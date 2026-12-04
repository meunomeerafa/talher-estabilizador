#include "attitude.h"
#include <math.h>
#include <string.h>

#define RAD2DEG 57.29577951f

static void v_norm(float v[3]) {
    float l = sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
    if (l < 1e-12f) return;
    v[0] /= l; v[1] /= l; v[2] /= l;
}

static void v_cross(const float a[3], const float b[3], float o[3]) {
    float x = a[1]*b[2] - a[2]*b[1], y = a[2]*b[0] - a[0]*b[2], z = a[0]*b[1] - a[1]*b[0];
    o[0] = x; o[1] = y; o[2] = z;
}

static void m_mul(const float A[3][3], const float B[3][3], float O[3][3]) {
    float T[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            T[i][j] = A[i][0]*B[0][j] + A[i][1]*B[1][j] + A[i][2]*B[2][j];
    memcpy(O, T, sizeof(T));
}

void mat_mul_vec(const float M[3][3], const float v[3], float out[3]) {
    float o0 = M[0][0]*v[0] + M[0][1]*v[1] + M[0][2]*v[2];
    float o1 = M[1][0]*v[0] + M[1][1]*v[1] + M[1][2]*v[2];
    float o2 = M[2][0]*v[0] + M[2][1]*v[1] + M[2][2]*v[2];
    out[0] = o0; out[1] = o1; out[2] = o2;
}

/* Rodrigues: rotação de vetor φ (rad) */
static void m_exp(const float p[3], float R[3][3]) {
    float th = sqrtf(p[0]*p[0] + p[1]*p[1] + p[2]*p[2]);
    if (th < 1e-9f) {
        /* aproximação de 1ª ordem: I + [φ]x */
        R[0][0] = 1;     R[0][1] = -p[2]; R[0][2] =  p[1];
        R[1][0] = p[2];  R[1][1] = 1;     R[1][2] = -p[0];
        R[2][0] = -p[1]; R[2][1] = p[0];  R[2][2] = 1;
        return;
    }
    float k[3] = {p[0]/th, p[1]/th, p[2]/th};
    float s = sinf(th), c = 1.0f - cosf(th);
    float K[3][3] = {{0, -k[2], k[1]}, {k[2], 0, -k[0]}, {-k[1], k[0], 0}};
    float K2[3][3];
    m_mul(K, K, K2);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            R[i][j] = (i == j ? 1.0f : 0.0f) + s*K[i][j] + c*K2[i][j];
}

/* Gram–Schmidt nas colunas: mantém R ortonormal apesar do arredondamento em float */
static void m_orth(float R[3][3]) {
    float x[3] = {R[0][0], R[1][0], R[2][0]}, y[3] = {R[0][1], R[1][1], R[2][1]}, z[3];
    v_norm(x);
    float d = x[0]*y[0] + x[1]*y[1] + x[2]*y[2];
    y[0] -= d*x[0]; y[1] -= d*x[1]; y[2] -= d*x[2];
    v_norm(y);
    v_cross(x, y, z);
    for (int i = 0; i < 3; i++) { R[i][0] = x[i]; R[i][1] = y[i]; R[i][2] = z[i]; }
}

void mat_from_to(const float a_in[3], const float b_in[3], float R[3][3]) {
    float a[3] = {a_in[0], a_in[1], a_in[2]}, b[3] = {b_in[0], b_in[1], b_in[2]}, c[3];
    v_norm(a); v_norm(b);
    v_cross(a, b, c);
    float s = sqrtf(c[0]*c[0] + c[1]*c[1] + c[2]*c[2]);
    float co = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    if (s < 1e-9f) {
        if (co > 0) { float I[3][3] = {{1,0,0},{0,1,0},{0,0,1}}; memcpy(R, I, sizeof(I)); return; }
        /* 180°: gira em torno de qualquer eixo perpendicular */
        float ax[3] = {1, 0, 0};
        if (fabsf(a[0]) > 0.9f) { ax[0] = 0; ax[2] = 1; }
        v_cross(a, ax, c); v_norm(c);
        float p[3] = {c[0]*3.14159265f, c[1]*3.14159265f, c[2]*3.14159265f};
        m_exp(p, R);
        return;
    }
    float th = atan2f(s, co);
    float p[3] = {c[0]/s*th, c[1]/s*th, c[2]/s*th};
    m_exp(p, R);
}

void att_init(att_filter_t *f, const float a_h[3]) {
    const float up[3] = {0, 1, 0};
    mat_from_to(a_h, up, f->R);
    f->fbar[0] = 0; f->fbar[1] = 1; f->fbar[2] = 0;
    f->init = true;
}

void att_update(att_filter_t *f, const float w_h[3], const float a_h[3], float dt, float tau, float kp) {
    /* 1) propaga com o giroscópio: R ← R · exp([ω]·dt) */
    float p[3] = {w_h[0]*dt, w_h[1]*dt, w_h[2]*dt}, E[3][3];
    m_exp(p, E);
    m_mul(f->R, E, f->R);

    /* 2) acelerômetro no mundo, passa-baixa */
    float fw[3];
    mat_mul_vec(f->R, a_h, fw);
    float al = dt / tau;
    for (int i = 0; i < 3; i++) f->fbar[i] += (fw[i] - f->fbar[i]) * al;

    /* 3) correção: rotação que leva f̄ para ŷ, aplicada no mundo */
    float fb[3] = {f->fbar[0], f->fbar[1], f->fbar[2]}, e[3];
    const float up[3] = {0, 1, 0};
    v_norm(fb);
    v_cross(fb, up, e);
    float q[3] = {e[0]*kp*dt, e[1]*kp*dt, e[2]*kp*dt}, C[3][3];
    m_exp(q, C);
    m_mul(C, f->R, f->R);
    m_orth(f->R);
}

void att_up(const att_filter_t *f, float u[3]) {
    /* Rᵀ·ŷ = segunda linha de R */
    u[0] = f->R[1][0]; u[1] = f->R[1][1]; u[2] = f->R[1][2];
}

void att_handle_tilt(const float u[3], float *pitch_deg, float *roll_deg) {
    float ux = u[0] > 1 ? 1 : (u[0] < -1 ? -1 : u[0]);
    *pitch_deg = asinf(ux) * RAD2DEG;
    *roll_deg  = atan2f(-u[2], u[1]) * RAD2DEG;
}

void att_predict_up(const float u[3], const float w_h[3], float lead_s, float out[3]) {
    float c[3];
    v_cross(w_h, u, c);
    out[0] = u[0] - c[0]*lead_s; out[1] = u[1] - c[1]*lead_s; out[2] = u[2] - c[2]*lead_s;
    v_norm(out);
}

void ik_level(const float u[3], float *q_pitch_deg, float *q_roll_deg) {
    float ux = u[0] > 1 ? 1 : (u[0] < -1 ? -1 : u[0]);
    *q_pitch_deg = -asinf(ux) * RAD2DEG;
    *q_roll_deg  = atan2f(u[2], u[1]) * RAD2DEG;
}
