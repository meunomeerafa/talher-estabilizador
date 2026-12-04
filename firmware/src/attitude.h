/**
 * attitude.h — filtro de atitude "anti-vibração" + cinemática inversa de nivelamento.
 * Código C puro (sem SDK): também compila no PC para teste (tools/test_attitude.c).
 *
 * Referencial do CABO (igual ao CAD): X = ao longo do cabo, para a ponta da colher;
 * Y = para cima; Z = lateral (direita, olhando do cabo para a ponta).
 */
#pragma once
#include <stdbool.h>

typedef struct {
    float R[3][3];   // rotação cabo -> mundo estimada (yaw livre)
    float fbar[3];   // média do acelerômetro no referencial do mundo (g)
    bool  init;
} att_filter_t;

/* Inicializa com a primeira leitura do acelerômetro (já no referencial do cabo, em g). */
void att_init(att_filter_t *f, const float a_h[3]);

/* Um passo do filtro.
 * w_h: giro no referencial do cabo (rad/s, bias já descontado); a_h: acelerômetro (g); dt (s).
 * Integra o giro numa rotação completa e corrige a inclinação com a MÉDIA do acelerômetro
 * girado para o mundo — lá a aceleração do tremor tem média zero (sem retificação). */
void att_update(att_filter_t *f, const float w_h[3], const float a_h[3], float dt, float tau, float kp);

/* Vetor "para cima" do mundo expresso no cabo: u = Rᵀ·ŷ. */
void att_up(const att_filter_t *f, float u[3]);

/* Inclinação do cabo (°): pitch > 0 = ponta para cima; roll > 0 = tomba para a direita. */
void att_handle_tilt(const float u[3], float *pitch_deg, float *roll_deg);

/* Predição de primeira ordem: gira u por −ω·lead (cobre o atraso da malha). */
void att_predict_up(const float u[3], const float w_h[3], float lead_s, float out[3]);

/* IK de forma fechada para a cadeia cabo → Rx(q_roll) → Rz(q_pitch) → colher:
 *   q_pitch = −asin(ux),  q_roll = atan2(uz, uy)   (graus, relativos à posição de nível) */
void ik_level(const float u[3], float *q_pitch_deg, float *q_roll_deg);

/* utilitários */
void mat_from_to(const float a[3], const float b[3], float R[3][3]);
void mat_mul_vec(const float M[3][3], const float v[3], float out[3]);
