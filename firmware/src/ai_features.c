/* ai_features.c — espectro do giroscópio (Hann + FFT radix-2 de 128 pontos) e as 6 características da IA.
 * Mesmo cálculo de tools/ia/features.py (verificado por tools/test_ai.c). */
#include "ai_features.h"
#include <math.h>

#define K_LOW0   0
#define K_LOW1   2
#define K_TREM0  4
#define K_TREM1  15
#define K_HIGH0  16
#define K_HIGH1  63

static float s_hann[AI_N];
static float s_cos[AI_N / 2], s_sin[AI_N / 2];
static int   s_ready;

static void tables(void) {
    for (int n = 0; n < AI_N; n++) s_hann[n] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * n / AI_N);
    for (int k = 0; k < AI_N / 2; k++) { s_cos[k] = cosf(2.0f * (float)M_PI * k / AI_N); s_sin[k] = -sinf(2.0f * (float)M_PI * k / AI_N); }
    s_ready = 1;
}

/* FFT complexa in-place, radix-2, decimação no tempo (N = 128) */
static void fft(float *re, float *im) {
    for (int i = 1, j = 0; i < AI_N; i++) {          // reordenação bit-reversa
        int bit = AI_N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= AI_N; len <<= 1) {
        int half = len >> 1, step = AI_N / len;
        for (int i = 0; i < AI_N; i += len)
            for (int k = 0; k < half; k++) {
                float wr = s_cos[k * step], wi = s_sin[k * step];
                int a = i + k, b = a + half;
                float tr = re[b] * wr - im[b] * wi, ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] += tr;        im[a] += ti;
            }
    }
}

void ai_features(const float g[AI_N][3], float fsr_pct, float f[AI_NFEAT]) {
    static float re[AI_N], im[AI_N], P[AI_N / 2 + 1];   // estático: não pesa na pilha da tarefa
    if (!s_ready) tables();
    for (int k = 0; k <= AI_N / 2; k++) P[k] = 0.0f;

    for (int ax = 0; ax < 3; ax++) {
        for (int n = 0; n < AI_N; n++) { re[n] = g[n][ax] * s_hann[n]; im[n] = 0.0f; }
        fft(re, im);
        for (int k = 0; k <= AI_N / 2; k++) {
            float p = (re[k] * re[k] + im[k] * im[k]) / (float)(AI_N * AI_N);
            P[k] += k ? 2.0f * p : p;
        }
    }
    float pl = 0, pt = 0, ph = 0, num = 0;
    for (int k = K_LOW0;  k <= K_LOW1;  k++) pl += P[k];
    for (int k = K_TREM0; k <= K_TREM1; k++) { pt += P[k]; num += k * (AI_FS_HZ / AI_N) * P[k]; }
    for (int k = K_HIGH0; k <= K_HIGH1; k++) ph += P[k];

    f[0] = log10f(1.0f + pl);
    f[1] = log10f(1.0f + pt);
    f[2] = log10f(1.0f + ph);
    f[3] = pt > 1e-6f ? num / pt : 0.0f;
    f[4] = pt / (pl + pt + ph + 1e-3f);
    f[5] = fsr_pct;
}
