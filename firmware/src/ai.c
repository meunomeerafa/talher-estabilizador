/* ai.c — tarefa tAI: a cada 250 ms pega a última janela de 1,28 s do giroscópio, extrai as características
 * (ai_features.c), roda a árvore de decisão treinada no PC (ai_model.h) e vota as 3 últimas respostas. */
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "pico/stdlib.h"
#include "app_config.h"
#include "shared.h"
#include "ai.h"
#include "ai_model.h"

volatile uint8_t  g_ai_class = AI_REPOUSO;
volatile uint8_t  g_ai_raw   = AI_REPOUSO;
volatile float    g_ai_freq  = 0.0f;
volatile bool     g_ai_auto  = true;
volatile uint32_t g_ai_seq   = 0;
volatile uint32_t g_ai_us    = 0;
float             g_ai_feat[AI_NFEAT];

static float    s_ring[AI_N][3];
static uint32_t s_head;          // próxima posição a escrever
static uint32_t s_count;         // amostras recebidas (satura em AI_N)

void ai_push(const float w_dps[3]) {
    taskENTER_CRITICAL();
    s_ring[s_head][0] = w_dps[0];
    s_ring[s_head][1] = w_dps[1];
    s_ring[s_head][2] = w_dps[2];
    s_head = (s_head + 1) % AI_N;
    if (s_count < AI_N) s_count++;
    taskEXIT_CRITICAL();
}

const char *ai_class_name(uint8_t c)  { return c == AI_TREMOR ? "TREMOR" : c == AI_VOLUNTARIO ? "VOLUNTARIO" : "REPOUSO"; }
const char *ai_class_label(uint8_t c) { return c == AI_TREMOR ? "tremor" : c == AI_VOLUNTARIO ? "voluntario" : "repouso"; }

void task_ai(void *arg) {
    (void)arg;
    static float win[AI_N][3];
    uint8_t hist[3] = {AI_REPOUSO, AI_REPOUSO, AI_REPOUSO};
    int hi = 0;
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(AI_PERIOD_MS));
        if (s_count < AI_N) continue;                       // ainda enchendo a primeira janela

        taskENTER_CRITICAL();                               // copia em ordem cronológica
        uint32_t h = s_head;
        for (int i = 0; i < AI_N; i++) {
            uint32_t j = (h + i) % AI_N;
            win[i][0] = s_ring[j][0]; win[i][1] = s_ring[j][1]; win[i][2] = s_ring[j][2];
        }
        taskEXIT_CRITICAL();

        sensors_t se;
        float fsr = xQueuePeek(qSensors, &se, 0) == pdTRUE ? se.fsr_pct : 0.0f;
        float f[AI_NFEAT];
        ai_features((const float (*)[3])win, fsr, f);
        int c = ai_model_predict(f);
        if (c == AI_TREMOR && f[1] < AI_TREM_MIN_LOGP)      // ruído minúsculo com espectro plano ≠ tremor
            c = f[0] > 0.4f ? AI_VOLUNTARIO : AI_REPOUSO;

        hist[hi] = (uint8_t)c; hi = (hi + 1) % 3;
        uint8_t voto = g_ai_class;                          // empate total: mantém a anterior
        if (hist[0] == hist[1] || hist[0] == hist[2]) voto = hist[0];
        else if (hist[1] == hist[2])                  voto = hist[1];

        memcpy(g_ai_feat, f, sizeof f);
        g_ai_raw = (uint8_t)c;
        if (c == AI_TREMOR) g_ai_freq = f[3];
        g_ai_class = voto;
        g_ai_us = time_us_32();
        g_ai_seq++;
    }
}
