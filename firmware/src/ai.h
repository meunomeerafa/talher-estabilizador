/* ai.h — IA embarcada: classificador de movimento (repouso / voluntário / tremor) */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "ai_features.h"

extern volatile uint8_t  g_ai_class;        // classe atual (após votação de 3)
extern volatile float    g_ai_freq;         // frequência do tremor (Hz)
extern volatile bool     g_ai_auto;         // predição automática quando há tremor (padrão: ligada)
extern volatile uint32_t g_ai_seq;          // incrementa a cada nova inferência
extern volatile uint32_t g_ai_us;           // tempo da última inferência (µs)
extern float             g_ai_feat[AI_NFEAT];   // características da última janela
extern volatile uint8_t  g_ai_raw;          // classe da última janela, sem votação

void ai_push(const float w_dps[3]);         // tIMU: 1 amostra do giro do cabo (°/s) a 100 Hz
void task_ai(void *arg);
const char *ai_class_name(uint8_t c);       // "REPOUSO" / "VOLUNTARIO" / "TREMOR"
const char *ai_class_label(uint8_t c);      // "repouso" / "voluntario" / "tremor" (arquivos de treino)
