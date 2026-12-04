/* ai_features.h — extração de características da IA (C puro, testável no PC).
 * Espelho EXATO de tools/ia/features.py: qualquer mudança aqui tem de ser feita lá também. */
#pragma once

#define AI_N        128         // amostras por janela (1,28 s a 100 Hz)
#define AI_FS_HZ    100.0f
#define AI_NFEAT    6

enum { AI_REPOUSO = 0, AI_VOLUNTARIO = 1, AI_TREMOR = 2 };

/* g: AI_N amostras × 3 eixos do giroscópio do cabo (°/s), da mais antiga para a mais nova.
 * f: saída com AI_NFEAT características. fsr_pct entra como a 6ª. */
void ai_features(const float g[AI_N][3], float fsr_pct, float f[AI_NFEAT]);
