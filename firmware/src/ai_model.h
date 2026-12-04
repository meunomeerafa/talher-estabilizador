/* ai_model.h — GERADO por tools/ia/treinar.py. Não edite à mão.
 * gerado: 2026-11-30 15:43
 * dados: 9000 sintéticos + 0 reais
 * acuracia_teste: 99.6%
 * acuracia_dados_reais: -
 * profundidade: 5
 * folhas: 10
 */
#pragma once

/* árvore de decisão: f[] = características de ai_features.c; retorna 0 repouso, 1 voluntário, 2 tremor */
static inline int ai_model_predict(const float *f) {
    if (f[4] <= 0.274603f) {   /* razao_tremor */
        if (f[0] <= 0.403605f) {   /* log_P_lenta */
            return 0;   /* repouso */
        } else {
            if (f[1] <= 2.394716f) {   /* log_P_tremor */
                if (f[2] <= 0.856432f) {   /* log_P_alta */
                    return 1;   /* voluntario */
                } else {
                    return 2;   /* tremor */
                }
            } else {
                return 2;   /* tremor */
            }
        }
    } else {
        return 2;   /* tremor */
    }
}
