/* test_ai.c — confere que src/ai_features.c dá os mesmos números que tools/ia/features.py.
 * python3 ia/gerar_teste.py && gcc -O2 -I../src test_ai.c ../src/ai_features.c -lm -o test_ai && ./test_ai */
#include <stdio.h>
#include <math.h>
#include "ai_features.h"
#include "ai_model.h"
int main(void) {
    FILE *fp = fopen("ia/teste_paridade.bin", "rb");
    if (!fp) { printf("rode antes: python3 ia/gerar_teste.py\n"); return 1; }
    static float g[AI_N][3]; double fpy[AI_NFEAT]; float fsr; int cls, n = 0, ok_cls = 0, ok_model = 0;
    double maxerr[AI_NFEAT] = {0};
    while (fread(g, sizeof g, 1, fp) == 1 && fread(&fsr, 4, 1, fp) == 1 && fread(fpy, sizeof fpy, 1, fp) == 1 && fread(&cls, 4, 1, fp) == 1) {
        float f[AI_NFEAT];
        ai_features((const float (*)[3])g, fsr, f);
        for (int i = 0; i < AI_NFEAT; i++) { double e = fabs(f[i] - fpy[i]) / (fabs(fpy[i]) + 1e-3); if (e > maxerr[i]) maxerr[i] = e; }
        float fp32[AI_NFEAT]; for (int i = 0; i < AI_NFEAT; i++) fp32[i] = (float)fpy[i];
        ok_model += ai_model_predict(f) == ai_model_predict(fp32);
        ok_cls += ai_model_predict(f) == cls;
        n++;
    }
    printf("janelas: %d\nerro relativo máximo por característica:", n);
    for (int i = 0; i < AI_NFEAT; i++) printf(" %.2e", maxerr[i]);
    printf("\nmesma classe C vs Python: %d/%d\nacerto do modelo em C (rótulo verdadeiro): %.1f%%\n", ok_model, n, 100.0 * ok_cls / n);
    return ok_model == n ? 0 : 1;
}
