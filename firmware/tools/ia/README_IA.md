# IA embarcada — classificador de movimento (v2.6)

A colher reconhece **sozinha**, dentro do Pico e em tempo real, o que a mão está fazendo:

| Classe | O que é | O que a colher faz |
|---|---|---|
| **REPOUSO** | mão parada / colher apoiada | estabiliza normalmente |
| **VOLUNTÁRIO** | movimento intencional lento (levar à boca, inclinar, girar) | estabiliza normalmente |
| **TREMOR** | oscilação involuntária de 3–12 Hz (Parkinson ~4–6 Hz, tremor essencial 4–12 Hz) | **liga a predição de fase** sozinha e mostra a frequência |

O OLED mostra o resultado na 2ª linha, por exemplo `IA: TREMOR 5.0HZ`, e a 1ª linha ganha `+PRED` enquanto houver tremor.

![Telas do OLED no emulador](oled_ia_emulador.png)

## Como funciona (pipeline)

```
MPU6050 200 Hz → giro no referencial do cabo → 1 a cada 2 amostras (100 Hz) → buffer circular de 128 amostras (1,28 s)
   └─ tAI (núcleo 1, a cada 250 ms): janela de Hann → FFT de 128 pontos (3 eixos) → 6 características
        → árvore de decisão (treinada no PC, exportada para C) → trava física → voto das 3 últimas → g_ai_class
             ├─ tDisplay: "IA: TREMOR 5.0HZ"
             └─ tControl: predição ligada enquanto a classe for TREMOR
```

**Características** (`src/ai_features.c` = `tools/ia/features.py`, mesmas contas):

| # | Característica | Faixa | Por quê |
|---|---|---|---|
| 0 | log10(1 + P_lenta) | 0–2,3 Hz | energia do movimento voluntário |
| 1 | log10(1 + P_tremor) | 3,1–11,7 Hz | energia do tremor |
| 2 | log10(1 + P_alta) | 12,5–49 Hz | vibração dos servos / ruído |
| 3 | f_tremor | centroide 3–12 Hz | frequência do tremor (mostrada no OLED) |
| 4 | razão_tremor | P_tremor / P_total | "quanto do movimento é tremor" (independe da amplitude) |
| 5 | força no FSR (%) | — | contexto: como a pessoa segura o talher |

**Modelo:** árvore de decisão (scikit-learn, profundidade ≤ 5, ~10 folhas), exportada como `if/else` em
`src/ai_model.h`. A árvore foi escolhida porque é **explicável** (dá para mostrar no relatório cada regra), roda em
microssegundos sem FPU, ocupa < 1 KB e não precisa de biblioteca nenhuma no Pico.

**Trava física:** se a energia na faixa do tremor for desprezível (`log10(1+P_tremor) < 0,6`, ≈ ±0,1° a 5 Hz), não é
tremor, mesmo que o espectro do ruído do sensor seja "plano". **Voto de 3:** a classe só muda quando 2 das 3 últimas
janelas concordam (evita o display piscar). **Latência:** o tremor é detectado em ~1,5 s.

**Custo no Pico:** 3 FFTs de 128 pontos + árvore a cada 250 ms no núcleo 1 (poucos ms de CPU), ~3,5 KB de RAM.
O laço de controle (núcleo 0) não é afetado.

## Resultados

Modelo inicial, treinado com **9 000 janelas sintéticas** (modelos físicos de repouso, movimento voluntário de
0,2–1,5 Hz e tremor de 3,5–11 Hz com 0,5–8° de amplitude, com e sem movimento voluntário junto, mais a vibração dos
servos e o ruído do MPU6050). Teste em 25 % separados: **99,6 % de acerto** (matriz de confusão e importância das
características em [`relatorio_ia.md`](relatorio_ia.md)).

Validação:
- **C × Python:** `tools/test_ai.c` compara as características calculadas no firmware com as do Python em 900 janelas:
  erro relativo < 4·10⁻⁵ e a **mesma classe em 900/900**.
- **Emulador do RP2040 (firmware real):** cabo parado → `REPOUSO`; levar à boca a 0,4 Hz → `VOLUNTARIO`;
  tremor de 5 Hz ±4° → `TREMOR 5.0HZ` + predição ligada; tremor para → `REPOUSO` (imagem acima).

> Os números acima são em dados sintéticos. Para o relatório, o ideal é **retreinar com dados da própria colher**
> (abaixo, ~10 min) e apresentar a acurácia em dados reais.

## Retreinar com dados reais da colher

1. Grave cada classe pelo terminal (cada comando imprime 4 linhas `AI,...` por segundo):
   ```
   ai gravar repouso 60       ← colher apoiada / mão parada
   ai gravar voluntario 60    ← movimentos normais de comer: levar à boca, voltar, pegar comida
   ai gravar tremor 60        ← simule o tremor: balance o punho rápido (4–8 vezes por segundo)
   ```
   Dá para gravar várias vezes, com pessoas diferentes. Salve **todo o texto do terminal** num arquivo
   (ex.: `dados.txt`; linhas que não começam com `AI,` são ignoradas).
2. No PC:
   ```bash
   pip install numpy scikit-learn
   cd tools/ia
   python treinar.py dados.txt            # sintéticos + reais (dado real pesa 5×)
   python treinar.py --so-reais dados.txt # só os reais
   ```
   Ele imprime a acurácia, a matriz de confusão, regrava `src/ai_model.h` e `relatorio_ia.md`.
3. Recompile e grave o `.uf2` (mesmo procedimento de sempre).

## Comandos no terminal
| Comando | Função |
|---|---|
| `ai` | classe atual, frequência e as 6 características da última janela |
| `ai auto on\|off` | liga/desliga a predição automática por tremor (padrão: on) |
| `ai gravar <classe> <s>` | grava dados de treino |
| `status` | também mostra a linha `IA: ...` |

## Arquivos
| Arquivo | Função |
|---|---|
| `src/ai_features.c/.h` | janela de Hann, FFT radix-2, características (C puro, testável no PC) |
| `src/ai.c/.h` | buffer circular, tarefa tAI, trava física, votação, comandos |
| `src/ai_model.h` | árvore de decisão **gerada** pelo `treinar.py` |
| `tools/ia/features.py` | as mesmas características em Python |
| `tools/ia/sinteticos.py` | gerador de dados sintéticos |
| `tools/ia/treinar.py` | treino, métricas, exportação para C, relatório |
| `tools/ia/gerar_teste.py` + `tools/test_ai.c` | teste de paridade C × Python |
