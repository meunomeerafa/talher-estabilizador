# Relatório do modelo de IA — colher estabilizadora

- Gerado em 2026-11-30 15:43
- Dados: 9000 sintéticos + 0 reais
- Modelo: árvore de decisão (profundidade 5, 10 folhas), classes balanceadas
- Acurácia (25% de teste): **99.6%**

## Matriz de confusão (linhas = real, colunas = previsto)

| | repouso | voluntario | tremor |
|---|---|---|---|
| **repouso** | 750 | 0 | 0 |
| **voluntario** | 1 | 746 | 3 |
| **tremor** | 0 | 4 | 746 |

## Por classe

```
              precision    recall  f1-score   support

     repouso      0.999     1.000     0.999       750
  voluntario      0.995     0.995     0.995       750
      tremor      0.996     0.995     0.995       750

    accuracy                          0.996      2250
   macro avg      0.996     0.996     0.996      2250
weighted avg      0.996     0.996     0.996      2250
```

## Importância das características

| característica | importância |
|---|---|
| log_P_lenta | 0.498 |
| razao_tremor | 0.491 |
| log_P_tremor | 0.008 |
| log_P_alta | 0.003 |
| f_tremor_Hz | 0.000 |
| forca_fsr | 0.000 |

## Árvore

```
|--- razao_tremor <= 0.27
|   |--- log_P_lenta <= 0.40
|   |   |--- f_tremor_Hz <= 5.88
|   |   |   |--- class: 0
|   |   |--- f_tremor_Hz >  5.88
|   |   |   |--- forca_fsr <= 59.62
|   |   |   |   |--- log_P_lenta <= 0.32
|   |   |   |   |   |--- class: 0
|   |   |   |   |--- log_P_lenta >  0.32
|   |   |   |   |   |--- class: 0
|   |   |   |--- forca_fsr >  59.62
|   |   |   |   |--- class: 0
|   |--- log_P_lenta >  0.40
|   |   |--- log_P_tremor <= 2.39
|   |   |   |--- log_P_alta <= 0.86
|   |   |   |   |--- razao_tremor <= 0.13
|   |   |   |   |   |--- class: 1
|   |   |   |   |--- razao_tremor >  0.13
|   |   |   |   |   |--- class: 1
|   |   |   |--- log_P_alta >  0.86
|   |   |   |   |--- class: 2
|   |   |--- log_P_tremor >  2.39
|   |   |   |--- class: 2
|--- razao_tremor >  0.27
|   |--- log_P_tremor <= 1.71
|   |   |--- class: 2
|   |--- log_P_tremor >  1.71
|   |   |--- class: 2
```
