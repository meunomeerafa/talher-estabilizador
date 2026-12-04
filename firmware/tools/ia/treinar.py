"""
treinar.py — treina a árvore de decisão da colher e gera src/ai_model.h para o firmware.

Uso:
  pip install numpy scikit-learn
  python treinar.py                                  # só dados sintéticos (modelo inicial)
  python treinar.py dados_reais.txt [mais.txt ...]   # sintéticos + dados reais gravados com 'ai gravar'
  python treinar.py --so-reais dados_reais.txt       # só dados reais

Os arquivos de dados reais são o texto do terminal (pode colar tudo): só as linhas que começam com
"AI," são usadas, no formato  AI,<classe>,f0,f1,f2,f3,f4,f5   (classe: repouso | voluntario | tremor).
Gera também relatorio_ia.md com acurácia, matriz de confusão e importância das características (para o relatório).
"""
import argparse
import datetime
import os
import sys

import numpy as np
from sklearn.metrics import accuracy_score, classification_report, confusion_matrix
from sklearn.model_selection import train_test_split
from sklearn.tree import DecisionTreeClassifier, export_text

from features import CLASSES, NOMES, trava_fisica

AQUI = os.path.dirname(os.path.abspath(__file__))
SAIDA_H = os.path.normpath(os.path.join(AQUI, "..", "..", "src", "ai_model.h"))


def ler_reais(arquivos):
    X, y = [], []
    for arq in arquivos:
        with open(arq, encoding="utf-8", errors="replace") as f:
            for linha in f:
                linha = linha.strip()
                if not linha.startswith("AI,"):
                    continue
                p = linha.split(",")
                if len(p) != 2 + len(NOMES) or p[1] not in CLASSES:
                    continue
                X.append([float(v) for v in p[2:]])
                y.append(CLASSES.index(p[1]))
    return np.array(X), np.array(y)


def exportar_c(clf, caminho, info):
    t = clf.tree_
    linhas = []

    def classes_sob(i):
        if t.children_left[i] == t.children_right[i]:
            return {int(np.argmax(t.value[i][0]))}
        return classes_sob(t.children_left[i]) | classes_sob(t.children_right[i])

    def no(i, ind):
        pad = "    " * ind
        cs = classes_sob(i)
        if len(cs) == 1:                       # subárvore inteira dá a mesma classe → vira folha
            c = cs.pop()
            linhas.append(f"{pad}return {c};   /* {CLASSES[c]} */")
            return
        if t.children_left[i] == t.children_right[i]:
            linhas.append(f"{pad}return {int(np.argmax(t.value[i][0]))};   /* {CLASSES[int(np.argmax(t.value[i][0]))]} */")
            return
        f, th = t.feature[i], t.threshold[i]
        linhas.append(f"{pad}if (f[{f}] <= {th:.6f}f) {{   /* {NOMES[f]} */")
        no(t.children_left[i], ind + 1)
        linhas.append(f"{pad}}} else {{")
        no(t.children_right[i], ind + 1)
        linhas.append(f"{pad}}}")

    no(0, 1)
    with open(caminho, "w", encoding="utf-8") as h:
        h.write("/* ai_model.h — GERADO por tools/ia/treinar.py. Não edite à mão.\n")
        for k, v in info.items():
            h.write(f" * {k}: {v}\n")
        h.write(" */\n#pragma once\n\n")
        h.write("/* árvore de decisão: f[] = características de ai_features.c; retorna 0 repouso, 1 voluntário, 2 tremor */\n")
        h.write("static inline int ai_model_predict(const float *f) {\n")
        h.write("\n".join(linhas) + "\n}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dados", nargs="*", help="arquivos com linhas AI,<classe>,... gravadas pelo firmware")
    ap.add_argument("--so-reais", action="store_true")
    ap.add_argument("--profundidade", type=int, default=5)
    ap.add_argument("--saida", default=SAIDA_H)
    a = ap.parse_args()

    Xs, ys = np.empty((0, len(NOMES))), np.empty(0, int)
    if not a.so_reais:
        from sinteticos import gerar
        Xs, ys = gerar()
    Xr, yr = ler_reais(a.dados) if a.dados else (np.empty((0, len(NOMES))), np.empty(0, int))
    if a.dados and len(yr) == 0:
        sys.exit("Nenhuma linha 'AI,<classe>,...' encontrada nos arquivos.")
    X = np.vstack([Xs, Xr]) if len(Xr) else Xs
    y = np.concatenate([ys, yr]) if len(yr) else ys
    w = np.concatenate([np.ones(len(ys)), np.full(len(yr), 5.0)]) if len(yr) else np.ones(len(ys))  # dado real vale 5×
    if len(y) == 0:
        sys.exit("Sem dados.")

    Xtr, Xte, ytr, yte, wtr, _ = train_test_split(X, y, w, test_size=0.25, random_state=1, stratify=y)
    clf = DecisionTreeClassifier(max_depth=a.profundidade, min_samples_leaf=10, class_weight="balanced", random_state=1)
    clf.fit(Xtr, ytr, sample_weight=wtr)
    pred = np.array([trava_fisica(int(c), f) for c, f in zip(clf.predict(Xte), Xte)])   # = firmware
    acc = accuracy_score(yte, pred)
    cm = confusion_matrix(yte, pred, labels=[0, 1, 2])
    rep = classification_report(yte, pred, labels=[0, 1, 2], target_names=CLASSES, digits=3)
    acc_real = None
    if len(yr):
        acc_real = accuracy_score(yr, [trava_fisica(int(c), f) for c, f in zip(clf.predict(Xr), Xr)])

    print(f"Amostras: {len(ys)} sintéticas + {len(yr)} reais   |   folhas: {clf.get_n_leaves()}, profundidade: {clf.get_depth()}")
    print(f"Acurácia no teste: {acc*100:.1f}%" + (f"   |   nos dados reais: {acc_real*100:.1f}%" if acc_real is not None else ""))
    print("Matriz de confusão (linhas = real, colunas = previsto):", CLASSES)
    print(cm)
    print(rep)

    info = {"gerado": datetime.datetime.now().strftime("%Y-%m-%d %H:%M"),
            "dados": f"{len(ys)} sintéticos + {len(yr)} reais",
            "acuracia_teste": f"{acc*100:.1f}%",
            "acuracia_dados_reais": f"{acc_real*100:.1f}%" if acc_real is not None else "-",
            "profundidade": clf.get_depth(), "folhas": clf.get_n_leaves()}
    exportar_c(clf, a.saida, info)
    print(f"→ modelo escrito em {a.saida}  (recompile o firmware)")

    imp = sorted(zip(NOMES, clf.feature_importances_), key=lambda x: -x[1])
    with open(os.path.join(AQUI, "relatorio_ia.md"), "w", encoding="utf-8") as r:
        r.write("# Relatório do modelo de IA — colher estabilizadora\n\n")
        r.write(f"- Gerado em {info['gerado']}\n- Dados: {info['dados']}\n")
        r.write(f"- Modelo: árvore de decisão (profundidade {clf.get_depth()}, {clf.get_n_leaves()} folhas), classes balanceadas\n")
        r.write(f"- Acurácia (25% de teste): **{acc*100:.1f}%**" + (f"; nos dados reais: **{acc_real*100:.1f}%**" if acc_real is not None else "") + "\n\n")
        r.write("## Matriz de confusão (linhas = real, colunas = previsto)\n\n| | " + " | ".join(CLASSES) + " |\n|---|---|---|---|\n")
        for i, c in enumerate(CLASSES):
            r.write(f"| **{c}** | " + " | ".join(str(v) for v in cm[i]) + " |\n")
        r.write("\n## Por classe\n\n```\n" + rep + "```\n\n## Importância das características\n\n| característica | importância |\n|---|---|\n")
        for n, v in imp:
            r.write(f"| {n} | {v:.3f} |\n")
        r.write("\n## Árvore\n\n```\n" + export_text(clf, feature_names=NOMES) + "```\n")
    print("→ relatório em tools/ia/relatorio_ia.md")


if __name__ == "__main__":
    main()
