"""gerar_teste.py — janelas sintéticas + características do Python, para tools/test_ai.c comparar com o C."""
import numpy as np, struct, os
import sinteticos as s
from features import caracteristicas
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "teste_paridade.bin")
s.rng = np.random.default_rng(7)
with open(out, "wb") as f:
    for c, ger in enumerate([s.repouso, s.voluntario, s.tremor]):
        for _ in range(300):
            g = ger().astype(np.float32)
            fsr = np.float32(s.rng.uniform(0, 100))
            feat = caracteristicas(g.astype(np.float64), float(fsr))
            f.write(g.tobytes()); f.write(struct.pack("<f", fsr)); f.write(feat.astype(np.float64).tobytes()); f.write(struct.pack("<i", c))
print("ok:", out)
