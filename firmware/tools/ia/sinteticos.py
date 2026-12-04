"""
sinteticos.py — janelas de giroscópio sintéticas para o modelo inicial (antes de existirem dados reais).

Modelos físicos usados (°/s no referencial do cabo, 100 Hz):
  repouso    : ruído do MPU6050 (~0,1 °/s), vibração dos servos segurando posição (20–45 Hz, 0,3–1,5 °/s),
               micro-movimentos lentos da mão apoiada (< 0,5 Hz, < 2 °/s)
  voluntario : movimentos de 0,2–1,5 Hz com 10–120 °/s (levar a colher à boca, inclinar, girar), com perfil
               de mínimo "jerk", + ruído e vibração dos servos (que reagem ao movimento)
  tremor     : oscilação de 3,5–11 Hz, amplitude angular 0,5–8° (pico de giro = 2πfA), em 1–3 eixos, com
               modulação de amplitude; em metade dos casos somada a um movimento voluntário (tremor de ação)
"""
import numpy as np
from features import N, FS, caracteristicas

rng = np.random.default_rng(42)
t = np.arange(N) / FS


def _ruido(amp=0.12):
    return rng.normal(0, amp, (N, 3))


def _servos():
    f = rng.uniform(20, 45)
    a = rng.uniform(0.3, 1.5)
    ph = rng.uniform(0, 2 * np.pi, 3)
    d = rng.normal(0, 1, 3)
    d /= np.linalg.norm(d)
    return a * np.sin(2 * np.pi * f * t[:, None] + ph) * d


def _direcao(n_eixos=None):
    d = rng.normal(0, 1, 3)
    if n_eixos == 1:
        d = np.zeros(3); d[rng.integers(0, 3)] = 1
    return d / np.linalg.norm(d)


def repouso():
    # metade sem vibração dos servos (servos desligados / parados): só ruído branco, cuja potência se espalha
    # por todas as faixas (razão_tremor ≈ 0,19) — o modelo tem de aprender que isso NÃO é tremor
    g = _ruido(rng.uniform(0.03, 1.0)) + (_servos() if rng.random() < 0.5 else 0)
    drift = rng.uniform(0, 2.0) * np.sin(2 * np.pi * rng.uniform(0.05, 0.5) * t + rng.uniform(0, 6))
    return g + drift[:, None] * _direcao()


def voluntario():
    g = _ruido() + _servos() * rng.uniform(0.5, 4.0)   # servos reagem ao movimento: vibração maior
    for _ in range(rng.integers(1, 4)):
        f = rng.uniform(0.2, 1.5)
        a = rng.uniform(10, 120) / rng.integers(1, 3)
        # perfil suave tipo mínimo-jerk (seno elevado) com fase aleatória
        s = a * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi)) ** rng.choice([1, 3])
        g += s[:, None] * _direcao()
    return g


def tremor():
    f = rng.uniform(3.5, 11.0)
    A = rng.uniform(0.5, 8.0)                       # graus
    pico = 2 * np.pi * f * A                        # °/s
    mod = 1 + rng.uniform(0, 0.35) * np.sin(2 * np.pi * rng.uniform(0.2, 0.8) * t + rng.uniform(0, 6))
    g = _ruido() + _servos() * rng.uniform(0.5, 2.5)
    nd = rng.choice([1, 2, 3])
    for i in range(nd):
        g += (pico / nd ** 0.5) * mod[:, None] * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))[:, None] * _direcao(1 if nd == 1 else None)
    g += (0.18 * pico) * np.sin(2 * np.pi * 2 * f * t)[:, None] * _direcao() * (2 * f < 49)   # 2º harmônico
    if rng.random() < 0.5:
        g += voluntario() * rng.uniform(0.3, 1.0)
    return g


def gerar(n_por_classe=3000):
    X, y = [], []
    geradores = [repouso, voluntario, tremor]
    for c, ger in enumerate(geradores):
        for _ in range(n_por_classe):
            fsr = rng.uniform(0, 100) if c else rng.uniform(0, 60)
            X.append(caracteristicas(ger(), fsr))
            y.append(c)
    return np.array(X), np.array(y)
