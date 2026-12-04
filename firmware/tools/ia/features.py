"""
features.py — extração de características da IA (espelho EXATO de src/ai_features.c).

Janela: 128 amostras do giroscópio do cabo (°/s, 3 eixos) a 100 Hz = 1,28 s.
Espectro: janela de Hann + DFT de 128 pontos (resolução 0,78 Hz), potência somada nos 3 eixos.
Características (6):
  0  log10(1 + P_lenta)    0–2,3 Hz   → movimento voluntário (levar à boca, inclinar)
  1  log10(1 + P_tremor)   3,1–11,7 Hz → tremor (Parkinson 4–6 Hz, essencial 4–12 Hz)
  2  log10(1 + P_alta)     12,5–49 Hz → vibração dos servos / ruído
  3  f_tremor (Hz)         centroide espectral na faixa do tremor
  4  razão_tremor          P_tremor / (P_lenta + P_tremor + P_alta)
  5  força FSR (%)
"""
import numpy as np

N = 128
FS = 100.0
K_LOW = (0, 2)      # bins inclusivos
K_TREM = (4, 15)
K_HIGH = (16, 63)
NOMES = ["log_P_lenta", "log_P_tremor", "log_P_alta", "f_tremor_Hz", "razao_tremor", "forca_fsr"]
CLASSES = ["repouso", "voluntario", "tremor"]

_n = np.arange(N)
HANN = (0.5 - 0.5 * np.cos(2.0 * np.pi * _n / N)).astype(np.float64)


def espectro(g):
    """g: array (N, 3) em °/s → potência por bin (0..N/2), somada nos 3 eixos."""
    X = np.fft.rfft(g * HANN[:, None], axis=0)          # (N/2+1, 3)
    P = (np.abs(X) ** 2) / (N * N)
    P[1:] *= 2.0
    return P.sum(axis=1)


def caracteristicas(g, fsr_pct=0.0):
    P = espectro(np.asarray(g, dtype=np.float64))
    pl = P[K_LOW[0]:K_LOW[1] + 1].sum()
    pt = P[K_TREM[0]:K_TREM[1] + 1].sum()
    ph = P[K_HIGH[0]:K_HIGH[1] + 1].sum()
    k = np.arange(K_TREM[0], K_TREM[1] + 1)
    pk = P[K_TREM[0]:K_TREM[1] + 1]
    fc = float((k * FS / N * pk).sum() / pk.sum()) if pk.sum() > 1e-6 else 0.0
    return np.array([np.log10(1 + pl), np.log10(1 + pt), np.log10(1 + ph), fc,
                     pt / (pl + pt + ph + 1e-3), fsr_pct], dtype=np.float64)


TREM_MIN_LOGP = 0.6   # = AI_TREM_MIN_LOGP em app_config.h


def trava_fisica(c, f):
    """Mesma regra de src/ai.c: sem energia na faixa do tremor não é tremor (ruído de espectro plano)."""
    if c == 2 and f[1] < TREM_MIN_LOGP:
        return 1 if f[0] > 0.4 else 0
    return c
