"""Simulação do talher: porte fiel de firmware/src/attitude.c + cenários de tools/test_attitude.c
+ malha de controle (tIMU 200 Hz, tControl 50 Hz, servo de 1ª ordem). Gera CSVs e um resumo."""
import json, math, sys
import numpy as np

D2R = math.pi / 180
OUT = sys.argv[1] if len(sys.argv) > 1 else '.'

# ---------------- porte de attitude.c ----------------
def m_exp(p):
    th = np.linalg.norm(p)
    if th < 1e-9:
        return np.array([[1, -p[2], p[1]], [p[2], 1, -p[0]], [-p[1], p[0], 1]], float)
    k = p / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)

def m_orth(R):
    x = R[:, 0] / np.linalg.norm(R[:, 0]); y = R[:, 1] - (x @ R[:, 1]) * x; y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])

def mat_from_to(a, b):
    a = a / np.linalg.norm(a); b = b / np.linalg.norm(b); c = np.cross(a, b); s = np.linalg.norm(c); co = a @ b
    if s < 1e-9:
        return np.eye(3)
    return m_exp(c / s * math.atan2(s, co))

UP = np.array([0.0, 1.0, 0.0])

class Att:
    def __init__(self): self.init = False
    def start(self, a): self.R = mat_from_to(a, UP); self.fbar = UP.copy(); self.init = True
    def update(self, w, a, dt, tau=0.5, kp=2.0):
        self.R = self.R @ m_exp(w * dt)
        fw = self.R @ a
        self.fbar += (fw - self.fbar) * (dt / tau)
        fb = self.fbar / np.linalg.norm(self.fbar)
        e = np.cross(fb, UP)
        self.R = m_orth(m_exp(e * kp * dt) @ self.R)
    def up(self): return self.R[1, :].copy()

def handle_tilt(u):
    return math.degrees(math.asin(max(-1, min(1, u[0])))), math.degrees(math.atan2(-u[2], u[1]))

def ik_level(u):
    return -math.degrees(math.asin(max(-1, min(1, u[0])))), math.degrees(math.atan2(u[2], u[1]))

def predict_up(u, w, lead):
    o = u - np.cross(w, u) * lead
    return o / np.linalg.norm(o)

# ---------------- cenários (test_attitude.c) ----------------
def Rx(a): c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def Ry(a): c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def trem(t, f, a, ph):
    return a * (1 + 0.25 * math.sin(2 * math.pi * 0.37 * t + ph)) * math.sin(2 * math.pi * f * t + ph) \
        + 0.18 * a * math.sin(2 * math.pi * 2 * f * t + 2.1 * ph)

def make_angles(kind, F=5.0, A=4.0):
    def f(t):
        if kind == 'tremor':         return trem(t, F, A, 0), trem(t, F * 1.03, A * 0.8, 1.3), 0.0
        if kind == 'pitch_lento':    return 30 * math.sin(2 * math.pi * 0.2 * t), 0.0, 0.0
        if kind == 'roll_lento':     return 0.0, 30 * math.sin(2 * math.pi * 0.2 * t), 0.0
        if kind == 'uso':            return 18 * math.sin(2 * math.pi * 0.17 * t) + 3, 16 * math.sin(2 * math.pi * 0.23 * t + 0.7), 20 * math.sin(2 * math.pi * 0.09 * t)
        if kind == 'uso_tremor':
            p, r, y = make_angles('uso')(t)
            return p + trem(t, F, A, 0), r + trem(t, F * 1.03, A * 0.8, 1.3), y
        raise ValueError(kind)
    return f

WR = np.array([-190.0, -15.0, 0.0]); IMU = np.array([-70.0, 5.0, -15.0])   # mm (punho e MPU no cabo)

def handleR(ang, t):
    p, r, y = ang(t); return Ry(y * D2R) @ Rz(p * D2R) @ Rx(r * D2R)

def sensors(ang, t):
    R = handleR(ang, t); e = 1e-5
    W = R.T @ ((handleR(ang, t + e) - handleR(ang, t - e)) / (2 * e))
    w = np.array([(W[2, 1] - W[1, 2]) / 2, (W[0, 2] - W[2, 0]) / 2, (W[1, 0] - W[0, 1]) / 2])
    pos = lambda tt: WR + handleR(ang, tt) @ (IMU - WR); h = 2e-3
    acc = (pos(t + h) - 2 * pos(t) + pos(t - h)) / (h * h) / 1000 / 9.81
    return R, w, R.T @ (acc + UP)

# ---------------- simulação ----------------
def run(kind, seconds=40.0, stab=True, pred=False, noise=True, trace=False, seed=1, lag=0.004):
    rng = np.random.default_rng(seed)
    ang = make_angles(kind)
    dt = 0.005; f = Att(); comp = None; gyro_only = None
    bias = np.array([0.15, -0.10, 0.12]) * D2R           # resíduo de bias após a calibração (°/s → rad/s)
    q_cmd = np.zeros(2); q = np.zeros(2); att = None

    rows = []; hs = []; ss = []; est_err = []
    for k in range(int(seconds / dt)):
        t = k * dt
        R_true, _, _ = sensors(ang, t)
        _, w, a = sensors(ang, t - lag)
        if noise:
            w = w + bias + rng.normal(0, 0.05 * D2R, 3); a = a + rng.normal(0, 0.004, 3)
        # tIMU
        if not f.init:
            f.start(a); comp = np.array(handle_tilt(a / np.linalg.norm(a))); gyro_only = comp.copy()
        else:
            f.update(w, a, dt)
            pa, ra = handle_tilt(a / np.linalg.norm(a))
            rate = np.array([w[2], w[0]]) / D2R           # pitch ≈ wz, roll ≈ wx
            comp = 0.98 * (comp + rate * dt) + 0.02 * np.array([pa, ra])
            gyro_only = gyro_only + rate * dt
        u = f.up(); att = (u, w)
        # tControl a 50 Hz
        if k % 4 == 0:
            if stab:
                uu = predict_up(u, w, 0.025) if pred else u
                qp, qr = ik_level(uu)
                q_cmd = np.clip([qp, qr], -75, 75)
            else:
                q_cmd = np.zeros(2)
        # servo: 1ª ordem τ = 10 ms, até 600 °/s (5 subpassos de 1 ms)
        for _ in range(5):
            dq = (q_cmd - q) * (0.001 / 0.010)
            q = q + np.clip(dq, -0.6, 0.6)
        Rs = R_true @ Rx(q[1] * D2R) @ Rz(q[0] * D2R)
        spoon_tilt = math.degrees(math.acos(min(1.0, (Rs @ UP)[1])))
        handle_tilt_deg = math.degrees(math.acos(min(1.0, R_true[1, 1])))
        tp, tr = handle_tilt(R_true.T @ UP); ep, er = handle_tilt(u)
        if t >= 8:
            hs.append(handle_tilt_deg); ss.append(spoon_tilt); est_err.append((ep - tp, er - tr))
        if trace:
            pa, ra = handle_tilt(a / np.linalg.norm(a))
            rows.append([t, tp, tr, pa, ra, comp[0], comp[1], gyro_only[0], gyro_only[1], ep, er,
                         q_cmd[0], q_cmd[1], q[0], q[1], handle_tilt_deg, spoon_tilt])
    rms = lambda v: float(np.sqrt(np.mean(np.square(v))))
    ee = np.array(est_err)
    res = dict(kind=kind, stab=stab, pred=pred, handle_rms=rms(hs), spoon_rms=rms(ss),
               est_rms_pitch=rms(ee[:, 0]), est_rms_roll=rms(ee[:, 1]))
    if trace:
        np.savetxt(f'{OUT}/trace_{kind}{"_pred" if pred else ""}.csv', np.array(rows), delimiter=',', fmt='%.5f',
                   header='t,true_p,true_r,acc_p,acc_r,comp_p,comp_r,gyro_p,gyro_r,est_p,est_r,qcmd_p,qcmd_r,q_p,q_r,handle_tilt,spoon_tilt', comments='')
    return res

if __name__ == '__main__':
    out = {}
    # verificação do porte: mesmo cenário do test_attitude.c, sem ruído (alvo publicado: 0,237° RMS em pitch)
    out['check_tremor5_noiseless'] = run('tremor', noise=False)
    for kind in ['pitch_lento', 'roll_lento', 'uso', 'tremor', 'uso_tremor']:
        out[kind] = run(kind, trace=True)
        out[kind + '_pred'] = run(kind, pred=True, trace=kind in ('tremor', 'uso_tremor'))
    json.dump(out, open(f'{OUT}/resultados.json', 'w'), indent=1)
    for k, v in out.items():
        red = 100 * (1 - v['spoon_rms'] / v['handle_rms'])
        print(f"{k:26s} cabo {v['handle_rms']:6.2f}°  colher {v['spoon_rms']:6.2f}°  redução {red:5.1f}%  "
              f"erro estimador p {v['est_rms_pitch']:.3f}° r {v['est_rms_roll']:.3f}°")
