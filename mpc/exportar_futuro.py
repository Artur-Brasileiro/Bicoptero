"""
Dados da cena "O que o MPC prevê" da página (assets/v4/v4-3d.js): a gangorra da v4 com o servo de 20 ms levando a
rajada de 0,02 N·m (0,2 a 1,7 s), com o PID e o MPC da comparação justa (mpc/resultados/comparacao_v4.json).

O PID roda na gangorra em C (simular.simular). O MPC roda num laço em Python que é a mesma gangorra passo a passo
(filtro do giroscópio, atraso puro, servo de 2ª ordem com limites), chamando o MPC em C; assim dá para guardar, a cada
passo de 2,5 ms, a arfagem que o MPC prevê para daqui a 25, 50, 100 e 150 ms (θ_pred = Pth·ξ + Hth·z).
O laço é conferido contra a gangorra em C (diferença impressa no fim; deu 0,017° na rodada de 16/12).
Uso: python mpc/exportar_futuro.py  ->  assets/v4/dados/mpc_futuro.json
"""
import json, math, os, sys
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import simular as S, comparar as K

RAIZ = os.path.dirname(AQUI)
res = json.load(open(os.path.join(AQUI, "resultados", "comparacao_v4.json")))
SV = K.servo("20 ms"); PL = K.PL
pid = K.pid_de(res["casos"]["20 ms"]["pid"]["parametros"])
mpc = K.mpc_de(res["casos"]["20 ms"]["mpc"]["parametros"], SV)
T, dt = 3.0, 5e-4
teste = S.rajada(0.02)
rp = S.simular(pid, SV, PL, teste, gravar_cada=5)

G = PL.M * 9.81; H = PL.H; Ib = PL.Ib; Im2 = 2 * PL.Im; b = PL.b
wn = 2.15 / SV.tau; wmax = SV.wmax; amax = SV.amax; AMP = S.AMP
K_ = math.tan(math.pi * 20 * dt); n_ = 1 / (1 + math.sqrt(2) * K_ + K_ * K_); b0 = K_ * K_ * n_
c = [b0, 2 * b0, b0, 2 * (K_ * K_ - 1) * n_, (1 - math.sqrt(2) * K_ + K_ * K_) * n_]   # filtro de 20 Hz do giroscópio
x1 = x2 = y1 = y2 = 0.0; th = q = al = ald = 0.0
L = round(SV.atraso / dt) + 1; buf = [0.0] * L; bi = 0; uH = 0.0; srv = 0.0
e = mpc.estado_inicial()
nxo = 7; Cq = np.array(mpc.Cq); nz = mpc.nz
passos_prev = [10, 20, 40, 60]                    # 25, 50, 100 e 150 ms à frente (passos de 2,5 ms)
reg = dict(t=[], th=[], al=[], u=[], d_est=[], prev=[])
for k in range(int(round(T / dt))):
    t = k * dt
    dist = 0.02 if 0.2 <= t < 1.7 else 0.0
    qf = c[0] * q + c[1] * x1 + c[2] * x2 - c[3] * y1 - c[4] * y2; x2 = x1; x1 = q; y2 = y1; y1 = qf
    if k % 5 == 0:                                # controladora a 400 Hz
        xo = np.array(e.xo[:nxo], dtype=float); bb = np.array(e.b[:mpc.nb], dtype=float)
        med = np.array([th, qf])
        x_c = xo + mpc.L @ (med - mpc.Co @ xo)
        xi = np.concatenate([x_c, bb])
        uH = mpc.passo_c(e, med, 0.0)
        z = Cq[:nz] @ np.array(e.z[:nz], dtype=float)
        thp = mpc.Pth @ xi + mpc.Hth @ z
        reg["t"].append(round(t, 4)); reg["th"].append(round(math.degrees(th), 4)); reg["al"].append(round(math.degrees(al), 3))
        reg["u"].append(round(math.degrees(uH), 3)); reg["d_est"].append(round(float(x_c[4]), 5))
        reg["prev"].append([round(math.degrees(float(thp[i - 1])), 4) for i in passos_prev])
    if k % 6 == 0: srv = max(-AMP, min(AMP, uH))   # pulso do servo a 333 Hz
    buf[bi] = srv; bi = (bi + 1) % L; cmd = buf[bi]
    a = max(-amax, min(amax, wn * wn * (cmd - al) - 2 * wn * ald)); aldn = max(-wmax, min(wmax, ald + a * dt))
    alpp = (aldn - ald) / dt; ald = aldn; al += ald * dt
    if abs(al) > AMP: al = math.copysign(AMP, al); ald = 0.0
    thdd = (G * H * math.sin(al) - Im2 * alpp - b * q + dist) / (Ib + Im2); q += thdd * dt; th += q * dt
rm = S.simular(mpc, SV, PL, teste, gravar_cada=5)
dif = np.max(np.abs(np.array(reg["th"]) - np.degrees(rm.theta[:len(reg["th"])])))
print("laço em Python × gangorra em C (MPC): maior diferença de θ", round(float(dif), 5), "°")
out = dict(descricao="Gangorra da v4, servo de 20 ms, rajada de 0,02 N·m de 0,2 a 1,7 s; PID e MPC da comparação justa "
                     "(mpc/resultados/comparacao_v4.json). Passo de 2,5 ms. 'prev' = arfagem que o MPC prevê para daqui a "
                     "25, 50, 100 e 150 ms, a cada passo.",
           passos_prev_ms=[2.5 * p for p in passos_prev], rajada=dict(t0=0.2, t1=1.7, Nm=0.02),
           pid=dict(t=[round(v, 4) for v in rp.t], th=[round(math.degrees(v), 4) for v in rp.theta],
                    al=[round(math.degrees(v), 3) for v in rp.alfa], u=[round(math.degrees(v), 3) for v in rp.u]),
           mpc=reg)
json.dump(out, open(os.path.join(RAIZ, "assets", "v4", "dados", "mpc_futuro.json"), "w"), ensure_ascii=False, separators=(",", ":"))
print("pontos", len(reg["t"]), "| maior θ PID", round(max(map(abs, out["pid"]["th"])), 2), "MPC", round(max(map(abs, reg["th"])), 2))
