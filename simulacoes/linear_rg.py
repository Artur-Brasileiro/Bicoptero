"""Análise linear (discreta e exata no passo) de rolagem + guinada do bicóptero v3.

Por que existe: a busca eixo por eixo da simulação de 3 eixos (assets/sim3d.js) deu resultados que dependiam
da ordem do ajuste. Aqui o mesmo modelo, linearizado em torno do pairado, vira uma matriz por passo de 0,5 ms,
e a estabilidade sai dos autovalores, sem depender de um teste no tempo. Os dois PID (rolagem e guinada) são
ajustados juntos.

O que entra (igual a assets/sim3d.js, linearizado):
  - rolagem pelo empuxo diferencial, motor de 1ª ordem (tauM), controladora a 400 Hz;
  - guinada pela inclinação diferencial dos rotores: servo = atraso puro (exato, em passos de 0,5 ms) +
    2ª ordem criticamente amortecida, pulso a 333 Hz;
  - acoplamentos: giroscópio (−2·J·w0·δ̇ na rolagem), torque de reação inclinado (−2·Q0·δ na rolagem),
    diferença de torque de reação dos motores na guinada (ΔQ + J·Δẇ);
  - PID tipo ArduPilot: P do ângulo → PID da taxa, giroscópio filtrado a 20 Hz, D filtrado a 20 Hz.
  - A arfagem não entra: no nível linear ela não se acopla com rolagem e guinada (os giroscópios dos dois
    rotores se cancelam na inclinação conjunta).
O que fica de fora: limites de velocidade e de curso do servo, saturação dos motores, segurança de altura
(efeitos de 2ª ordem). Os ganhos escolhidos aqui são conferidos depois no modelo não linear.

O sistema é periódico (400 Hz e 333 Hz se repetem a cada 30 passos = 15 ms): a estabilidade vem dos
autovalores da matriz de um período (monodromia).
"""
import math
import numpy as np

DT = 5e-4
DTC = 5 * DT
AMP = 25 * math.pi / 180
NPER = 30
TPER = NPER * DT


def biquad(fc, fs):
    K = math.tan(math.pi * fc / fs)
    n = 1 / (1 + math.sqrt(2) * K + K * K)
    b0 = K * K * n
    return b0, 2 * b0, b0, 2 * (K * K - 1) * n, (1 - math.sqrt(2) * K + K * K) * n


GB = biquad(20.0, 1 / DT)
AD = DTC / (DTC + 1 / (2 * math.pi * 20.0))

# índices do estado
PHI, P, PSI, R, DW, DEL, DELD, TCH, CMDH, SRV = range(10)
RC, YC = 10, 17            # controladores: x1, x2, y1, y2, integ, ef, efPrev
BUF = 24
NIN = 4                    # entradas: ref φ, ref ψ, Mx, Mz


class Modelo:
    def __init__(self, pl, servo_tau, servo_delay):
        self.pl = pl
        self.d = int(round(servo_delay / DT))
        self.n = BUF + self.d
        self.wn = 2.15 / servo_tau
        self.T0 = pl["kT"] * pl["w0"] ** 2
        self.Q0 = pl["kQ"] * pl["w0"] ** 2

    def passo(self, X, U, j, g):
        """um passo de 0,5 ms aplicado a um lote de vetores (colunas de X), entradas U"""
        pl = self.pl
        X = X.copy()
        phi, p, psi, r = X[PHI].copy(), X[P].copy(), X[PSI].copy(), X[R].copy()
        b0, b1, b2, a1, a2 = GB
        for ia, w in ((RC, p), (YC, r)):
            x1, x2, y1, y2 = X[ia].copy(), X[ia + 1].copy(), X[ia + 2].copy(), X[ia + 3].copy()
            yv = b0 * w + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            X[ia + 1] = x1
            X[ia] = w
            X[ia + 3] = y1
            X[ia + 2] = yv
        if j % 5 == 0:
            us = []
            for ia, ang, ref, k in ((RC, phi, U[0], g["r"]), (YC, psi, U[1], g["y"])):
                wf = X[ia + 2]
                e = k["Kang"] * (ref - ang) - wf
                X[ia + 4] = X[ia + 4] + k["Ki"] * e * DTC
                X[ia + 5] = X[ia + 5] + AD * (e - X[ia + 5])
                D = k["Kd"] * (X[ia + 5] - X[ia + 6]) / DTC
                X[ia + 6] = X[ia + 5].copy()
                us.append(k["Kp"] * e + X[ia + 4] + D)
            X[TCH] = us[0] * pl["Tmax"]
            X[CMDH] = us[1] * AMP
        if j % 6 == 0:
            X[SRV] = X[CMDH].copy()
        d = self.d
        if d > 0:
            c = X[BUF + d - 1].copy()
            if d > 1:
                X[BUF + 1:BUF + d] = X[BUF:BUF + d - 1].copy()
            X[BUF] = X[SRV].copy()
        else:
            c = X[SRV].copy()
        wn = self.wn
        a = wn * wn * (c - X[DEL]) - 2 * wn * X[DELD]
        X[DELD] = X[DELD] + a * DT
        X[DEL] = X[DEL] + X[DELD] * DT
        kT, kQ, w0 = pl["kT"], pl["kQ"], pl["w0"]
        dwc = X[TCH] / (2 * kT * w0)
        wd = (dwc - X[DW]) / pl["tauM"]
        X[DW] = X[DW] + wd * DT
        dT = 2 * kT * w0 * X[DW]
        dQ = 2 * kQ * w0 * X[DW]
        Mx = pl["y"] * dT - 2 * self.Q0 * X[DEL] - 2 * pl["J"] * w0 * X[DELD] - pl["b"] * p + U[2]
        Mz = 2 * pl["y"] * self.T0 * X[DEL] + dQ + pl["J"] * wd - pl["b"] * r + U[3]
        X[P] = p + Mx / pl["Ix"] * DT
        X[R] = r + Mz / pl["Iz"] * DT
        X[PHI] = phi + X[P] * DT
        X[PSI] = psi + X[R] * DT
        return X

    def matrizes(self, g):
        """A_j, B_j para j = 0..29"""
        n = self.n
        I = np.eye(n)
        Z = np.zeros((NIN, n))
        AB = []
        for j in range(NPER):
            A = self.passo(I, Z, j, g)
            B = self.passo(np.zeros((n, NIN)), np.eye(NIN), j, g)
            AB.append((A, B))
        return AB

    def levantado(self, g):
        """matriz de um período e saídas (ângulos no início de cada passo)"""
        AB = self.matrizes(g)
        n = self.n
        Psi, Gam = np.eye(n), np.zeros((n, NIN))
        Cx, Du = [], []
        for A, B in AB:
            Cx.append(Psi[[PHI, PSI]])
            Du.append(Gam[[PHI, PSI]])
            Psi = A @ Psi
            Gam = A @ Gam + B
        return Psi, Gam, np.array(Cx), np.array(Du)      # Cx: (30, 2, n), Du: (30, 2, 4)

    def rho(self, g):
        Phi, _, _, _ = self.levantado(g)
        return float(np.max(np.abs(np.linalg.eigvals(Phi))))


def escala(g, kr=1.0, ky=1.0):
    f = lambda k, s: {"Kang": k["Kang"], "Kp": s * k["Kp"], "Ki": s * k["Ki"], "Kd": s * k["Kd"]}
    return {"r": f(g["r"], kr), "y": f(g["y"], ky)}


def testes_iae(mod, g, lev=None, lim_sd=0.5):
    """degrau de 10° (1,5 s) e rajada de 0,02 N·m (3 s) em cada eixo (como tuneEixo), alinhados ao período de
    15 ms. Devolve IAE (graus·s) do eixo testado, desvios e o critério de "estável" do modelo não linear
    (assets/sim3d.js): desvio < 45° e desvio-padrão dos últimos 0,4 s < 0,5° nos dois eixos."""
    Phi, Gam, Cx, Du = lev if lev is not None else mod.levantado(g)
    deg = math.pi / 180
    res = {}
    for nome, eixo, tipo in (("rolagem_degrau", 0, "d"), ("rolagem_rajada", 0, "r"),
                             ("guinada_degrau", 1, "d"), ("guinada_rajada", 1, "r")):
        K = 100 if tipo == "d" else 200
        T = K * TPER
        x = np.zeros(mod.n)
        iae, outro, desvio = 0.0, 0.0, 0.0
        fim = []
        for k in range(K):
            u = np.zeros(NIN)
            if tipo == "d" and k >= 3:
                u[eixo] = 10 * deg
            if tipo == "r" and 13 <= k < 113:
                u[2 + eixo] = 0.02
            Y = Cx @ x + Du @ u                       # (30, 2)
            ref = u[eixo]
            e = ref - Y[:, eixo]
            iae += np.abs(e).sum() * DT
            outro = max(outro, float(np.abs(Y[:, 1 - eixo]).max()))
            desvio = max(desvio, float(np.abs(Y[:, eixo]).max()))
            if (k + 1) * TPER > T - 0.4:
                fim.append(Y)
            x = Phi @ x + Gam @ u
            if not np.all(np.isfinite(x)) or np.abs(x).max() > 1e3:
                return None
        F = np.vstack(fim)
        sd = F.std(axis=0)
        estavel = bool(max(outro, desvio) < 45 * deg and np.all(sd < lim_sd * deg))
        res[nome] = {"iae": iae / deg, "outro_eixo_max_graus": outro / deg, "desvio_max_graus": desvio / deg,
                     "estavel": estavel, "sd_fim_graus": float(sd.max()) / deg}
    return res


def avaliar(mod, g, exigir_margem=True, lim_sd=0.4):
    """custo do ajuste conjunto: IAE rolagem + guinada (degrau + rajada). Exige o mesmo "estável" do modelo não
    linear nos 4 testes, com os ganhos nominais e com os ganhos de taxa ×1,6 em cada eixo e nos dois
    (mesma regra de margem da gangorra). No ajuste, o limite do que ainda balança no fim é 0,4° (o não linear
    usa 0,5°): sem essa sobra a busca para exatamente na borda e o não linear às vezes reprova. Quando falha, o
    custo cresce com o quanto ainda balança no fim dos testes (penalidade contínua, para a busca achar o caminho)."""
    variantes = [(1.0, 1.0)] + ([(1.6, 1.0), (1.0, 1.6), (1.6, 1.6)] if exigir_margem else [])
    excesso, out = 0.0, {}
    for kr, ky in variantes:
        gg = escala(g, kr, ky)
        lv = mod.levantado(gg)
        rr = float(np.max(np.abs(np.linalg.eigvals(lv[0]))))
        if (kr, ky) == (1.0, 1.0):
            out["rho"] = rr
        else:
            out["rho_16"] = max(out.get("rho_16", 0.0), rr)
        if rr >= 1:
            excesso += 20 + 100 * (rr - 1)
            continue
        tt = testes_iae(mod, gg, lv, lim_sd)
        if tt is None:
            excesso += 20
            continue
        if (kr, ky) == (1.0, 1.0):
            out["testes"] = tt
        excesso += sum(max(0.0, v["sd_fim_graus"] / lim_sd - 1.0) for v in tt.values() if not v["estavel"])
        excesso += sum(0.05 for v in tt.values() if not v["estavel"])
    if excesso > 0:
        return 500 + 50 * excesso, out
    t = out["testes"]
    Jr = t["rolagem_degrau"]["iae"] + t["rolagem_rajada"]["iae"]
    Jy = t["guinada_degrau"]["iae"] + t["guinada_rajada"]["iae"]
    out.update(J_rolagem=Jr, J_guinada=Jy)
    return Jr + Jy, out


def simular_passo_a_passo(mod, g, teste, T):
    """simulação passo a passo (sem alinhar ao período), para conferir com assets/sim3d.js.
    teste(t) -> vetor de entradas (4,)."""
    n = mod.n
    x = np.zeros((n, 1))
    steps = int(round(T / DT))
    phis, psis = [], []
    for k in range(steps):
        u = np.asarray(teste(k * DT), float).reshape(NIN, 1)
        phis.append(float(x[PHI, 0]))
        psis.append(float(x[PSI, 0]))
        x = mod.passo(x, u, k % NPER, g)
    return np.array(phis), np.array(psis)
