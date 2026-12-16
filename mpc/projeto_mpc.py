"""Projeto do MPC de arfagem: monta as matrizes que o núcleo em C (mpc/nucleo/mpc_nucleo.c) usa.

Modelo interno (o mesmo da gangorra, linearizado: sen α ≈ α), estados xo = [θ, q, α, α̇, d, f, ḟ]:
  θ̇ = q
  q̇ = (G·H·α − Im2·α̈ − b·q + d) / (Ib + Im2)        ← empuxo inclinado, contraesterço, amortecimento, perturbação
  α̈ = wn²·(c − α) − 2·wn·α̇                          ← servo de 2ª ordem (ζ = 1, wn = 2,15/τ)
  ḋ = 0                                              ← perturbação lenta (é o "integrador" do MPC)
  f̈ = wf²·(q − f) − √2·wf·ḟ                          ← filtro do giroscópio a 20 Hz (o que a controladora lê)
  medidas: θ e f.  c = comando do servo, que chega com atraso D = atraso do servo + 1,5 ms (pulso de 333 Hz).
O atraso entra como uma fila dos comandos já enviados (o MPC sabe o que mandou e o servo ainda não fez);
a parte fracionária do atraso (D não é múltiplo de 2,5 ms) é tratada exatamente, dividindo o passo em dois.

Custo nos próximos N passos: Qθ·(θ − ref)² + Qq·q² + RΔ·(variação do comando)²; comando em blocos (1, 1, 1, 2, 2, 4…).
Restrições: comando ±25° e velocidade prevista do servo ±wmax. Observador: Kalman estacionário.
"""
import ctypes as C
import math
import numpy as np
from scipy.linalg import expm, solve_discrete_are
import simular as S

def _f(x):
    """número em float literal de C/C++ válido (sempre com ponto ou expoente)"""
    t = f"{float(x):.9g}"
    if not any(c in t for c in ".en"):
        t += ".0"
    return t + "f"


F32 = C.POINTER(C.c_float)
S.LIB.mpc_passo.restype = C.c_float
S.LIB.mpc_passo.argtypes = [C.POINTER(S.MpcDados), C.POINTER(S.MpcEstado), F32, C.c_float]
S.LIB.mpc_iniciar.restype = None
S.LIB.mpc_iniciar.argtypes = [C.POINTER(S.MpcDados), C.POINTER(S.MpcEstado), C.c_float, C.c_float, C.c_float]

PESOS_PADRAO = dict(Qth=1.0, Qq=0.003, Rdu=1e-2, horizonte=0.25)
OBS_PADRAO = dict(sig_th=1e-3, sig_g=1e-2, w_q=0.02, w_d=0.3, w_al=0.01, w_ald=1.0)
IX = dict(th=0, q=1, al=2, ald=3, d=4, f=5, fd=6)


def _blocos(N):
    """Comprimentos dos blocos de comando: 1, 1, 1, 2, 2, 4, 4, 8, 8, … até cobrir N passos."""
    out, k = [1, 1, 1], 2
    while sum(out) < N:
        out += [k, k]
        k *= 2
    while sum(out) > N:
        out[-1] -= 1
        if out[-1] == 0:
            out.pop()
    return out


class MPC:
    def __init__(self, planta, servo, pesos=None, obs=None, Ts=1 / 400, atraso_extra=0.0015, iters=40, rho=0.5,
                 sigma=1e-6, alfa=1.6, fc_giro=20.0, n_vel=10):
        self.pl, self.sv, self.Ts = planta, servo, Ts
        self.p = {**PESOS_PADRAO, **(pesos or {})}
        self.o = {**OBS_PADRAO, **(obs or {})}
        self.iters, self.rho, self.sigma, self.alfa = iters, rho, sigma, alfa
        G, H, Ib, Im2, b = planta.M * 9.81, planta.H, planta.Ib, 2 * planta.Im, planta.b
        It = Ib + Im2
        wn = 2.15 / servo.tau
        wf = 2 * math.pi * fc_giro
        self.gh = G * H
        A = np.zeros((7, 7)); B = np.zeros(7)
        A[0, 1] = 1
        A[1, 1] = -b / It; A[1, 2] = (G * H + Im2 * wn ** 2) / It; A[1, 3] = 2 * Im2 * wn / It; A[1, 4] = 1 / It
        B[1] = -Im2 * wn ** 2 / It
        A[2, 3] = 1
        A[3, 2] = -wn ** 2; A[3, 3] = -2 * wn; B[3] = wn ** 2
        A[5, 6] = 1
        A[6, 1] = wf ** 2; A[6, 5] = -wf ** 2; A[6, 6] = -math.sqrt(2) * wf
        self.Ac, self.Bc = A, B
        # atraso: D = n·Ts + τf
        D = servo.atraso + atraso_extra
        n = int(math.floor(D / Ts + 1e-9)); tf = D - n * Ts
        self.n_atraso, self.nb = n, n + 1

        def gam(h):                       # ∫₀ʰ e^{Aσ}dσ·B e e^{Ah}
            Mx = np.zeros((8, 8)); Mx[:7, :7] = A * h; Mx[:7, 7] = B * h
            E = expm(Mx)
            return E[:7, :7], E[:7, 7]
        Ad, _ = gam(Ts)
        E1, g_tf = gam(tf)
        E2, g_rest = gam(Ts - tf)
        self.Ao = Ad
        self.G0 = g_rest                  # u[k−n] age no fim do passo
        self.G1 = E2 @ g_tf               # u[k−n−1] age no começo do passo
        self.Co = np.zeros((2, 7)); self.Co[0, 0] = 1; self.Co[1, 5] = 1
        # modelo aumentado ξ = [xo; fila]
        nxo, nb = 7, self.nb
        nxi = nxo + nb
        Ax = np.zeros((nxi, nxi)); Bx = np.zeros(nxi)
        Ax[:nxo, :nxo] = Ad
        Ax[:nxo, nxo + 0] = self.G1
        if nb >= 2:
            Ax[:nxo, nxo + 1] = self.G0
        else:
            Bx[:nxo] = self.G0
        for i in range(nb - 1):
            Ax[nxo + i, nxo + i + 1] = 1
        Bx[nxo + nb - 1] = 1
        self.Ax, self.Bx, self.nxi = Ax, Bx, nxi
        # previsão condensada com blocos
        N = int(round(self.p["horizonte"] / Ts))
        bl = _blocos(N)
        nz = len(bl)
        Mb = np.zeros((N, nz)); i0 = 0
        for j, L in enumerate(bl):
            Mb[i0:i0 + L, j] = 1; i0 += L
        Px = np.zeros((N, nxi, nxi)); Gu = np.zeros((N, nxi, N))   # ξ_{k+i+1} = Px[i]·ξ + Gu[i]·u
        Ak = np.eye(nxi); prevG = np.zeros((nxi, N))
        for i in range(N):
            Ak = Ax @ Ak
            G_i = Ax @ prevG; G_i[:, i] += Bx
            Px[i], Gu[i] = Ak, G_i; prevG = G_i
        Pth, Hth = Px[:, 0, :], Gu[:, 0, :] @ Mb
        self.Pth, self.Hth = Pth, Hth                                # guardados para mostrar a previsão (página 3D)
        Pq, Hq = Px[:, 1, :], Gu[:, 1, :] @ Mb
        Dm = np.eye(N) - np.eye(N, k=-1)                            # Δu = Dm·u − e1·u[k−1]
        DM = Dm @ Mb
        sel_ult = np.zeros(nxi); sel_ult[nxo + nb - 1] = 1          # u[k−1] = último da fila
        e1 = np.zeros(N); e1[0] = 1
        Qth, Qq, Rdu = self.p["Qth"], self.p["Qq"], self.p["Rdu"]
        Hm = 2 * (Qth * Hth.T @ Hth + Qq * Hq.T @ Hq + Rdu * DM.T @ DM)
        Fxi = 2 * (Qth * Hth.T @ Pth + Qq * Hq.T @ Pq - Rdu * DM.T @ np.outer(e1, sel_ult))
        Fr = -2 * Qth * Hth.T @ np.ones(N)
        esc = np.mean(np.diag(Hm))                                  # escala: não muda a solução
        self.Hm, Fxi, Fr = Hm / esc, Fxi / esc, Fr / esc
        # restrições de velocidade do servo em alguns passos previstos (só onde o comando já faz efeito)
        cand = sorted(set(int(round(n + 2 + (N - n - 2) * (x / (n_vel - 1)) ** 2)) for x in range(n_vel)))
        cand = [c for c in cand if n + 2 <= c <= N]
        rows_P, rows_H = [], []
        for c in cand:
            h = Gu[c - 1, 3, :] @ Mb
            if np.max(np.abs(h)) > 1e-9:
                rows_P.append(Px[c - 1, 3, :]); rows_H.append(h)
        # linhas de velocidade em escala de ângulo (todas as restrições ficam com tamanho parecido)
        s_r = S.AMP / servo.wmax
        self.Pa = s_r * np.array(rows_P).reshape(-1, nxi)
        Cz = np.vstack([np.eye(nz), s_r * np.array(rows_H).reshape(-1, nz)])
        self.nz, self.m, self.blocos, self.N = nz, Cz.shape[0], bl, N
        # troca de variável w = R·z, com H = RᵀR: o custo vira ½|w|² + fᵀw (bem condicionado → ADMM converge rápido)
        R = np.linalg.cholesky(self.Hm).T
        Ri = np.linalg.inv(R)
        self.Fxi, self.Fr = Ri.T @ Fxi, Ri.T @ Fr
        self.Cq = Cz @ Ri                                           # linha 0 = primeiro comando z0
        self.W1 = R @ np.ones(nz)                                   # w de "todos os blocos = 1"
        self.Kinv = np.linalg.inv((1 + sigma) * np.eye(nz) + rho * self.Cq.T @ self.Cq)
        self.umax, self.wmax = S.AMP, servo.wmax
        self.lim_vel = S.AMP                                        # limite das linhas de velocidade já escaladas
        # lei linear sem restrição: u = Kxi·ξ + Kr·ref   (w = −f, u = Cq[0]·w)
        self.Kxi = -(self.Cq[0] @ self.Fxi)
        self.Kr = -(self.Cq[0] @ self.Fr)
        # Kalman estacionário (forma de correção: x = x⁻ + L·(y − Co·x⁻))
        o = self.o
        W = np.diag([1e-12, (o["w_q"] / It) ** 2, o["w_al"] ** 2, o["w_ald"] ** 2, o["w_d"] ** 2, 1e-10, 1e-8]) * Ts
        V = np.diag([o["sig_th"] ** 2, o["sig_g"] ** 2])
        Pk = solve_discrete_are(Ad.T, self.Co.T, W, V)
        self.L = Pk @ self.Co.T @ np.linalg.inv(self.Co @ Pk @ self.Co.T + V)
        assert nz <= 16 and self.m <= 48 and nb <= 24, "tamanhos maiores que os do núcleo em C"
        self._guardar()

    # ---------- dados para o C ----------
    def _guardar(self):
        a = lambda M: np.ascontiguousarray(M, dtype=np.float32).ravel()
        self._arr = dict(Ao=a(self.Ao), G0=a(self.G0), G1=a(self.G1), L=a(self.L), Co=a(self.Co), Fxi=a(self.Fxi),
                         Fr=a(self.Fr), Kinv=a(self.Kinv), W1=a(self.W1), Cq=a(self.Cq),
                         Pa=a(self.Pa) if self.Pa.size else np.zeros(1, np.float32))
        p = {k: v.ctypes.data_as(F32) for k, v in self._arr.items()}
        self._d = S.MpcDados(7, self.nb, self.nz, self.m, self.n_atraso, p["Ao"], p["G0"], p["G1"], p["L"], p["Co"],
                             p["Fxi"], p["Fr"], p["Kinv"], p["W1"], p["Cq"], p["Pa"], self.umax, self.lim_vel,
                             self.rho, self.sigma, self.alfa, self.iters, self.gh)

    def dados(self):
        return self._d

    def estado_inicial(self, theta=0.0, q=0.0, u0=0.0):
        e = S.MpcEstado()
        S.LIB.mpc_iniciar(C.byref(self._d), C.byref(e), theta, q, u0)
        return e

    def passo_c(self, e, med, ref):
        m = np.ascontiguousarray(med, dtype=np.float32)
        return float(S.LIB.mpc_passo(C.byref(self._d), C.byref(e), m.ctypes.data_as(F32), ref))

    # ---------- referência em numpy (sem restrições), para os testes ----------
    def estado_numpy(self, theta=0.0, q=0.0, u0=0.0):
        x = np.array([theta, q, u0, 0.0, -self.gh * u0, q, 0.0])
        return {"x": x, "b": np.full(self.nb, u0)}

    def passo_numpy(self, e, med, ref):
        x = e["x"] + self.L @ (np.asarray(med) - self.Co @ e["x"])
        xi = np.concatenate([x, e["b"]])
        u = float(self.Kxi @ xi + self.Kr * ref)
        un = e["b"][1] if self.nb >= 2 else u
        e["x"] = self.Ao @ x + self.G1 * e["b"][0] + self.G0 * un
        e["b"] = np.concatenate([e["b"][1:], [u]])
        return u

    def malha_aberta(self, u_seq):
        """θ previsto pelo modelo para uma sequência de comandos (um por passo de 2,5 ms), partindo do repouso."""
        xi = np.zeros(self.nxi); out = []
        for u in u_seq:
            out.append(xi[0])
            xi = self.Ax @ xi + self.Bx * u
        return np.array(out)

    # ---------- exportação para o firmware ----------
    def cabecalho_c(self, nome="mpc_dados_v4"):
        """Texto de um .h com as matrizes como vetores constantes e um mpc_dados pronto."""
        linhas = [f"/* Gerado por mpc/projeto_mpc.py — não editar à mão. Servo do modelo: atraso {self.sv.atraso*1e3:.1f} ms, "
                  f"τ {self.sv.tau*1e3:.1f} ms; pesos {self.p}; observador {self.o}. */",
                  "#pragma once", '#include "mpc_nucleo.h"']
        for k, v in self._arr.items():
            corpo = ", ".join(_f(x) for x in v)
            linhas.append(f"static const float {nome}_{k}[{v.size}] = {{{corpo}}};")
        linhas.append(f"static const mpc_dados {nome} = {{7, {self.nb}, {self.nz}, {self.m}, {self.n_atraso}, "
                      + ", ".join(f"{nome}_{k}" for k in ("Ao", "G0", "G1", "L", "Co", "Fxi", "Fr", "Kinv", "W1",
                                                            "Cq", "Pa"))
                      + f", {_f(self.umax)}, {_f(self.lim_vel)}, {_f(self.rho)}, {_f(self.sigma)}, {_f(self.alfa)}, "
                        f"{self.iters}, {_f(self.gh)}}};")
        return "\n".join(linhas) + "\n"
