"""Comportamento do MPC de arfagem (mpc/projeto_mpc.py + mpc_passo em C) na gangorra v4.

(a) o modelo interno, em malha aberta, prevê a gangorra (mesmo sinal, contraesterço incluído, erro ≤ 8 % até 0,15 s);
(b) sem restrição ativa, o C dá o mesmo comando que a conta em numpy (≤ 1e-4 rad);
(c) no pairado sem perturbação o comando fica em zero;
(d) com torque constante, o ângulo volta a zero (sem erro permanente);
(e) numa rajada que pede mais que o curso, o comando nunca passa de ±25° e o drone volta depois;
(f) degrau de 10°: estável, com sobressinal menor que 30 %.
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import simular as S
import projeto_mpc as P

PL = S.Planta(M=0.7733, H=0.0506, Ib=0.0021003088098246097, Im=2.8495705180971844e-05)
SV = S.Servo(tau=0.020, atraso=0.020)
falhas = []


def confere(nome, ok, info):
    print(("ok    " if ok else "FALHA ") + nome + ": " + info)
    if not ok:
        falhas.append(nome)


mpc = P.MPC(PL, SV)

# (a) modelo × gangorra em malha aberta: comando de 2° a partir de 0,05 s
r = S.simular(None, SV, PL, S.Teste(T=0.2, ref_graus=2.0, t_ref=0.05), gravar_cada=5)
th_mod = mpc.malha_aberta(np.where(r.t >= 0.05, 2 * S.DEG, 0.0))
sel = r.t <= 0.15
erro = np.max(np.abs(th_mod[sel] - r.theta[sel])) / np.max(np.abs(r.theta[sel]))
confere("(a) modelo prevê a gangorra", erro <= 0.08, f"erro máximo {100 * erro:.1f} % do maior ângulo até 0,15 s")
confere("(a) contraesterço no modelo e na gangorra", th_mod.min() < 0 and r.theta.min() < 0,
        f"menor θ: modelo {th_mod.min() / S.DEG:.4f}°, gangorra {r.theta.min() / S.DEG:.4f}°")

# (b) C × numpy sem restrição ativa: malha fechada com o próprio modelo como planta, referência e empurrões pequenos;
#     a cada passo o numpy parte do mesmo estado do C e os dois comandos são comparados
rng = np.random.default_rng(1)
e_c = mpc.estado_inicial()
xi = np.zeros(mpc.nxi)
dif, umaior = 0.0, 0.0
for k in range(400):
    med = mpc.Co @ xi[:7]
    ref = 0.002 * np.sin(k / 30)
    e_py = {"x": np.array(e_c.xo[:7], dtype=float), "b": np.array(e_c.b[:mpc.nb], dtype=float)}
    u_c = mpc.passo_c(e_c, med, ref)
    u_py = mpc.passo_numpy(e_py, med, ref)
    dif, umaior = max(dif, abs(u_c - u_py)), max(umaior, abs(u_c))
    xi = mpc.Ax @ xi + mpc.Bx * u_c
    xi[1] += rng.normal(scale=0.002)
confere("(b) C igual ao numpy sem restrição ativa", dif <= 1e-4 and umaior < 0.5 * S.AMP,
        f"maior diferença {dif:.1e} rad (maior comando {umaior / S.DEG:.1f}°)")

# (c) pairado sem perturbação
r = S.simular(mpc, SV, PL, S.Teste(T=2.0), gravar_cada=5)
confere("(c) pairado parado", np.max(np.abs(r.u)) < 1e-6 and r.desvio_max < 1e-6,
        f"maior comando {np.max(np.abs(r.u)):.1e} rad, maior θ {r.desvio_max:.1e}°")

# (d) torque constante: sem erro permanente
r = S.simular(mpc, SV, PL, S.Teste(T=4.0, rajada=0.02, t0=0.2, t1=99.0), gravar_cada=5)
fim = np.abs(r.theta[r.t > 3.5]).max() / S.DEG
confere("(d) torque constante sem erro permanente", r.estavel and fim < 0.05,
        f"|θ| nos últimos 0,5 s ≤ {fim:.3f}°; servo parado em {r.alfa[-1] / S.DEG:.2f}°")

# (e) rajada maior que o curso: comando dentro de ±25° e volta depois
r = S.simular(mpc, SV, PL, S.Teste(T=4.0, rajada=0.12, t0=0.2, t1=1.2), gravar_cada=5)
umax = np.max(np.abs(r.u)) / S.DEG
confere("(e) comando dentro de ±25°", umax <= 25.0 + 1e-4, f"maior comando {umax:.4f}°; no batente {100 * r.frac_lim:.1f} % do tempo")
confere("(e) volta depois da rajada", r.estavel and r.frac_lim > 0, f"desvio máximo {r.desvio_max:.1f}°, estável {r.estavel}")

# (f) degrau de 10°
r = S.simular(mpc, SV, PL, S.DEGRAU, gravar_cada=5)
sob = (r.theta.max() / S.DEG - 10) / 10
confere("(f) degrau estável", r.estavel and sob < 0.30, f"IAE {r.iae:.2f} graus·s, sobressinal {100 * sob:.1f} %")

print("FALHAS: " + (", ".join(falhas) if falhas else "nenhuma"))
sys.exit(1 if falhas else 0)
