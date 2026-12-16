"""Ruído de sensor e esforço do servo na gangorra em C.

(a) a mesma semente dá o mesmo resultado; outra semente dá outro;
(b) com ruído zero, nada muda (o teste da gangorra continua igual ao JavaScript);
(c) o esforço do servo (soma de |variação do comando| por segundo, em graus/s) é o mesmo que se calcula a partir do
    comando gravado em cada passo de controle.
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import simular as S

PL = S.Planta(M=0.7733, H=0.0506, Ib=0.0021003088098246097, Im=2.8495705180971844e-05)
SV = S.Servo(tau=0.020, atraso=0.020)
PID = S.PID(Kang=12, Kp=0.1413, Ki=0.1413, Kd=0.002)
falhas = []


def confere(nome, ok, info):
    print(("ok    " if ok else "FALHA ") + nome + ": " + info)
    if not ok:
        falhas.append(nome)


base = S.rajada(0.02)
com = S.Teste(**{**base.__dict__, "ruido_th": 0.002, "ruido_g": 0.05, "semente_ruido": 5})
r1, r2 = S.simular(PID, SV, PL, com), S.simular(PID, SV, PL, com)
r3 = S.simular(PID, SV, PL, S.Teste(**{**com.__dict__, "semente_ruido": 6}))
confere("(a) mesma semente, mesmo resultado", r1.iae == r2.iae, f"{r1.iae:.6f} × {r2.iae:.6f}")
confere("(a) outra semente, outro resultado", r1.iae != r3.iae, f"{r1.iae:.6f} × {r3.iae:.6f}")
r0, rz = S.simular(PID, SV, PL, base), S.simular(PID, SV, PL, S.Teste(**{**base.__dict__, "ruido_th": 0.0}))
confere("(b) ruído zero não muda nada", r0.iae == rz.iae, f"{r0.iae:.6f} × {rz.iae:.6f}")
r = S.simular(PID, SV, PL, com, gravar_cada=5)
esf = np.sum(np.abs(np.diff(r.u))) / base.T / S.DEG
confere("(c) esforço do servo", abs(r.esforco - esf) <= 1e-6 * max(1, esf), f"C {r.esforco:.4f} × gravado {esf:.4f} °/s")
print("FALHAS: " + (", ".join(falhas) if falhas else "nenhuma"))
sys.exit(1 if falhas else 0)
