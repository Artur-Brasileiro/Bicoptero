"""A gangorra em C (mpc/nucleo/gangorra.c) com o PID dá os mesmos números da gangorra em JavaScript (assets/sim.js).

Para cada caso de servo de cad/v4/conferir_v4.json: IAE do degrau de 10° e da rajada de 0,02 N·m iguais a 0,1 %;
mesmo veredito de estabilidade com os ganhos ×1,6 (a regra de robustez do ajuste do PID).
"""
import json, os, subprocess, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
import simular as S

ref = json.loads(subprocess.run(["node", os.path.join(AQUI, "referencia_js.js")], capture_output=True, text=True,
                                check=True).stdout)
planta = S.Planta(**ref["planta"])
falhas = []


def confere(nome, ok, info):
    print(("ok    " if ok else "FALHA ") + nome + ": " + info)
    if not ok:
        falhas.append(nome)


for nome, c in ref["casos"].items():
    sv = S.Servo(tau=c["tau"], atraso=c["delay"])
    g = c["ganhos"]
    for k, sufixo in ((1.0, ""), (1.6, " ×1,6")):
        pid = S.PID(Kang=g["Kang"], Kp=k * g["Kp"], Ki=k * g["Kp"], Kd=k * g["Kd"])
        rd = S.simular(pid, sv, planta, S.DEGRAU)
        rr = S.simular(pid, sv, planta, S.rajada(0.02))
        if k == 1.0:
            confere(f"{nome}: IAE degrau", abs(rd.iae - c["iae_degrau"]) <= 1e-3 * c["iae_degrau"],
                    f"C {rd.iae:.4f} × JS {c['iae_degrau']:.4f} graus·s")
            confere(f"{nome}: IAE rajada", abs(rr.iae - c["iae_rajada"]) <= 1e-3 * c["iae_rajada"],
                    f"C {rr.iae:.4f} × JS {c['iae_rajada']:.4f} graus·s")
            confere(f"{nome}: desvio na rajada", abs(rr.desvio_max - c["desvio_rajada"]) <= 1e-3 * c["desvio_rajada"],
                    f"C {rr.desvio_max:.3f} × JS {c['desvio_rajada']:.3f}°")
        est = rd.estavel and rr.estavel
        confere(f"{nome}: estável{sufixo}", est == c["estavel" + ("_16" if k == 1.6 else "")],
                f"C {est} × JS {c['estavel' + ('_16' if k == 1.6 else '')]}")

print("FALHAS: " + (", ".join(falhas) if falhas else "nenhuma"))
sys.exit(1 if falhas else 0)
