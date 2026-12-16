"""Voa no SITL, para cada servo, o PID reajustado (qual=comparacao) e o MPC de arfagem, e junta os números da arfagem.
Saída: sitl/saida/mpc_resumo.json. Uso: python3 sitl/voar_mpc_todos.py
"""
import json, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import voar_v4, analisar_v4

out = {}
for caso in voar_v4.SERVO:
    out[caso] = {}
    for k, mpc in (("pid", 0), ("mpc", 1)):
        pasta = voar_v4.main(caso, qual="comparacao", mpc=mpc)
        r = analisar_v4.resumo(pasta)
        json.dump(r, open(os.path.join(pasta, "resumo.json"), "w"), ensure_ascii=False, indent=1)
        t = r.get("testes", {})
        out[caso][k] = dict(estavel=r.get("estavel"), motivo=r.get("motivo", ""), pasta=os.path.basename(pasta),
                            rajada_arfagem=t.get("rajada_arfagem"), degrau_arfagem=t.get("degrau_arfagem"),
                            degrau_arfagem_volta=t.get("degrau_arfagem_volta"), turbulencia=t.get("turbulencia"),
                            pairado=r.get("pairado"))
        ra = (t.get("rajada_arfagem") or {})
        print(caso, k, "estável" if r.get("estavel") else "INSTÁVEL " + r.get("motivo", ""), "| rajada de arfagem:",
              ra.get("desvio_max_graus"), "°, IAE", ra.get("iae_graus_s"), "| turbulência RMS arfagem:",
              (t.get("turbulencia") or {}).get("rms_arfagem_graus"), flush=True)
json.dump(out, open(os.path.join(AQUI, "saida", "mpc_resumo.json"), "w"), ensure_ascii=False, indent=1)
