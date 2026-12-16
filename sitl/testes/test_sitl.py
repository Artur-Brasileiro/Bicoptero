"""Confere os voos do SITL com a configuração recomendada (ganhos do nosso ajuste, ATC_RAT_YAW_FLTE = 0, hélice de 2 pás).

Rodar depois de sitl/voar_v4.py (um voo por atraso do servo) e sitl/analisar_v4.py.
"""
import json, os, sys

RAIZ = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CASOS = {"5 ms": "5", "10 ms": "10", "20 ms": "20", "30 ms": "30", "40 ms": "40", "literatura 30 ms + τ 33 ms": "literatura"}
ref = json.load(open(os.path.join(RAIZ, "cad/v4/conferir_v4.json")))["v4"]["melhor_IAE_grade_ampliada"]
falhas = []


def confere(nome, ok, info):
    print(("ok    " if ok else "FALHA ") + nome + ": " + info)
    if not ok:
        falhas.append(nome)


for caso, pasta in CASOS.items():
    f = os.path.join(RAIZ, "sitl", "saida", f"{pasta}_nosso_flte0_2pas", "resumo.json")
    if not os.path.exists(f):
        confere(f"voo {caso}", False, "sem resumo.json")
        continue
    r = json.load(open(f))
    confere(f"{caso}: estável no firmware real", r["estavel"], r.get("motivo", "") or
            ("pouco amortecido em " + ", ".join(r["pouco_amortecido"]) if r.get("pouco_amortecido") else "sem balanço"))
    ap, md = r["testes"]["rajada_arfagem"]["desvio_max_graus"], ref[caso]["desvio_rajada_graus"]
    confere(f"{caso}: rajada de arfagem perto do nosso modelo", 0.8 * md <= ap <= 1.4 * md,
            f"ArduPilot {ap:.2f}° contra {md:.2f}° no modelo ({100 * (ap / md - 1):+.0f} %)")
    tq = r["torque_servo_max_voo_kgfcm"]
    confere(f"{caso}: servo com folga de 2× (trava em 3,7 kgf·cm)", tq <= 3.7 / 2, f"{tq:.2f} kgf·cm")
    bat = max(v.get("servo_no_batente_pct", 0) for v in r["testes"].values())
    confere(f"{caso}: servo longe do batente", bat < 1.0, f"{bat:.1f} % do tempo")

print("FALHAS: " + (", ".join(falhas) if falhas else "nenhuma"))
sys.exit(1 if falhas else 0)
