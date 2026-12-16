"""O programa de análise do servo acha de volta os parâmetros de um servo inventado (medição falsa da bancada).

Para cada servo inventado: gera a medição completa (servo/medicao_falsa.py, com quadro de 333 Hz, atraso, 2ª ordem,
limite de velocidade, folga, zona morta, ruído e resolução do encoder) e confere o que servo/analise_servo.py tira dela.
"""
import os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from medicao_falsa import ServoFalso, gerar_csv
from analise_servo import analisar

SERVOS = {
    "rápido": ServoFalso(atraso_s=0.006, tau_s=0.015, t60_s=0.050, folga_graus=0.10, zona_morta_us=1.0),
    "médio": ServoFalso(atraso_s=0.018, tau_s=0.025, t60_s=0.065, folga_graus=0.30, zona_morta_us=2.0),
    "lento": ServoFalso(atraso_s=0.040, tau_s=0.033, t60_s=0.090, folga_graus=0.50, zona_morta_us=3.0,
                        graus_por_us=0.095, centro_us=1515),
}
# Encoder do Artur: "4000 pulsos por volta". Se forem 4000 contagens por volta: 0,09°; se forem 4000 pulsos por
# canal lidos em quadratura (×4): 16 000 contagens, 0,0225°. Os dois casos são testados.
ENCODERS = {"enc 4000": 360 / 4000, "enc 16000": 360 / 16000}
falhas = []


def confere(nome, ok, info):
    print(("ok    " if ok else "FALHA ") + nome + ": " + info)
    if not ok:
        falhas.append(nome)


for (enc, res), (nome, sv) in [(e, s) for e in ENCODERS.items() for s in SERVOS.items()]:
    with tempfile.TemporaryDirectory() as d:
        arq = os.path.join(d, "medicao.csv")
        gerar_csv(sv, arq, encoder_graus=res, ruido_graus=0.03, semente=7)
        r = analisar(arq)
    nome = f"{enc}, {nome}"
    confere(f"{nome}: escala", abs(r["graus_por_us"] - sv.graus_por_us) / sv.graus_por_us < 0.02,
            f"{r['graus_por_us']:.4f} °/µs (verdade {sv.graus_por_us})")
    confere(f"{nome}: centro", abs(r["centro_us"] - sv.centro_us) < 3, f"{r['centro_us']:.1f} µs (verdade {sv.centro_us})")
    confere(f"{nome}: atraso puro", abs(r["atraso_s"] - sv.atraso_s) < 0.0015,
            f"{1000 * r['atraso_s']:.1f} ms (verdade {1000 * sv.atraso_s:.0f})")
    confere(f"{nome}: τ", abs(r["tau_s"] - sv.tau_s) / sv.tau_s < 0.20, f"{1000 * r['tau_s']:.1f} ms (verdade {1000 * sv.tau_s:.0f})")
    confere(f"{nome}: velocidade (t60)", abs(r["t60_s"] - sv.t60_s) / sv.t60_s < 0.10,
            f"{r['t60_s']:.3f} s/60° (verdade {sv.t60_s})")
    confere(f"{nome}: folga", abs(r["folga_graus"] - sv.folga_graus) < 0.12, f"{r['folga_graus']:.2f}° (verdade {sv.folga_graus})")
    confere(f"{nome}: zona morta", abs(r["zona_morta_us"] - sv.zona_morta_us) < 0.75,
            f"{r['zona_morta_us']:.2f} µs (verdade {sv.zona_morta_us})")
    confere(f"{nome}: resposta em frequência bate com o modelo ajustado", r["bode"]["erro_fase_max_graus"] < 10,
            f"maior diferença de fase {r['bode']['erro_fase_max_graus']:.1f}° até {r['bode']['f_max_hz']:.0f} Hz")

print("FALHAS: " + (", ".join(falhas) if falhas else "nenhuma"))
sys.exit(1 if falhas else 0)
