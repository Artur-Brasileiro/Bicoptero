"""Aquecimento da bateria Li-ion 4S1P (21700) dentro da gaveta fechada da v4, num voo de pairado inteiro.

Modelo de um nó (as 4 células juntas, temperatura única): C dT/dt = Q − UA (T − T_ar).
- Calor: Q = I² · 4 · R_dc (perda ôhmica nas 4 células em série). O calor reversível (entrópico) fica de fora: em
  células NMC ele muda de sinal ao longo da descarga e é pequeno perto do ôhmico a ~2C (ESTIMATIVA, ver o relatório).
- Corrente: potência constante da bateria no pairado com a perda de sombra alta (129,9 W, inclui 6 W de aviônicos;
  cad/analises/aero_propulsao_v4.json), I = P / V, V = 4·OCV(SOC) − I·4·R_dc. Voo até 80 % da carga (o critério de
  tempo de voo do projeto).
- Célula de referência: Molicel INR-21700-P50B (a mais citada nas baterias prontas): 5,0 Ah típicos, 70 g, resistência
  DC 12,8 mΩ (ficha), descarga permitida com o ambiente de −40 a 60 °C, 60 A contínuos com corte a 80 °C (ficha).
  R_dc ×1,5 no caso "célula gasta / fim da descarga" (ESTIMATIVA).
- OCV(SOC): curva típica de NMC 21700 (ESTIMATIVA; só muda a corrente em poucos %).
- Calor específico: 1000 J/(kg·K), faixa 850–1100 (ESTIMATIVA, ordem dos valores medidos em células cilíndricas).
- Troca de calor (UA): ESTIMATIVAS em três cenários. A caixa da bateria tem 76 × 43 × 43 mm (área 0,0168 m²); dela até
  o ar de fora: folga de ar dentro da gaveta, parede da gaveta (PETG 1,2 mm, k = 0,2 W/(m·K)), folga de 0,3 mm,
  casca da fuselagem (PETG 1,2 mm) e convecção por fora (h). Com h = 8 W/(m²·K) (ar parado, fuselagem fora do jato
  das hélices) UA ≈ 0,10 W/K; com h = 25 (algum jato das hélices na lateral) UA ≈ 0,25 W/K. Adiabático: UA = 0.
Saída: cad/analises/bateria_termica_v4.json
"""
import json, math, os

RAIZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
ap = json.load(open(os.path.join(RAIZ, "cad", "analises", "aero_propulsao_v4.json")))
P_PAIRADO = ap["pairado_com_perda_alta"]["potencia_W"]
OCV = [(0.0, 3.00), (0.05, 3.30), (0.10, 3.45), (0.20, 3.55), (0.30, 3.62), (0.40, 3.68), (0.50, 3.75),
       (0.60, 3.83), (0.70, 3.92), (0.80, 4.00), (0.90, 4.08), (1.00, 4.18)]


def ocv(s):
    for (s0, v0), (s1, v1) in zip(OCV, OCV[1:]):
        if s <= s1:
            return v0 + (v1 - v0) * (s - s0) / (s1 - s0)
    return OCV[-1][1]


def voo(T_ar, UA, R_mult=1.0, cp=1000.0, P=P_PAIRADO, Q_Ah=5.0, R_cel=0.0128, m_cel=0.070, m_extra=0.020,
        T0=None, uso=0.80, dt=1.0):
    C = (4 * m_cel + m_extra) * cp
    R = 4 * R_cel * R_mult
    T = T_ar if T0 is None else T0
    soc, t, serie = 1.0, 0.0, []
    while soc > 1 - uso:
        V = 4 * ocv(soc)
        I = (V - math.sqrt(max(V * V - 4 * R * P, 0))) / (2 * R)     # P = I(V − I R)
        Q = I * I * R
        T += (Q - UA * (T - T_ar)) / C * dt
        soc -= I * dt / 3600 / Q_Ah
        if int(t) % 30 == 0:
            serie.append([round(t / 60, 2), round(T, 2), round(I, 2), round(Q, 2), round(V - I * R, 2)])
        t += dt
    return {"T_fim_C": round(T, 1), "subida_K": round(T - (T_ar if T0 is None else T0), 1), "duracao_min": round(t / 60, 1),
            "I_medio_A": round(sum(r[2] for r in serie) / len(serie), 2), "calor_medio_W": round(sum(r[3] for r in serie) / len(serie), 2),
            "serie_min_C_A_W_V": serie}


CENARIOS = {"adiabático (sem troca de calor)": 0.0, "ar parado em volta (UA 0,10 W/K)": 0.10,
            "algum jato das hélices (UA 0,25 W/K)": 0.25}
out = {"potencia_pairado_W": P_PAIRADO, "celula": "Molicel P50B (ficha): 5,0 Ah, 70 g, 12,8 mΩ DC, ambiente de descarga até 60 °C, corte de 80 °C a 60 A",
       "casos": {}}
for amb in (25, 35, 40):
    for nome, UA in CENARIOS.items():
        for rm, rn in ((1.0, "nova"), (1.5, "gasta ou fim da descarga (R ×1,5)")):
            out["casos"][f"{amb} °C | {nome} | {rn}"] = voo(amb, UA, rm)
# sensibilidade ao calor específico (35 °C, ar parado, célula nova)
out["sensibilidade_cp"] = {cp: voo(35, 0.10, 1.0, cp)["T_fim_C"] for cp in (850, 1000, 1100)}
# dois voos seguidos sem esfriar (troca de bateria não esfria a nova; isto é se a MESMA bateria voar de novo quente)
v1 = voo(35, 0.10, 1.0)
out["mesma_bateria_recarregada_quente"] = {"inicio_C": v1["T_fim_C"], "T_fim_C": voo(35, 0.10, 1.0, T0=v1["T_fim_C"])["T_fim_C"]}
# maior temperatura do ar que ainda termina o voo a 60 °C (ar parado, célula nova e gasta)
for rm, rn in ((1.0, "nova"), (1.5, "gasta")):
    lo, hi = 0.0, 60.0
    for _ in range(40):
        mid = (lo + hi) / 2
        (lo, hi) = (mid, hi) if voo(mid, 0.10, rm)["T_fim_C"] < 60 else (lo, mid)
    out[f"ar_maximo_para_60C_{rn}"] = round(lo, 1)
json.dump(out, open(os.path.join(RAIZ, "cad", "analises", "bateria_termica_v4.json"), "w"), ensure_ascii=False, indent=1)
for k, v in out["casos"].items():
    print(f"{k:75s} fim {v['T_fim_C']:5.1f} °C (+{v['subida_K']:4.1f} K) em {v['duracao_min']} min, I {v['I_medio_A']} A, calor {v['calor_medio_W']} W")
print("cp:", out["sensibilidade_cp"], "| mesma bateria de novo:", out["mesma_bateria_recarregada_quente"])
print("ar máximo para terminar a 60 °C (ar parado):", out["ar_maximo_para_60C_nova"], "°C (nova),", out["ar_maximo_para_60C_gasta"], "°C (gasta)")
