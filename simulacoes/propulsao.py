"""Dimensionamento de motor, hélice e bateria (14/12/2026, versão corrigida).  Uso: python propulsao.py

1. Lê tabelas de bancada publicadas pela T-Motor (store.tmotor.com/goods.php?id=1064).
2. Tira os coeficientes de empuxo (kT) e torque (kQ) da hélice com um modelo de motor CC
   (KV, resistência, corrente em vazio), separando corrente da bateria e corrente do motor.
3. Valida o modelo contra a própria tabela e calibra o ponto de máximo.
4. Compara 5", 6" e 7" em 3S e 4S.

Correção (14/12): a 1ª versão somava a massa da hélice em kg com massas em gramas (hélices ~0 g).
HIPÓTESES marcadas abaixo.
"""
import numpy as np
import pandas as pd

g = 9.81; RPM2W = 2 * np.pi / 60; ETA_ESC = 0.95  # eficiência do ESC (hipótese)

# (acelerador, empuxo_g, V, I_bateria_A, rpm, P_W) — T-Motor
F90_1300_HQ7040 = [(0.30,353.46,24.24,2.14,8192,51.97),(0.35,478.74,24.22,3.31,9342,80.15),(0.40,596.38,24.19,4.55,10488,110.13),
                   (0.45,758.30,24.15,6.71,11716,162.08),(0.50,947.57,24.10,8.83,12801,212.90),(0.55,1131.80,24.06,11.29,13891,271.71),
                   (0.60,1290.19,24.01,14.27,14807,342.61),(0.70,1585.74,23.90,20.64,16402,493.17),(0.80,1865.32,23.78,27.73,17739,659.40),
                   (0.90,2210.20,23.63,36.73,18865,867.82),(1.00,2360.61,23.48,45.11,19617,1059.16)]
F90_1500_T6143 = [(0.30,280.07,23.98,1.84,9810,44.17),(0.35,378.01,23.96,2.86,11345,68.63),(0.40,489.09,23.93,4.14,12852,99.07),
                  (0.45,596.88,23.91,5.58,14198,133.44),(0.50,686.68,23.88,7.01,15518,167.43),(0.55,811.55,23.84,8.86,16693,211.08),
                  (0.60,930.00,23.80,10.95,17812,260.63),(0.70,1185.39,23.70,15.83,19986,375.13),(0.80,1451.51,23.59,21.60,21879,509.59),
                  (0.90,1708.33,23.46,28.24,23664,662.53),(1.00,1961.04,23.32,35.73,25185,833.01)]
F60_1750_T5147 = [(0.20,227.0,25.2,2.1,11132,53.6),(0.40,558.6,25.2,6.6,16928,165.2)]  # só 2 linhas publicadas

motors = {  # KV, R (ohm), I0 (A), massa (g)
    "F90 1300KV": dict(KV=1300, R=0.076, I0=0.95, m=46.6),
    "F90 1500KV": dict(KV=1500, R=0.062, I0=1.20, m=46.7),
    "F60 PRO V 1750KV": dict(KV=1750, R=0.055, I0=1.00, m=34.3),      # R estimada (não publicada)
    "XING2 2506 1500KV": dict(KV=1500, R=0.07488, I0=1.2, m=38.2),    # I0 estimada (não publicada)
}


def motor_side(mot, rpm, P_batt):
    w = rpm * RPM2W; Kv = mot["KV"] * RPM2W; R = mot["R"]; Pm = ETA_ESC * P_batt
    Im = (-w / Kv + np.sqrt((w / Kv)**2 + 4 * R * Pm)) / (2 * R)
    return w, Im, w / Kv + Im * R


def prop_coeffs(rows, mot, use=slice(1, 8)):
    Kt = 1 / (mot["KV"] * RPM2W); kT, kQ = [], []
    for thr, T, V, I, rpm, P in rows[use]:
        w, Im, Vm = motor_side(mot, rpm, P)
        kT.append(T / 1000 * g / w**2); kQ.append((Im - mot["I0"]) * Kt / w**2)
    return dict(kT=np.mean(kT), kQ=np.mean(kQ))


props = {"7in HQ7040-3": prop_coeffs(F90_1300_HQ7040, motors["F90 1300KV"]),
         "6in T6143-3": prop_coeffs(F90_1500_T6143, motors["F90 1500KV"]),
         "5in T5147-3": prop_coeffs(F60_1750_T5147, motors["F60 PRO V 1750KV"], use=slice(0, 2))}


def at_thrust(mot, prop, T_N):
    Kv = mot["KV"] * RPM2W; w = np.sqrt(T_N / prop["kT"]); Im = mot["I0"] + prop["kQ"] * w**2 * Kv
    Vm = w / Kv + Im * mot["R"]; return w, Im, Vm, Vm * Im / ETA_ESC


def at_voltage(mot, prop, Vm):
    Kv = mot["KV"] * RPM2W; a = mot["R"] * prop["kQ"] * Kv**2; c = -Kv * (Vm - mot["R"] * mot["I0"])
    w = (-1 + np.sqrt(1 - 4 * a * c)) / (2 * a); Im = mot["I0"] + prop["kQ"] * w**2 * Kv
    return w, Im, prop["kT"] * w**2


def k_eff(mot, prop, V, rpm_meas):
    lo, hi = 0.3, 1.0
    for _ in range(60):
        mid = (lo + hi) / 2; w, _, _ = at_voltage(mot, prop, mid * V)
        lo, hi = (mid, hi) if w / RPM2W < rpm_meas else (lo, mid)
    return mid


KEFF = min(k_eff(motors["F90 1300KV"], props["7in HQ7040-3"], 23.48, 19617),
           k_eff(motors["F90 1500KV"], props["6in T6143-3"], 23.32, 25185))

bell = {k: (0.4 * v["m"] / 1000, r) for (k, v), r in zip(motors.items(), (0.015, 0.015, 0.0125, 0.0145))}  # estimativa
prop_geom = {"5in T5147-3": (5.1, 4.5, 90), "6in T6143-3": (6.1, 5.5, 105), "7in HQ7040-3": (7.0, 7.5, 120)}  # D pol, hélice g, estrutura g (estimativas)
batts = {"3S 2200 (145 g)": (3, 2.2, 145), "3S 2200 (183 g)": (3, 2.2, 183), "4S 1100 (146 g)": (4, 1.1, 146), "4S 1500 (183 g)": (4, 1.5, 183)}  # CNHL Black
FIXED = 12 + 15 + 2 + 10 + 20 + 40   # controladora, ESC, receptor, BEC, fios (estimativas) + 2 servos de 20 g
P_AVI = 5.0                          # W (estimativa)

if __name__ == "__main__":
    print("Validação (F90 1300KV + HQ7040-3, 24 V): potência prevista × medida")
    for thr, T, V, I, rpm, P in F90_1300_HQ7040[:8]:
        w, Im, Vm, Pb = at_thrust(motors["F90 1300KV"], props["7in HQ7040-3"], T / 1000 * g)
        print(f"  {T:6.0f} g: {Pb:5.0f} W (medido {P:5.0f} W, erro {100*(Pb-P)/P:+.0f}%)")
    print(f"Fator de tensão efetiva no máximo: {KEFF:.3f}\n")
    rows = []
    for pname, mname in [("5in T5147-3", "F60 PRO V 1750KV"), ("6in T6143-3", "F90 1500KV"),
                         ("6in T6143-3", "XING2 2506 1500KV"), ("7in HQ7040-3", "F90 1300KV")]:
        mot, prop = motors[mname], props[pname]; D_in, m_prop_g, m_struct = prop_geom[pname]
        D = D_in * 0.0254; mb, rb = bell[mname]; J = m_prop_g / 1000 * D**2 / 12 + mb * rb**2
        for bname, (S, Ah, mbat) in batts.items():
            auw = FIXED + m_struct + 2 * (mot["m"] + m_prop_g) + mbat
            wh, Imh, Vmh, Pbh = at_thrust(mot, prop, auw / 1000 * g / 2)
            Vnom, Vend = 3.7 * S, 3.5 * S
            P_tot = 2 * Pbh + P_AVI
            wmax, Imax, Tmax = at_voltage(mot, prop, KEFF * Vend)
            Kt = 1 / (mot["KV"] * RPM2W)
            rows.append(dict(helice=pname.split()[0], motor=mname, bateria=bname, massa_g=round(auw),
                             empuxo_peso=round(2 * Tmax / (auw / 1000 * g), 2), pairado_pct=round(100 * Vmh / (0.97 * Vnom)),
                             W=round(P_tot), min=round(0.8 * Ah * Vnom / P_tot * 60, 1),
                             giro_servo_kgfcm=round(J * wh * 2.0 / 0.0980665, 2),
                             tau_motor_ms=round(1000 * J / (Kt**2 / mot["R"] + 2 * prop["kQ"] * wh))))
    print(pd.DataFrame(rows).to_string(index=False))
