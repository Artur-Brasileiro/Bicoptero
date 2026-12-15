"""Dimensionamento v1 do servo de inclinação (14/12/2026).  Uso: python dimensionamento_servo.py

Soma o torque para acelerar a parte que gira (braço + motor + hélice), o torque giroscópico quando o corpo
rola e "o resto" (desalinhamento do empuxo, atrito, peso fora do eixo). Compara com a força dos servos.

HIPÓTESES: motor 30 g com CG 15 mm acima do eixo; hélice 30 mm acima do eixo; suporte 8 g a 10 mm;
sino 12 g (anel de raio 13 mm); Ct = 0,10; empuxo máx. = 2× peso; 1 mm de desalinhamento;
atrito 0,005 N·m; o servo chega à velocidade máxima em 15 ms.
"""
import numpy as np
import pandas as pd

g = 9.81; rho = 1.2; Ct = 0.10; KGFCM = 0.0980665


def assembly(prop_in, m_prop, m_motor=0.030, m_bell=0.012, r_bell=0.013,
             d_motor=0.015, d_prop=0.030, m_mount=0.008, r_mount=0.010):
    D = prop_in * 0.0254
    I_motor = m_motor * d_motor**2 + m_motor * (3 * 0.014**2 + 0.020**2) / 12
    I_prop = m_prop * D**2 / 24 + m_prop * d_prop**2
    Im = I_motor + I_prop + m_mount * r_mount**2
    I_spin = m_prop * D**2 / 12 + m_bell * r_bell**2
    return D, Im, I_spin, (m_motor * d_motor + m_prop * d_prop) * g


servos = {  # força (kgf·cm) e tempo para 60° (s) — dados de catálogo
    "KST DS215MG @7.4V": (3.7, 0.05), "KST DS215MG @8.4V": (4.0, 0.05),
    "KST X12-508 @8.4V": (6.2, 0.07), "EMAX ES9257 @4.8V": (2.5, 0.08),
}
rows = []
for M, prop_in, m_prop in [(0.4, 6, 0.005), (0.5, 6, 0.005), (0.5, 7, 0.007), (0.6, 7, 0.007)]:
    D, Im, I_spin, grav_arm = assembly(prop_in, m_prop)
    T_max = M * g  # por motor (2× o pairado)
    n_max = np.sqrt(T_max / (Ct * rho * D**4)); Om_max = 2 * np.pi * n_max
    other = 0.001 * T_max + 0.005 + grav_arm * np.sin(np.radians(25))
    for p in (1.0, 2.0, 3.0):
        for name, (stall_k, t60) in servos.items():
            w_nl = (np.pi / 3) / t60
            acc = Im * w_nl / 0.015; gyro = I_spin * Om_max * p; peak = acc + gyro + other
            stall = stall_k * KGFCM
            rows.append(dict(massa_kg=M, helice=prop_in, rolagem=p, servo=name, acel=acc / KGFCM, giro=gyro / KGFCM,
                             resto=other / KGFCM, pico=peak / KGFCM, margem=stall / peak, vel_sobra=max(0, 1 - peak / stall)))
df = pd.DataFrame(rows).round(2)
if __name__ == "__main__":
    print(df[df.rolagem == 2.0].to_string(index=False))
