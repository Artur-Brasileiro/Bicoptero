"""
Resistência das peças da v3.2, em ordem de grandeza (contas de livro, não elementos finitos), a partir do CAD.
Uso: python resistencia_v32.py PASTA_DE_SAIDA   -> grava resistencia_v32.json

Critério do plano: tensão <= 1/3 da resistência do material (PETG impresso ~50 MPa; carbono trançado ~500 MPa;
alumínio 6061-T6 240 MPa, ESTIMATIVAS de catálogo), carga nos rolamentos <= 1/3 da carga estática deles, e trava da
gaveta segurando >= 15 N (300 g a 5 g).
Cargas:
- servo travado a 8,4 V: 4,0 kgf·cm = 0,39 N·m (ficha KST do DS215MG) — só acontece com o rotor preso (batida);
- empuxo máximo por rotor: no fim da bateria, empuxo/peso ~2,4 dá ~9 N por rotor; com a bateria cheia (16,8 V
  contra 12,8 V) o empuxo cresce ~com V², até ~15 N, e o limite de corrente (MOT_BAT_CURR_MAX 50 A) segura perto
  disso: usar 15 N por rotor (ESTIMATIVA conservadora);
- queda de 50 cm em pé nos patins, com ~5 mm de deformação até parar (ESTIMATIVA).
"""
import json, math, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(AQUI, "..", "v3"))
PETG, CARBONO, ALUMINIO = 50.0, 500.0, 240.0   # MPa (alumínio 6061-T6: escoamento)
G = 9.81


def rodar(out):
    import bicoptero_v32 as m32
    g, linhas, M, cg, I = m32.ajustar()
    P = m32.P
    cc = g["cotas"]
    casos = []
    # 1. encaixe do braço do servo no berço: a pá do braço (2,2 mm de espessura) empurra a parede do rasgo do berço
    T_trav = 4.0 * 0.0981                                  # N·m
    r_cubo, r_pa = 4.0, P["braco_servo_r"]                # mm: cubo do braço e ponta cortada
    esp = 2.2                                             # mm: espessura da pá na direção do eixo (CAD)
    r_med = (r_cubo + r_pa) / 2
    F = T_trav / (r_med * 1e-3)
    A = esp * (r_pa - r_cubo)
    casos.append(dict(peca="berço: rasgo do braço do servo (servo travado, 8,4 V)", forca_N=round(F, 1), area_mm2=round(A, 2),
                      tensao_MPa=round(F / A, 1), limite_MPa=PETG))
    # o mesmo encaixe na maior carga em voo (simulação de 3 eixos, rolagem de 30°: 1,5 kgf·cm)
    T_voo = 1.5 * 0.0981
    casos.append(dict(peca="berço: rasgo do braço do servo (maior carga em voo, 1,5 kgf·cm)", forca_N=round(T_voo / (r_med * 1e-3), 1),
                      area_mm2=round(A, 2), tensao_MPa=round(T_voo / (r_med * 1e-3) / A, 1), limite_MPa=PETG))
    # 2. tubo do braço: flexão na raiz com o empuxo máximo
    Tmax = 15.0
    braco_y = g["R_e"].y - g["tubo_p0"].y                  # mm, do soquete até o eixo do rotor
    Mr = Tmax * braco_y                                    # N·mm
    D, d = P["tubo_D"], P["tubo_d"]
    Z = math.pi * (D ** 4 - d ** 4) / (32 * D)
    casos.append(dict(peca="tubo de carbono 20 x 18: flexão na raiz (empuxo máximo)", momento_Nmm=round(Mr), tensao_MPa=round(Mr / Z, 1),
                      limite_MPa=CARBONO))
    # 3. soquete (PETG) apertando o tubo: o momento vira um binário ao longo do comprimento do soquete
    L = P["soquete_L"] + 2.0
    F_soq = Mr / (2.0 * L / 3.0)
    A_soq = D * L / 2.0
    casos.append(dict(peca="soquete do corpo: pressão do tubo (empuxo máximo)", forca_N=round(F_soq), area_mm2=round(A_soq),
                      tensao_MPa=round(F_soq / A_soq, 1), limite_MPa=PETG))
    # 4. ponta em balanço (copo do motor no eixo, 2 rolamentos MR128ZZ dentro da cápsula)
    y1, y2 = cc["y_rolamentos"]                            # centros dos rolamentos (mm; o motor está em y = 0)
    a_ = -y1; vao = y1 - y2
    R1, R2 = Tmax * (a_ + vao) / vao, Tmax * a_ / vao      # reações nos rolamentos (alavanca)
    C0 = 276.0                                             # N: carga estática do MR128ZZ (62 lbf, Bearings Direct)
    casos.append(dict(peca="rolamento MR128ZZ de fora (empuxo máximo em balanço)", carga_N=round(R1, 1),
                      limite_N=C0, nota=f"o de dentro leva {R2:.1f} N"))
    Mx = Tmax * a_
    De, de = P["eixo_D"], P["eixo_d"]
    Ze = math.pi * (De ** 4 - de ** 4) / (32 * De)
    casos.append(dict(peca="eixo de alumínio 8 x 6: flexão no rolamento de fora", momento_Nmm=round(Mx), tensao_MPa=round(Mx / Ze, 1),
                      limite_MPa=ALUMINIO))
    casos.append(dict(peca="cápsula: assento do rolamento de fora (pressão)", forca_N=round(R1, 1),
                      area_mm2=round(P["rol_eixo_D"] * P["rol_eixo_B"], 1),
                      tensao_MPa=round(R1 / (P["rol_eixo_D"] * P["rol_eixo_B"]), 1), limite_MPa=PETG))
    yh0, yh1 = cc["yh"]
    zb0, zb1 = cc["zb"]
    r_cubo = De / 2 + 2.6
    Mc = Tmax * (-yh1)                                     # o empuxo no centro do motor dobra o copo na raiz do cubo
    bc, hc = 2 * r_cubo, zb1 - (-r_cubo)                   # alma do copo: largura x altura
    Ic = bc * hc ** 3 / 12.0
    casos.append(dict(peca="copo do motor: flexão na raiz do cubo (empuxo máximo)", momento_Nmm=round(Mc),
                      tensao_MPa=round(Mc * (hc / 2) / Ic, 1), limite_MPa=PETG))
    # 5. queda de 50 cm em pé: energia m·g·h parada em ~5 mm, dividida entre os 2 patins
    Eq = M * 1e-3 * G * 0.5
    Fq = Eq / 0.005 / 2
    Ap = P["patim_w"] * (g["W"] - 8.0)
    casos.append(dict(peca="patim: queda de 50 cm em pé", forca_N=round(Fq), area_mm2=round(Ap), tensao_MPa=round(Fq / Ap, 1),
                      limite_MPa=PETG))
    # 6. trava da gaveta: lingueta de 12 mm de largura com um dente de 0,8 mm, face de retenção a 90°: puxando a
    # gaveta ela não solta (o dente teria de ser cortado); solta levantando a lingueta com o dedo.
    A_dente = 0.8 * 12.0
    trava_N = A_dente * (0.6 * PETG) / 3.0                  # cisalhamento do dente (~0,6 x tração), com fator 3
    Lt, tt, dt, bt = P["trava_L"], 1.6, 0.8, 12.0
    eps = 3 * tt * dt / (2 * Lt ** 2)
    F_dedo = bt * tt ** 3 * 2100.0 * dt / (4 * Lt ** 3)
    casos.append(dict(peca=f"lingueta da trava ({Lt:.0f} mm): flexão ao levantar o dente", deformacao_pct=round(100 * eps, 2),
                      forca_no_dedo_N=round(F_dedo, 1), tensao_MPa=round(eps * 2100.0, 1), limite_MPa=PETG))
    r = dict(casos=casos, trava_N=round(trava_N, 1), massa_g=round(M, 1),
             nota="ordem de grandeza; tensões de contato e de flexão simples; materiais de catálogo (ESTIMATIVAS)")
    with open(os.path.join(out, "resistencia_v32.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    for c in casos:
        if "carga_N" in c:
            print(c["peca"], "->", c["carga_N"], "N (limite/3 =", round(c["limite_N"] / 3, 1), ")")
        else:
            print(c["peca"], "->", c["tensao_MPa"], "MPa (limite/3 =", round(c["limite_MPa"] / 3, 1), ")")
    print("trava:", r["trava_N"], "N")
    return r


if __name__ == "__main__":
    rodar(sys.argv[1] if len(sys.argv) > 1 else "saida")
