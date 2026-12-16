"""
Resistência das peças da v4, em ordem de grandeza (contas de livro, não elementos finitos), a partir do CAD.
Uso: python resistencia_v4.py PASTA_DE_SAIDA   -> grava resistencia_v4.json  (sai com código 1 se algum caso reprovar)

Mesmo critério da v3.2 (cad/v32/resistencia_v32.py): tensão <= 1/3 da resistência do material (PETG impresso ~50 MPa;
alumínio 6061-T6 240 MPa; fita de carbono pultrudado: 400 MPa, o menor valor da ficha da Easy Composites),
carga nos rolamentos <= 1/3 da carga estática, e trava da gaveta segurando >= 15 N (300 g a 5 g).
Cargas (as mesmas da v3.2):
- servo travado a 8,4 V: 4,0 kgf·cm = 0,39 N·m (ficha KST do DS215MG); maior carga em voo 1,5 kgf·cm (simulação);
- empuxo máximo por rotor: 15 N (bateria cheia, ver aero_propulsao_v4.json: 15,4 N a 16,8 V sem limite de corrente);
- queda de 50 cm em pé nos patins, com ~5 mm de deformação até parar (ESTIMATIVA);
- conector XT60: 30 N para encaixar ou soltar (ESTIMATIVA: medido em conectores novos fica entre 20 e 40 N).
"""
import json, math, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
for p in (AQUI, os.path.join(AQUI, "..", "v32"), os.path.join(AQUI, "..", "v3")):
    sys.path.insert(0, p)
PETG, CARBONO, ALUMINIO = 50.0, 400.0, 240.0   # MPa
E_PETG, E_FITA = 2100.0, 40000.0               # MPa (fita: hipótese baixa, a que mais carrega o plástico)
G = 9.81


def secao_da_asa(m4, g, y):
    """área (mm²), altura (mm) e momento de inércia (mm⁴) do plástico da asa + tampa cortados no plano y, em torno
    do eixo x que passa pelo centro da seção (flexão no sobe-desce) e do eixo z (flexão no frente-trás)"""
    fix = {n: s for (n, _, s) in g["fixas"]}
    fatia = m4.B(-60, 60, y - 0.25, y + 0.25, -80, 120)
    partes = [fix["asa"].intersect(fatia)]
    if fix["tampa do servo esq."].BoundingBox().ymin < y < fix["tampa do servo esq."].BoundingBox().ymax:
        partes.append(fix["tampa do servo esq."].intersect(fatia))
    A = Ix = Iz = 0.0
    cz_num = 0.0; cx_num = 0.0
    props = []
    for s in partes:
        vol, c, Iu = m4.props_vol(s)
        props.append((vol, c, Iu)); A += vol / 0.5; cz_num += vol * c[2]; cx_num += vol * c[0]
    V = sum(p[0] for p in props); zc, xc = cz_num / V, cx_num / V
    zs = []
    for s in partes:
        bb = s.BoundingBox(); zs += [bb.zmin, bb.zmax]
    for vol, c, Iu in props:                                   # Iu: inércia por unidade de densidade em torno do CG da parte
        Ix += (Iu[0][0] + vol * (c[2] - zc) ** 2) / 0.5        # ∫ z² dA  (o termo em y² da fatia de 0,5 mm é desprezível)
        Iz += (Iu[2][2] + vol * (c[0] - xc) ** 2) / 0.5
    return dict(area=A, altura=max(zs) - min(zs), z_centro=zc, z_topo=max(zs), z_fundo=min(zs), Ix=Ix, Iz=Iz)


def rodar(out):
    import bicoptero_v4 as m4
    g, linhas, M, cg, I = m4.ajustar()
    P = m4.P
    cc = g["cotas"]; ca = g["cotas_asa"]; ci = g["corpo_info"]
    R = g["R_e"]
    casos = []

    def caso(peca, tensao=None, limite=None, **k):
        d = dict(peca=peca, **{a: (round(b, 2) if isinstance(b, float) else b) for a, b in k.items()})
        if tensao is not None:
            d.update(tensao_MPa=round(tensao, 1), limite_MPa=limite, passa=bool(tensao <= limite / 3.0))
        casos.append(d)
        return d
    # 1. acoplamento: a pá do braço do servo empurra a parede do bolso (como na v3.2)
    T_trav, T_voo = 4.0 * 0.0981, 1.5 * 0.0981
    r_cubo, r_pa, esp = 4.0, P["braco_servo_r"], 2.2
    r_med = (r_cubo + r_pa) / 2; A_pa = esp * (r_pa - r_cubo)
    caso("acoplamento: bolso do braço do servo (servo travado, 8,4 V)", T_trav / (r_med * 1e-3) / A_pa, PETG, forca_N=T_trav / (r_med * 1e-3))
    caso("acoplamento: bolso do braço do servo (maior carga em voo, 1,5 kgf·cm)", T_voo / (r_med * 1e-3) / A_pa, PETG, forca_N=T_voo / (r_med * 1e-3))
    # 2. servo preso pelo corpo entre a asa e a tampa: o torque vira um binário nas réguas (braço ~ 2/3 do comprimento do servo)
    F_s = T_trav / (2.0 / 3.0 * P["servo_L"] * 1e-3)
    A_s = 2.4 * (P["servo_H"] - 9.4)
    caso("réguas de aperto do servo (servo travado)", F_s / A_s, PETG, forca_N=F_s, area_mm2=A_s)
    n_par = 3
    caso("parafusos M2,5 da tampa do servo: o binário do servo abre a tampa", forca_N=F_s, por_parafuso_N=F_s / n_par,
         limite_N=200.0, passa=bool(F_s / n_par <= 200.0 / 3), nota="inserto M2,5 a quente em PETG: > 200 N de arrancamento (ESTIMATIVA de catálogo)")
    # 3. asa: flexão com o empuxo máximo, na raiz (ao lado do corpo) e no começo do nariz fechado
    Tmax = 15.0
    for (nome, y) in (("na raiz, ao lado do corpo", g["W"] / 2 + 1.0), ("na baia do servo", R.y + cc["y_f"] - P["servo_H"] / 2),
                      ("no começo do nariz dos rolamentos", ca["Yb"] + 1.0)):
        sc = secao_da_asa(m4, g, y)
        Mx = Tmax * (R.y - y)
        fw, ft = P["fita"]; lw, lt = P["fita_lado"]
        zl0, zl1 = ca["z_fita_lado"]
        d_t = sc["z_topo"] - 1.2 - sc["z_centro"]             # fita de cima (2 lâminas no rasgo do topo)
        d_s = sc["z_centro"] - (zl0 + zl1) / 2                # fitas baixas da frente e de trás
        tem_t = y < ca["L_fita_t"] / 2; tem_s = y < ca["L_fita_lado"] / 2
        EI = E_PETG * sc["Ix"] + E_FITA * ((fw * ft * d_t ** 2 if tem_t else 0.0) + (2 * lw * lt * d_s ** 2 if tem_s else 0.0))
        c = max(sc["z_topo"] - sc["z_centro"], sc["z_centro"] - sc["z_fundo"])
        s_petg = Mx / EI * c * E_PETG
        caso(f"asa: flexão no sobe-desce {nome} (empuxo máximo)", s_petg, PETG, momento_Nmm=Mx, altura_mm=sc["altura"],
             Ix_plastico_mm4=sc["Ix"], Iz_plastico_mm4=sc["Iz"], so_plastico_MPa=Mx * c / sc["Ix"])
        if tem_t or tem_s:
            dm = max(d_t if tem_t else 0.0, d_s if tem_s else 0.0)
            caso(f"fita de carbono {nome} (empuxo máximo)", Mx / EI * dm * E_FITA, CARBONO,
                 cisalhamento_na_cola_MPa=Tmax * E_FITA * (fw * ft if tem_t else lw * lt) * dm / EI / (fw if tem_t else lw))
    # 4. parafusos asa x corpo (4 x M3): um rotor no máximo e o outro parado (momento de rolagem), mais o corpo pendurado
    Mr = Tmax * R.y
    ys = sorted({abs(y) for (_, y) in ca["furos_corpo"]})
    braco = g["W"] / 2 + ys[0]                               # a asa tomba sobre a quina do teto do lado oposto
    F_par = Mr / (braco * 2.0)
    caso("parafusos M3 asa x corpo (um rotor no máximo, o outro parado)", forca_N=Mr / braco, por_parafuso_N=F_par, limite_N=500.0,
         passa=bool(F_par <= 500.0 / 3), nota="inserto M3 a quente em PETG: > 500 N de arrancamento (ESTIMATIVA de catálogo)")
    # 5. ponta em balanço: rolamentos, eixo, engaste do eixo no copo, pescoço do copo
    y1, y2 = cc["y_rolamentos"]
    a_ = -y1; vao = y1 - y2
    R1, R2 = Tmax * (a_ + vao) / vao, Tmax * a_ / vao
    C0 = 276.0                                               # N: carga estática do MR128ZZ (62 lbf, Bearings Direct)
    caso("rolamento MR128ZZ de fora (empuxo máximo em balanço)", carga_N=R1, limite_N=C0, passa=bool(R1 <= C0 / 3),
         nota=f"o de dentro leva {R2:.1f} N; vão entre centros {vao:.1f} mm")
    De, de = P["eixo_D"], P["eixo_d"]
    Ze = math.pi * (De ** 4 - de ** 4) / (32 * De)
    caso("eixo de alumínio 8 x 6: flexão no rolamento de fora", Tmax * a_ / Ze, ALUMINIO, momento_Nmm=Tmax * a_)
    caso("nariz da asa: assento do rolamento de fora (pressão)", R1 / (P["rol_eixo_D"] * P["rol_eixo_B"]), PETG, forca_N=R1)
    yh0, yh1 = cc["yh"]
    L_eng = (yh1 - 0.8) - (yh0 - 0.0)                        # comprimento do eixo dentro do cubo
    M_eng = Tmax * (-(yh0 + yh1) / 2 - 0.0)
    caso("copo: engaste do eixo no cubo (pressão de borda, distribuição linear)", 6 * M_eng / (De * L_eng ** 2) + Tmax / (De * L_eng), PETG,
         momento_Nmm=M_eng, comprimento_engastado_mm=L_eng)
    zb0, zb1 = cc["zb"]
    rc = cc["r_cubo"]
    zw = P["copo_alma_z"]
    # pescoço do copo na saída do cubo: bloco de 2·rc de largura do fundo do cubo até o topo do prato + alma de 6,4 mm até zw
    b1, h1 = 2 * rc, zb1 - (-rc); b2, h2 = 6.4, (-rc) - zw
    A1, A2 = b1 * h1, b2 * h2
    zc1, zc2 = (zb1 - rc) / 2, (zw - rc) / 2
    zc_ = (A1 * zc1 + A2 * zc2) / (A1 + A2)
    Ic = b1 * h1 ** 3 / 12 + A1 * (zc1 - zc_) ** 2 + b2 * h2 ** 3 / 12 + A2 * (zc2 - zc_) ** 2
    Mc = Tmax * (-yh1)
    caso("copo do motor: flexão na saída do cubo (empuxo máximo)", Mc * max(zb1 - zc_, zc_ - zw) / Ic, PETG, momento_Nmm=Mc)
    # 6. queda de 50 cm em pé: energia m·g·h parada em ~5 mm, dividida entre os 2 patins
    Eq = M * 1e-3 * G * 0.5
    Fq = Eq / 0.005 / 2
    Lp = (ci["x_ant"] + 30.0) - (ci["x_g0"] + 10.0) - P["patim_h"]
    caso("patim: queda de 50 cm em pé", Fq / (P["patim_w"] * Lp), PETG, forca_N=Fq, area_mm2=P["patim_w"] * Lp)
    # 7. trava da gaveta (lingueta de 12 mm com dente de 0,8 mm, como na v3.2) e parafusos da cauda
    trava_N = 0.8 * 12.0 * (0.6 * PETG) / 3.0
    Lt, tt, dt_, bt = P["trava_L"], 1.6, 0.8, 12.0
    eps = 3 * tt * dt_ / (2 * Lt ** 2)
    caso(f"lingueta da trava ({Lt:.0f} mm): flexão ao levantar o dente", eps * E_PETG, PETG, deformacao_pct=100 * eps,
         forca_no_dedo_N=bt * tt ** 3 * E_PETG * dt_ / (4 * Lt ** 3))
    F_xt = 30.0
    caso("cauda da gaveta: 2 x M2,5 ao puxar a gaveta (XT60 + atrito)", forca_N=F_xt + 15.0, por_parafuso_N=(F_xt + 15.0) / 2, limite_N=200.0,
         passa=bool((F_xt + 15.0) / 2 <= 200.0 / 3))
    # 8. antepara do chassi: o XT60 empurra/puxa a antepara acima da linha da capota (em balanço até a nervura da capota)
    h_b = ci["z_x"] - ci["zl"]
    b_ant, t_ant = g["W"] - 2 * P["corpo_parede"] - 3.7 - 16.0, 2.2      # largura útil (sem a janela do conector) e espessura
    M_ant = F_xt * h_b / 2.0                                  # apoiada em cima pela nervura da capota e embaixo pelas cavernas
    caso("antepara do chassi: flexão ao encaixar o XT60 (apoiada na capota e nas cavernas)", 6 * M_ant / (b_ant * t_ant ** 2), PETG,
         momento_Nmm=M_ant, nota="sem a capota (só em bancada) a antepara trabalha em balanço: o dobro")
    r = dict(casos=casos, trava_N=round(trava_N, 1), massa_g=round(M, 1), passa=bool(all(c.get("passa", True) for c in casos) and trava_N >= 15.0),
             nota="ordem de grandeza; tensões de contato e de flexão simples; materiais de catálogo (ESTIMATIVAS)")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "resistencia_v4.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    for c in casos:
        if "tensao_MPa" in c:
            print(("ok  " if c["passa"] else "FALHA"), c["peca"], "->", c["tensao_MPa"], "MPa (limite/3 =", round(c["limite_MPa"] / 3, 1), ")")
        else:
            v = c.get("por_parafuso_N", c.get("carga_N"))
            print(("ok  " if c["passa"] else "FALHA"), c["peca"], "->", v, "N (limite/3 =", round(c["limite_N"] / 3, 1), ")")
    print("trava:", r["trava_N"], "N | passa:", r["passa"])
    return r


if __name__ == "__main__":
    r = rodar(sys.argv[1] if len(sys.argv) > 1 else "saida")
    sys.exit(0 if r["passa"] else 1)
