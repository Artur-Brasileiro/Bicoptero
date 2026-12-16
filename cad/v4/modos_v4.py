"""
Modos de vibração da v4 por elementos finitos 3D (fe_v4.py). Uso:
  python modos_v4.py asa PASTA       -> meia asa (y >= 0) com o rotor, presa no teto do corpo (projeto da asa)
  python modos_v4.py aeronave PASTA  -> meia aeronave livre no ar (asa + corpo + gaveta + bateria + chassi), o caso real
Cada modelo roda com simetria (os dois rotores em fase: u_y = 0 no plano do meio) e antissimetria (em oposição:
u_x = u_z = 0), e com as hipóteses de material: PETG 1,5 e 2,1 GPa; fita de carbono 40 e 135 GPa (a ficha da Easy
Composites dá 28–40 GPa para a fita pultrudada dela; um pultrudado de T700 com 60% de fibra, como o da Rock West, dá
~135 GPa: a fita comprada tem de ser medida, ver o diário); servo "mole", "médio" e "duro"
(rigidez de giro do conjunto engrenagens + malha de posição: 3, 20 e 200 N·m/rad, ESTIMATIVAS: medir no servo real).

Hélice: disco rígido com a massa e a inércia média da hélice (m·D²/24 em torno de um diâmetro). As pás flexíveis e o
efeito giroscópico entram depois, no diagrama de Campbell (campbell_v4.py), a partir destes modos.
Saída: PASTA/modos_<modelo>_v4.json
"""
import json, math, os, sys, time
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import fe_v4

NU = {"asa": 0.38, "tampa": 0.38, "copo": 0.38, "acopl": 0.38, "corpo": 0.38, "capota": 0.38, "gaveta": 0.38, "chassi": 0.38,
      "fita_t": 0.30, "fita_f": 0.30, "fita_r": 0.30, "rol_i": 0.30, "rol_o": 0.30, "eixo": 0.33, "rotor": 0.33, "helice": 0.33, "servo": 0.35,
      "estria": 0.35, "bateria": 0.30, "espuma": 0.30, "eletronica": 0.30, "coxins": 0.45}


# coxins da controladora: módulo escolhido para o salto (sobe-desce) da placa ficar em ~60 Hz neste modelo (alvo de
# projeto: todos os modos da placa sobre os coxins entre 25 e 90 Hz, abaixo de 1x a rotação; conferir no log)
E_COXIM = 0.2e6


def solidos(g, P, linhas, modelo, m4):
    B, CY, CZ, U, C = m4.B, m4.CY, m4.CZ, m4.U, m4.C
    V = m4.V
    fix = {n: s for (n, _, s) in g["fixas"]}
    gir = {n: s for (n, _, s) in g["gira_e"]}
    m = {l["nome"]: l["massa_g"] * 1e-3 for l in linhas}
    R = g["R_e"]; cc = g["cotas"]; ca = g["cotas_asa"]
    meio = B(-400, 400, 0.0, 400, -400, 400)                  # metade esquerda (y >= 0)
    y_f = R.y + cc["y_f"]; yac1 = R.y + cc["yac1"]
    sv = cc["servo"]
    # servo: bloco (sem orelhas) encostado nas réguas (colado); a estria é um cilindro livre de 3,3 mm entre o servo e
    # o fundo do bolso do acoplamento: a rigidez de giro do servo (engrenagens + malha de posição) entra pelo E dela
    sW = P["servo_W"] / 2 + 0.02
    servo = B(-sW, sW, y_f - P["servo_H"], y_f, R.z + sv["z0"], R.z + sv["z1"])
    estria = CY(2.5, y_f - 1.5, y_f + 3.3, 0.0, R.z)
    acopl = C(CY(cc["r_ac"], y_f + 0.6, yac1, 0.0, R.z), CY(2.9, y_f, y_f + 3.3, 0.0, R.z),
              CY(cc["ea"], R.y + cc["ya0"] - 0.01, yac1 + 0.1, 0.0, R.z))
    rotor = U(gir["motor esq."], g["cubo_e"])
    # hélice: disco rígido com o raio que dá a inércia média certa (a² = D²/6) e 2 mm de espessura
    zc = R.z + cc["z_helice"]; a = P["helice_D"] / math.sqrt(6.0)
    helice = C(CZ(a, zc - 1.0, zc + 1.0, R.x, R.y), g["cubo_e"])
    fw = P["fita"][0] / 2 + 0.1
    # rolamentos: anel de dentro (colado ao eixo) e anel de fora (colado ao assento), ligados depois por molas radiais e
    # axiais (fe_v4.molas_rolamento): o giro em torno do eixo fica LIVRE, como num rolamento de verdade
    yb1a, yb1b, yb2a, yb2b = (R.y + v for v in cc["yb"])
    rol_i = U(*[C(CY(4.9, y0, y1, 0.0, R.z), CY(cc["ea"], y0 - 0.1, y1 + 0.1, 0.0, R.z)) for (y0, y1) in ((yb1b, yb1a), (yb2b, yb2a))])
    rol_o = U(*[C(CY(cc["rbo"], y0, y1, 0.0, R.z), CY(5.5, y0 - 0.1, y1 + 0.1, 0.0, R.z)) for (y0, y1) in ((yb1b, yb1a), (yb2b, yb2a))])
    corpos = {
        "rol_i": rol_i, "rol_o": rol_o, "eixo": gir["eixo esq."], "servo": servo, "estria": estria,
        "acopl": acopl, "copo": gir["copo do motor esq."], "rotor": rotor, "helice": helice,
    }
    asa_m = fix["asa"].intersect(meio)
    # as fitas enchem os rasgos (coladas): o sólido da fita é o próprio rasgo
    for k_, sol in g["fitas_fe"].items():
        corpos[k_] = sol.intersect(meio)
    corpos["tampa"] = fix["tampa do servo esq."]
    corpos["asa"] = asa_m
    massas = {"rol_i": 0.4 * m["rolamentos do eixo esq."], "rol_o": 0.6 * m["rolamentos do eixo esq."], "eixo": m["eixo esq."], "servo": m["servo esq."] - 0.0005,
              "estria": 0.0005, "acopl": m["acoplamento esq."] + m["braço do servo esq."], "copo": m["copo do motor esq."],
              "rotor": m["motor esq."] + 0.25 * m["hélice esq."], "helice": 0.75 * m["hélice esq."],
              "fita_t": m["fita de cima"] / 2, "fita_f": m["fita da frente"] / 2, "fita_r": m["fita de trás"] / 2, "tampa": m["tampa do servo esq."],
              "asa": m["asa"] / 2 + m["fios do motor esq."]}
    tam = {"helice": 9.0, "rotor": 6.0}
    if modelo == "aeronave":
        ci = g["corpo_info"]
        corpo = fix["corpo"].intersect(meio)
        capota = fix["capota"].intersect(meio)
        gav = U(fix["gaveta"], fix["cauda da gaveta"]).intersect(meio)
        bat = fix["bateria"].intersect(meio)
        bolso = g["bolso_gaveta"].intersect(meio)
        espuma = bolso.cut(fix["bateria"])
        # eletrônica: controladora + ESC + capacitor + receptor + GPS como um bloco sobre a bandeja do chassi, apoiado em
        # 4 coxins (aqui só 2: meia aeronave). Chassi colado ao corpo onde encosta (cavernas e piso).
        chassi = fix["chassi da eletrônica"].intersect(meio)
        fc = fix["controladora"].intersect(meio)
        xe, zt0 = ci["xe"], ci["zt0"]
        cox = U(*[CZ(2.5, zt0 + 2.0, zt0 + 6.0, xe + dx, 12.5) for dx in (-12.5, 12.5)])
        corpos.update({"bateria": bat, "espuma": espuma, "eletronica": fc, "coxins": cox, "chassi": chassi, "gaveta": gav,
                       "capota": capota, "corpo": corpo})
        outros = (m["ESC"] + m["capacitor"] + m["receptor"] + m["GPS (reserva)"] + m["XT60 fixo"]
                  + m["XT60 e fios de potência"] + m["cabos de sinal"]) / 2
        massas.update({"bateria": m["bateria"] / 2, "espuma": 0.0005, "eletronica": m["controladora"] / 2, "coxins": 0.0002,
                       "chassi": m["chassi da eletrônica"] / 2 + outros, "gaveta": (m["gaveta"] + m["cauda da gaveta"]) / 2, "capota": m["capota"] / 2,
                       "corpo": m["corpo"] / 2 + m["parafusos, insertos e pinos"] / 2})
        tam.update({"bateria": 9.0, "espuma": 5.0, "eletronica": 6.0})
    return corpos, massas, tam


def casos_material(modelo):
    cs = []
    # material: rígido = PETG 2,1 GPa + fita 135 GPa; mole = PETG 1,5 GPa (peça quente ou camadas fracas) + fita 100 GPa,
    # que é o MÍNIMO aceito para a fita (medir antes de colar: ver o diário). V4_FITA_RUIM=1 troca o "mole" por fita de 40 GPa.
    ec_mole = 40e9 if os.environ.get("V4_FITA_RUIM") else 100e9
    for (Ep, Ec, tagm) in ((2.1e9, 135e9, "rígido"), (1.5e9, ec_mole, "mole")):
        for (ks, tags) in ((20.0, "servo médio"), (3.0, "servo mole")) if tagm == "mole" else ((200.0, "servo duro"), (20.0, "servo médio"), (3.0, "servo mole")):
            cs.append((f"PETG {Ep / 1e9:.1f} GPa, fita {Ec / 1e9:.0f} GPa, {tags}", Ep, Ec, ks))
    return cs


def rodar(modelo, out, h=4.2, hmin=1.0, n_modos=14):
    import bicoptero_v4 as m4
    t0 = time.time()
    if os.environ.get("V4_ZB"):                               # experiência: fundo da asa em outra altura (mm, relativo ao eixo)
        m4.P["asa_zb"] = float(os.environ["V4_ZB"])
    g, linhas, M, cg, I = m4.ajustar(detalhe=False)
    P = m4.P
    corpos, massas, tam = solidos(g, P, linhas, modelo, m4)
    msh, nomes = fe_v4.malhar(corpos, h, hmin, os.path.join(out, f"fe_{modelo}"), tam, nome=modelo)
    mesh, sub, ncomp = fe_v4.carregar(msh, nomes)
    print(f"malha: {mesh.t.shape[1]} elementos, peças soltas: {ncomp - 1}, {time.time() - t0:.0f} s", flush=True)
    mod = fe_v4.Modelo(mesh, sub, NU)
    print(f"montagem: {mod.N} graus de liberdade, {time.time() - t0:.0f} s", flush=True)
    R = g["R_e"]; Rc = [R.x, R.y, R.z]
    X = mod.X
    cc = g["cotas"]
    yb = [R.y + v for v in cc["yb"]]
    # rigidez de cada MR128ZZ com pré-carga leve: radial 8 N/µm, axial 2 N/µm (ESTIMATIVAS de ordem de grandeza)
    npar = mod.molas_rolamento("rol_i", "rol_o", Rc, 4.9, 5.5, [(yb[1], yb[0]), (yb[3], yb[2])], 8e6, 2e6)
    print("molas dos rolamentos (pares por rolamento):", npar, flush=True)
    res = dict(modelo=modelo, massa_total_g=round(M, 1), elementos=int(mesh.t.shape[1]), graus_de_liberdade=int(mod.N),
               pecas_soltas=int(ncomp - 1), massa_do_modelo_g=round(2e3 * sum(massas.values()), 1), casos={})
    no_plano = np.abs(X[1]) < 1e-6
    for sim in ("simétrico", "antissimétrico"):
        presos = np.zeros(mod.N, dtype=bool)
        if sim == "simétrico":
            presos |= no_plano & (mod.comp == 1)
        else:
            presos |= no_plano & (mod.comp != 1)
        if modelo == "asa":                                   # presa onde assenta no teto do corpo (z < 0,4 mm)
            presos |= (X[2] < 0.4) & np.isin(np.arange(mod.N), mod.dofs_de("asa"))
        for (nome, Ep, Ec, ks) in casos_material(modelo):
            if os.environ.get("V4_CASOS") and not any(t in f"{sim}; {nome}" for t in os.environ["V4_CASOS"].split("|")):
                continue
            # rigidez de giro do servo: cilindro Ø5 x 3,3 mm entre o servo e o acoplamento; k = G·J/L -> E
            J, L = math.pi * 5.0 ** 4 / 32 * 1e-12, 3.3e-3
            E_estria = ks * L / J * 2 * (1 + NU["estria"])
            E = {"asa": Ep, "tampa": Ep, "copo": Ep, "acopl": Ep, "corpo": Ep, "capota": Ep, "gaveta": Ep, "chassi": Ep,
                 "fita_t": Ec, "fita_f": Ec, "fita_r": Ec, "rol_i": 200e9, "rol_o": 200e9, "eixo": 70e9, "rotor": 70e9, "helice": 200e9,
                 "servo": 3e9, "estria": E_estria, "bateria": 10e9, "espuma": 2e6, "eletronica": 20e9, "coxins": E_COXIM}
            f, U_, md = mod.resolver({n: E[n] for n in sub}, massas, presos, n_modos=n_modos)
            for i, x in enumerate(md):
                rb = mod.corpo_rigido(U_[:, i], "rotor", Rc)
                x["rotor"] = [float(v) for v in rb]
                x["rotor_principal"] = fe_v4.nome_do_movimento(rb)
                if "eletronica" in sub:
                    ci = g["corpo_info"]
                    x["controladora"] = [float(v) for v in mod.corpo_rigido(U_[:, i], "eletronica", [ci["xe"], 0.0, ci["zt0"] + 13.0])]
            res["casos"][f"{sim}; {nome}"] = md
            print(f"{sim}; {nome}  ({time.time() - t0:.0f} s)", flush=True)
            for x in md:
                if x["f_Hz"] < 2.0:
                    continue
                print("   ", x["f_Hz"], x["rotor_principal"], "| mexe", x["quem_se_mexe_pct"], "| deforma", x["onde_deforma_pct"], flush=True)
            if os.environ.get("V4_DIAG"):                      # onde, dentro da asa e do corpo, está a energia de deformação
                for i, x in enumerate(md):
                    if not (100.0 < x["f_Hz"] < 300.0) or x["onde_deforma_pct"].get("asa", 0) < 25:
                        continue
                    for pc, eixo, cortes in (("asa", 1, (0, 13.5, 24, 34, 46, 60, 74, 96, 200)), ("asa", 2, (-40, -10, 5, 14, 24, 40, 60)),
                                             ("asa", 0, (-40, -7.4, 7.4, 40)), ("corpo", 0, (-200, -60, -25, -9, 9, 25, 60, 200)),
                                             ("corpo", 2, (-80, -30, -12, 0, 20))):
                        if pc not in sub:
                            continue
                        val, cent = mod.energia_elementos(U_[:, i], pc)
                        tot = val.sum() or 1.0
                        z = [round(100 * float(val[(cent[:, eixo] >= a_) & (cent[:, eixo] < b_)].sum()) / tot) for a_, b_ in zip(cortes[:-1], cortes[1:])]
                        print(f"      {x['f_Hz']} Hz {pc} por {'xyz'[eixo]} {cortes}: {z}", flush=True)
    with open(os.path.join(out, f"modos_{modelo}_v4.json"), "w", encoding="utf-8") as fh:
        json.dump(res, fh, ensure_ascii=False, indent=1)
    return res


if __name__ == "__main__":
    rodar(sys.argv[1], sys.argv[2], h=float(sys.argv[3]) if len(sys.argv) > 3 else 4.2)
