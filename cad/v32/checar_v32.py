"""
Verificador automático do CAD v3.2 (Tarefa 1 do plano cad-v32). Uso:
  python checar_v32.py PASTA            -> confere a v3.2 (cad/v32/bicoptero_v32.py)
  python checar_v32.py --v31 PASTA      -> confere a v3.1 com as regras novas (ela deve reprovar)
Sai com código 1 se alguma regra for quebrada; grava PASTA/checagem_v32.json. Cada falha começa pelo nome da regra.

Regras (documento de projeto v3.2, seção 3, e "Regras globais" do plano):
  sombra_ponderada  perda de empuxo estimada pela sombra nas hélices (Cd alto) <= 5%
  inercia_servo     Im <= 3,8e-5 kg·m²
  braco_empuxo      braço do empuxo >= 45 mm
  massa             massa <= 783 g
  cg_fora           CG a no máximo 1 mm da linha dos rotores (x)
  dobradica         nenhuma dobradiça, e a bateria tem gaveta
  fixas_cruzando    nenhuma peça fixa entra em outra (> 1 mm³)
  capsula_curso     a parte que gira, de -30° a +30° a cada 2,5°, fica a > 0,3 mm das peças fixas (menos as que
                    ela abraça de propósito: g["encaixe"])
  helice_ponta / helice_miolo / helices
                    de -25° a +25°, a coroa de fora (r > 60 mm) a >= 10 mm de peça fixa, o miolo a >= 4 mm, e
                    >= 10 mm entre as hélices (inclinação conjunta e diferencial); até ±30° nada encosta
  gaveta_serve_todas, gaveta_sai, xt60_alinhado, furo_dos_fios   (só onde a geometria tem gaveta e eixo oco)
  mesa              toda peça impressa cabe em 220 x 220 x 250 mm
"""
import json, math, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(AQUI, "..", "v3"))
import cadquery as cq
import bicoptero_v3 as b3
import aero

V = cq.Vector
BATERIAS = [(43, 43, 76), (42, 42, 75), (45, 45, 75), (43, 43, 78), (42, 42, 72)]   # documento, seção 6
FIOS_MM2 = 3 * math.pi * 1.0 ** 2 + 3 * math.pi * 0.6 ** 2                           # 3 x 20 AWG + 3 x servo
ENCAIXE_V31 = {"braço do servo": ["servo"], "berço": ["rolamento grande"], "espaçador": ["rolamento"]}


def falha_furo(area_mm2):
    return area_mm2 < 1.3 * FIOS_MM2


def base(n):
    for s in (" esq.", " dir."):
        if n.endswith(s):
            return n[: -len(s)], s.strip(" .")
    return n, None


def girar(s, R, ang):
    return s.rotate(R, R + V(0, 1, 0), ang)


def composto(lista):
    return cq.Compound.makeCompound([s for (_, s) in lista])


def checar(g, massas, impressas, P):
    falhas, res = [], {}
    # --- números ---
    alto, baixo = aero.sombra(g, P, "alto"), aero.sombra(g, P, "baixo")
    res["sombra"] = dict(alto=alto, baixo=baixo)
    if alto["perda_pct"] > 5.0:
        falhas.append(f"sombra_ponderada: perda estimada {alto['perda_pct']}% > 5% (área {alto['area_pct']}%)")
    Im = massas["parte_que_gira"]["Im_eixo_kgm2"]
    if Im > 3.8e-5:
        falhas.append(f"inercia_servo: Im {Im:.3e} > 3,8e-5 kg·m²")
    if massas["braco_empuxo_mm"] < 45.0:
        falhas.append(f"braco_empuxo: {massas['braco_empuxo_mm']} mm < 45 mm")
    if massas["massa_total_g"] > 783.0:
        falhas.append(f"massa: {massas['massa_total_g']} g > 783 g")
    if abs(massas["cg_mm"][0]) > 1.0:
        falhas.append(f"cg_fora: CG em x = {massas['cg_mm'][0]} mm")
    fixas = [(n, s) for (n, _, s) in g["fixas"]]
    if any(n.startswith("dobradiça") for (n, _) in fixas) or "gaveta" not in g:
        falhas.append("dobradica: há dobradiça ou a bateria não tem gaveta")
    # --- peças fixas se cruzando ---
    sob = []
    for i in range(len(fixas)):
        for j in range(i + 1, len(fixas)):
            a, b = fixas[i], fixas[j]
            A, B = a[1].BoundingBox(), b[1].BoundingBox()
            if (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin
                    or A.zmax < B.zmin or B.zmax < A.zmin):
                continue
            v = b3.interseccao_mm3(a[1], b[1])
            if v > 1.0:
                sob.append([a[0], b[0], round(v, 1)])
    res["fixas_cruzando"] = sob
    if sob:
        falhas.append(f"fixas_cruzando: {sob[:4]}")
    # --- curso da parte que gira (lado esquerdo; o direito é o espelho) ---
    encaixe = g.get("encaixe", ENCAIXE_V31)
    alvo_de = {}
    for (n, _, s) in g["gira_e"]:
        if n.startswith("hélice"):
            continue
        b_, _ = base(n)
        livres = next((v for k, v in encaixe.items() if b_.startswith(k)), [])
        alvo = [(m, t) for (m, t) in fixas if base(m)[1] != "dir" and base(m)[0] not in livres]
        alvo_de[n] = composto(alvo)
    curso, min_curso = [], 1e9
    for k in range(-12, 13):
        ang = 2.5 * k
        lin = dict(ang=ang)
        for (n, _, s) in g["gira_e"]:
            if n in alvo_de:
                d = b3.distancia(girar(s, g["R_e"], ang), alvo_de[n])
                lin[n] = round(d, 2); min_curso = min(min_curso, d)
        curso.append(lin)
    res["capsula_curso"] = dict(folga_min_mm=round(min_curso, 2), varredura=curso)
    if min_curso <= 0.3:
        falhas.append(f"capsula_curso: a parte que gira chega a {min_curso:.2f} mm de uma peça fixa")
    # --- hélices ---
    tudo = composto(fixas)
    partes = {}
    for lado, R, disco in (("esq", g["R_e"], g["disco_e"]), ("dir", g["R_d"], g["disco_d"])):
        miolo = cq.Solid.makeCylinder(60.0, 200.0, V(R.x, R.y, R.z - 100.0), V(0, 0, 1))
        partes[lado] = (disco.cut(miolo), disco.intersect(miolo))
    mp, mm_, md, varr = 1e9, 1e9, 1e9, []
    for ang in range(-30, 31, 5):
        lin = dict(ang=ang)
        for lado, R in (("esq", g["R_e"]), ("dir", g["R_d"])):
            fora, dentro = (girar(p, R, ang) for p in partes[lado])
            df, dd = b3.distancia(fora, tudo), b3.distancia(dentro, tudo)
            lin[f"{lado} fora"], lin[f"{lado} miolo"] = round(df, 1), round(dd, 1)
            if abs(ang) <= 25:
                mp, mm_ = min(mp, df), min(mm_, dd)
            elif min(df, dd) <= 0.0:
                falhas.append(f"helice_ponta: hélice {lado} encosta em {ang}°")
        dc = b3.distancia(girar(g["disco_e"], g["R_e"], ang), girar(g["disco_d"], g["R_d"], ang))
        dd2 = b3.distancia(girar(g["disco_e"], g["R_e"], ang), girar(g["disco_d"], g["R_d"], -ang))
        lin["entre conjunta"], lin["entre diferencial"] = round(dc, 1), round(dd2, 1)
        if abs(ang) <= 25:
            md = min(md, dc, dd2)
        varr.append(lin)
    res["helices"] = dict(ponta_mm=round(mp, 1), miolo_mm=round(mm_, 1), entre_mm=round(md, 1), varredura=varr)
    if mp < 10.0:
        falhas.append(f"helice_ponta: {mp:.1f} mm < 10 mm")
    if mm_ < 4.0:
        falhas.append(f"helice_miolo: {mm_:.1f} mm < 4 mm")
    if md < 10.0:
        falhas.append(f"helices: {md:.1f} mm entre as hélices < 10 mm")
    # --- gaveta, conector e furo dos fios (só na v3.2) ---
    if "gaveta" in g:
        bolso = g["bolso_gaveta"]
        bb = bolso.BoundingBox()
        nao = []
        for (a, b, c) in BATERIAS:
            # bloco de 2 x 2 células 21700 (Ø21,5): quinas longitudinais com o raio da célula (10 mm, com folga)
            caixa = (cq.Workplane("XY").box(c + 1, a + 1, b + 1).translate((bb.center.x, bb.center.y, bb.center.z))
                     .edges("|X").fillet(10.0).val())
            fora = b3.props_vol(caixa.cut(bolso))[0]
            if fora > 1.0:
                nao.append([a, b, c, round(fora, 1)])
        res["gaveta_serve_todas"] = nao
        if nao:
            falhas.append(f"gaveta_serve_todas: não cabem {nao}")
        movel = composto([(n, s) for (n, _, s) in g["gaveta"]])
        da_gaveta = {n for (n, _, _) in g["gaveta"]}
        fixas_sem_xt = composto([(n, s) for (n, s) in fixas if not n.startswith("XT60 fixo") and n not in da_gaveta])
        pior = 0.0
        for dx in range(0, 101, 2):
            pior = max(pior, b3.interseccao_mm3(movel.translate(V(-dx, 0, 0)), fixas_sem_xt))
        res["gaveta_sai_cruzando_mm3"] = round(pior, 1)
        if pior > 1.0:
            falhas.append(f"gaveta_sai: a gaveta cruza {pior:.1f} mm³ de peça fixa ao sair")
        (pf, ef), (pg, eg) = g["xt60_fixo"][1], g["xt60_gaveta"][1]
        ef, eg = V(*ef).normalized(), V(*eg).normalized()
        ang = math.degrees(math.acos(max(-1.0, min(1.0, abs(ef.dot(eg))))))
        w = V(*pg) - V(*pf)
        dist = (w - ef * w.dot(ef)).Length
        guiado = g.get("guiado_antes_do_engate_mm", 0.0)
        res["xt60"] = dict(desalinho_mm=round(dist, 2), angulo_graus=round(ang, 2), guiado_mm=guiado)
        if dist > 0.5 or ang > 1.0 or guiado < 3.0:
            falhas.append(f"xt60_alinhado: {dist:.2f} mm, {ang:.2f}°, guiado {guiado} mm")
    if "eixo_ponta_furo_mm2" in g:
        res["furo_dos_fios_mm2"] = round(g["eixo_ponta_furo_mm2"], 1)
        if falha_furo(g["eixo_ponta_furo_mm2"]):
            falhas.append(f"furo_dos_fios: {g['eixo_ponta_furo_mm2']:.1f} mm² < {1.3 * FIOS_MM2:.1f} mm²")
    # --- mesa ---
    res["impressas"] = impressas
    for i in impressas:
        if not i["cabe_na_mesa"]:
            falhas.append(f"mesa: {i['arquivo']} não cabe")
    res["falhas"] = falhas
    return res


if __name__ == "__main__":
    args = sys.argv[1:]
    v31 = "--v31" in args
    out = [a for a in args if a != "--v31"][0]
    os.makedirs(out, exist_ok=True)
    if v31:
        mod = b3
        r, g, linhas = b3.main(out, exportar_arquivos=False)
    else:
        import bicoptero_v32 as mod
        r, g, linhas = mod.main(out, exportar_arquivos=True)
    res = checar(g, r, r.get("impressas", []), mod.P)
    res["versao"] = r.get("versao")
    with open(os.path.join(out, "checagem_v32.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in res.items() if k in ("falhas", "versao")}, ensure_ascii=False, indent=1))
    print("folgas:", {k: res[k] for k in ("helices",) if k in res} and
          {k: v for k, v in res["helices"].items() if k != "varredura"}, "| curso:", res["capsula_curso"]["folga_min_mm"])
    sys.exit(1 if res["falhas"] else 0)
