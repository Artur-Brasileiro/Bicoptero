"""
Verificador automático do CAD v3 (Tarefa 3 do plano). Uso: python checar_v3.py PASTA_DE_SAIDA
Sai com código 1 se alguma regra do projeto for quebrada; grava checagem_v3.json.

Regras (documento de projeto, seção 4 e "Regras globais" do plano):
  1. nenhuma peça fixa entra em outra (tolerância de 1 mm³);
  2. o berço, o motor e o braço do servo giram de -30° a +30° sem encostar em peça fixa (folga > 0,5 mm),
     exceto o braço do servo no eixo do próprio servo (é encaixado nele);
  3. de -25° a +25° (inclinação conjunta e diferencial), a parte de fora do disco da hélice (raio > 60 mm,
     onde a pá flexiona mais) fica a >= 10 mm de qualquer peça fixa e da outra hélice, e a parte de dentro
     (raio <= 60 mm) a >= 4 mm; até ±30° (batente) nada encosta;
  4. dobrado (braços para trás), nada se cruza e o conjunto cabe numa caixa (relatada);
  5. a bateria sai pela escotilha, para baixo, sem encostar no corpo;
  6. toda peça impressa cabe na mesa da Ender-3 V3 SE (220 x 220 x 250 mm).
"""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cadquery as cq
import bicoptero_v3 as b3

V = cq.Vector


def girar_rotor(s, R, ang):
    return s.rotate(R, R + V(0, 1, 0), ang)


def checar(g, impressas):
    res = dict(falhas=[])
    fixas = [(n, s) for (n, _, s) in g["fixas"]]
    # 1. interferências entre peças fixas
    sob = []
    for i in range(len(fixas)):
        for j in range(i + 1, len(fixas)):
            a, b = fixas[i], fixas[j]
            bba, bbb = a[1].BoundingBox(), b[1].BoundingBox()
            if (bba.xmax < bbb.xmin or bbb.xmax < bba.xmin or bba.ymax < bbb.ymin or bbb.ymax < bba.ymin
                    or bba.zmax < bbb.zmin or bbb.zmax < bba.zmin):
                continue
            v = b3.interseccao_mm3(a[1], b[1])
            if v > 1.0:
                sob.append([a[0], b[0], round(v, 1)])
    res["sobreposicoes_fixas"] = sob
    if sob:
        res["falhas"].append("peças fixas se cruzando")
    # 2 e 3. varredura da inclinação
    # peças que giram encostam de propósito no que as segura: braço do servo no eixo do servo, berço no anel de
    # fora do 6803 (rolamento grande), espaçador no anel de dentro do 683 (rolamento)
    encaixe = {"braço do servo": "servo", "berço": "rolamento grande", "espaçador": "rolamento"}
    def alvos(n, lado):
        for k, v in encaixe.items():
            if n.startswith(k):
                return [(m, s) for (m, s) in fixas if m != f"{v} {lado}."]
        return fixas
    comp = {lado: cq.Compound.makeCompound([s for (_, s) in fixas]) for lado in ("esq", "dir")}
    varr = []
    min_rotor, min_disco, min_discos, min_dentro = 1e9, 1e9, 1e9, 1e9
    partes = {}
    for lado, R, disco in (("esq", g["R_e"], g["disco_e"]), ("dir", g["R_d"], g["disco_d"])):
        miolo = cq.Solid.makeCylinder(60.0, 200.0, V(R.x, R.y, R.z - 100.0), V(0, 0, 1))
        partes[lado] = (disco.cut(miolo), disco.intersect(miolo))
    for ang in range(-30, 31, 5):
        lin = dict(ang=ang)
        for lado, R, gira, disco in (("esq", g["R_e"], g["gira_e"], g["disco_e"]), ("dir", g["R_d"], g["gira_d"], g["disco_d"])):
            for (n, _, s) in gira:
                if n.startswith("hélice"):
                    continue
                sr = girar_rotor(s, R, ang)
                alvo = alvos(n, lado)
                d = min(b3.distancia(sr, t) for (_, t) in alvo)
                lin[f"{n}"] = round(d, 2)
                min_rotor = min(min_rotor, d)
            fora, dentro = (girar_rotor(p, R, ang) for p in partes[lado])
            df, dd = b3.distancia(fora, comp[lado]), b3.distancia(dentro, comp[lado])
            lin[f"disco {lado} fora"] = round(df, 1)
            lin[f"disco {lado} dentro"] = round(dd, 1)
            if abs(ang) <= 25:
                min_disco = min(min_disco, df)
                min_dentro = min(min_dentro, dd)
            elif min(df, dd) <= 0.0:
                res["falhas"].append(f"hélice {lado} encosta em {ang}°")
        # outra hélice: inclinação conjunta (arfagem) e diferencial (guinada)
        d_conj = b3.distancia(girar_rotor(g["disco_e"], g["R_e"], ang), girar_rotor(g["disco_d"], g["R_d"], ang))
        d_dif = b3.distancia(girar_rotor(g["disco_e"], g["R_e"], ang), girar_rotor(g["disco_d"], g["R_d"], -ang))
        lin["discos_conjunta"] = round(d_conj, 1)
        lin["discos_diferencial"] = round(d_dif, 1)
        if abs(ang) <= 25:
            min_discos = min(min_discos, d_conj, d_dif)
        varr.append(lin)
    res["varredura"] = varr
    res["folga_min_rotor_mm"] = round(min_rotor, 2)
    res["folga_min_helice_pecas_mm"] = round(min_disco, 1)
    res["folga_min_helice_miolo_mm"] = round(min_dentro, 1)
    res["folga_min_entre_helices_mm"] = round(min_discos, 1)
    if min_rotor <= 0.5:
        res["falhas"].append("berço/motor encosta na cápsula")
    if min_disco < 10.0:
        res["falhas"].append("ponta da hélice a menos de 10 mm de uma peça")
    if min_dentro < 4.0:
        res["falhas"].append("miolo da hélice a menos de 4 mm de uma peça")
    if min_discos < 10.0:
        res["falhas"].append("hélices a menos de 10 mm uma da outra")
    # 4. dobrado
    yh = b3.P["dobra_y"]
    corpo_fixo = [(n, s) for (n, s) in fixas if not (n.endswith(" esq.") or n.endswith(" dir."))]
    dobr = {}
    for lado, sinal in (("esq", +1), ("dir", -1)):
        eixo0 = V(0, sinal * yh, 0); eixo1 = V(0, sinal * yh, 1)
        pecas = [(n, s) for (n, s) in fixas if n.endswith(f" {lado}.")] + \
                [(n, s) for (n, _, s) in g[f"gira_{lado[0]}"] if not n.startswith("hélice")]
        dobr[lado] = [(n, s.rotate(eixo0, eixo1, sinal * 90.0)) for (n, s) in pecas]
        cubo = g[f"cubo_{lado[0]}"]                       # hélice dobrada: só o cubo fica no lugar
        dobr[lado].append(("cubo da hélice " + lado, cubo.rotate(eixo0, eixo1, sinal * 90.0)))
    cruz = []
    for lado in ("esq", "dir"):
        for (n, s) in dobr[lado]:
            for (m, t) in corpo_fixo:
                v = b3.interseccao_mm3(s, t)
                if v > 1.0:
                    cruz.append([n, m, round(v, 1)])
    for (n, s) in dobr["esq"]:
        for (m, t) in dobr["dir"]:
            v = b3.interseccao_mm3(s, t)
            if v > 1.0:
                cruz.append([n, m, round(v, 1)])
    res["dobrado_cruzamentos"] = cruz
    if cruz:
        res["falhas"].append("dobrado, peças se cruzam")
    tudo = [s for (_, s) in corpo_fixo] + [s for l in dobr.values() for (_, s) in l]
    bb = cq.Compound.makeCompound(tudo).BoundingBox()
    res["dobrado_caixa_mm"] = [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)]
    res["dobrado_folga_min_corpo_mm"] = round(min(b3.distancia(s, cq.Compound.makeCompound([t for (_, t) in corpo_fixo]))
                                                  for l in dobr.values() for (_, s) in l), 1)
    # 5. a bateria sai para baixo
    bat = [s for (n, _, s) in g["fixas"] if n == "bateria"][0]
    caminho = bat.translate(V(0, 0, -30)).fuse(bat.translate(V(0, 0, -60))).fuse(bat.translate(V(0, 0, -15))).fuse(bat.translate(V(0, 0, -45)))
    corpo = [s for (n, _, s) in g["fixas"] if n == "corpo"][0]
    v = b3.interseccao_mm3(caminho, corpo)
    res["bateria_sai_cruzando_mm3"] = round(v, 1)
    if v > 1.0:
        res["falhas"].append("a bateria não sai pela escotilha")
    # 6. mesa da impressora
    res["impressas"] = impressas
    for i in impressas:
        if not i["cabe_na_mesa"]:
            res["falhas"].append(f"{i['arquivo']} não cabe na mesa")
    return res


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "saida"
    r, g, linhas = b3.main(out, exportar_arquivos=True)
    res = checar(g, r["impressas"])
    with open(os.path.join(out, "checagem_v3.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != "varredura"}, ensure_ascii=False, indent=1))
    sys.exit(1 if res["falhas"] else 0)
