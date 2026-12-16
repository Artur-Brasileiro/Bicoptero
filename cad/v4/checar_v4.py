"""
Verificador automático do CAD v4. Uso: python checar_v4.py PASTA  (sai com código 1 se alguma regra for quebrada)
Reaproveita todas as regras da v3.2 (cad/v32/checar_v32.py: sombra, Im, braço do empuxo, massa, CG, peças se cruzando,
curso da parte que gira, folgas das hélices, gaveta, XT60, furo dos fios, mesa) e acrescenta as da v4:
  inercia_servo_3pas  Im <= 3,8e-5 kg·m² também com a hélice de 3 pás (plano B da vibração)
  servo_sai           com a tampa do servo fora, servo + acoplamento + braço do servo saem pela frente (x) sem cruzar a asa
  tampa_sai           a tampa do servo sai pela frente sem cruzar nada
  chassi_sai          o chassi da eletrônica (com ESC e controladora) sai por cima com a capota fora
  capota_sai          a capota sai por cima
  integridade         cada peça impressa é um sólido válido numa peça só, e a asa é igual ao próprio espelho
  impressao           em cada peça, na posição de imprimir: área voltada para baixo a menos de 45° da mesa que
                      precisaria de suporte (não contam pontes e abas curtas nem furos pequenos deitados: ver
                      pendurado()). Reprova acima de 60 mm² por peça: tudo imprime sem suporte.
Grava PASTA/checagem_v4.json.
"""
import json, math, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
for p in (AQUI, os.path.join(AQUI, "..", "v32"), os.path.join(AQUI, "..", "v3")):
    sys.path.insert(0, p)
import numpy as np
import cadquery as cq
import bicoptero_v3 as b3
import checar_v32 as c32

V = cq.Vector
# peça: área máxima (mm²) de superfície "pendurada" aceita sem suporte
PENDURADO_OK = {"fuselagem": 60.0, "capota": 60.0, "chassi_da_eletronica": 60.0, "gaveta": 60.0, "cauda_da_gaveta": 60.0, "asa": 60.0,
                "tampa_do_servo_esq": 60.0, "tampa_do_servo_dir": 60.0, "copo_do_motor": 60.0, "acoplamento": 60.0}
PONTE_OK = 10.0     # mm: largura efetiva (2·área/perímetro) de um teto plano que a impressora vence como ponte ou aba curta
FURO_OK = 7.5       # mm: raio de furo deitado que imprime sem suporte
SIMETRICAS = ("asa",)   # peças que têm de ser iguais ao próprio espelho (as outras do plano de simetria só são medidas)


def pendurado(s, rot):
    """Na posição de imprimir: (área em mm² que precisaria de suporte, área na mesa, maior ponte aceita em mm).
    Conta as faces voltadas para baixo a menos de 45° da horizontal, fora a primeira camada. Não contam: tetos planos
    com largura efetiva 2A/P <= PONTE_OK (ponte curta ou aba: um quadrado de 20 mm ou uma faixa de 10 mm), furos
    deitados de raio <= FURO_OK e restos menores que 8 mm² por face."""
    if rot:
        s = s.rotate(V(0, 0, 0), V(*rot[0]), rot[1])
    bb = s.BoundingBox()
    tot, mesa, ponte = 0.0, 0.0, 0.0
    for f in s.Faces():
        vs, ts = f.tessellate(0.1, 0.3)
        if not ts:
            continue
        P_ = np.array([(v.x, v.y, v.z - bb.zmin) for v in vs]); T = np.array(ts)
        a, b, c = P_[T[:, 0]], P_[T[:, 1]], P_[T[:, 2]]
        n = np.cross(b - a, c - a); A = 0.5 * np.linalg.norm(n, axis=1)
        nz = n[:, 2] / np.maximum(2 * A, 1e-12)
        zmed = (a[:, 2] + b[:, 2] + c[:, 2]) / 3
        mesa += float(A[(nz < -0.99) & (zmed <= 0.3)].sum())
        m = (nz < -math.cos(math.radians(44.0))) & (zmed > 0.3)
        ap = float(A[m].sum())
        if ap < 8.0:
            continue
        tipo = f.geomType()
        if tipo == "PLANE":
            w = 2.0 * f.Area() / max(sum(e.Length() for e in f.Edges()), 1e-9)
            if w <= PONTE_OK:
                ponte = max(ponte, w); continue
        if tipo == "CYLINDER":
            try:
                if f._geomAdaptor().Cylinder().Radius() <= FURO_OK:
                    continue
            except Exception:
                pass
        tot += ap
    return tot, mesa, ponte


def checar_v4(g, r, m4):
    P = m4.P
    res = c32.checar(g, r, r.get("impressas", []), P)
    falhas = res["falhas"]
    Im3 = r["parte_que_gira"]["Im_eixo_kgm2_helice_3_pas"]
    if Im3 > 3.8e-5:
        falhas.append(f"inercia_servo_3pas: Im {Im3:.3e} > 3,8e-5 kg·m² com a hélice de 3 pás")
    fix = {n: s for (n, _, s) in g["fixas"]}
    gir = {n: s for (n, _, s) in g["gira_e"]}
    asa = fix["asa"]
    # --- desmontagem pela frente: tampa, depois servo + acoplamento + braço do servo ---
    tampa = fix["tampa do servo esq."]
    resto = cq.Compound.makeCompound([s for (n, s) in fix.items() if n not in ("tampa do servo esq.",)] + list(gir.values()))
    pior_t = max(b3.interseccao_mm3(tampa.translate(V(dx, 0, 0)), resto) for dx in (1, 3, 6, 10, 20))
    res["tampa_sai_cruzando_mm3"] = round(pior_t, 2)
    if pior_t > 1.0:
        falhas.append(f"tampa_sai: a tampa do servo cruza {pior_t:.1f} mm³ ao sair pela frente")
    movel = cq.Compound.makeCompound([fix["servo esq."], gir["acoplamento esq."], gir["braço do servo esq."]])
    pior_s = max(b3.interseccao_mm3(movel.translate(V(dx, 0, 0)), asa) for dx in (1, 3, 6, 9, 14, 20))
    res["servo_sai_cruzando_mm3"] = round(pior_s, 2)
    if pior_s > 1.0:
        falhas.append(f"servo_sai: servo + acoplamento cruzam {pior_s:.1f} mm³ da asa ao sair pela frente")
    # --- eletrônica: capota e chassi saem por cima ---
    capota = fix["capota"]
    sem_capota = cq.Compound.makeCompound([s for (n, s) in fix.items() if n != "capota"])
    pior_c = max(b3.interseccao_mm3(capota.translate(V(0, 0, dz)), sem_capota) for dz in (2, 6, 12, 25, 40))
    res["capota_sai_cruzando_mm3"] = round(pior_c, 2)
    if pior_c > 1.0:
        falhas.append(f"capota_sai: a capota cruza {pior_c:.1f} mm³ ao sair por cima")
    modulo = cq.Compound.makeCompound([fix[n] for n in ("chassi da eletrônica", "controladora", "ESC", "receptor", "capacitor", "XT60 fixo")])
    casco = cq.Compound.makeCompound([fix[n] for n in ("corpo", "asa")])
    pior_m = max(b3.interseccao_mm3(modulo.translate(V(0, 0, dz)), casco) for dz in (2, 6, 12, 25, 40, 60))
    res["chassi_sai_cruzando_mm3"] = round(pior_m, 2)
    if pior_m > 1.0:
        falhas.append(f"chassi_sai: o chassi da eletrônica cruza {pior_m:.1f} mm³ ao sair por cima")
    # --- impressão ---
    todas = g["fixas"] + g["gira_e"]
    imp = {}
    for arq, (pn, q, rot, como) in m4.STL.items():
        s = [s for (n, gr, s) in todas if n == pn][0]
        ap, am, pt = pendurado(s, rot)
        imp[arq] = dict(pendurado_mm2=round(ap, 0), na_mesa_mm2=round(am, 0), maior_ponte_mm=round(pt, 1), limite_mm2=PENDURADO_OK.get(arq), como=como)
        if ap > PENDURADO_OK.get(arq, 0.0):
            falhas.append(f"impressao: {arq} tem {ap:.0f} mm² pendurados (declarado: até {PENDURADO_OK.get(arq, 0):.0f})")
    res["impressao"] = imp
    # --- integridade: cada peça impressa é um sólido válido, numa peça só; as simétricas por projeto são iguais ao espelho ---
    # (regra nova de 16/12: a asa da v4 entregue de manhã saiu sem 1433 mm³ de casca do lado direito, entre as duas
    # cavernas da raiz, por um defeito da limpeza do OpenCascade, e nenhuma regra antiga olhava para isso)
    integ = {}
    for (n, gr, pc) in todas:
        if gr != "impressa":
            continue
        item = dict(valida=bool(pc.isValid()), solidos=len(pc.Solids()))
        if not item["valida"] or item["solidos"] != 1:
            falhas.append(f"integridade: {n} inválida ou em {item['solidos']} pedaços")
        if not n.startswith(("tampa do servo", "copo do motor", "acoplamento")):      # peças do plano de simetria
            esp = pc.mirror("XZ")
            item["assimetria_mm3"] = round(float(pc.cut(esp).Volume() + esp.cut(pc).Volume()), 1)
            if n in SIMETRICAS and item["assimetria_mm3"] > 2.0:
                falhas.append(f"integridade: {n} não é simétrica (esquerda e direita diferem em {item['assimetria_mm3']:.0f} mm³)")
        integ[n] = item
    res["integridade"] = integ
    res["falhas"] = falhas
    return res


if __name__ == "__main__":
    out = sys.argv[1]
    import bicoptero_v4 as m4
    r, g, linhas = m4.main(out, exportar_arquivos=True)
    res = checar_v4(g, r, m4)
    res["versao"] = r.get("versao")
    with open(os.path.join(out, "checagem_v4.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in res.items() if k in ("falhas", "versao", "tampa_sai_cruzando_mm3", "servo_sai_cruzando_mm3",
                                                            "capota_sai_cruzando_mm3", "chassi_sai_cruzando_mm3", "impressao", "integridade", "fixas_cruzando")}, ensure_ascii=False, indent=1))
    print("massa", r["massa_total_g"], "| Im", f"{r['parte_que_gira']['Im_eixo_kgm2']:.3e}", "| braço", r["braco_empuxo_mm"],
          "| sombra", res["sombra"]["alto"]["perda_pct"], "% (área", res["sombra"]["alto"]["area_pct"], "%)")
    print("folgas:", {k: v for k, v in res["helices"].items() if k != "varredura"}, "| curso:", res["capsula_curso"]["folga_min_mm"],
          "| gaveta:", res.get("gaveta_serve_todas"), res.get("gaveta_sai_cruzando_mm3"), "| xt60:", res.get("xt60"))
    sys.exit(1 if res["falhas"] else 0)
