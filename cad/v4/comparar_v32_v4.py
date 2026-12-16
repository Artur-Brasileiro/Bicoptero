"""
Tabela v3.2 x v4, montada só com números que estão nos arquivos de resultado (nada digitado à mão).
Uso: python comparar_v32_v4.py > docs/handoff/tabela-v32-v4.md   (também grava cad/v4/saida/comparacao_v32_v4.json)
"""
import json, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", ".."))


def ler(*p):
    f = os.path.join(RAIZ, *p)
    return json.load(open(f, encoding="utf-8")) if os.path.exists(f) else None


def pt(v, n=1):
    if v is None:
        return "—"
    if isinstance(v, str):
        return v
    return f"{v:.{n}f}".replace(".", ",")


def pior_margem(res, chave_t="tensao_MPa"):
    """menor folga = limite / (3 x valor): >= 1 passa"""
    pior, nome = 1e9, ""
    for c in res["casos"]:
        if chave_t in c:
            f = c["limite_MPa"] / 3.0 / max(c[chave_t], 1e-9)
        elif "carga_N" in c:
            f = c["limite_N"] / 3.0 / max(c["carga_N"], 1e-9)
        elif "por_parafuso_N" in c:
            f = c["limite_N"] / 3.0 / max(c["por_parafuso_N"], 1e-9)
        else:
            continue
        if f < pior:
            pior, nome = f, c["peca"]
    return pior, nome


def modos_v32(mv):
    out = {}
    for nome, ms in mv["casos"].items():
        d = {}
        for m in ms:
            d.setdefault(m["rotor_principal"].split(" (")[0], m["f_Hz"])
        out[nome] = d
    return out


def main():
    m3, m4 = ler("cad", "v32", "saida", "massas_v32.json"), ler("cad", "v4", "saida", "massas_v4.json")
    c3, c4 = ler("cad", "v32", "saida", "checagem_v32.json"), ler("cad", "v4", "saida", "checagem_v4.json")
    a3, a4 = ler("cad", "analises", "aero_propulsao_v32.json"), ler("cad", "analises", "aero_propulsao_v4.json")
    r3, r4 = ler("cad", "v32", "saida", "resistencia_v32.json"), ler("cad", "v4", "saida", "resistencia_v4.json")
    v3b, v3c = ler("cad", "v32", "saida", "modos_v32.json"), ler("cad", "v32", "saida", "modos_corpo_v32.json")
    fa = ler("cad", "v4", "saida_fe", "modos_asa_v4.json")
    vib2, vib3 = ler("cad", "v4", "saida_fe", "vibracao_v4.json"), ler("cad", "v4", "saida_fe", "vibracao_v4_3pas.json")
    g4 = ler("cad", "v4", "conferir_v4.json")              # traz a v3.2 ao lado (chaves "v4" e "v3.2")
    g3 = g4
    rg4 = ler("cad", "v4", "conferir_rg_v4.json")            # idem (opções "v32" e "v4")
    rg3 = rg4
    L = []

    def linha(nome, a, b, nota=""):
        L.append((nome, a, b, nota))
    imp3 = sum(p["massa_g"] for p in m3["pecas"] if p["grupo"] == "impressa")
    imp4 = sum(p["massa_g"] for p in m4["pecas"] if p["grupo"] == "impressa")
    linha("Massa total (g)", pt(m3["massa_total_g"]), pt(m4["massa_total_g"]), "limite da regra: 783 g")
    linha("Peças impressas (g)", pt(imp3), pt(imp4))
    linha("Peças impressas diferentes (sem contar espelhadas)", str(len(c3.get("impressas", []))), str(len(c4.get("impressas", []))))
    linha("Centro de gravidade x; z (mm)", f"{pt(m3['cg_mm'][0])}; {pt(m3['cg_mm'][2])}", f"{pt(m4['cg_mm'][0])}; {pt(m4['cg_mm'][2])}", "x = 0 é a linha dos rotores")
    for k, n in (("Ixx_rolagem", "Inércia de rolagem Ixx (10⁻³ kg·m²)"), ("Iyy_arfagem", "Inércia de arfagem Iyy (10⁻³ kg·m²)"), ("Izz_guinada", "Inércia de guinada Izz (10⁻³ kg·m²)")):
        linha(n, pt(m3["I_cg_kgm2"][k] * 1e3, 2), pt(m4["I_cg_kgm2"][k] * 1e3, 2))
    Im3 = m3["parte_que_gira"]["Im_eixo_kgm2"]
    Im4, Im4_3 = m4["parte_que_gira"]["Im_eixo_kgm2"], m4["parte_que_gira"]["Im_eixo_kgm2_helice_3_pas"]
    linha("Inércia da parte que gira, Im (10⁻⁵ kg·m²), hélice de 11,6 g", pt(Im3 * 1e5, 2), pt(Im4_3 * 1e5, 2),
          "11,6 g é a massa da hélice de 3 pás; a v3.2 foi toda calculada com ela")
    linha("Im com a hélice de 2 pás, 7,79 g (10⁻⁵ kg·m²)", "não calculado", pt(Im4 * 1e5, 2))
    linha("Braço do empuxo (mm)", pt(m3["braco_empuxo_mm"]), pt(m4["braco_empuxo_mm"]))
    linha("Massa da parte que gira, por lado (g)", pt(m3["parte_que_gira"]["massa_g"]), pt(m4["parte_que_gira"]["massa_g"]))
    linha("Tempo de pairado sem perda de sombra (min)", pt(a3["pairado_sem_perda"]["pairado_min"]), pt(a4["pairado_sem_perda"]["pairado_min"]))
    linha("Tempo de pairado com a perda de sombra alta (min)", pt(a3["pairado_com_perda_alta"]["pairado_min"]), pt(a4["pairado_com_perda_alta"]["pairado_min"]))
    linha("Potência no pairado, sem perda (W)", pt(a3["pairado_sem_perda"]["potencia_W"]), pt(a4["pairado_sem_perda"]["potencia_W"]))
    linha("Rotação de pairado, com perda alta (rpm)", str(a3["pairado_com_perda_alta"]["rpm_pairado"]), str(a4["pairado_com_perda_alta"]["rpm_pairado"]))
    linha("Empuxo/peso no fim da bateria, com perda alta", pt(a3["empuxo_peso_fim"], 2), pt(a4["empuxo_peso_fim"], 2), "regra: >= 2,0")
    if a4.get("folga_dos_motores"):
        fm = a4["folga_dos_motores"]
        linha("Empuxo/peso com a bateria cheia (16,8 V)", "não calculado", pt(fm["baterias"]["cheia 16,8 V"]["empuxo_peso"], 2))
        linha("Acelerador no pairado: bateria cheia / fim (%)", "não calculado",
              f"{fm['baterias']['cheia 16,8 V']['acelerador_no_pairado_pct']} / {fm['baterias']['fim 12,8 V']['acelerador_no_pairado_pct']}")
        linha("Corrente por motor: pairado / máxima (A)", "não calculado",
              f"{pt(fm['pairado']['corrente_por_motor_A'])} / {pt(max(b['corrente_max_por_motor_A'] for b in fm['baterias'].values()))}",
              f"pico de 60 s do motor: {pt(fm['limites_da_ficha_do_motor']['corrente_de_pico_60s_A'])} A")
    linha("Sombra nas hélices: área (%)", pt(a3["sombra_alto"]["area_pct"], 2), pt(a4["sombra_alto"]["area_pct"], 2))
    linha("Sombra: perda de empuxo estimada, Cd baixo a alto (%)", f"{pt(a3['sombra_baixo']['perda_pct'], 2)} a {pt(a3['sombra_alto']['perda_pct'], 2)}",
          f"{pt(a4['sombra_baixo']['perda_pct'], 2)} a {pt(a4['sombra_alto']['perda_pct'], 2)}", "regra: <= 5 %")
    linha("Área vista de frente (cm²)", pt(a3["areas"]["frente_cm2"]), pt(a4["areas"]["frente_cm2"]))
    linha("Velocidade máxima teórica (m/s)", " a ".join(pt(v) for v in a3["vmax_m_s"]), " a ".join(pt(v) for v in a4["vmax_m_s"]))
    h3, h4 = c3["helices"], c4["helices"]
    linha("Folga da hélice: ponta / miolo / entre as duas (mm)", f"{pt(h3['ponta_mm'])} / {pt(h3['miolo_mm'])} / {pt(h3['entre_mm'])}",
          f"{pt(h4['ponta_mm'])} / {pt(h4['miolo_mm'])} / {pt(h4['entre_mm'])}", "regra: >= 10 / >= 4 / >= 10")
    linha("Folga mínima da parte que gira no curso de ±30° (mm)", pt(c3["capsula_curso"]["folga_min_mm"], 2), pt(c4["capsula_curso"]["folga_min_mm"], 2), "regra: > 0,3")
    linha("Verificador automático", "passa" if not c3["falhas"] else f"{len(c3['falhas'])} falha(s)", "passa" if not c4["falhas"] else f"{len(c4['falhas'])} falha(s)",
          "o da v4 tem 6 regras a mais (desmontagem e impressão)")
    if c4.get("impressao"):
        sup = sum(1 for v in c4["impressao"].values() if v["pendurado_mm2"] > 60)
        linha("Peças que pedem suporte na impressão", "não conferido", str(sup))
    # vibração
    mv = modos_v32(v3b)
    r_ = mv.get("soquete de PETG, PETG 2.1 GPa, carbono 90 GPa", {}); m_ = mv.get("soquete de PETG, PETG 1.5 GPa, carbono 40 GPa", {})
    # modos em que o rotor participa: v3.2 (braço preso no corpo, modelo antigo) e v4 (aeronave solta no ar)
    def v4_min(vib, mat, prefixos):
        vs = [m["f_Hz"] for nome, c in vib["casos"].items() if c.get("vale_para_a_regra") and mat in nome
              for m in c["modos"] if m["tipo"] == "estrutura com o rotor" and m["movimento_do_rotor"].startswith(prefixos)]
        return min(vs) if vs else None
    if vib2:
        for (rot, mats) in (("frente-trás", ("frente", "inclina")), ("sobe-desce", ("sobe", "tomba"))):
            linha(f"1º modo de {rot} com o rotor (Hz): material mole a rígido",
                  f"{pt(m_.get(rot))} a {pt(r_.get(rot))}",
                  f"{pt(v4_min(vib2, 'PETG 1.5', mats))} a {pt(v4_min(vib2, 'PETG 2.1', mats))}",
                  "v3.2: braço preso no corpo (modelo antigo); v4: aeronave solta, servo mole e médio. Faixa de 1×: "
                  + " a ".join(pt(v, 0) for v in vib2["casos"][next(iter(vib2["casos"]))]["faixas_Hz"]["1x"]) + " Hz")
    if False:
        def faixa_asa(mov):
            vs = []
            for nome, ms in fa["casos"].items():
                if "servo duro" in nome or "mole" in nome.split(";")[1]:
                    pass
                if "servo duro" not in nome and "PETG 1.5" not in nome:
                    continue
                for m in ms:
                    if m["f_Hz"] > 2 and m["rotor_principal"].startswith(mov):
                        vs.append(m["f_Hz"]); break
            return f"{pt(min(vs))} a {pt(max(vs))}" if vs else "—"
        linha("Braço preso no corpo, 1º modo de sobe-desce (Hz)", f"{pt(m_.get('sobe-desce'))} a {pt(r_.get('sobe-desce'))}", faixa_asa("sobe-desce"),
              "mole a rígido; v3.2 com soquete de PETG")
        linha("Braço preso no corpo, 1º modo de frente-trás (Hz)", f"{pt(m_.get('frente-trás'))} a {pt(r_.get('frente-trás'))}", faixa_asa("frente-trás"))
    prim3 = min(ms[0]["f_Hz"] for ms in v3c["casos"].values())
    linha("Modo mais baixo do corpo, sem contar a controladora nos coxins (Hz)", pt(prim3),
          pt(min(m["f_Hz"] for c in vib2["casos"].values() for m in c["modos"] if m["tipo"] not in ("controladora nos coxins", "inclinação sobre o servo") and m["f_Hz"] > 2)) if vib2 else "—",
          "v3.2: bateria sobre a espuma; v4: bateria presa na gaveta")
    for nome, vib in (("2 pás", vib2), ("3 pás", vib3)):
        if not vib:
            continue
        linha(f"Regra de vibração da v4, hélice de {nome}", "não se aplica (reprovava na regra antiga)", "passa" if vib["passa"] else "reprova",
              f"pairado a {vib['rpm_pairado']} rpm")
        vs = [c["resposta_G63"]["pico_na_faixa_do_pairado_m_s2"] for c in vib["casos"].values() if c.get("vale_para_a_regra")]
        linha(f"Vibração na controladora na faixa do pairado, hélice balanceada G6,3 (m/s²), {nome}", "não calculado",
              f"{pt(min(vs), 2)} a {pt(max(vs), 2)}", "servo mole e médio; limite da regra: 3; ArduPilot aceita até 30")
        dur = [c["resposta_G63"]["pico_na_faixa_do_pairado_m_s2"] for n_, c in vib["casos"].items() if "servo duro" in n_]
        if dur:
            linha(f"Idem, se o servo for duro (200 N·m/rad), {nome}", "não calculado", pt(max(dur), 2),
                  "o modo de inclinação sobre o servo cai no 1×: medir o servo (regra V5)")
    f3, n3 = pior_margem(r3); f4, n4 = pior_margem(r4)
    linha("Resistência: menor folga sobre o critério (limite/3)", f"{pt(f3, 2)}x ({n3})", f"{pt(f4, 2)}x ({n4})", ">= 1 passa")
    linha("Trava da gaveta segura (N)", pt(r3["trava_N"]), pt(r4["trava_N"]), "regra: >= 15")
    if g3 and g4:
        for at in ("20 ms", "40 ms"):
            linha(f"Gangorra (arfagem): erro do PID com servo de {at} (graus·s)", pt(g3["v3.2"]["melhor_IAE_grade_ampliada"][at]["J"], 2),
                  pt(g4["v4"]["melhor_IAE_grade_ampliada"][at]["J"], 2), "menor é melhor")
        linha("Contraesterço para 5° de comando (graus)", pt(g3["v3.2"]["recuo_graus"], 3), pt(g4["v4"]["recuo_graus"], 3))
    if rg3 and rg4:
        k3, k4 = rg3.get("v32"), rg4.get("v4")
        if k3 and k4:
            ok3 = all(v and v["estavel_com_margem"] for v in k3.values()); ok4 = all(v and v["estavel_com_margem"] for v in k4.values())
            linha("Rolagem + guinada estáveis com folga em todos os atrasos do servo", "sim" if ok3 else "não", "sim" if ok4 else "não")
            s3 = max(v["rolagem_30"]["servo_kgfcm"] for v in k3.values() if v); s4 = max(v["rolagem_30"]["servo_kgfcm"] for v in k4.values() if v)
            linha("Maior torque no servo, rolagem de 30° (kgf·cm)", pt(s3, 2), pt(s4, 2), "o servo trava em 3,7 a 7,4 V")
    print("| Item | v3.2 | v4 | Nota |\n|---|---|---|---|")
    for (n, a, b, nota) in L:
        print(f"| {n} | {a} | {b} | {nota} |")
    json.dump([dict(item=n, v32=a, v4=b, nota=nota) for (n, a, b, nota) in L],
              open(os.path.join(RAIZ, "cad", "v4", "saida", "comparacao_v32_v4.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
