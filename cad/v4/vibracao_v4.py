"""
Regra de vibração da v4, aplicada aos modos de elementos finitos da aeronave livre (modos_aeronave_v4.json).
Uso: python vibracao_v4.py PASTA_FE PASTA_CAD AERO.json SAIDA.json [--pas 2|3] [--rpm RPM_DE_PAIRADO]
     (sai com código 1 se a regra reprovar)

A regra (explicada, com as contas, em docs/handoff/diario-v4.md, seção "Regra de vibração"):
 V1  separação do controle: nenhum modo da estrutura abaixo de 60 Hz (3x o filtro de 20 Hz do giroscópio). Os modos da
     controladora sobre os coxins são de propósito e têm faixa própria (V6).
 V2  faixa de 1x: nenhum modo da estrutura em que o rotor participa (>= 15 % da energia de movimento no rotor, hélice e
     copo) dentro de ±15 % da rotação de pairado. ±15 % de rotação = +32 %/-28 % de empuxo: cobre manobra, carga e ar.
 V3  faixa de N x (N = número de pás): meta de projeto igual à V2; como acima de ~200 Hz há modos demais para tirar
     todos, quem reprova é a resposta forçada (V4), e a lista dos modos que ficam na faixa vai para o relatório.
 V4  resposta forçada: desbalanceamento residual ISO G6,3 (hélice balanceada) nos dois rotores, em fase e em oposição,
     amortecimento modal de 2 % (5 % no acoplamento... não: 10 % só nos modos dos coxins de silicone):
     aceleração na controladora <= 3 m/s² em toda a faixa de 1x do pairado e <= 15 m/s² em qualquer rotação entre a
     marcha lenta (3000 rpm) e a máxima; com G40 (hélice sem balancear), <= 30 m/s² na faixa do pairado.
     (ArduPilot: vibração abaixo de 30 m/s² é normalmente aceitável, acima de 60 quase sempre dá problema; 15 é o normal.)
 V5  modo de inclinação sobre a rigidez do servo: f = sqrt(k/Im)/2pi. Depende do servo real: aqui só se informa onde ele
     cai para k = 3, 20 e 200 N·m/rad. Medir k no servo antes do primeiro voo.
 V6  controladora nos coxins: todos os modos dela entre 25 Hz e 0,75 x a rotação de pairado.
 V7  pás: f(Ω) = sqrt(f0² + 1,15·Ω²) nunca cruza 1x; cruza N x abaixo da marcha lenta de voo (informativo; f0 estimado).
"""
import json, math, os, sys
import numpy as np

BANDA, F_MIN, ZETA, ZETA_COXIM = 0.15, 60.0, 0.02, 0.10
G_BAL, G_RUIM = 6.3e-3, 40e-3
LIM_PAIRADO, LIM_TUDO, LIM_RUIM = 3.0, 15.0, 30.0
LIM_ROTOR_MM = 0.05                                         # amplitude do rotor com a passagem das pás (ver o diário)
SERVOS_DA_REGRA = ("servo mole", "servo médio")             # V2 e V3 valem para estes; "servo duro" é só informação (V5)
RPM_LENTA = 3000.0


def tipo_do_modo(m):
    ke, se = m["quem_se_mexe_pct"], m["onde_deforma_pct"]
    rotor = ke.get("rotor", 0) + ke.get("helice", 0) + ke.get("copo", 0)
    if se.get("coxins", 0) >= 50.0 or ke.get("eletronica", 0) >= 60.0:
        return "controladora nos coxins", rotor
    cadeia = se.get("estria", 0) + se.get("servo", 0) + se.get("acopl", 0)
    if (se.get("estria", 0) >= 30.0 or (cadeia >= 25.0 and m.get("rotor_principal", "").startswith("inclina"))) and rotor >= 40.0:
        return "inclinação sobre o servo", rotor
    if ke.get("chassi", 0) >= 50.0:
        return "chassi da eletrônica", rotor
    if ke.get("bateria", 0) + ke.get("gaveta", 0) >= 45.0:
        return "bateria e gaveta", rotor
    return ("estrutura com o rotor" if rotor >= 15.0 else "estrutura"), rotor


def resposta(ms, freqs, m_gira, z_h, G_):
    """aceleração (m/s², amplitude) na controladora e no cubo da hélice para cada rotação em freqs (Hz)"""
    a_fc = np.zeros((len(freqs), 3)); a_cubo = np.zeros((len(freqs), 3))
    for i, f in enumerate(freqs):
        om = 2 * np.pi * f
        F = m_gira * G_ * om                                  # m·e·Ω², com e·Ω = G
        afc = np.zeros(3, dtype=complex); acb = np.zeros(3, dtype=complex)
        for m in ms:
            wn = 2 * np.pi * m["f_Hz"]
            tx, ty, tz, rx, ry, rz = m["rotor"]
            ux, uy = tx + ry * z_h, ty - rx * z_h              # deslocamento modal do cubo da hélice, no plano do disco
            zeta = ZETA_COXIM if m["tipo"] == "controladora nos coxins" else ZETA
            q = (ux * F + uy * F * (-1j)) / (wn ** 2 - om ** 2 + 2j * zeta * wn * om)
            acb += np.array([ux, uy, tz]) * q
            if "controladora" in m:
                afc += np.array(m["controladora"][:3]) * q
        a_fc[i] = np.abs(afc) * om ** 2; a_cubo[i] = np.abs(acb) * om ** 2
    return a_fc, a_cubo


def resposta_vertical(ms, freqs, Fz):
    """aceleração (m/s²) na controladora e deslocamento (mm) do rotor para uma força vertical Fz (N) no rotor"""
    a_fc, d_rot = np.zeros(len(freqs)), np.zeros(len(freqs))
    for i, f in enumerate(freqs):
        om = 2 * np.pi * f
        afc = np.zeros(3, dtype=complex); dz = 0j
        for m in ms:
            wn = 2 * np.pi * m["f_Hz"]
            zeta = ZETA_COXIM if m["tipo"] == "controladora nos coxins" else ZETA
            q = m["rotor"][2] * Fz / (wn ** 2 - om ** 2 + 2j * zeta * wn * om)
            dz += m["rotor"][2] * q
            if "controladora" in m:
                afc += np.array(m["controladora"][:3]) * q
        a_fc[i] = float(np.linalg.norm(np.abs(afc))) * om ** 2; d_rot[i] = abs(dz) * 1e3
    return a_fc, d_rot


def analisar(modos, f_h, n_pas, m_gira, z_h, f_max, F_pas=0.0):
    ms = []
    for m in modos:
        if m["f_Hz"] < 2.0:
            continue
        m = dict(m); m["tipo"], m["rotor_pct"] = tipo_do_modo(m)
        ms.append(m)
    b1 = (f_h * (1 - BANDA), f_h * (1 + BANDA)); bn = (n_pas * f_h * (1 - BANDA), n_pas * f_h * (1 + BANDA))
    falhas, avisos, linhas = [], [], []
    for m in ms:
        f = m["f_Hz"]
        onde = "1x" if b1[0] <= f <= b1[1] else (f"{n_pas}x" if bn[0] <= f <= bn[1] else "")
        linhas.append(dict(f_Hz=f, tipo=m["tipo"], movimento_do_rotor=m["rotor_principal"], rotor_pct=round(m["rotor_pct"], 1), faixa=onde,
                           onde_deforma=m["onde_deforma_pct"]))
        if m["tipo"] == "controladora nos coxins":
            if not (25.0 <= f <= 0.75 * f_h):
                avisos.append(f"V6: modo da controladora nos coxins em {f} Hz (alvo: 25 a {0.75 * f_h:.0f} Hz)")
            continue
        if m["tipo"] == "inclinação sobre o servo":
            if onde == "1x":
                avisos.append(f"V5: com esta rigidez de servo, a inclinação sobre o servo cai em {f} Hz, dentro da faixa de 1x")
            continue
        if f < F_MIN:
            falhas.append(f"V1: modo de {m['tipo']} em {f} Hz < {F_MIN} Hz")
        if onde == "1x" and m["tipo"] == "estrutura com o rotor":
            falhas.append(f"V2: {f} Hz ({m['rotor_principal']}; rotor {m['rotor_pct']:.0f} %) dentro da faixa de 1x ({b1[0]:.0f}-{b1[1]:.0f} Hz)")
        elif onde == "1x":
            avisos.append(f"V2 (sem o rotor): {f} Hz ({m['tipo']}) dentro da faixa de 1x")
        elif onde:
            avisos.append(f"V3: {f} Hz ({m['tipo']}; {m['rotor_principal']}) dentro da faixa de {onde} ({bn[0]:.0f}-{bn[1]:.0f} Hz)")
    freqs = np.arange(RPM_LENTA / 60.0, f_max + 0.25, 0.5)
    a6, c6 = resposta(ms, freqs, m_gira, z_h, G_BAL)
    na = np.linalg.norm(a6, axis=1)
    em1 = (freqs >= b1[0]) & (freqs <= b1[1])
    pico_pairado, pico_tudo = float(na[em1].max()), float(na.max())
    f_pico = float(freqs[int(np.argmax(na))])
    pico_ruim = pico_pairado * G_RUIM / G_BAL
    if pico_pairado > LIM_PAIRADO:
        falhas.append(f"V4: {pico_pairado:.1f} m/s² na controladora na faixa do pairado com G6,3 (limite {LIM_PAIRADO})")
    if pico_tudo > LIM_TUDO:
        falhas.append(f"V4: {pico_tudo:.1f} m/s² na controladora a {f_pico * 60:.0f} rpm com G6,3 (limite {LIM_TUDO})")
    if pico_ruim > LIM_RUIM:
        falhas.append(f"V4: {pico_ruim:.1f} m/s² na controladora na faixa do pairado com G40 (limite {LIM_RUIM})")
    k = int(np.argmin(np.abs(freqs - f_h)))
    # passagem das pás sobre a asa (N x): força vertical no rotor, na faixa de N x do pairado (estimativa de teto: 2 x a
    # perda de sombra x o empuxo de pairado)
    fN = np.arange(bn[0], bn[1] + 0.25, 0.5)
    aN, dN = resposta_vertical(ms, fN, F_pas)
    pas = dict(forca_N=round(F_pas, 3), controladora_pico_m_s2=round(float(aN.max()), 2), rotor_pico_mm=round(float(dN.max()), 4),
               Hz_do_pico=round(float(fN[int(np.argmax(dN))]), 1))
    if pas["controladora_pico_m_s2"] > LIM_PAIRADO:
        falhas.append(f"V3: {pas['controladora_pico_m_s2']} m/s² na controladora com a passagem das pás ({n_pas}x) na faixa do pairado (limite {LIM_PAIRADO})")
    if pas["rotor_pico_mm"] > LIM_ROTOR_MM:
        falhas.append(f"V3: o rotor balança {pas['rotor_pico_mm']} mm com a passagem das pás ({n_pas}x) a {pas['Hz_do_pico']} Hz (limite {LIM_ROTOR_MM} mm)")
    return dict(passagem_das_pas=pas, faixas_Hz={"1x": [round(v, 1) for v in b1], f"{n_pas}x": [round(v, 1) for v in bn]}, modos=linhas, falhas=falhas, avisos=avisos,
                passa=not falhas,
                resposta_G63=dict(no_pairado_m_s2=round(float(na[k]), 2), pico_na_faixa_do_pairado_m_s2=round(pico_pairado, 2),
                                  pico_em_toda_a_faixa_m_s2=round(pico_tudo, 2), rpm_do_pico=round(f_pico * 60),
                                  cubo_no_pairado_m_s2=round(float(np.linalg.norm(c6[k])), 1),
                                  forca_no_pairado_N=round(m_gira * G_BAL * 2 * np.pi * f_h, 3)),
                curva=dict(rpm=[round(float(f * 60)) for f in freqs[::2]], controladora_m_s2=[round(float(v), 3) for v in na[::2]],
                           cubo_m_s2=[round(float(v), 2) for v in np.linalg.norm(c6, axis=1)[::2]]))


def rodar(pasta_fe, pasta_cad, arq_aero, saida, n_pas=2, rpm=None):
    d = json.load(open(os.path.join(pasta_fe, "modos_aeronave_v4.json"), encoding="utf-8"))
    m = json.load(open(os.path.join(pasta_cad, "massas_v4.json"), encoding="utf-8"))
    ap = json.load(open(arq_aero, encoding="utf-8"))
    rpm_h = rpm or ap["pairado_com_perda_alta"]["rpm_pairado"]
    f_h = rpm_h / 60.0
    Pm = m["parametros"]
    mh = (Pm["helice_m_3pas"] if n_pas == 3 else Pm["helice_m"]) * 1e-3
    m_gira = mh + 0.025                                        # hélice + sino e ímãs do motor (ESTIMATIVA: 25 g dos 46,7 g)
    z_h = (m["z_helice_mm"] - m["z_eixo_mm"]) * 1e-3
    f_max = ap["folga_dos_motores"]["baterias"]["cheia 16,8 V"]["empuxo_max_por_motor_N"]
    f_max = f_h * math.sqrt(f_max / ap["folga_dos_motores"]["pairado"]["empuxo_por_motor_N"])   # rotação máxima (empuxo ~ rotação²)
    Im = m["parte_que_gira"]["Im_eixo_kgm2_helice_3_pas" if n_pas == 3 else "Im_eixo_kgm2"]
    T_h = ap["folga_dos_motores"]["pairado"]["empuxo_por_motor_N"]
    F_pas = 2.0 * ap["sombra_alto"]["perda_pct"] / 100.0 * T_h
    res = dict(n_pas=n_pas, rpm_pairado=rpm_h, rotacao_pairado_Hz=round(f_h, 1), rotacao_maxima_Hz=round(f_max, 1), casos={},
               inclinacao_sobre_o_servo_Hz={f"{k} N·m/rad": round(math.sqrt(k / Im) / (2 * math.pi), 1) for k in (3.0, 20.0, 200.0)},
               pas_flexao=dict(nota="f0 (pá parada) estimado entre 100 e 180 Hz: medir batendo na pá",
                               cruza_N_x_em_rpm=[round(60 * f0 / math.sqrt(n_pas ** 2 - 1.15)) for f0 in (100.0, 180.0)]),
               tranco_2x=None)
    if n_pas == 2:                                             # momento giroscópico oscilante a 2x no eixo de inclinação: J·Ω·q
        J = mh * (Pm["helice_D"] * 1e-3) ** 2 / 12
        res["tranco_2x"] = [dict(taxa_rad_s=q, momento_kgf_cm=round(J * 2 * math.pi * f_h * q / 0.0980665, 2),
                                 balanco_do_rotor_graus=round(math.degrees(J * 2 * math.pi * f_h * q / Im / (2 * 2 * math.pi * f_h) ** 2), 3))
                            for q in (1.0, 3.0, 10.0)]
    ok = True
    for nome, modos in d["casos"].items():
        r = analisar(modos, f_h, n_pas, m_gira, z_h, f_max, F_pas)
        r["vale_para_a_regra"] = any(t in nome for t in SERVOS_DA_REGRA)
        res["casos"][nome] = r
        ok = ok and (r["passa"] or not r["vale_para_a_regra"])
        print((("ok    " if r["passa"] else "FALHA ") if r["vale_para_a_regra"] else ("(info) " if r["passa"] else "(info: reprovaria) ")) + nome, "| G6,3 na controladora: pairado", r["resposta_G63"]["no_pairado_m_s2"],
              "pico na faixa", r["resposta_G63"]["pico_na_faixa_do_pairado_m_s2"], "pico geral", r["resposta_G63"]["pico_em_toda_a_faixa_m_s2"],
              "a", r["resposta_G63"]["rpm_do_pico"], "rpm | passagem das pás:", r["passagem_das_pas"])
        for f in r["falhas"]:
            print("      ", f)
        for a in r["avisos"]:
            print("       aviso:", a)
    res["passa"] = ok
    json.dump(res, open(saida, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("faixas:", res["casos"][next(iter(res["casos"]))]["faixas_Hz"], "| inclinação sobre o servo:", res["inclinacao_sobre_o_servo_Hz"], "| passa:", ok)
    return res


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    opt = sys.argv[1:]
    n_pas = int(opt[opt.index("--pas") + 1]) if "--pas" in opt else 2
    rpm = float(opt[opt.index("--rpm") + 1]) if "--rpm" in opt else None
    a = [x for x in a if x not in (str(n_pas), str(rpm), opt[opt.index("--rpm") + 1] if "--rpm" in opt else None)] if ("--pas" in opt or "--rpm" in opt) else a
    r = rodar(a[0], a[1], a[2], a[3], n_pas, rpm)
    sys.exit(0 if r["passa"] else 1)
