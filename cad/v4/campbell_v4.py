"""
Regra de vibração da v4 e diagrama de Campbell, a partir dos modos de elementos finitos (modos_*_v4.json).
Uso: python campbell_v4.py MODOS.json RPM_PAIRADO [SAIDA.json] [--pas 2|3]

O que entra na conta (cada item explicado no diário, docs/handoff/diario-v4.md):
1. Excitação: 1x a rotação (desbalanceamento) e N_pás x a rotação (cada pá passa por cima da asa uma vez por volta).
   Com 2 pás existe ainda o "tranco giroscópico" a 2x: a inércia da hélice em torno do eixo de inclinação varia de
   0 a m·D²/12 duas vezes por volta, e o momento giroscópico chega ao servo oscilando com amplitude J·Ω·q.
2. Faixas proibidas para modos da estrutura com participação do rotor: ±15 % em torno de 1x e de N x a rotação do
   pairado (a rotação muda com manobra, carga e densidade do ar; ±15 % em rotação = +32 %/-28 % em empuxo).
3. Efeito giroscópico: os modos em que o rotor tomba se dividem em dois (precessão para a frente e para trás) quando
   a hélice gira. Calculado com a base modal reduzida: (-w² I + i w G + diag(w_n²)) q = 0, G_ij = Ip·Ω·(rx_i·ry_j - ry_i·rx_j),
   onde (rx, ry) é a rotação do rotor em cada modo. Para 2 pás usa-se a inércia média (exato para 3 pás).
4. Hélice dobrável: a pá gira livre no pino (avanço-recuo) com frequência nu·Ω, nu² = 1,5·e/L (pá uniforme, pino a "e"
   do eixo). No referencial fixo isso aparece em (1 - nu)·Ω: um modo do cubo NO PLANO do disco perto dessa linha no
   pairado pode entrar em "ressonância de solo" (Coleman) se o atrito do pino for baixo. Faixa a evitar para modos no
   plano: ±15 % em torno de (1 - nu)·Ω do pairado, com nu de 0,30 a 0,45 (ESTIMATIVA: medir "e" na hélice real).
5. Pás (flexão): f(Ω) = sqrt(f0² + K·Ω²), K ~ 1,15 (Southwell, viga em balanço girando); f0 estimado de 100 a 180 Hz
   (ESTIMATIVA: nylon com fibra, 2 a 3 mm na raiz). Nunca cruza 1x; cruza N x abaixo da marcha lenta.
6. Separação do controle: primeiro modo da estrutura >= 60 Hz (>= 3x o filtro de 20 Hz do giroscópio).
7. Resposta forçada: desbalanceamento ISO G6,3 (hélice balanceada) e G40 (sem balancear) aplicado no plano da hélice,
   amortecimento modal de 2 % (PETG, ESTIMATIVA): aceleração na ponta e, no modelo da aeronave, na controladora.
"""
import json, math, sys
import numpy as np

NU_PINO = (0.30, 0.45)
BANDA = 0.15
F_MIN = 60.0


def faixas(f_h, n_pas):
    return {"1x": (f_h * (1 - BANDA), f_h * (1 + BANDA)), f"{n_pas}x": (n_pas * f_h * (1 - BANDA), n_pas * f_h * (1 + BANDA)),
            "pino (só modos no plano)": ((1 - NU_PINO[1]) * f_h * (1 - BANDA), (1 - NU_PINO[0]) * f_h * (1 + BANDA))}


def giroscopico(f0, rot, Ip, omega):
    """frequências (Hz) com a hélice girando a omega (rad/s); rot: lista de (rx, ry) do rotor por modo"""
    n = len(f0)
    w2 = (2 * np.pi * np.asarray(f0)) ** 2
    rx = np.array([r[0] for r in rot]); ry = np.array([r[1] for r in rot])
    G = Ip * omega * (np.outer(rx, ry) - np.outer(ry, rx))
    A = np.block([[np.zeros((n, n)), np.eye(n)], [-np.diag(w2), -G]])
    ev = np.linalg.eigvals(A)
    f = np.sort(np.abs(ev.imag[ev.imag > 1e-6])) / (2 * np.pi)
    return f[:n]


def analisar(modos, f_h, n_pas, Ip, m_gira, z_h, f_max=273.0):
    """modos: lista de dicts do FE (f_Hz, rotor [tx,ty,tz,rx,ry,rz], ...). Devolve o veredito e os dados do diagrama."""
    ms = [m for m in modos if m["f_Hz"] > 2.0]
    f0 = [m["f_Hz"] for m in ms]
    rot = [(m["rotor"][3], m["rotor"][4]) for m in ms]
    fx = faixas(f_h, n_pas)
    oms = np.linspace(0.0, f_max, 40)
    camp = np.array([giroscopico(f0, rot, Ip, 2 * np.pi * o) for o in oms])
    f_gir = giroscopico(f0, rot, Ip, 2 * np.pi * f_h)
    linhas, falhas = [], []
    for i, m in enumerate(ms):
        t = np.array(m["rotor"][:3]); r = np.array(m["rotor"][3:])
        no_plano = (abs(t[0]) + abs(t[1]) + abs(r[1]) * 0.03 + abs(r[0]) * 0.03) > 2.0 * abs(t[2])
        # participação do rotor: energia cinética do rotor no modo
        part = m["quem_se_mexe_pct"].get("rotor", 0.0) + m["quem_se_mexe_pct"].get("helice", 0.0) + m["quem_se_mexe_pct"].get("copo", 0.0)
        em = []
        for nome, (a, b) in fx.items():
            for f in (m["f_Hz"], f_gir[i] if i < len(f_gir) else m["f_Hz"]):
                if a <= f <= b and (not nome.startswith("pino") or no_plano):
                    em.append(nome)
        em = sorted(set(em))
        lin = dict(f_Hz=m["f_Hz"], f_girando_Hz=round(float(f_gir[i]), 1) if i < len(f_gir) else None, movimento=m["rotor_principal"],
                   participacao_rotor_pct=round(part, 1), no_plano=bool(no_plano), nas_faixas=em,
                   onde_deforma=m["onde_deforma_pct"])
        linhas.append(lin)
        if em and part >= 5.0:
            falhas.append(f"{m['f_Hz']} Hz ({m['rotor_principal']}; rotor {part:.0f} %) em {em}")
    if f0 and min(f0) < F_MIN:
        falhas.append(f"primeiro modo em {min(f0)} Hz < {F_MIN} Hz (perto demais do controle)")
    # resposta forçada no pairado: força girando no plano do disco, aplicada z_h acima do eixo de inclinação
    resp = {}
    om = 2 * np.pi * f_h
    for nome, G_ in (("G6,3 (balanceada)", 6.3e-3), ("G40 (sem balancear)", 40e-3)):
        F = m_gira * G_ * om                                   # U·Ω² = m·e·Ω², com e·Ω = G
        zeta = 0.02
        ax = 0.0 + 0.0j; ay = 0.0 + 0.0j; az = 0.0 + 0.0j
        acc_fc = np.zeros(3, dtype=complex)
        for m in ms:
            wn = 2 * np.pi * m["f_Hz"]
            tx, ty, tz, rx, ry, rz = m["rotor"]
            ux, uy = tx + ry * z_h, ty - rx * z_h              # deslocamento modal do cubo da hélice (no plano)
            H = 1.0 / (wn ** 2 - om ** 2 + 2j * zeta * wn * om)
            q = (ux * F + uy * F * (-1j)) * H                  # Fx = F cos, Fy = F sen (atrasada 90°)
            ax += ux * q; ay += uy * q; az += tz * q
            if "controladora" in m:
                acc_fc += np.array(m["controladora"][:3]) * q
        resp[nome] = dict(forca_N=round(F, 2), desloc_cubo_um=[round(abs(v) * 1e6, 1) for v in (ax, ay, az)],
                          acel_cubo_m_s2=[round(abs(v) * om ** 2, 1) for v in (ax, ay, az)],
                          acel_controladora_m_s2=[round(abs(v) * om ** 2, 2) for v in acc_fc] if acc_fc.any() else None)
    return dict(rotacao_pairado_Hz=round(f_h, 1), n_pas=n_pas, faixas_Hz={k: [round(a, 1), round(b, 1)] for k, (a, b) in fx.items()},
                modos=linhas, falhas=falhas, passa=not falhas, resposta_forcada_no_pairado=resp,
                campbell=dict(rotacao_Hz=[round(float(o), 1) for o in oms], modos_Hz=[[round(float(v), 1) for v in row] for row in camp]))


def tranco_2x(J_pa, f_h, Im, taxas=(1.0, 3.0, 21.0)):
    """hélice de 2 pás: momento oscilante a 2x no eixo de inclinação, amplitude J·Ω·q (q = taxa de rolagem do corpo ou
    de giro do servo, rad/s), e o quanto o rotor balança contra a própria inércia (sem contar o servo)."""
    om = 2 * np.pi * f_h
    out = []
    for q in taxas:
        Mz = J_pa * om * q
        out.append(dict(taxa_rad_s=q, momento_N_m=round(Mz, 4), momento_kgf_cm=round(Mz / 0.0980665, 2),
                        balanco_do_rotor_graus=round(math.degrees(Mz / Im / (2 * om) ** 2), 3)))
    return out


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    n_pas = 3 if "--pas" in sys.argv and sys.argv[sys.argv.index("--pas") + 1] == "3" else 2
    d = json.load(open(args[0], encoding="utf-8"))
    f_h = float(args[1]) / 60.0
    m = json.load(open(args[0].rsplit("/", 1)[0] + "/massas_v4.json", encoding="utf-8"))
    D = m["parametros"]["helice_D"] * 1e-3
    mh = (m["parametros"]["helice_m_3pas"] if n_pas == 3 else m["parametros"]["helice_m"]) * 1e-3
    Ip = mh * D * D / 12 + 2.0e-6                               # hélice + sino do motor (ESTIMATIVA: 2e-6 kg·m²)
    z_h = (m["z_helice_mm"] - m["z_eixo_mm"]) * 1e-3
    m_gira = mh + 0.025                                        # hélice + sino e ímãs do motor (ESTIMATIVA: 25 g)
    res = {}
    for nome, modos in d["casos"].items():
        res[nome] = analisar(modos, f_h, n_pas, Ip, m_gira, z_h)
        print(nome, "->", "passa" if res[nome]["passa"] else "FALHA", res[nome]["falhas"])
    if len(args) > 2:
        json.dump(dict(modelo=d.get("modelo"), casos=res, tranco_2x=tranco_2x(m["parametros"]["helice_m"] * 1e-3 * D * D / 12, f_h,
                                                                                m["parte_que_gira"]["Im_eixo_kgm2"])),
                  open(args[2], "w", encoding="utf-8"), ensure_ascii=False, indent=1)
