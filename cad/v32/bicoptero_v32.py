"""
CAD paramétrico do bicóptero v3.2 (15/12/2026): braços fixos, bateria em gaveta pela traseira, corpo em fuselagem e
ponta com o servo dentro de uma cápsula fina (o "garfo"). Documento de projeto: docs/superpowers/specs/
2026-12-15-v32-redesenho-design.md. Plano: docs/superpowers/plans/2026-12-15-cad-v32.md.

Mesmas convenções da v3.1 (cad/v3/bicoptero_v3.py): mm e g; X para a frente, Y para a esquerda, Z para cima; origem
na linha dos rotores (x = 0), no plano de simetria, no topo do corpo (z = 0). Inclinação positiva = empuxo para a frente.

Ponta (e), "copo em balanço" (ideia do Artur, 15/12 22h09): o motor fica num copo (prato com borda baixa) preso a um
eixo de alumínio que entra na cápsula e gira em 2 rolamentos MR128ZZ, como o cubo de uma roda presa de um lado só.
O servo fica dentro da cápsula, atrás dos rolamentos, e só dá o torque pela ponta do eixo. Substitui a ponta (d)
"quilha" (berço entre um 6703 e um 683 numa perna de fora), que o Artur achou com cara de gambiarra.

Toda medida tem fonte ou está marcada como ESTIMATIVA. Uso: python bicoptero_v32.py PASTA_DE_SAIDA
"""
import json, math, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, "..", "v3"))
import cadquery as cq
import bicoptero_v3 as b3
from bicoptero_v3 import B, CY, CZ, U, C, props_vol, area, distancia, interseccao_mm3, servo_solido, slug, somar

V = cq.Vector
P = dict(b3.P)
P.update(
    # --- rotores: 46 mm entre as hélices (v3.1: 20). Tira o corpo de baixo das hélices (sombra): com 40 mm a perda
    # estimada ficava em 4,98% (limite 5%), com 46 mm em 4,55%; o drone fica 2,6 cm mais largo que a v3.1 ---
    folga_discos=46.0,
    z_R=46.0,                              # eixo de inclinação acima do topo do corpo (v3.1: 46,6)
    helice_acima_eixo=24.5,                # v3.1: 22,5. +2 mm: a ponta de dentro da cápsula (aberta, do tamanho das orelhas
                                           # do servo) ficava a 8,4 mm da parte de fora da hélice (regra: 10 mm)
    # --- bateria: bolso da gaveta para todas as baterias prontas achadas (documento, seção 6), + 1 mm e espuma ---
    bolso=(81.0, 47.0, 47.0), bolso_r=10.5,   # x, y, z; quinas arredondadas como o bloco de 4 células (Ø21,5)
    gaveta_t=1.2, gaveta_folga=0.3,        # parede da gaveta (3 filetes, como o rabo); folga de cada lado no túnel
    rabo_L=26.0,                           # tampa da gaveta = ponta da cauda
    trava_L=18.0,                          # lingueta da trava (12 mm: 1,3% de deformação ao soltar; 18 mm: 0,6%)
    xt60=(16.0, 15.6, 8.2),                # conector XT60 encaixado (comprimento, largura, altura), ESTIMATIVA
    xt60_engate=6.0,                       # curso do encaixe do XT60 (pinos dentro das buchas), ESTIMATIVA
    xt60_zona=20.0,                        # espaço entre a gaveta e a antepara (conector + fios)
    # --- corpo ---
    corpo_parede=1.6, raio_topo=12.0, raio_baixo=6.0, raio_bico=22.0,
    bico_L=66.0,                           # nariz: ESC embaixo, placa adaptadora e controladora em cima; capacitor na frente
    tampa_bico_h=12.0,                     # a tampa do nariz é a casca de cima (12 mm), presa por 2 parafusos
    patim_h=10.0, patim_w=5.0,
    # --- braço fixo: tubo de carbono 20 x 18 entre o soquete do corpo e o queixo da cápsula ---
    soquete_L=8.0, queixo_L=12.0, luva_r=11.6,      # luvas mais curtas: a cápsula do copo (e) é ~20 mm mais comprida
    carenagem_parede=0.8, carenagem_preenchimento=0.10,   # a carenagem só dá forma: 2 filetes, 10 %
    # --- ponta (e): copo do motor em balanço num eixo de alumínio, 2 rolamentos MR128ZZ dentro da cápsula ---
    eixo_D=8.0, eixo_d=6.0, rho_aluminio=2.70e-3,                # tubo de alumínio 8 x 6 (os fios do motor passam por dentro)
    rol_eixo_D=12.0, rol_eixo_d=8.0, rol_eixo_B=3.5, rol_eixo_vao=9.0,    # MR128ZZ, centros a 9 mm
    cubo_L=5.0, copo_borda_h=2.0, acopl_L=7.0,
    copo_prato=3.5, copo_nervura=(6.4, 4.0), capsula_piso=2.0,  # prato do copo, nervura (largura, altura), piso da cápsula
    # --- cápsula (quilha) ---
    quilha_x=4.5, quilha_z=(-31.0, -21.2), canal=(4.8, 6.6),
    # --- impressão ---
    preenchimento=0.30,
    # ajustes do 2º passo (ajustar): bateria em x (CG na linha dos rotores)
    x_bat=-18.0,
)
R_PROP = P["helice_D"] / 2


def cil(r, p0, p1):
    return cq.Solid.makeCylinder(r, (p1 - p0).Length, p0, (p1 - p0).normalized())


def filete_bico(s, r):
    """arredonda o nariz em planta (arestas verticais da frente); se o OCC não fechar o raio, tenta menores"""
    for rr in (r, r * 0.8, r * 0.6, r * 0.4):
        try:
            return cq.Workplane().add(s).edges("|Z and >X").fillet(rr).val()
        except Exception:
            continue
    return s


def caixa_arred(x0, x1, w, z0, z1, r_topo, r_baixo):
    """caixa ao longo de x, largura w (centrada em y), com as arestas longitudinais de cima e de baixo arredondadas"""
    s = (cq.Workplane("XY").box(x1 - x0, w, z1 - z0, centered=(False, True, False)).translate((x0, 0, z0))
         .edges("|X and >Z").fillet(r_topo).edges("|X and <Z").fillet(r_baixo))
    return s.val()


# ----------------------------------------------------------------------------
# Ponta (e): cápsula fixa com o servo e os rolamentos; copo do motor em balanço num eixo
# ----------------------------------------------------------------------------
def capsula_local(P):
    """Ponta (e) "copo em balanço" (ideia do Artur, 15/12 22h09: "um copinho feito para encaixar o motor").
    Referencial do rotor: origem no eixo de inclinação, embaixo do centro do motor; y para fora (lado esquerdo).
    - copo do motor (gira): prato de 3 mm embaixo do motor (4 x M3), com uma borda baixa de assento (o sino do
      motor gira acima dela, com folga) e, do lado de dentro, um cubo onde entra o eixo;
    - eixo: tubo de alumínio 8 x 6, colado e pinado no cubo; os fios do motor passam por dentro dele;
    - dois rolamentos MR128ZZ (8 x 12 x 3,5) a 10 mm um do outro, dentro da cápsula: seguram peso, empuxo e
      giroscópio (como o cubo de uma roda presa de um lado só);
    - acoplamento (gira): na ponta de dentro do eixo, com um rasgo onde entra o braço do servo cortado; folga radial,
      então o servo só dá o torque;
    - cápsula (fixa): bloco dos rolamentos e, para dentro, o servo inteiro (entra pela ponta de dentro e fecha com a
      tampa); embaixo, a quilha oca leva os fios até o tubo; o queixo é a luva do tubo.
    Devolve (fixas, que giram, disco, cotas)."""
    rm, hz = P["motor_D"] / 2, P["motor_corpo_h"] / 2
    hm = P["helice_acima_eixo"] - (hz + 1.0 + P["helice_cubo_h"] / 2)
    t = P["casca_t"]
    ea, ei = P["eixo_D"] / 2, P["eixo_d"] / 2                # eixo de alumínio
    rbo, rbi, rbB = P["rol_eixo_D"] / 2, P["rol_eixo_d"] / 2, P["rol_eixo_B"]
    # ---------------- copo do motor (gira) ----------------
    zb1 = hm - hz                                             # fundo do motor
    zb0 = zb1 - P["copo_prato"]
    r_copo = rm + 2.3
    base = CZ(r_copo, zb0, zb1)
    for ang in (45, 135, 225, 315):
        a = math.radians(ang)
        r0, r1 = P["motor_furo_r"]
        for r in [r0 + i * (r1 - r0) / 8 for i in range(9)]:
            base = base.cut(CZ(1.7, zb0 - 1, zb1 + 1, r * math.cos(a), r * math.sin(a)))
    base = base.cut(CZ(6.0, zb0 + 1.0, zb1 + 1))              # folga da ponta do eixo do motor (bolso de 2,5 mm)
    borda = C(CZ(r_copo, zb1, zb1 + P["copo_borda_h"]), CZ(rm + 0.4, zb1 - 0.1, zb1 + P["copo_borda_h"] + 0.1))
    yh1 = -(rm + 0.6)                                         # cubo: começa ao lado do motor
    yh0 = yh1 - P["cubo_L"]
    r_cubo = ea + 2.6
    cubo = CY(r_cubo, yh0, yh1)
    alma = B(-r_cubo, r_cubo, yh0, -(rm - 4.0), -r_cubo, zb1)  # liga o cubo ao prato, por baixo do motor
    # nervura central embaixo do prato, do cubo até a borda da frente (o prato sozinho dobrava: modo de 276 Hz). Fica
    # em |x| <= 3,2 mm, entre as cabeças dos parafusos do motor (diagonais, |x| >= 3,95 mm), que continuam acessíveis
    nw, nh = P["copo_nervura"]
    y_n1 = math.sqrt(r_copo ** 2 - (nw / 2) ** 2) - 0.3
    nerv = B(-nw / 2, nw / 2, yh0, y_n1, zb0 - nh, zb0 + 0.5)
    copo = U(base, borda, cubo, alma, nerv)
    copo = C(copo, CY(ea, yh0 - 1.0, yh1 - 0.8),               # furo do eixo (eixo colado, entra até yh1 - 0,8)
             CY(ei, yh0 - 1.0, yh1 + 1.0),                    # passagem dos fios para dentro do eixo
             CZ(ei, -r_cubo - 1.0, zb1 + 1.0, 0.0, yh1 - 1.5))  # fios descem do motor até o eixo
    motor = U(CZ(rm, hm - hz, hm + hz), CZ(2.0, hm + hz, hm - hz + P["motor_total_h"]))
    zh0 = hm + hz + 1.0
    zh1 = zh0 + P["helice_cubo_h"]
    helice = U(CZ(P["helice_cubo_D"] / 2, zh0, zh1),
               B(-R_PROP, R_PROP, -9.0, 9.0, (zh0 + zh1) / 2 - 1.5, (zh0 + zh1) / 2 + 1.5))
    disco = CZ(R_PROP, (zh0 + zh1) / 2 - 2.0, (zh0 + zh1) / 2 + 2.0)
    cubo_helice = CZ(P["helice_cubo_D"] / 2, zh0, zh1)
    # ---------------- rolamentos, eixo, acoplamento ----------------
    yc1 = yh0 - 0.6                                           # face de fora da cápsula (0,6 mm do cubo)
    yb1a = yc1 - 0.5; yb1b = yb1a - rbB                       # rolamento 1 (de fora)
    yb2a = yb1a - P["rol_eixo_vao"]; yb2b = yb2a - rbB        # rolamento 2 (de dentro), centros a 10 mm
    rolamentos = U(C(CY(rbo, yb1b, yb1a), CY(rbi, yb1b - 0.1, yb1a + 0.1)),
                   C(CY(rbo, yb2b, yb2a), CY(rbi, yb2b - 0.1, yb2a + 0.1)))
    yac1 = yb2b - 0.6                                         # face de fora do acoplamento (0,6 mm do rolamento 2)
    ya0 = yac1 - 3.0                                          # ponta de dentro do eixo: 3 mm dentro do acoplamento
    eixo = C(CY(ea, ya0, yh1 - 0.8), CY(ei, ya0 - 0.1, yh1))
    eixo = eixo.cut(B(-ei, ei, yb2a + 1.0, yb1b - 1.0, -ea - 1.0, -ei + 0.5))   # janela de baixo: saída dos fios
    rb = P["braco_servo_r"]
    r_ac = rb + 0.8
    y_f = yac1 - P["acopl_L"] - 0.6                          # topo do servo (saída do eixo do servo)
    servo, sv = servo_solido(P, y_f)
    braco_servo = U(CY(4.0, y_f + 0.2, y_f + 2.4),
                    B(-3.15, 3.15, y_f + 0.2, y_f + 2.4, -rb, 0.0).intersect(CY(rb, y_f + 0.1, y_f + 2.5)))
    acopl = CY(r_ac, y_f + 0.6, yac1)
    acopl = C(acopl, CY(4.4, y_f, y_f + 2.8),                 # cubo do braço do servo (com folga radial)
              CY(2.9, y_f, y_f + P["servo_estria_h"] + 0.5),  # ponta da estria do servo e o parafuso do braço
              B(-3.45, 3.45, y_f, y_f + 2.8, -rb - 0.5, 0.4),  # rasgo da pá do braço do servo
              CY(ea, ya0 - 0.01, yac1 + 0.1))                 # furo da ponta do eixo (colada, 3 mm)
    # ---------------- cápsula (fixa) ----------------
    xb = P["servo_W"] / 2 + 0.3
    zc_ = sv["zc"]
    zcav = (zc_ - P["orelha_vao"] / 2 - 0.3, zc_ + P["orelha_vao"] / 2 + 0.3)
    ycav0 = y_f - P["servo_H"] - 0.3
    y_box0 = ycav0 - 2.0
    xo = xb + t
    zq0, zq1 = P["quilha_z"]
    dzq = min(0.0, (zcav[0] - P["capsula_piso"]) - zq1)     # as orelhas do servo descem abaixo de zq1: a quilha desce
    zq0, zq1 = zq0 + dzq, zq1 + dzq                           # junto, e sobra um piso de 2 mm embaixo da cavidade
    z_fundo = zq1
    z_teto = zcav[1] + t
    caps = (cq.Workplane("XY").box(2 * xo, yc1 - y_box0, z_teto - z_fundo, centered=(True, False, False))
            .translate((0, y_box0, z_fundo)).edges("|Y and >Z").fillet(xo - 0.05).val())
    # bojo em volta do acoplamento (ele é mais largo que o servo)
    caps = caps.fuse(CY(r_ac + 0.4 + t, y_f - 0.4, yb2b)).clean()
    caps = C(caps, B(-xb, xb, y_box0 - 0.1, y_f + 0.1, zcav[0], zcav[1]),        # cavidade do servo, aberta por dentro
             CY(r_ac + 0.4, y_f - 0.1, yac1 + 0.4),                                # bolso do acoplamento
             CY(rbo, yb2b - 0.2, yb2a),                                            # assento do rolamento 2
             CY(ea + 0.4, yb2a - 0.1, yb1b + 0.1),                                 # furo do eixo entre os rolamentos
             CY(rbo, yb1b, yc1 + 0.1),                                             # assento do rolamento 1
             B(-ei, ei, yb2a + 1.0, yb1b - 1.0, z_fundo - 1.0, -ea + 0.2))         # canal dos fios: eixo -> quilha
    # apoios das orelhas (2 M2 por orelha, como na v3.1)
    yo0 = y_f - P["orelha_desce"] - P["orelha_t"]
    ya = (yo0 - 2.0, yo0)
    for zz in ((zcav[0], sv["z0"] - 0.3), (sv["z1"] + 0.3, zcav[1])):
        caps = caps.fuse(B(-xb, xb, ya[0], ya[1], *zz))
    furos_orelha = [(xf, zf) for zf in (zc_ - P["orelha_furos"] / 2, zc_ + P["orelha_furos"] / 2)
                    for xf in (-P["orelha_furos_x"] / 2, P["orelha_furos_x"] / 2)]
    for xf, zf in furos_orelha:
        caps = caps.cut(CY(0.8, ya[0] - 0.5, ya[1] + 0.1, xf, zf))
    # quilha oca, só embaixo da cápsula: do queixo até o bloco dos rolamentos (fios do motor e do servo)
    xq = P["quilha_x"]
    cw, ch = P["canal"]
    yq0 = y_box0 - 4.0
    yq1 = yb1b + 1.0
    quilha = C(B(-xq, xq, yq0, yq1, zq0, zq1),
               B(-cw / 2, cw / 2, yq0 + 2.0, yq1 - 2.0, (zq0 + zq1) / 2 - ch / 2, (zq0 + zq1) / 2 + ch / 2))
    quilha = C(quilha, B(-ei, ei, yb2a + 1.0, yb1b - 1.0, (zq0 + zq1) / 2, zq1 + 0.1),   # fios do eixo descem
               CZ(2.0, zq0 + 1.0, zcav[0] + 0.5, 0.0, ycav0 + 6.0))                    # fios do servo
    # queixo: luva do tubo do braço, embaixo da ponta de dentro da cápsula
    a = math.radians(P["braco_ang"])
    d = V(0.0, math.cos(a), math.sin(a))
    E = V(0.0, y_box0 + 6.0, zq0 - 4.0)                     # ponta de fora do tubo do braço
    queixo = C(cil(P["luva_r"], E - d * P["queixo_L"], E + d * 2.0), cil(P["tubo_D"] / 2 + 0.1, E - d * 30.0, E))
    queixo = C(queixo, B(-30, 30, y_box0 - 0.1, y_f, zcav[0], zcav[1]))     # não invade a cavidade do servo
    # queixo maciço: a ponta de dentro da cápsula vira um bloco da largura dela, do eixo do tubo até o piso. Sem ele a
    # luva só encostava na quilha oca e no piso fino: um "pescoço" mole (o motor pulava a ~40 Hz na simulação)
    y_q0 = (E - d * P["queixo_L"]).y - 1.0
    bloco = B(-xo, xo, y_q0, E.y + 14.0, E.z, z_fundo)
    capsula = U(caps, quilha, queixo, bloco)
    capsula = C(capsula, B(-xb, xb, y_box0 - 0.1, y_f + 0.1, zcav[0], zcav[1]),                # cavidade do servo
                B(-cw / 2, cw / 2, yq0 + 2.0, yq1 - 2.0, (zq0 + zq1) / 2 - ch / 2, (zq0 + zq1) / 2 + ch / 2),  # canal
                CZ(2.0, zq0 + 1.0, zcav[0] + 0.5, 0.0, ycav0 + 6.0),                          # fios do servo
                cil(P["tubo_d"] / 2, E - d * 3.0, E + d * 6.0),       # fios saem do tubo para a quilha
                cil(P["tubo_D"] / 2 + 0.1, E - d * 30.0, E))                       # o tubo entra inteiro
    # tampa da ponta de dentro da cápsula
    tampa = U(B(-xo, xo, y_box0 - 1.6, y_box0, z_fundo + 0.4, z_teto - xo),
              CY(xo, y_box0 - 1.6, y_box0, 0.0, z_teto - xo).intersect(B(-xo, xo, y_box0 - 2, y_box0 + 1, z_teto - xo, z_teto)),
              B(-xb + 0.2, xb - 0.2, y_box0, y_box0 + 1.5, zcav[0] + 0.2, zcav[1] - 0.2))
    cotas = dict(y_f=y_f, hm=hm, hz=hz, z_helice=(zh0 + zh1) / 2, cubo_helice=cubo_helice, servo=sv, y_box0=y_box0,
                 E=E, d=d, canal_mm2=cw * ch, zq=(zq0, zq1), eixo_furo_mm2=math.pi * ei ** 2,
                 y_rolamentos=((yb1a + yb1b) / 2, (yb2a + yb2b) / 2), ya0=ya0, yh=(yh0, yh1), yc1=yc1, zb=(zb0, zb1))
    cotas["_partes"] = dict(caps=caps, quilha=quilha, queixo=queixo)   # depuração e figuras
    fixas = [("braço", capsula), ("servo", servo), ("rolamentos do eixo", rolamentos), ("tampa do servo", tampa)]
    gira = [("copo do motor", copo), ("motor", motor), ("hélice", helice), ("eixo", eixo), ("acoplamento", acopl),
            ("braço do servo", braco_servo)]
    return fixas, gira, disco, cotas


# ----------------------------------------------------------------------------
# Corpo em fuselagem, túnel, gaveta e eletrônica
# ----------------------------------------------------------------------------
def corpo_e_gaveta(P):
    t = P["corpo_parede"]
    bl, bw, bh = P["bolso"]
    gt, gf = P["gaveta_t"], P["gaveta_folga"]
    # medidas de dentro para fora (y e z): bolso -> gaveta -> folga -> parede do corpo
    gw = bw + 2 * gt                       # gaveta (largura)
    tw = gw + 2 * gf                       # túnel (largura)
    W = tw + 2 * t
    tz_in = gt + bh + 1.0 + gf             # altura livre do túnel: fundo da gaveta + bolso + 1 mm em cima + folga
    H = tz_in + 2 * t
    xb = P["x_bat"]
    x_g1 = xb + bl / 2 + gt                # frente da gaveta
    x_g0 = xb - bl / 2 - gt                # traseira da gaveta (começo do rabo)
    x_ant = x_g1 + P["xt60_zona"]          # antepara entre o túnel e o nariz
    x_nariz = x_ant + t + P["bico_L"]
    x_cauda = x_g0                         # o corpo termina na boca do túnel
    # casca externa: caixa com topo arredondado, nariz arredondado em planta e de lado
    ext = caixa_arred(x_cauda, x_nariz, W, -H, 0.0, P["raio_topo"], P["raio_baixo"])
    ext = filete_bico(ext, P["raio_bico"] - 0.5)
    oco = caixa_arred(x_cauda - 1.0, x_nariz - t, W - 2 * t, -H + t, -t, P["raio_topo"] - t, max(P["raio_baixo"] - t, 0.5))
    oco = filete_bico(oco, P["raio_bico"] - t - 0.5)
    corpo = C(ext, oco)
    # antepara com a passagem dos fios de potência e o XT60 fixo encostado nela
    zg0 = -H + t + gf                      # fundo da gaveta
    z_x = zg0 + gt + bh - 8.0              # XT60 no alto do bolso (o fio sai da ponta da bateria)
    ant = C(B(x_ant, x_ant + t, -W / 2, W / 2, -H, 0.0).intersect(ext), B(x_ant - 1, x_ant + t + 1, -9, 9, z_x - 6, z_x + 6))
    corpo = corpo.fuse(ant).clean()
    # patins: dois, de lado a lado, embaixo do nariz e embaixo do túnel
    for xp in (x_ant + 30.0, xb - 20.0):
        corpo = corpo.fuse(B(xp - P["patim_w"] / 2, xp + P["patim_w"] / 2, -W / 2 + 4.0, W / 2 - 4.0, -H - P["patim_h"], -H + 1.0))
    corpo = corpo.clean()
    # tampa do nariz: a casca de cima, de 12 mm, da antepara até o bico (sai para montar a eletrônica)
    faixa = B(x_ant + t, x_nariz + 1, -W, W, -P["tampa_bico_h"], 1.0)
    tampa_bico = corpo.intersect(faixa)
    corpo = corpo.cut(faixa).clean()
    # gaveta: casca com o perfil do bolso (quinas arredondadas: passa pelos cantos arredondados do túnel), aberta em
    # cima a partir de 34 mm, menos na frente (suporte do XT60 da bateria); o rabo é a ponta da cauda
    hg = gt + bh
    gav = (cq.Workplane("XY").box(x_g1 - x_g0, gw, hg, centered=(False, True, False)).translate((x_g0, 0, zg0))
           .edges("|X and >Z").fillet(P["bolso_r"] + gt).edges("|X and <Z").fillet(P["raio_baixo"] - t - gf + 0.5).val())
    bolso = (cq.Workplane("XY").box(bl, bw, bh, centered=(True, True, False)).translate((xb, 0, zg0 + gt))
             .edges("|X").fillet(P["bolso_r"]).val())
    gav = C(gav, bolso, B(x_g0 - 1, x_g1 - gt, -gw, gw, zg0 + gt + 34.0, 1.0))
    # rabo: tronco arredondado, da boca do túnel até a ponta
    s1 = cq.Sketch().rect(W - 0.4, H - 0.4).vertices().fillet(9.0)
    s2 = cq.Sketch().rect(W * 0.45, H * 0.45).vertices().fillet(4.0)
    rab = (cq.Workplane("YZ", origin=(x_g0, 0, -H / 2))
           .placeSketch(s1, s2.moved(cq.Location(cq.Vector(0, 0, -P["rabo_L"])))).loft()
           .faces(">X").shell(-1.2).val())                                   # casca de 1,2 mm, aberta para o bolso
    # trava: lingueta que sai do rabo, passa por cima da borda do corpo e engata (dente de 0,8 mm, ver o registro)
    trava = U(B(x_g0, x_g0 + P["trava_L"], -6.0, 6.0, 0.0, 1.6), B(x_g0 - 1.5, x_g0 + 0.01, -6.0, 6.0, -3.0, 1.6))
    gav = U(gav, rab, trava)
    # bateria (bloco de 2 x 2 células, ~43 x 43 x 76) dentro do bolso, encostada na frente
    bat = (cq.Workplane("XY").box(76.0, 43.0, 43.0, centered=(True, True, False))
           .translate((x_g1 - gt - 38.0 - 2.0, 0, zg0 + gt + 1.0)).edges("|X").fillet(10.0).val())
    # XT60: metade fixa na antepara (aponta para trás), metade da bateria no suporte da gaveta (aponta para a frente)
    Lx, wx, hx = P["xt60"]
    x_meio = x_g1 + (x_ant - x_g1) / 2.0 + 2.0                             # plano de encaixe
    xt_fixo = B(x_meio, x_ant, -wx / 2, wx / 2, z_x - hx / 2, z_x + hx / 2)
    xt_gav = B(x_g1, x_meio, -wx / 2, wx / 2, z_x - hx / 2, z_x + hx / 2)
    gav = U(gav, B(x_g1, x_g1 + 3.0, -wx / 2 - 2, wx / 2 + 2, z_x - hx / 2 - 2, z_x + hx / 2 + 2).cut(xt_gav))
    # eletrônica no nariz: ESC embaixo, placa adaptadora, controladora em cima, receptor e capacitor
    zf = -H + t
    xe = x_ant + t + 4.0 + P["esc"][0] / 2
    esc = B(xe - P["esc"][0] / 2, xe + P["esc"][0] / 2, -P["esc"][1] / 2, P["esc"][1] / 2, zf + 5.0, zf + 5.0 + P["esc"][2])
    fc_z0 = zf + 5.0 + P["esc"][2] + 4.0 + 5.0
    fc = B(xe - P["fc"][0] / 2, xe + P["fc"][0] / 2, -P["fc"][1] / 2, P["fc"][1] / 2, fc_z0, fc_z0 + P["fc"][2])
    cap = CY(5.0, -12.0, 12.0, xe + P["esc"][0] / 2 + 6.0, -H / 2)              # deitado, na frente do ESC, a meia altura
                                                                                # (embaixo, bate na curva do bico)
    rx = B(xe - 6.5, xe + 6.5, -5.5, 5.5, fc_z0 + P["fc"][2] + 0.5, fc_z0 + P["fc"][2] + 3.5)
    gps = B(xe - 10.0, xe + 10.0, -10.0, 10.0, 0.0, P["gps"][2])
    # postes da eletrônica (impressos com o corpo)
    for (dx, dy) in ((-10, -10), (-10, 10), (10, -10), (10, 10)):
        corpo = corpo.fuse(C(CZ(2.6, zf - 0.5, zf + 5.0, xe + dx, dy), CZ(1.1, zf, zf + 5.1, xe + dx, dy)))
    return dict(corpo=corpo, tampa_bico=tampa_bico, gaveta=gav, bolso=bolso, bateria=bat, xt_fixo=xt_fixo, xt_gav=xt_gav,
                esc=esc, fc=fc, cap=cap, rx=rx, gps=gps, W=W, H=H, x_ant=x_ant, x_nariz=x_nariz, x_g0=x_g0, x_g1=x_g1,
                x_meio=x_meio, z_x=z_x, zg0=zg0)


def geometria(P):
    g = {}
    cg_ = corpo_e_gaveta(P)
    W, H = cg_["W"], cg_["H"]
    fix_l, gira_l, disco_l, cc = capsula_local(P)
    y_r = (P["helice_D"] + P["folga_discos"]) / 2
    z_R = P["z_R"]
    R = V(0.0, y_r, z_R)
    d = cc["d"]
    E = R + cc["E"]
    # soquete no corpo: o tubo começa fora da parede, com uma luva curta fundida no ombro do corpo
    y_s = W / 2 + 6.0
    S0 = V(0.0, y_s, E.z - (E.y - y_s) * math.tan(math.radians(P["braco_ang"])))
    soq = C(cil(P["luva_r"], S0 - d * 2.0, S0 + d * P["soquete_L"]), cil(P["tubo_D"] / 2 + 0.1, S0, S0 + d * 40))
    ponte = B(-P["luva_r"], P["luva_r"], W / 2 - P["corpo_parede"] + 0.05, y_s + 2.0, S0.z - 6.0, min(S0.z + 6.0, -0.5))
    soquete = U(soq, ponte.cut(cil(P["tubo_D"] / 2 + 0.1, S0 - d * 5, S0 + d * 40)))
    soquete = C(soquete, B(-60, 60, -(W / 2 - P["corpo_parede"]), W / 2 - P["corpo_parede"], -H + 1, -P["corpo_parede"]))
    soquete = C(soquete, B(-0.75, 0.75, y_s - 3, y_s + 14, S0.z - 20, S0.z + 20))          # rasgo da braçadeira
    tubo = C(cil(P["tubo_D"] / 2, S0, E), cil(P["tubo_d"] / 2, S0 - d, E + d))
    # carenagem: perfil em gota em volta do tubo exposto (cauda para baixo e para fora, a favor do vento da hélice)
    p0, p1 = S0 + d * P["soquete_L"], E - d * P["queixo_L"]
    Lc = (p1 - p0).Length
    pl = cq.Plane(origin=(p0.x, p0.y, p0.z), xDir=(1, 0, 0), normal=(d.x, d.y, d.z))
    r_ = P["luva_r"]; cauda = 2.4 * r_
    ang = math.asin(r_ / cauda)
    tx, ty = r_ * math.cos(ang), r_ * math.sin(ang)
    gota = (cq.Workplane(pl).circle(r_).extrude(Lc).union(
        cq.Workplane(pl).polyline([(-tx, ty), (0, cauda), (tx, ty)]).close().extrude(Lc))).val()
    carenagem = C(gota, cil(P["tubo_D"] / 2 + 0.1, p0 - d, p1 + d))
    # a carenagem continua por cima da luva do queixo até a cápsula (furo em degrau: entra pelo lado do corpo, passa
    # pelo tubo e veste a luva). Sem isso a luva (cilindro de 23 mm) fica exposta embaixo da hélice.
    r2 = r_ + 1.2; cauda2 = 2.4 * r2
    ang2 = math.asin(r2 / cauda2); tx2, ty2 = r2 * math.cos(ang2), r2 * math.sin(ang2)
    pl2 = cq.Plane(origin=(p1.x, p1.y, p1.z), xDir=(1, 0, 0), normal=(d.x, d.y, d.z))
    Lq = P["queixo_L"] + 2.0
    gota2 = (cq.Workplane(pl2).circle(r2).extrude(Lq).union(
        cq.Workplane(pl2).polyline([(-tx2, ty2), (0, cauda2), (tx2, ty2)]).close().extrude(Lq))).val()
    ponta_fixa = U(*[s.translate(R) for (n, s) in fix_l if n in ("braço", "tampa do servo", "servo")])
    gota2 = C(gota2, cil(r_ + 0.15, p1 - d, E + d * 3.0), ponta_fixa.translate(V(0, -0.4, 0)), ponta_fixa)
    carenagem = U(carenagem, gota2)
    esp = lambda s: s.mirror("XZ")
    corpo = U(cg_["corpo"], soquete, esp(soquete))
    fixas_braco_l = [(n, s.translate(R)) for (n, s) in fix_l] + [("tubo do braço", tubo), ("carenagem", carenagem)]
    gira_e = [(n, s.translate(R)) for (n, s) in gira_l]
    disco_e = disco_l.translate(R)
    fixas = ([("corpo", "impressa", corpo), ("tampa do bico", "impressa", cg_["tampa_bico"]),
              ("controladora", "eletronica", cg_["fc"]), ("ESC", "eletronica", cg_["esc"]),
              ("capacitor", "eletronica", cg_["cap"]), ("receptor", "eletronica", cg_["rx"]),
              ("GPS (reserva)", "eletronica", cg_["gps"]), ("XT60 fixo", "miudezas", cg_["xt_fixo"])]
             + [(n + " esq.", grp(n), s) for (n, s) in fixas_braco_l]
             + [(n + " dir.", grp(n), esp(s)) for (n, s) in fixas_braco_l])
    gaveta = [("gaveta", "impressa", cg_["gaveta"]), ("bateria", "bateria", cg_["bateria"]),
              ("XT60 da bateria", "miudezas", cg_["xt_gav"])]
    forma = {"corpo": "arco", "tampa do bico": "arco", "braço esq.": "arco", "braço dir.": "arco",
             "carenagem esq.": "carenado", "carenagem dir.": "carenado",
             "tubo do braço esq.": "cilindro", "tubo do braço dir.": "cilindro"}
    eixo = (lambda c: ((c.x, c.y, c.z), (1.0, 0.0, 0.0)))
    cx = V(cg_["x_meio"], 0.0, cg_["z_x"])
    g.update(dict(
        fixas=fixas + gaveta,              # a gaveta, fechada, conta como fixa para massas e folgas
        gira_e=[(n + " esq.", grp(n), s) for (n, s) in gira_e],
        gira_d=[(n + " dir.", grp(n), esp(s)) for (n, s) in gira_e],
        disco_e=disco_e, disco_d=esp(disco_e), R_e=R, R_d=V(0.0, -y_r, z_R),
        cubo_e=cc["cubo_helice"].translate(R), cubo_d=esp(cc["cubo_helice"].translate(R)),
        y_r=y_r, z_R=z_R, z_helice=z_R + cc["z_helice"], cotas=cc, H=H, W=W,
        gaveta=gaveta, bolso_gaveta=cg_["bolso"],
        xt60_fixo=(cg_["xt_fixo"], eixo(cx)), xt60_gaveta=(cg_["xt_gav"], eixo(cx)),
        guiado_antes_do_engate_mm=round((cg_["x_g1"] - cg_["x_g0"]) - P["xt60_engate"], 1),
        eixo_ponta_furo_mm2=min(cc["canal_mm2"], math.pi / 4 * P["tubo_d"] ** 2, cc["eixo_furo_mm2"]),
        forma=forma, encaixe={"braço do servo": ["servo"], "eixo": ["rolamentos do eixo"]},
        tubo_p0=S0, tubo_p1=E, L_tubo=(E - S0).Length, corpo_info=cg_,
    ))
    return g


def grp(n):
    return {"braço": "impressa", "tubo do braço": "mecanismo", "servo": "servo", "rolamentos do eixo": "mecanismo",
            "copo do motor": "impressa", "motor": "propulsao", "hélice": "propulsao", "braço do servo": "mecanismo",
            "eixo": "mecanismo", "acoplamento": "impressa", "tampa do servo": "impressa", "carenagem": "impressa"}[n]


# ----------------------------------------------------------------------------
# Massas
# ----------------------------------------------------------------------------
MASSA_FIXA = dict(b3.MASSA_FIXA)
MASSA_FIXA.update({
    "bateria": (P["bat_m"], "4S1P 21700 pronta: 274–307 g nas 5 achadas (KiwiQuads P50B 307 g); 300 g", True),
    "XT60 fixo": (3.0, "estimativa (metade do XT60 com 2 cm de fio)", True),
    "XT60 da bateria": (0.0, "vem na bateria (já na massa dela)", False),
    "rolamentos do eixo": (2 * 3.0, "2 x MR128ZZ: 3 g cada (Albeco, EZO: 0,003 kg; CNBTR: 12 g o pacote de 10)", False),
})


COR_ESPECIAL = {"gaveta": (0.80, 0.40, 0.10), "carenagem": (0.98, 0.74, 0.45), "tampa do bico": (0.96, 0.62, 0.30)}


def cor(nome, grupo):
    for k, c in COR_ESPECIAL.items():
        if nome.startswith(k):
            return c
    return b3.cor(nome, grupo)


def massa_da_peca(nome, grupo, s, vol):
    if grupo == "impressa" and nome.startswith("carenagem"):
        # carenagem não leva carga (o tubo de carbono é o braço): 2 filetes (0,8 mm) e 10 % de preenchimento
        A = area(s)
        casca = min(vol, A * P["carenagem_parede"])
        m = P["rho_petg"] * (casca + (vol - casca) * P["carenagem_preenchimento"])
        return m, "CAD (PETG, 2 filetes, 10 %: carenagem não leva carga)", True
    if grupo == "impressa":
        A = area(s)
        casca = min(vol, A * P["parede"])
        return P["rho_petg"] * (casca + (vol - casca) * P["preenchimento"]), "CAD (PETG, 4 filetes, 30 %)", True
    if nome.startswith("eixo"):
        return P["rho_aluminio"] * vol, "alumínio 6061 (2,70 g/cm³) x volume do CAD", False
    if nome.startswith("tubo do braço"):
        L = vol / (math.pi / 4 * (P["tubo_D"] ** 2 - P["tubo_d"] ** 2))
        return P["tubo_g_por_mm"] * L, "anúncio (45 g por 50 cm) x comprimento", False
    for k in sorted(MASSA_FIXA, key=len, reverse=True):
        if nome.startswith(k):
            m, fonte, est = MASSA_FIXA[k]
            return m, fonte, est
    raise KeyError(nome)


def montar_massas(g):
    linhas = []
    for lado, lista in (("fixa", g["fixas"]), ("esq", g["gira_e"]), ("dir", g["gira_d"])):
        for (nome, grupo, s) in lista:
            vol, c, Iu = props_vol(s)
            m, fonte, est = massa_da_peca(nome, grupo, s, vol)
            I = [[m / vol * v for v in row] for row in Iu]
            if nome.startswith("hélice"):
                D = P["helice_D"]
                I = [[m * D * D / 24, 0, 0], [0, m * D * D / 24, 0], [0, 0, m * D * D / 12]]
            linhas.append(dict(nome=nome, grupo=grupo, lado=lado, massa_g=m, cg=c, I=I, fonte=fonte, estimativa=est))
    zc = -g["H"] / 2
    ci = g["corpo_info"]
    for nome, m, c, dims, fonte in (
            ("XT60 e fios de potência", P["fios_potencia_m"], (ci["x_ant"], 0, zc), (40, 40, 40), "estimativa"),
            ("cabos de sinal", P["fios_sinal_m"], (ci["x_ant"] + 30, 0, -20), (120, 60, 20), "estimativa"),
            ("parafusos, insertos e pinos", P["parafusos_m"], (0, 0, -15), (150, 80, 30), "estimativa")):
        a, b, h = dims
        I = [[m * (b * b + h * h) / 12, 0, 0], [0, m * (a * a + h * h) / 12, 0], [0, 0, m * (a * a + b * b) / 12]]
        linhas.append(dict(nome=nome, grupo="miudezas", lado="fixa", massa_g=m, cg=c, I=I, fonte=fonte, estimativa=True))
    for s, lado in ((1, "esq"), (-1, "dir")):
        linhas.append(dict(nome=f"fios do motor {lado}.", grupo="miudezas", lado="fixa", massa_g=P["fios_motor_m"],
                           cg=(0, s * (g["y_r"] - 40), g["z_R"] - 25), I=[[0.0] * 3 for _ in range(3)],
                           fonte="estimativa (extensão dos fios)", estimativa=True))
    return linhas


def calcular():
    g = geometria(P)
    linhas = montar_massas(g)
    M, cg, I = somar(linhas)
    return g, linhas, M, cg, I


def ajustar():
    """A posição da bateria (e do batente da gaveta) em x põe o CG na linha dos rotores (2 passos)."""
    for _ in range(3):
        g, linhas, M, cg, I = calcular()
        m_mov = sum(l["massa_g"] for l in linhas if l["lado"] == "fixa" and not (l["nome"].endswith(" esq.") or l["nome"].endswith(" dir.")))
        P["x_bat"] = round(P["x_bat"] - M * cg[0] / m_mov, 2)       # o corpo inteiro anda junto com a bateria
    return calcular()


# ----------------------------------------------------------------------------
# Exportação
# ----------------------------------------------------------------------------
STL = {  # arquivo: (peça, quantidade, rotação para imprimir)
    "corpo": ("corpo", 1, None),
    "tampa_do_bico": ("tampa do bico", 1, None),
    "gaveta": ("gaveta", 2, None),                       # uma por bateria
    "braco_capsula": ("braço esq.", 2, None),            # o direito é o espelho (espelhar no fatiador)
    "carenagem": ("carenagem esq.", 2, None),
    "copo_do_motor": ("copo do motor esq.", 2, ((1, 0, 0), 180)),
    "tampa_do_servo": ("tampa do servo esq.", 2, ((1, 0, 0), 90)),
    "acoplamento": ("acoplamento esq.", 2, ((1, 0, 0), 90)),
}


def exportar(g, out):
    import trimesh
    import numpy as np
    os.makedirs(os.path.join(out, "stl"), exist_ok=True)
    asm = cq.Assembly(name="bicoptero_v32")
    for lado, lista in (("fixo", g["fixas"]), ("rotor_esq", g["gira_e"]), ("rotor_dir", g["gira_d"])):
        for (n, gr, s) in lista:
            asm.add(s, name=f"{lado}__{slug(n)}", color=cq.Color(*cor(n, gr)))
    asm.save(os.path.join(out, "bicoptero_v32.step"))
    todas = g["fixas"] + g["gira_e"]
    impressas = []
    for arq, (nome, q, rot) in STL.items():
        s = [s for (n, gr, s) in todas if n == nome][0]
        if rot:
            s = s.rotate(V(0, 0, 0), V(*rot[0]), rot[1])
        bb = s.BoundingBox()
        s2 = s.translate(V(-bb.center.x, -bb.center.y, -bb.zmin))
        cq.exporters.export(s2, os.path.join(out, "stl", arq + ".stl"), tolerance=0.02, angularTolerance=0.1)
        cx = b3.caixa(s2)
        impressas.append(dict(arquivo=f"stl/{arq}.stl", quantidade=q, caixa_mm=cx,
                              cabe_na_mesa=max(cx[:2]) <= 220 and cx[2] <= 250))
    cena = trimesh.Scene()
    to_gl = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)
    cena.graph.update(frame_to="bicoptero", frame_from=cena.graph.base_frame, matrix=to_gl)
    piv = {"fixo": np.zeros(3), "rotor_esq": np.array([g["R_e"].x, g["R_e"].y, g["R_e"].z]) / 1000.0,
           "rotor_dir": np.array([g["R_d"].x, g["R_d"].y, g["R_d"].z]) / 1000.0}
    for no in ("fixo", "rotor_esq", "rotor_dir"):
        T = np.eye(4); T[:3, 3] = piv[no]
        cena.graph.update(frame_to=no, frame_from="bicoptero", matrix=T)
    for lado, lista in (("fixo", g["fixas"]), ("rotor_esq", g["gira_e"]), ("rotor_dir", g["gira_d"])):
        for (n, gr, s) in lista:
            vs, ts = s.tessellate(0.08, 0.25)
            m = trimesh.Trimesh(vertices=np.array([(v.x, v.y, v.z) for v in vs]) / 1000.0 - piv[lado], faces=np.array(ts), process=True)
            c = [((v + 0.055) / 1.055) ** 2.4 for v in cor(n, gr)]
            alpha = 150 if n.startswith("hélice") else 255
            m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=[int(255 * c[0]), int(255 * c[1]), int(255 * c[2]), alpha],
                metallicFactor=0.25 if gr in ("mecanismo", "propulsao") else 0.0, roughnessFactor=0.55,
                alphaMode="BLEND" if alpha < 255 else "OPAQUE", doubleSided=True))
            cena.add_geometry(m, node_name=f"{lado}__{slug(n)}", geom_name=f"{lado}__{slug(n)}", parent_node_name=lado)
    cena.export(os.path.join(out, "bicoptero_v32.glb"))
    return impressas


def main(out, exportar_arquivos=True):
    os.makedirs(out, exist_ok=True)
    g, linhas, M, cg, I = ajustar()
    k = 1e-9
    lado_e = lambda l: l["lado"] == "esq"
    Mr, cgr, _ = somar(linhas, lado_e)
    R = g["R_e"]
    _, _, Ir_eixo = somar(linhas, lado_e, eixo_ref=[R.x, cgr[1], R.z])
    H_eixo = g["z_R"] - cg[2]
    braco = H_eixo + 2 * Mr * (cgr[2] - g["z_R"]) / M
    grupos = {}
    for l in linhas:
        grupos[l["grupo"]] = grupos.get(l["grupo"], 0.0) + l["massa_g"]
    bb = cq.Compound.makeCompound([s for (_, _, s) in g["fixas"] + g["gira_e"] + g["gira_d"]]).BoundingBox()
    impressas = exportar(g, out) if exportar_arquivos else []
    r = dict(
        versao="CAD v3.2 (15/12/2026): braços fixos, gaveta da bateria pela traseira, fuselagem, ponta com copo em balanço",
        massa_total_g=round(M, 1),
        massa_estimada_g=round(sum(l["massa_g"] for l in linhas if l["estimativa"]), 1),
        cg_mm=[round(v, 1) for v in cg],
        I_cg_kgm2={"Ixx_rolagem": I[0][0] * k, "Iyy_arfagem": I[1][1] * k, "Izz_guinada": I[2][2] * k,
                   "Ixy": I[0][1] * k, "Ixz": I[0][2] * k, "Iyz": I[1][2] * k},
        z_eixo_mm=round(g["z_R"], 1), z_helice_mm=round(g["z_helice"], 1),
        z_chao_mm=round(-g["H"] - P["patim_h"], 1),
        H_eixo_mm=round(H_eixo, 1), braco_empuxo_mm=round(braco, 1),
        H_helice_mm=round(g["z_helice"] - cg[2], 1),
        y_motor_mm=round(g["y_r"], 1),
        comprimento_mm=round(bb.xlen, 1), largura_sem_helices_mm=round(bb.ylen, 1), altura_mm=round(bb.zlen, 1),
        envergadura_com_helices_mm=round(2 * (g["y_r"] + R_PROP), 1),
        tubo_do_braco_mm=round(g["L_tubo"], 1),
        parte_que_gira={"massa_g": round(Mr, 1), "cg_mm": [round(v, 1) for v in cgr],
                        "cg_acima_do_eixo_mm": round(cgr[2] - g["z_R"], 1), "Im_eixo_kgm2": Ir_eixo[1][1] * k},
        bateria_x_mm=P["x_bat"],
        massa_por_grupo_g={k2: round(v, 1) for k2, v in grupos.items()},
        pecas=[dict(id=slug(l["nome"]), nome=l["nome"], grupo=l["grupo"], massa_g=round(l["massa_g"], 2), fonte=l["fonte"],
                    estimativa=l["estimativa"], cg_mm=[round(v, 1) for v in l["cg"]]) for l in linhas],
        impressas=impressas,
        parametros={k2: v for k2, v in P.items()},
    )
    with open(os.path.join(out, "massas_v32.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    return r, g, linhas


if __name__ == "__main__":
    r, g, linhas = main(sys.argv[1] if len(sys.argv) > 1 else "saida")
    print(json.dumps({k: v for k, v in r.items() if k not in ("pecas", "parametros", "impressas")}, ensure_ascii=False, indent=1))
