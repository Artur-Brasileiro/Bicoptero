"""
Bicóptero v3 em V (15/12/2026): CAD paramétrico (CadQuery).

Documento de projeto: docs/superpowers/specs/2026-12-15-v3-em-v-design.md (aprovado pelo Artur).
- Finalidade própria: voo longo (filmar, mapear, inspecionar). Pesquisa: PID x MPC com o servo.
- Servo NA PONTA do braço (abordagem A): o servo gira só o berço do motor, num eixo horizontal (y);
  do outro lado, o berço gira num rolamento 683ZZ (o servo não segura o motor sozinho).
- Eixo de inclinação na meia altura do motor: o CG da parte que gira fica perto do eixo
  (menos inércia para o servo e menos "contraesterço").
- Hélice de 8" (Gemfan F8041 dobrável), motor T-Motor F90 1500KV, bateria Li-ion 4S1P 21700 (2 x 2).
- Corpo em linha: controladora na frente, bateria no meio, ESC atrás. Bateria sai por uma tampa embaixo.
- Braços dobram para trás numa dobradiça de pino vertical, com trava (parafuso de mão M3).

Unidades: mm e g. Eixos: X para a frente, Y para a esquerda, Z para cima. Origem: centro do corpo, no topo
do corpo (z = 0), na linha dos rotores (x = 0). Inclinação positiva = empuxo para a frente.

Toda medida tem fonte ou está marcada como ESTIMATIVA.
Uso: python bicoptero_v3.py PASTA_DE_SAIDA
"""
import json, math, os, sys
import cadquery as cq
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

V = cq.Vector

P = dict(
    # --- Propulsão (Tarefa 1, cad/analises/propulsao_v3.json) ---
    # T-Motor F90 1500KV: Ø33,4 x 34,7 mm (34,7 com o eixo), 46,7 g, fixação 4 x M3 (lojas dizem 19 x 19 mm;
    # o desenho mostra Ø19: o berço tem rasgos que servem aos dois), eixo de 4 mm com rosca M5 para a hélice.
    motor_D=33.4, motor_corpo_h=22.0,      # ESTIMATIVA: altura do corpo (sino); 34,7 inclui o eixo
    motor_total_h=34.7, motor_m=46.7, motor_furo_r=(9.5, 13.4),
    # Gemfan F8041 dobrável: 203,3 mm, cubo de 7,25 mm de altura, eixo de 5 mm; 11,6 g (GetFPV; outra ficha
    # da mesma loja diz 7,79 g: usar a maior). Diâmetro do cubo: ESTIMATIVA.
    helice_D=203.3, helice_m=11.6, helice_cubo_h=7.25, helice_cubo_D=26.0,
    folga_discos=20.0,                     # entre as duas hélices, sobre o corpo
    # plano da hélice 22,5 mm acima do eixo de inclinação: o motor fica 6,9 mm acima do meio. Com o eixo no meio
    # do motor (1ª versão) a hélice passava a ~2 mm da orelha de cima do servo inclinando 25°.
    helice_acima_eixo=22.5,
    # --- Servo KST DS215MG V8.0 (desenho oficial da KST, igual à v2.3) ---
    servo_L=23.0, servo_W=12.0, servo_H=27.5, servo_m=20.0, servo_eixo_do_topo=5.8, servo_estria_h=3.5,
    orelha_vao=32.0, orelha_furos=28.0, orelha_furos_x=7.0, orelha_desce=6.4, orelha_t=1.2,
    braco_servo_m=0.4,                     # RJX "KST 25T-5" cortado no raio de 10 mm (como na v2.3)
    # --- Pivô do lado de fora: rolamento 683ZZ (3 x 7 x 3 mm) e parafuso M3 ---
    rol_d=3.0, rol_D=7.0, rol_B=3.0, rol_m=0.5,   # massa: ESTIMATIVA
    # --- Bateria Li-ion 4S1P, 4 células Molicel P50B (Ø21,55 x 70,15 mm, ~70 g cada) em 2 x 2 ---
    # envelope com fita de níquel, fios e capa: ESTIMATIVA (pacote pronto ou montado a confirmar)
    bat=(78.0, 45.0, 45.0), bat_m=300.0,
    # --- Eletrônica (igual à v2.3) ---
    fc=(45.0, 30.0, 14.6), fc_m=28.0, fc_furos=25.0, apoio_h=5.0,
    esc=(46.6, 38.0, 6.0), esc_m=15.6, esc_furos=20.0,      # Tekko32 F4 4in1 Mini 50A, deitado ao longo de X
    rx=(13.0, 11.0, 3.0), rx_m=0.55,
    capacitor_m=5.0,                       # ESTIMATIVA
    gps_m=12.0, gps=(20.0, 20.0, 8.0),     # ESTIMATIVA: reserva para um GPS M10 pequeno (voo ao ar livre depois)
    # --- Miudezas (ESTIMATIVAS) ---
    fios_potencia_m=12.0, fios_motor_m=3.0, fios_sinal_m=6.0,
    parafusos_m=22.0,                      # insertos, pinos das dobradiças, parafusos de mão, M2 dos servos, M3
    # --- Impressão: PETG 1,27 g/cm³, casca de 1,6 mm (4 filetes), preenchimento 30 % ---
    rho_petg=1.27e-3, parede=1.6, preenchimento=0.30,
    # --- Corpo ---
    corpo_L=190.0, corpo_W=58.0, corpo_H=51.0, corpo_parede=1.2, corpo_raio=12.0,   # 1,2 mm = 3 filetes (como a v2.3)
    tampa_t=1.2, escotilha_t=1.6, patim_h=10.0, patim_w=4.5,
    # --- Dobradiça e braço ---
    dobra_y=43.0,                          # eixo do pino da dobradiça (do centro): dobrado, o braço passa a 2 mm do corpo
    dobra_z=(-22.0, 0.0),                  # placas do corpo: embaixo [-22,-17], em cima [-5, 0]
    trava_dx=11.0,                         # furo da trava, à frente do pino (dobrando para trás ele vai para fora)
    braco_ang=30.0,                        # inclinação do braço (V)
    luva_r=12.0,                           # luva impressa em volta do tubo de carbono 20 x 18 (alma do braço)
    tubo_D=20.0, tubo_d=18.0, tubo_g_por_mm=45.0 / 500,   # aerokitsbrasil (Mercado Livre): 45 g por 50 cm
    # --- Ajustes do 2º passo ---
    bateria_dx=0.0, pino_z=-30.0,
)
R_PROP = P["helice_D"] / 2


# ----------------------------------------------------------------------------
# Primitivas
# ----------------------------------------------------------------------------
def B(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def CY(r, y0, y1, x=0.0, z=0.0):
    return cq.Solid.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def CZ(r, z0, z1, x=0.0, y=0.0):
    return cq.Solid.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


def U(*ss):
    s = ss[0]
    for t in ss[1:]:
        s = s.fuse(t)
    return s.clean()


def C(s, *cs):
    for c in cs:
        s = s.cut(c)
    return s.clean()


def props_vol(s):
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(s.wrapped, p)
    c = p.CentreOfMass()
    M = p.MatrixOfInertia()
    return p.Mass(), (c.X(), c.Y(), c.Z()), [[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]


def area(s):
    p = GProp_GProps()
    BRepGProp.SurfaceProperties_s(s.wrapped, p)
    return p.Mass()


def distancia(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return d.Value()


def interseccao_mm3(a, b):
    try:
        return props_vol(a.intersect(b))[0]
    except Exception:
        return 0.0


# ----------------------------------------------------------------------------
# Geometria
# ----------------------------------------------------------------------------
def servo_solido(P, y_topo):
    """servo com o eixo de saída apontando para +y (para fora), na altura do eixo (z = 0) e em x = 0.
    Comprimento da carcaça na vertical, com o eixo perto da ponta de cima."""
    L, W, H = P["servo_L"], P["servo_W"], P["servo_H"]
    z1 = P["servo_eixo_do_topo"]; z0 = z1 - L
    caixa = B(-W / 2, W / 2, y_topo - H, y_topo, z0, z1)
    zc = (z0 + z1) / 2
    yo1 = y_topo - P["orelha_desce"]; yo0 = yo1 - P["orelha_t"]
    orelhas = B(-W / 2, W / 2, yo0, yo1, zc - P["orelha_vao"] / 2, zc + P["orelha_vao"] / 2)
    estria = CY(2.5, y_topo, y_topo + P["servo_estria_h"])
    return U(caixa, orelhas, estria), dict(z0=z0, z1=z1, zc=zc, yo0=yo0, yo1=yo1)


def capsula_local(P):
    """peças da ponta do braço no referencial do rotor: origem no eixo de inclinação, no centro do motor.
    Devolve (fixas, que giram, cotas)."""
    rm = P["motor_D"] / 2
    hz = P["motor_corpo_h"] / 2
    hm = P["helice_acima_eixo"] - (hz + 1.0 + P["helice_cubo_h"] / 2)     # centro do motor acima do eixo
    ch_in = rm + 1.8                       # face interna das bochechas do berço
    b_in = (-(ch_in + 5.0), -ch_in)        # bochecha de dentro (5 mm: bolsão do braço do servo)
    b_out = (ch_in, ch_in + 3.0)
    y_topo = b_in[0] - 1.0                 # face de cima do servo (de onde sai o eixo): 1 mm de folga
    servo, sv = servo_solido(P, y_topo)
    # berço (gira): base embaixo do motor + duas bochechas com ressalto redondo no eixo
    base_z = (hm - hz - 3.0, hm - hz)
    base = B(-19.0, 19.0, b_in[0], b_out[1], *base_z)
    for ang in (45, 135, 225, 315):        # rasgos para os furos do motor (Ø19 e 19 x 19)
        a = math.radians(ang)
        r0, r1 = P["motor_furo_r"]
        for r in [r0 + i * (r1 - r0) / 8 for i in range(9)]:
            base = base.cut(CZ(1.7, base_z[0] - 1, base_z[1] + 1, r * math.cos(a), r * math.sin(a)))
    base = base.cut(CZ(6.0, base_z[0] - 1, base_z[1] + 1))                  # centro: eixo, clipe e fios
    def bochecha(y0, y1):
        return U(B(-8.0, 8.0, y0, y1, base_z[0], 0.0), CY(8.0, y0, y1))
    bi = bochecha(*b_in)
    # bolsão do braço do servo (cubo Ø8,4 x 4,1 + braço 6,8 de largura até r = 10,5, 2,2 de fundo) e estria
    bi = C(bi, CY(4.2, b_in[0] - 0.1, b_in[0] + 4.1), B(-3.4, 3.4, b_in[0] - 0.1, b_in[0] + 2.2, -10.5, 0.0),
           CY(0.7, b_in[0] - 0.1, b_in[1] + 0.1, 0.0, -6.3), CY(0.7, b_in[0] - 0.1, b_in[1] + 0.1, 0.0, -9.0))
    bo = C(bochecha(*b_out), CY(2.0, b_out[0] - 0.1, b_out[1] + 0.1))         # inserto M3 (furo de 4 mm)
    berco = U(base, bi, bo)
    motor = U(CZ(rm, hm - hz, hm + hz), CZ(2.0, hm + hz, hm - hz + P["motor_total_h"]))
    zh0 = hm + hz + 1.0
    zh1 = zh0 + P["helice_cubo_h"]
    helice = U(CZ(P["helice_cubo_D"] / 2, zh0, zh1),
               B(-R_PROP, R_PROP, -9.0, 9.0, (zh0 + zh1) / 2 - 1.5, (zh0 + zh1) / 2 + 1.5))   # pás ao longo de X
    disco = CZ(R_PROP, (zh0 + zh1) / 2 - 2.0, (zh0 + zh1) / 2 + 2.0)     # envelope das pás girando
    cubo_helice = CZ(P["helice_cubo_D"] / 2, zh0, zh1)
    braco_servo = U(CY(4.0, y_topo + 0.2, y_topo + 4.4), B(-3.15, 3.15, y_topo + 2.2, y_topo + 4.4, -10.0, 0.0))
    # moldura da cápsula (fixa): parede de dentro (orelhas do servo), viga de baixo, poste de fora (rolamento)
    # ponto mais baixo que o berço e o motor alcançam de -30° a +30° (cantos da base e do motor)
    mais_baixo = min(z * math.cos(math.radians(d)) - x * math.sin(math.radians(d))
                     for d in range(-30, 31, 2) for x in (-19.0, 19.0, -rm, rm) for z in (base_z[0], hm - hz))
    zb1 = mais_baixo - 6.0; zb0 = zb1 - 10.0                              # viga de baixo com 10 mm de altura
    yw1 = sv["yo0"]; yw0 = yw1 - 3.0
    topo_orelha = sv["zc"] + P["orelha_vao"] / 2
    parede = B(-7.0, 7.0, yw0, yw1, zb0, topo_orelha + 0.3)
    parede = C(parede, B(-P["servo_W"] / 2 - 0.2, P["servo_W"] / 2 + 0.2, yw0 - 1, yw1 + 1, sv["z0"] - 0.2, sv["z1"] + 0.2))
    for zf in (sv["zc"] - P["orelha_furos"] / 2, sv["zc"] + P["orelha_furos"] / 2):
        for xf in (-P["orelha_furos_x"] / 2, P["orelha_furos_x"] / 2):
            parede = parede.cut(CY(0.8, yw0 - 1, yw1 + 1, xf, zf))           # M2 auto-atarraxante
    yp0 = b_out[1] + 3.0; yp1 = yp0 + P["rol_B"] + 2.0
    poste = U(B(-8.0, 8.0, yp0, yp1, zb0, 0.0), CY(8.0, yp0, yp1))
    poste = C(poste, CY(P["rol_D"] / 2, yp0 - 0.1, yp0 + P["rol_B"]), CY(1.7, yp0 - 1, yp1 + 1))
    viga = B(-8.0, 8.0, yw0, yp1, zb0, zb1)
    moldura = U(parede, poste, viga)
    rolamento = C(CY(P["rol_D"] / 2, yp0, yp0 + P["rol_B"]), CY(P["rol_d"] / 2, yp0 - 1, yp0 + P["rol_B"] + 1))
    cotas = dict(y_topo=y_topo, yw0=yw0, yw1=yw1, yp1=yp1, zb0=zb0, zb1=zb1, mais_baixo=mais_baixo, hm=hm,
                 z_helice=(zh0 + zh1) / 2, hz=hz, b_in=b_in, b_out=b_out, servo=sv, cubo_helice=cubo_helice,
                 E=(0.0, yw0 - 2.0, -33.0))   # fim do tubo do braço (embaixo do servo, encostado na parede)
    fixas = [("moldura", moldura), ("servo", servo), ("rolamento", rolamento)]
    gira = [("berço", berco), ("motor", motor), ("hélice", helice), ("braço do servo", braco_servo)]
    return fixas, gira, disco, cotas


def geometria(P):
    g = {}
    L, W, H = P["corpo_L"], P["corpo_W"], P["corpo_H"]
    t = P["corpo_parede"]
    # --- corpo: banheira aberta em cima (a tampa fecha), cantos arredondados em planta ---
    ext = (cq.Workplane("XY").box(L, W, H, centered=(True, True, False)).translate((0, 0, -H))
           .edges("|Z").fillet(P["corpo_raio"]).edges("<Z").chamfer(1.2).val())
    oco = (cq.Workplane("XY").box(L - 2 * t, W - 2 * t, H, centered=(True, True, False)).translate((0, 0, -H + t))
           .edges("|Z").fillet(P["corpo_raio"] - t).val())
    tub = ext.cut(oco).clean()
    # divisórias entre os compartimentos (bateria no meio)
    # baia da bateria: 1,5 mm de folga em cada ponta + 2 mm para deslizar a bateria e acertar o CG (com espuma)
    bx = P["bat"][0] / 2 + 3.5                 # face interna das divisórias
    for s in (+1, -1):
        tub = tub.fuse(B(bx if s > 0 else -bx - t, bx + t if s > 0 else -bx, -W / 2 + t, W / 2 - t, -H, -3.5))
    # janela da bateria embaixo (a escotilha fecha): a bateria sai por ela
    ew, el = P["bat"][1] / 2 + 1.0, bx
    tub = tub.cut(B(-el, el, -ew, ew, -H - 1, -H + t + 0.5))
    z_piso = -H + t
    # ressaltos dos parafusos de mão da escotilha (inserto M3), na frente e atrás da janela
    for s in (+1, -1):
        tub = tub.fuse(C(CZ(3.5, -H, z_piso + 5.0, s * (el + 4.0), 0.0), CZ(2.0, -H - 1, z_piso + 5.1, s * (el + 4.0), 0.0)))
    # patins (apoio no chão): duas barras de lado a lado, embaixo da controladora e do ESC (fora da escotilha)
    xp = el + 20.0
    for s in (+1, -1):
        tub = tub.fuse(B(s * xp - 5.0, s * xp + 5.0, -W / 2 + 3.0, W / 2 - 3.0, -H - P["patim_h"], -H + 1))
    # pinos da controladora (frente) e do ESC (trás): inserto M2, amortecedor
    fcx = bx + t + 2.0 + P["fc"][0] / 2
    escx = -(bx + t + 2.0 + P["esc"][0] / 2)
    for (cx, f) in ((fcx, P["fc_furos"]), (escx, P["esc_furos"])):
        for dx in (-f / 2, f / 2):
            for dy in (-f / 2, f / 2):
                tub = tub.fuse(C(CZ(2.6, z_piso - 0.5, z_piso + 10.0, cx + dx, dy), CZ(1.6, z_piso + 2, z_piso + 10.1, cx + dx, dy)))
    # dobradiças: duas placas por lado, presas na parede, com o furo do pino e o da trava
    yh = P["dobra_y"]; zd0, zd1 = P["dobra_z"]
    for s in (+1, -1):
        for (z0, z1) in ((zd0, zd0 + 5.0), (zd1 - 5.0, zd1)):
            pl = U(B(-6.0, P["trava_dx"], s * (W / 2 - t) if s > 0 else -yh, yh if s > 0 else -(W / 2 - t), z0, z1),
                   CZ(6.0, z0, z1, 0.0, s * yh), CZ(6.0, z0, z1, P["trava_dx"], s * yh))
            pl = C(pl, CZ(1.6, z0 - 1, z1 + 1, 0.0, s * yh), CZ(2.0 if z0 == zd0 else 1.6, z0 - 1, z1 + 1, P["trava_dx"], s * yh))
            tub = tub.fuse(pl)
    # ressaltos da gangorra (inserto M3) na altura do CG, nas laterais, atrás das dobradiças
    for s in (+1, -1):
        bos = CY(4.0, s * (W / 2 - t - 3) if s > 0 else -(W / 2), (W / 2) if s > 0 else -(W / 2 - t - 3), -16.0, P["pino_z"])
        tub = tub.fuse(C(bos, CY(2.0, -W, W, -16.0, P["pino_z"])))
    corpo = tub.clean()
    tampa = (cq.Workplane("XY").box(L, W, P["tampa_t"], centered=(True, True, False))
             .edges("|Z").fillet(P["corpo_raio"]).val())
    # aba de 3 mm por dentro da parede: centra a tampa e endurece a borda
    aba_ext = (cq.Workplane("XY").box(L - 2 * t - 0.4, W - 2 * t - 0.4, 3.0, centered=(True, True, False))
               .translate((0, 0, -3.0)).edges("|Z").fillet(P["corpo_raio"] - t - 0.2).val())
    aba_int = (cq.Workplane("XY").box(L - 2 * t - 2.8, W - 2 * t - 2.8, 3.2, centered=(True, True, False))
               .translate((0, 0, -3.1)).edges("|Z").fillet(P["corpo_raio"] - t - 1.4).val())
    tampa = U(tampa, aba_ext.cut(aba_int))
    tampa = C(tampa, CZ(6.5, -1, 5, 0.0, 0.0))                              # passagem dos fios do GPS/receptor
    escotilha = B(-el - 8, el + 8, -ew - 1.5, ew + 1.5, -H - P["escotilha_t"], -H)
    for s in (+1, -1):
        escotilha = escotilha.cut(CZ(1.7, -H - 5, -H + 1, s * (el + 4.0), 0.0))   # parafusos de mão M3
    # --- conteúdo do corpo ---
    bl, bw, bh = P["bat"]
    bat = B(-bl / 2 + P["bateria_dx"], bl / 2 + P["bateria_dx"], -bw / 2, bw / 2, -H + 1.0, -H + 1.0 + bh)
    zf0 = z_piso + 10.0
    fc = B(fcx - P["fc"][0] / 2, fcx + P["fc"][0] / 2, -P["fc"][1] / 2, P["fc"][1] / 2, zf0, zf0 + P["fc"][2])
    esc = B(escx - P["esc"][0] / 2, escx + P["esc"][0] / 2, -P["esc"][1] / 2, P["esc"][1] / 2, zf0, zf0 + P["esc"][2])
    cap = CY(5.0, -12.0, 12.0, escx, zf0 + P["esc"][2] + 5.5)
    rx = B(fcx - 6.5, fcx + 6.5, -5.5, 5.5, -9.0, -6.0)            # receptor em cima da controladora
    gps = B(-55.0 - 10, -55.0 + 10, -10.0, 10.0, P["tampa_t"], P["tampa_t"] + P["gps"][2])
    # --- braço + cápsula (lado esquerdo; o direito é o espelho) ---
    fix_l, gira_l, disco_l, cc = capsula_local(P)
    a = math.radians(P["braco_ang"])
    y_r = (P["helice_D"] + P["folga_discos"]) / 2               # centro do rotor
    # Braço: articulação (entre as placas) -> luva impressa com alma de tubo de carbono 20 x 18 subindo
    # com o ângulo do braço -> moldura da cápsula. A luva só começa depois das placas da dobradiça.
    zk = (zd0 + 5.0 + zd1 - 5.0) / 2                            # meio da articulação do braço
    d = V(0.0, math.cos(a), math.sin(a))
    S0 = V(0.0, yh + 13.0, zk)                                  # começo da luva
    Ex, Ey, Ez = cc["E"]
    z_R = zk + (y_r + Ey - S0.y) * math.tan(a) - Ez
    R = V(0.0, y_r, z_R)
    E = R + V(Ex, Ey, Ez)
    Lb = (E - S0).Length
    def cil(r, p0, p1):
        return cq.Solid.makeCylinder(r, (p1 - p0).Length, p0, (p1 - p0).normalized())
    luva = cil(P["luva_r"], S0, E + d * 4.0)
    artic = U(CZ(5.8, zd0 + 5.5, zd1 - 5.5, 0.0, yh), CZ(5.8, zd0 + 5.5, zd1 - 5.5, P["trava_dx"], yh),
              B(-5.8, P["trava_dx"], yh, yh + 5.8, zd0 + 5.5, zd1 - 5.5),
              B(-8.0, 8.0, yh, S0.y + 6.0, zd0 + 5.5, zd1 - 5.5))
    moldura_l = [s for (n, s) in fix_l if n == "moldura"][0].translate(R)
    braco = U(artic, luva, moldura_l)
    furo_tubo = cil(P["tubo_D"] / 2 + 0.1, S0 + d * 1.0, E + d * 3.0)
    braco = C(braco, CZ(1.7, zd0, zd1, 0.0, yh), CZ(1.7, zd0, zd1, P["trava_dx"], yh), furo_tubo)
    tubo = C(cil(P["tubo_D"] / 2, S0 + d * 1.0, E + d * 3.0), cil(P["tubo_d"] / 2, S0, E + d * 4.0))
    fixas_braco_l = [("braço", braco), ("tubo do braço", tubo)] + [(n, s.translate(R)) for (n, s) in fix_l if n != "moldura"]
    gira_e = [(n, s.translate(R)) for (n, s) in gira_l]
    disco_e = disco_l.translate(R)
    esp = lambda s: s.mirror("XZ")
    g.update(dict(
        fixas=[("corpo", "impressa", corpo), ("tampa", "impressa", tampa), ("escotilha", "impressa", escotilha),
               ("bateria", "bateria", bat), ("controladora", "eletronica", fc), ("ESC", "eletronica", esc),
               ("capacitor", "eletronica", cap), ("receptor", "eletronica", rx), ("GPS (reserva)", "eletronica", gps)]
              + [(n + " esq.", grp(n), s) for (n, s) in fixas_braco_l]
              + [(n + " dir.", grp(n), esp(s)) for (n, s) in fixas_braco_l],
        gira_e=[(n + " esq.", grp(n), s) for (n, s) in gira_e],
        gira_d=[(n + " dir.", grp(n), esp(s)) for (n, s) in gira_e],
        disco_e=disco_e, disco_d=esp(disco_e), R_e=R, R_d=V(0.0, -y_r, z_R),
        cubo_e=cc["cubo_helice"].translate(R), cubo_d=esp(cc["cubo_helice"].translate(R)), L_tubo=(Lb + 2.0),
        tubo_p0=S0 + d * 1.0, tubo_p1=E + d * 3.0,
        y_r=y_r, z_R=z_R, z_helice=z_R + cc["z_helice"], L_viga=Lb, cotas=cc, fcx=fcx, escx=escx,
        braco_l=fixas_braco_l, gira_l=gira_e, H=H,
    ))
    return g


def grp(n):
    return {"braço": "impressa", "tubo do braço": "mecanismo", "servo": "servo", "rolamento": "mecanismo", "berço": "impressa", "motor": "propulsao",
            "hélice": "propulsao", "braço do servo": "mecanismo"}[n]


# ----------------------------------------------------------------------------
# Massas
# ----------------------------------------------------------------------------
MASSA_FIXA = {  # nome: (massa g, fonte, é estimativa?)
    "bateria": (P["bat_m"], "4 x Molicel P50B (~70 g, lojas) + 20 g de níquel, fios e capa (estimativa)", True),
    "controladora": (P["fc_m"], "Holybro (com placa USB)", False),
    "ESC": (P["esc_m"], "Holybro", False),
    "capacitor": (P["capacitor_m"], "estimativa", True),
    "receptor": (P["rx_m"], "RaceDayQuads", False),
    "GPS (reserva)": (P["gps_m"], "estimativa (GPS M10 pequeno, reserva)", True),
    "servo": (P["servo_m"], "ficha KST", False),
    "rolamento": (P["rol_m"], "estimativa (683ZZ)", True),
    "braço do servo": (P["braco_servo_m"], "RJX (0,5 g inteiro; cortado)", True),
    "motor": (P["motor_m"], "T-Motor (F90 1500KV)", False),
    "hélice": (P["helice_m"], "GetFPV (Gemfan F8041; outra ficha: 7,79 g)", False),
}


def massa_tubo(vol):
    L = vol / (math.pi / 4 * (P["tubo_D"] ** 2 - P["tubo_d"] ** 2))
    return P["tubo_g_por_mm"] * L


def massa_da_peca(nome, grupo, s, vol):
    if grupo == "impressa":
        A = area(s)
        casca = min(vol, A * P["parede"])
        return P["rho_petg"] * (casca + (vol - casca) * P["preenchimento"]), "CAD (PETG, 4 filetes, 30 %)", True
    if nome.startswith("tubo do braço"):
        return massa_tubo(vol), "anúncio (45 g por 50 cm) x comprimento", False
    for k, (m, fonte, est) in MASSA_FIXA.items():
        if nome.startswith(k):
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
                # pá bipá girando: média no tempo em torno de um diâmetro = m·D²/24; em torno do eixo = m·D²/12
                D = P["helice_D"]
                I = [[m * D * D / 24, 0, 0], [0, m * D * D / 24, 0], [0, 0, m * D * D / 12]]
            linhas.append(dict(nome=nome, grupo=grupo, lado=lado, massa_g=m, cg=c, I=I, fonte=fonte, estimativa=est))
    zc = -g["H"] / 2
    for nome, m, c, dims, fonte in (
            ("XT60 e fios de potência", P["fios_potencia_m"], (0, 0, zc), (150, 40, 40), "estimativa"),
            ("cabos de sinal", P["fios_sinal_m"], (0, 0, -10), (120, 60, 20), "estimativa"),
            ("parafusos, insertos e pinos", P["parafusos_m"], (0, 0, -15), (150, 80, 30), "estimativa")):
        a, b, h = dims
        I = [[m * (b * b + h * h) / 12, 0, 0], [0, m * (a * a + h * h) / 12, 0], [0, 0, m * (a * a + b * b) / 12]]
        linhas.append(dict(nome=nome, grupo="miudezas", lado="fixa", massa_g=m, cg=c, I=I, fonte=fonte, estimativa=True))
    for s, lado in ((1, "esq"), (-1, "dir")):          # fios do motor: do berço ao braço (giram em parte; contam fixos)
        m = P["fios_motor_m"]
        linhas.append(dict(nome=f"fios do motor {lado}.", grupo="miudezas", lado="fixa", massa_g=m,
                           cg=(0, s * (g["y_r"] - 25), g["z_R"] - 20), I=[[0.0] * 3 for _ in range(3)],
                           fonte="estimativa (extensão dos fios)", estimativa=True))
    return linhas


def somar(linhas, sel=None, eixo_ref=None):
    ls = [l for l in linhas if sel is None or sel(l)]
    M = sum(l["massa_g"] for l in ls)
    cg = [sum(l["massa_g"] * l["cg"][i] for l in ls) / M for i in range(3)]
    ref = cg if eixo_ref is None else eixo_ref
    It = [[0.0] * 3 for _ in range(3)]
    for l in ls:
        d = [l["cg"][i] - ref[i] for i in range(3)]
        d2 = sum(v * v for v in d)
        for i in range(3):
            for j in range(3):
                It[i][j] += l["I"][i][j] + l["massa_g"] * ((d2 if i == j else 0.0) - d[i] * d[j])
    return M, cg, It


def calcular():
    g = geometria(P)
    linhas = montar_massas(g)
    M, cg, I = somar(linhas)
    return g, linhas, M, cg, I


def ajustar():
    """1º passo: bateria em X para pôr o CG na linha dos rotores; 2º: ressaltos da gangorra na altura do CG."""
    g, linhas, M, cg, I = calcular()
    dx = P["bateria_dx"] - M * cg[0] / P["bat_m"]
    P["bateria_dx"] = round(max(-2.0, min(2.0, dx)), 1)       # a baia deixa a bateria deslizar ±2 mm
    g, linhas, M, cg, I = calcular()
    P["pino_z"] = round(cg[2], 1)
    return calcular()


# ----------------------------------------------------------------------------
# Exportação
# ----------------------------------------------------------------------------
CORES = {"impressa": (0.93, 0.47, 0.13), "servo": (0.78, 0.12, 0.12), "bateria": (0.12, 0.13, 0.15),
         "eletronica": (0.10, 0.42, 0.25), "mecanismo": (0.70, 0.72, 0.75), "propulsao": (0.18, 0.19, 0.21),
         "miudezas": (0.85, 0.75, 0.10)}
COR_ESPECIAL = {"hélice": (0.55, 0.70, 0.95), "controladora": (0.10, 0.30, 0.65), "motor": (0.20, 0.21, 0.24),
                "tampa": (0.96, 0.62, 0.30), "escotilha": (0.80, 0.40, 0.10), "GPS": (0.15, 0.45, 0.30)}


def slug(nome):
    import unicodedata
    s = unicodedata.normalize("NFKD", nome).encode("ascii", "ignore").decode()
    return "_".join(s.lower().replace(".", "").replace("(", "").replace(")", "").split())


def cor(nome, grupo):
    for k, c in COR_ESPECIAL.items():
        if nome.startswith(k):
            return c
    return CORES[grupo]


def caixa(s):
    bb = s.BoundingBox()
    return [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)]


STL = {  # arquivo: (peça, quantidade, rotação para imprimir)
    "corpo": ("corpo", 1, None),
    "tampa": ("tampa", 1, None),
    "escotilha_da_bateria": ("escotilha", 1, None),
    "braco_com_capsula": ("braço esq.", 2, None),        # o direito é o espelho (imprimir espelhado no fatiador)
    "berco_do_motor": ("berço esq.", 2, ((1, 0, 0), 180)),
}


def exportar(g, out):
    import trimesh
    import numpy as np
    os.makedirs(os.path.join(out, "stl"), exist_ok=True)
    asm = cq.Assembly(name="bicoptero_v3")
    for lado, lista in (("fixo", g["fixas"]), ("rotor_esq", g["gira_e"]), ("rotor_dir", g["gira_d"])):
        for (n, gr, s) in lista:
            asm.add(s, name=f"{lado}__{slug(n)}", color=cq.Color(*cor(n, gr)))
    asm.save(os.path.join(out, "bicoptero_v3.step"))
    todas = g["fixas"] + g["gira_e"]
    impressas = []
    for arq, (nome, q, rot) in STL.items():
        s = [s for (n, gr, s) in todas if n.startswith(nome)][0]
        if rot:
            s = s.rotate(V(0, 0, 0), V(*rot[0]), rot[1])
        bb = s.BoundingBox()
        s2 = s.translate(V(-bb.center.x, -bb.center.y, -bb.zmin))
        cq.exporters.export(s2, os.path.join(out, "stl", arq + ".stl"), tolerance=0.02, angularTolerance=0.1)
        cx = caixa(s2)
        impressas.append(dict(arquivo=f"stl/{arq}.stl", quantidade=q, caixa_mm=cx,
                              cabe_na_mesa=max(cx[:2]) <= 220 and cx[2] <= 250))
    cena = trimesh.Scene()
    to_gl = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)
    cena.graph.update(frame_to="bicoptero", frame_from=cena.graph.base_frame, matrix=to_gl)
    # cada rotor fica num nó com origem no próprio eixo de inclinação: o visualizador gira o nó e pronto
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
    cena.export(os.path.join(out, "bicoptero_v3.glb"))
    return impressas


def main(out, exportar_arquivos=True):
    os.makedirs(out, exist_ok=True)
    g, linhas, M, cg, I = ajustar()
    k = 1e-9
    lado_e = lambda l: l["lado"] == "esq"
    Mr, cgr, _ = somar(linhas, lado_e)
    R = g["R_e"]
    _, _, Ir_eixo = somar(linhas, lado_e, eixo_ref=[R.x, cgr[1], R.z])
    # braço do empuxo: o empuxo passa pelo eixo de inclinação (z_R); a massa que gira inclina junto
    H_eixo = g["z_R"] - cg[2]
    braco = H_eixo + 2 * Mr * (cgr[2] - g["z_R"]) / M
    grupos = {}
    for l in linhas:
        grupos[l["grupo"]] = grupos.get(l["grupo"], 0.0) + l["massa_g"]
    bb = cq.Compound.makeCompound([s for (_, _, s) in g["fixas"] + g["gira_e"] + g["gira_d"]]).BoundingBox()
    impressas = exportar(g, out) if exportar_arquivos else []
    r = dict(
        versao="CAD v3 (15/12/2026): V, servo na ponta, hélice 8\", Li-ion 4S1P",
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
        viga_do_braco_mm=round(g["L_viga"], 1),
        parte_que_gira={"massa_g": round(Mr, 1), "cg_mm": [round(v, 1) for v in cgr],
                        "cg_acima_do_eixo_mm": round(cgr[2] - g["z_R"], 1), "Im_eixo_kgm2": Ir_eixo[1][1] * k},
        bateria_dx_mm=P["bateria_dx"], pino_gangorra_z_mm=P["pino_z"],
        massa_por_grupo_g={k2: round(v, 1) for k2, v in grupos.items()},
        pecas=[dict(id=slug(l["nome"]), nome=l["nome"], grupo=l["grupo"], massa_g=round(l["massa_g"], 2), fonte=l["fonte"],
                    estimativa=l["estimativa"], cg_mm=[round(v, 1) for v in l["cg"]]) for l in linhas],
        impressas=impressas,
        parametros={k2: v for k2, v in P.items()},
    )
    with open(os.path.join(out, "massas_v3.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    return r, g, linhas


if __name__ == "__main__":
    r, _, _ = main(sys.argv[1] if len(sys.argv) > 1 else "saida")
    print(json.dumps({k: v for k, v in r.items() if k not in ("pecas", "parametros")}, ensure_ascii=False, indent=1))
