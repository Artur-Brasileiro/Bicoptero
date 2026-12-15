"""
Bicóptero de rotores inclináveis: CAD paramétrico (CadQuery), versão 2.

v2 (15/12/2026): braço fixo de carbono 20 x 18 mm com eixo 12 x 10 mm girando por dentro
(rolamentos 6701ZZ nas pontas do braço), bateria deitada no sentido do voo, corpo estreito
e chanfrado com a controladora dentro, motores mais perto do corpo.
v2.1 (15/12/2026): preparado para um tiltrotor no futuro (fora do mestrado): segundo cubo com os
furos do disco girados 32,5°; folgas e fio do motor conferidos em todo o curso do servo.
v2.2 (15/12/2026): sem trem de pouso. A bateria fica numa gaiola (placa + colunas + patim) e o patim
é o apoio no chão; bateria 45 mm abaixo do corpo (espaçadores de 30, 45 ou 60 mm). Os pinos da
gangorra vão numa peça de teste separada.
v2.3 (15/12/2026): checagem das medidas e da montagem. Servo e controladora com as medidas dos desenhos
oficiais (KST e Holybro); corpo de 27 mm de altura (a controladora não cabia); braço de alumínio KST 25T
no lugar de um disco que não existe para esse estriado; a bateria fica sobre o patim, e o patim pendura
em 4 pilares de tubo de carbono 12 x 10 (os espaçadores da v2.2 não tinham onde pôr o parafuso, e a
bateria pendurada vibraria em ~215 Hz, dentro da faixa de rotação dos motores).
A v1 está em cad/v1/.

Gera: STEP do conjunto, STL das peças impressas, GLB/glTF para o visualizador 3D
da página e massas.json (massa, centro de gravidade, inércias e folgas).

Uso:  python bicoptero_cad.py PASTA_DE_SAIDA

Unidades: mm e g. Eixos: X para a frente, Y para a esquerda, Z para cima.
Origem: sobre o eixo de inclinação, no meio entre os dois servos.
Inclinação positiva = empuxo para a frente (rotação positiva em torno de +Y).

Toda medida tem fonte ou está marcada como ESTIMATIVA (conferir com a peça na mão).
"""
import json, math, os, sys
import cadquery as cq
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

V = cq.Vector

# ----------------------------------------------------------------------------
# Parâmetros
# ----------------------------------------------------------------------------
P = dict(
    # Servo KST DS215MG V8.0. Medidas do desenho oficial da KST ("DS215MG V8.0 Technical Specification",
    # conferido em 15/12/2026): carcaça 23 x 12 x 27,5 mm, 20 g, estriado 25T de 5 mm.
    servo_L=23.0, servo_W=12.0, servo_H=27.5, servo_m=20.0,
    servo_costas_y=1.0,            # folga entre as costas dos dois servos
    servo_eixo_do_topo=5.8,        # KST: eixo de saída a 5,8 mm da ponta da carcaça
    servo_estria_h=3.5,            # KST: o estriado sai 3,5 mm da carcaça
    orelha_vao=32.0,               # KST: comprimento total com as orelhas
    orelha_furos=28.0,             # KST: distância entre os furos das duas orelhas
    orelha_furos_x=7.0,            # KST: 2 furos de 2,5 mm em cada orelha, 7 mm entre eles
    orelha_y=19.9,                 # KST: face de cima da orelha 6,4 mm abaixo do topo (27,5 − 6,4 − 1,2)
    orelha_t=1.2,                  # KST: espessura da orelha
    # Braço do servo: alumínio para o estriado KST 25T de 5 mm (RJX "KST 25T-5", 0,5 g, 25 mm, 5 furos de
    # 1,5 mm), cortado no raio de 10 mm. Os braços "25T" comuns são de servo padrão (estriado de ~5,9 mm)
    # e NÃO servem. Forma do braço: ESTIMATIVA (cubo Ø8 x 4,4 mm, braço de 2 mm afinando de 6,3 mm);
    # o cubo impresso tem um bolsão com a forma do braço: imprimir só com o braço na mão.
    braco_servo_m=0.4, braco_servo_furos=(6.3, 9.0),
    # Curso do servo: ±70°, pulso 800–2200 µs (fichas de loja do DS215MG; conferir com o encoder).
    # Estriado 25T: um dente = 14,4°. O disco entra no estriado no dente mais perto do ângulo pedido,
    # então sobra um erro de até ±7,2° que se corrige no TRIM do ArduPilot.
    servo_curso=70.0, servo_dentes=25,
    # Tiltrotor (futuro, fora do mestrado): um segundo cubo, com os furos do disco e a janela dos fios
    # girados 32,5°. Com ele o centro do servo deixa o rotor 32,5° à frente e o curso vai de −37,5° a
    # +102,5° (cobre −25° a +90° com 12,5° de sobra de cada lado). O resto do drone não muda.
    tilt_desloc=32.5,
    # Janela dos fios do motor: no meio do curso de uso (embaixo do cubo, no mestrado)
    janela_ang=0.0,
    # Rolamento 6701ZZ (12 x 18 x 4 mm; 3 g segundo Kugellager-Express e Enduro)
    rol_d=12.0, rol_D=18.0, rol_B=4.0, rol_m=3.0,
    rol_ombro_r=6.8,               # ESTIMATIVA: encosto só no anel interno (diâmetro 13,6 mm)
    # Braço fixo: tubo de carbono 20 x 18 mm (o rolamento entra justo no furo de 18 mm)
    braco_D=20.0, braco_d=18.0,
    # Eixo que gira: tubo de carbono 12 x 10 mm (entra justo no furo de 12 mm do rolamento)
    eixo_D=12.0, eixo_d=10.0,
    # massa dos tubos: anúncios da aerokitsbrasil (Mercado Livre): 20 x 18 x 500 = 45 g; 12 x 10 x 500 = 26 g
    braco_g_por_mm=45.0 / 500, eixo_g_por_mm=26.0 / 500,
    # Motor iFlight XING2 2506 1500KV (iFlight: φ31,7 x 19,6 mm, 38,2 g, eixo 5 mm, 16x16 M3)
    motor_D=31.7, motor_h=19.6, motor_m=38.2, motor_eixo_h=15.0,
    # Hélice T-Motor T6143 (6,1", furo 5 mm, 6,5 g segundo a GetFPV)
    helice_D=6.1 * 25.4, helice_m=6.5,
    # da ponta da hélice até a lateral do drone: 10 mm para o poste da gangorra + 10 mm de folga
    folga_helice_lateral=20.0,
    # Eletrônica
    # Kakute H743-Wing (desenho de dimensões da Holybro, conferido em 15/12/2026): 45 x 30 mm, pilha de 14,6 mm
    # (a ficha diz 13,5), furos de 2,2 mm em quadrado de 25 x 25 mm no centro da placa; 28 g com a placa USB
    fc=(45.0, 30.0, 14.6), fc_m=28.0, fc_furos=25.0,
    apoio_h=5.0,                   # pinos da controladora e do ESC: inserto M2 + amortecedor de silicone
    esc=(38.0, 46.6, 6.0), esc_m=15.6,          # Tekko32 F4 4in1 Mini 50A (Holybro)
    rx=(11.0, 13.0, 3.0), rx_m=0.55,            # RadioMaster RP2 V2 (antena cerâmica)
    bat=(76.0, 36.0, 33.0), bat_m=174.0,        # CNHL Black V2 4S 1500 (36x33x76 mm, 174 g), deitada ao longo de X
    capacitor_m=5.0,                            # ESTIMATIVA (1000 µF 35 V, vem com o ESC; vai deitado em cima do ESC)
    # Miudezas (ESTIMATIVAS)
    fios_potencia_m=12.0,          # XT60, fios da bateria e do ESC
    fios_motor_m=3.0,              # por lado, dentro do eixo (gira junto)
    fios_sinal_m=4.0,              # cabos dos servos e do receptor
    parafusos_m=18.0,              # v2.3: + 4 M3 x 35, 8 insertos M3, 8 insertos M2 e os M2 das orelhas
    # Impressão (PETG): densidade 1,27 g/cm³; 4 filetes de 0,4 mm; preenchimento 30 %
    rho_petg=1.27e-3, parede=1.6, preenchimento=0.30,
    # Corpo: casca de 1,2 mm (3 filetes), chanfro de 45° de 2 mm embaixo. 27 mm de altura (v2.3; era 19,2): a
    # controladora tem 14,6 mm e precisa de pinos de 5 mm embaixo e ~6 mm em cima para os cabos.
    corpo_parede=1.2, corpo_chanfro=2.0, corpo_h=27.0,   # chanfro de 2 mm: os pilares da frente apoiam no fundo plano
    # Ajustes calculados no 2º passo
    # Altura da bateria: os níveis 30, 45 e 60 mm são as mesmas alturas da v2.2 (medidas abaixo do fundo do
    # corpo da v2.2, z = -42,2); o corpo da v2.3 é mais fundo, então o vão até ele ficou menor.
    bateria_desce=45.0, bateria_ref_z=-42.2,
    # Gaiola da bateria (v2.3): a bateria fica deitada no patim, sobre uma espuma de 2 mm, presa por duas fitas.
    # 4 pilares de tubo de carbono 12 x 10 mm ligam o patim ao corpo, na frente e atrás da bateria (nada
    # encosta nas laterais dela, que podem variar). Cada pilar tem um tampão impresso colado em cada ponta,
    # com inserto M3: em cima, o parafuso que prende a viga no corpo desce pela torre e entra no pilar; embaixo,
    # um M3 x 8 entra por baixo do patim. Trocar a altura da bateria = trocar os 4 pilares.
    pilar_D=12.0, pilar_d=10.0, pilar_g_por_mm=26.0 / 500, pilar_frente_y=7.0, pilar_tras_y=10.0,
    espuma=2.0, folga_bateria_x=2.5,
    patim_x=60.0, patim_y=43.0,
    bateria_dx=0.0, pino_z=-38.0,
)

R_PROP = P["helice_D"] / 2


# ----------------------------------------------------------------------------
# Primitivas
# ----------------------------------------------------------------------------
def B(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, pnt=V(x0, y0, z0))


def RB(x0, x1, y0, y1, z0, z1, r, eixo="Z"):
    """caixa com as arestas paralelas ao eixo arredondadas"""
    w = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0)
    if r > 0:
        w = w.edges("|" + eixo).fillet(r)
    return w.val().translate(V((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def CY(r, y0, y1, x=0.0, z=0.0):
    return cq.Solid.makeCylinder(r, y1 - y0, pnt=V(x, y0, z), dir=V(0, 1, 0))


def CZ(r, z0, z1, x=0.0, y=0.0):
    return cq.Solid.makeCylinder(r, z1 - z0, pnt=V(x, y, z0), dir=V(0, 0, 1))


def CX(r, x0, x1, y=0.0, z=0.0):
    return cq.Solid.makeCylinder(r, x1 - x0, pnt=V(x0, y, z), dir=V(1, 0, 0))


def prisma_xz(pts, y0, y1):
    """polígono no plano XZ (pontos (x, z)) extrudado de y0 a y1"""
    s = cq.Workplane("XY").polyline(pts).close().extrude(y1 - y0).val()
    s = s.rotate(V(0, 0, 0), V(1, 0, 0), 90)       # (x, y, z) -> (x, -z, y)
    return s.translate(V(0, y1, 0))


def uniao(*ss):
    s = ss[0]
    for o in ss[1:]:
        s = s.fuse(o)
    return s.clean()


def corta(s, *cs):
    for c in cs:
        s = s.cut(c)
    return s.clean()


def espelha_y(s):
    return s.mirror("XZ")


def contorno():
    """planta do corpo (XY): bico redondo na frente, laterais retas, cauda afinando"""
    return (cq.Workplane("XY").moveTo(32, 28).threePointArc((60, 0), (32, -28)).lineTo(-34, -28)
            .lineTo(-62, -10).threePointArc((-67, 0), (-62, 10)).lineTo(-34, 28).close())


def corpo_casca(z0, z1, P):
    t, c = P["corpo_parede"], P["corpo_chanfro"]
    fora = contorno().extrude(z1 - z0).edges("<Z").chamfer(c).val()
    # chanfro de dentro paralelo ao de fora (parede de t mm também no chanfro)
    c_in = c - 2 * t + t * math.sqrt(2)
    dentro = contorno().offset2D(-t).extrude(z1 - z0).edges("<Z").chamfer(c_in).val().translate(V(0, 0, t))
    dentro = dentro.translate(V(0, 0, z0))
    return fora.translate(V(0, 0, z0)).cut(dentro).clean(), dentro


# ----------------------------------------------------------------------------
# Geometria (lado esquerdo, +Y; o direito é o espelho)
# ----------------------------------------------------------------------------
def geometria(P):
    g = {}
    L, W, H = P["servo_L"], P["servo_W"], P["servo_H"]
    y_costas = P["servo_costas_y"]
    y_topo = y_costas + H                         # face do servo de onde sai o eixo
    z_topo = P["servo_eixo_do_topo"]              # ponta da carcaça acima do eixo
    z_base = z_topo - L
    z_c = (z_topo + z_base) / 2
    y_estria = y_topo + P["servo_estria_h"]
    y_or = y_costas + P["orelha_y"]
    zd0, zd1 = -23.0, -21.8                       # convés (fundo da viga = tampa do corpo)
    zc0 = zd0 - P["corpo_h"]                      # fundo do corpo
    # pilares da gaiola da bateria (tubo de carbono), na frente e atrás da bateria; a posição acompanha a
    # bateria (que anda em X para pôr o CG embaixo do eixo). Os parafusos que prendem a viga no corpo
    # descem por torres nessas posições e entram no tampão de cima de cada pilar.
    rp = P["pilar_D"] / 2
    bx_, by_, bz_ = P["bat"]
    xf = P["bateria_dx"] + bx_ / 2 + P["espuma"] + rp
    xr = P["bateria_dx"] - bx_ / 2 - P["folga_bateria_x"] - rp
    pilares = [(xf, P["pilar_frente_y"]), (xf, -P["pilar_frente_y"]), (xr, P["pilar_tras_y"]), (xr, -P["pilar_tras_y"])]
    lados = [(4.0, 25.0), (4.0, -25.0)]           # dois parafusos curtos nas laterais (como antes)
    g["pilares_xy"] = pilares

    # trem de pouso: placa em y 40..43 (a face de fora é a lateral do drone)
    y_t0, y_t1 = 40.0, 43.0
    # braço de alumínio do servo: cubo de 4,4 mm encaixado no estriado; a placa do braço (2 mm) fica na face
    # de fora e entra num bolsão de 2,2 mm do cubo impresso (o torque passa pela forma, não pelos parafusos)
    Y = dict(braco_servo0=y_topo + 0.5)
    Y["braco_servo1"] = Y["braco_servo0"] + 4.4
    Y["cubo0"] = Y["braco_servo1"] - 2.2
    Y["cubo_flange1"] = Y["cubo0"] + 5.0
    Y["cubo_janela1"] = Y["cubo_flange1"] + 4.0
    Y["eixo0"] = Y["cubo_janela1"]
    Y["cubo1"] = 46.0
    Y["tubo0"] = Y["rol_in0"] = Y["soquete0"] = 46.0
    Y["rol_in1"] = Y["rol_in0"] + P["rol_B"]
    Y["soquete1"] = 62.0
    y_m = math.ceil(y_t1 + P["folga_helice_lateral"] + R_PROP)
    Y["motor"] = y_m
    Y["tubo1"] = Y["rol_out1"] = y_m - 16.5      # ponta do braço logo antes do prato do motor (r = 15 mm)
    Y["rol_out0"] = Y["rol_out1"] - P["rol_B"]
    Y["suporte0"] = Y["tubo1"]
    Y["eixo1"] = y_m + 8.0
    Y["suporte1"] = y_m + 13.0
    g["Y"] = Y

    # ----------------------------- partes fixas -----------------------------
    # servo (comprado)
    servo = uniao(
        RB(-W / 2, W / 2, y_costas, y_topo, z_base, z_topo, 1.0, "Y"),
        B(-W / 2 + 0.5, W / 2 - 0.5, y_or, y_or + P["orelha_t"],
          z_c - P["orelha_vao"] / 2, z_c + P["orelha_vao"] / 2),
        CY(2.6, y_topo, y_estria),
    )
    fx_or = P["orelha_furos_x"] / 2
    servo = corta(servo, *[CY(1.25, y_or - 0.1, y_or + P["orelha_t"] + 0.1, sx * fx_or, z_c + s * P["orelha_furos"] / 2)
                           for s in (-1, 1) for sx in (-1, 1)])

    # viga do eixo (impressa, uma peça, imprime deitada sobre o convés, sem suporte):
    # convés (tampa do corpo) + berço aberto em cima para os dois servos + pontes em U até os
    # soquetes que apertam os braços de carbono
    rs = P["braco_D"] / 2 + 0.05                  # furo do soquete
    pecas = [
        contorno().extrude(zd1 - zd0).val().translate(V(0, 0, zd0)),         # convés
        B(-W / 2 - 2.15, W / 2 + 2.15, -y_or, y_or, zd0, z_topo + 0.15),     # berço
        *[CZ(2.5, zd0, z_topo + 0.15, sx * 10.5, sy * 14) for sx in (1, -1) for sy in (1, -1)],  # torres da tampa
    ]
    cortes = [B(-W / 2 - 0.15, W / 2 + 0.15, -y_or - 0.1, y_or + 0.1, z_base - 0.15, z_topo + 1.0),  # berço
              B(9, 12, -3, 3, zd0 - 1, zd1 + 1)]                                   # cabo do receptor
    cortes += [CZ(1.1, 0, z_topo + 0.5, sx * 10.5, sy * 14) for sx in (1, -1) for sy in (1, -1)]   # M2,5 da tampa
    cortes += [CZ(1.7, zd0 - 1, -18, x, y) for (x, y) in pilares + lados]   # M3 da viga no corpo
    for s in (1, -1):
        def yy(a, b):
            return (min(s * a, s * b), max(s * a, s * b))
        pecas += [
            B(-14, 14, *yy(y_or, Y["soquete0"] + 2), zd0, -20.6),                 # piso da ponte
            B(12, 14, *yy(y_or, Y["soquete0"] + 1), zd0, -4.0),                    # paredes da ponte
            B(-14, -12, *yy(y_or, Y["soquete0"] + 1), zd0, -4.0),
            prisma_xz([(-12.5, zd0), (12.5, zd0), (12.5, 0), (-12.5, 0)], *yy(Y["soquete0"], Y["soquete1"])),
            CY(12.5, *yy(Y["soquete0"], Y["soquete1"])),                           # soquete (lápide)
            B(-20, -11, *yy(Y["soquete0"] + 2, Y["soquete1"] - 2), zd0, 5.0),     # orelhas da braçadeira
        ]
        cortes += [
            CY(rs, *yy(Y["soquete0"] - 0.1, Y["soquete1"] + 0.1)),                 # furo do braço
            prisma_xz([(-7.1, 7.1), (7.1, 7.1), (3.2, 11.0), (-3.2, 11.0)],
                      *yy(Y["soquete0"] - 0.1, Y["soquete1"] + 0.1)),             # gota: imprime sem suporte
            prisma_xz([(-8.5, -21.0), (8.5, -21.0), (0, -11.8)], *yy(Y["soquete0"] + 1.5, Y["soquete1"] - 1.5)),  # alívio em V
            B(-21, -8, *yy(Y["soquete0"] - 0.1, Y["soquete1"] + 0.1), -0.6, 0.6),  # fenda da braçadeira
            CZ(1.6, -6, 6, -16, s * (Y["soquete0"] + 4.0)), CZ(1.6, -6, 6, -16, s * (Y["soquete1"] - 4.0)),  # M3
            CZ(3.2, 4.0, 6, -16, s * (Y["soquete0"] + 4.0)), CZ(3.2, 4.0, 6, -16, s * (Y["soquete1"] - 4.0)),  # cabeça
            B(-6.6, 6.6, *yy(y_or - 0.1, y_or + 2.5), zd1, -18.5),                 # rebaixo das orelhas
            B(-3, 3, *yy(3, 12), zd0 - 1, z_base + 0.5),                           # cabos do servo
            B(-11.6, -7, *yy(23, 27), zd0 - 1, -18),                               # fios do motor (do corpo à ponte)
            CZ(1.7, zd0 - 1, -18, 10, s * 39.5), CZ(1.7, zd0 - 1, -18, -10, s * 39.5),   # M3 do trem de pouso
            RB(11, 15, *yy(26, 43), -18, -8, 3.0, "X"), RB(-15, -11, *yy(26, 43), -18, -8, 3.0, "X"),  # janelas
            *[CY(0.8, *yy(y_or - 8, y_or + 0.5), sx * fx_or, z_c - P["orelha_furos"] / 2) for sx in (-1, 1)],  # parafusos de baixo das orelhas (M2)
        ]
    viga = corta(uniao(*pecas), *cortes)

    # tampa dos servos (impressa): segura os servos por cima, recebe os parafusos de cima das orelhas
    # e leva o receptor
    tampa = uniao(RB(-13, 13, -y_or, y_or, z_topo + 0.2, z_topo + 2.7, 3.0),
                  B(-W / 2 - 2.15, W / 2 + 2.15, y_or - 5, y_or, z_topo + 0.2, 12.0),     # blocos de 5 mm: os M2 de
                  B(-W / 2 - 2.15, W / 2 + 2.15, -y_or, -y_or + 5, z_topo + 0.2, 12.0))  # cima das orelhas entram 5 mm
    tampa = corta(tampa, *[CZ(1.3, z_topo, 13, sx * 10.5, sy * 14) for sx in (1, -1) for sy in (1, -1)],
                  *[CY(0.8, y_or - 8, y_or + 0.5, sx * fx_or, z_c + P["orelha_furos"] / 2) for sx in (-1, 1)],
                  *[CY(0.8, -y_or - 0.5, -y_or + 8, sx * fx_or, z_c + P["orelha_furos"] / 2) for sx in (-1, 1)],
                  RB(-7, 7, -16, -8, z_topo, 13, 2.0), RB(-7, 7, 8, 16, z_topo, 13, 2.0))

    # corpo (impresso): casca estreita com bico redondo e cauda fina; guarda a controladora (frente)
    # e o ESC (trás); a viga fecha por cima
    corpo, oco = corpo_casca(zc0, zd0, P)
    fl = zc0 + P["corpo_parede"]                      # face de cima do piso
    # torres dos parafusos (cortadas pelo lado de dentro da casca): 4 nos pilares da bateria (o M3 atravessa
    # a torre inteira e desce até o pilar) e 2 nas laterais (M3 curto, autoatarraxante)
    torres = [CZ(3.5, zc0, zd0, x, y).intersect(oco) for (x, y) in pilares] + \
             [CZ(3.0, zc0, zd0, x, y).intersect(oco) for (x, y) in lados]
    # assento de cada pilar: disco de 4 mm no piso, por dentro, para o tubo não apoiar só no piso de 1,2 mm
    assentos = [CZ(rp + 2.0, zc0, fl + 4.0, x, y).intersect(oco) for (x, y) in pilares]
    fc_x0 = 1.0
    fx, fy, fz = P["fc"]
    ex, ey, ez = P["esc"]
    esc_x0 = -38.0
    zap = fl + P["apoio_h"]                           # topo dos pinos (onde apoiam a controladora e o ESC)
    fcx = fc_x0 + fx / 2
    furos_fc = [(fcx + sx * P["fc_furos"] / 2, sy * P["fc_furos"] / 2) for sx in (1, -1) for sy in (1, -1)]
    furos_esc = [(esc_x0 + ex / 2 + sx * 10, sy * 10) for sx in (1, -1) for sy in (1, -1)]   # 20 x 20 (Holybro)
    apoios = [CZ(2.8, zc0 + 0.5, zap, x, y) for (x, y) in furos_fc + furos_esc]
    corpo = uniao(corpo, *torres, *assentos, *apoios)
    corpo = corta(corpo,
                  *[CZ(1.25, zd0 - 10, zd0 + 1, x, y) for (x, y) in lados],                 # M3 autoatarraxante
                  *[CZ(1.7, zc0 - 1, zd0 + 1, x, y) for (x, y) in pilares],                # M3 passante
                  *[CZ(1.6, zap - 4.0, zap + 1, x, y) for (x, y) in furos_fc + furos_esc],  # inserto M2 (3,2 mm)
                  B(-75, -60, -4.5, 4.5, fl + 3, fl + 12.5),                                # saída do XT60
                  B(fc_x0 + 14, fc_x0 + 28, 24, 30, zap + 2, zap + 9))                      # placa USB da controladora (a conferir)

    # gaiola da bateria (v2.3): bateria sobre o patim, com espuma, presa por duas fitas; 4 pilares de carbono
    # até o corpo. O patim é o apoio no chão: o drone pousa nele, nunca na bateria (LiPo amassada pode pegar fogo).
    bx, by, bz = P["bat"]
    dx = P["bateria_dx"]
    z_bat1 = P["bateria_ref_z"] - P["bateria_desce"] - 3.0   # topo da bateria (mesmas alturas da v2.2)
    z_bat0 = z_bat1 - bz                                     # fundo da bateria
    bateria = RB(-bx / 2 + dx, bx / 2 + dx, -by / 2, by / 2, z_bat0, z_bat1, 3.0, "X")
    # patim: bandeja de 2,5 mm embaixo da bateria (as fitas passam num vão de 1,5 mm entre ela e o chão) e
    # moldura de 120 x 86 mm no chão (a mesma área de apoio da v2), ligadas por travessas. Assentos de 2 mm
    # recebem os pilares; o M3 x 8 de cada pilar entra por baixo, com a cabeça num rebaixo.
    zb1 = z_bat0 - P["espuma"]                               # face de cima da bandeja
    zb0 = zb1 - 2.5
    z_pe = zb0 - 1.5                                         # chão
    PX, PY = P["patim_x"], P["patim_y"]
    zp_ = zb1 + 2.0                                          # pé dos pilares
    bandeja = corta(RB(xr - rp - 3, xf + rp + 3, -21.5, 21.5, zb0, zb1, 4.0),
                    *[B(dx + sx * 20 - 10.5, dx + sx * 20 + 10.5, sy * 19.0 - 1.25, sy * 19.0 + 1.25, zb0 - 1, zb1 + 1)
                      for sx in (1, -1) for sy in (1, -1)],                                   # fendas das fitas
                    *[RB(dx + a, dx + b, -12, 12, zb0 - 1, zb1 + 1, 3.0) for (a, b) in ((-32, -24), (-12, 12), (24, 32))])  # alívios
    # moldura leve (5 x 3,5 mm): só faz a área de apoio no chão; quem leva a carga são as travessas e a bandeja
    moldura = corta(RB(-PX, PX, -PY, PY, z_pe, z_pe + 3.5, 6.0), RB(-PX + 5, PX - 5, -PY + 5, PY - 5, z_pe - 1, z_pe + 5, 3.0))
    travessas = [B(x - 3, x + 3, -PY + 3, PY - 3, z_pe, zb1) for x in (xr, xf)]
    patim = uniao(bandeja, moldura, *travessas, *[CZ(rp + 1.5, zb0, zp_, x, y) for (x, y) in pilares])
    patim = corta(patim, *[CZ(1.7, z_pe - 1, zp_ + 1, x, y) for (x, y) in pilares],
                  *[CZ(3.2, z_pe - 1, zb0 + 1.0, x, y) for (x, y) in pilares])              # rebaixo da cabeça
    # pilares (tubo de carbono 12 x 10, comprado e cortado) com os tampões impressos (inserto M3) nas pontas
    L_pilar = zc0 - zp_
    pilar_tubo = lambda x, y: corta(CZ(rp, zp_, zc0, x, y), CZ(P["pilar_d"] / 2, zp_ - 1, zc0 + 1, x, y))
    tampao = lambda z0, z1, x, y: corta(CZ(P["pilar_d"] / 2 - 0.05, z0, z1, x, y), CZ(2.0, z0 - 1, z1 + 1, x, y))
    g["L_pilar"] = L_pilar
    g["vao_corpo_bateria"] = zc0 - z_bat1
    g["tampao_modelo"] = tampao(0.0, 8.0, 0.0, 0.0)


    # suporte da gangorra (peça só de teste, não voa): aparafusa nos furos M3 embaixo da ponte, onde ficava o
    # trem de pouso da v2, e leva a bucha do pino da gangorra na altura do CG
    pz = P["pino_z"]
    def suporte_g(y0, y1):
        alma = prisma_xz([(-7, -26), (7, -26), (7, pz - 8), (-7, pz - 8)], y0, y1)
        return uniao(alma, B(-14, 14, 36, y1, -26, zd0),                # sapata que aparafusa na ponte
                     CY(6.0, 36, y1, 0, pz))                            # bucha do pino da gangorra
    g["suporte_gangorra"] = corta(suporte_g(y_t0, y_t1), CZ(1.7, -28, -22, 10, 39.5), CZ(1.7, -28, -22, -10, 39.5),
                                  CY(2.6, 35, y_t1 + 1, 0, pz))

    # eletrônica (comprada)
    zfc = zap
    fc = RB(fc_x0, fc_x0 + fx, -fy / 2, fy / 2, zfc, zfc + fz, 2.0)
    esc = RB(esc_x0, esc_x0 + ex, -ey / 2, ey / 2, zap, zap + ez, 2.0)
    rx_, ry_, rz_ = P["rx"]
    rx = B(-rx_ / 2, rx_ / 2, -ry_ / 2, ry_ / 2, z_topo + 2.7, z_topo + 2.7 + rz_)
    capacitor = CX(5.0, -30, -12, 14.0, zap + ez + 5.5)        # deitado em cima do ESC, nos fios da bateria
    xt60 = B(-74, -58, -4, 4, fl + 3.3, fl + 11.3)

    # rolamentos (anel de fora preso no braço)
    rol = [corta(CY(P["rol_D"] / 2, a, b), CY(P["rol_d"] / 2, a - 1, b + 1))
           for (a, b) in ((Y["rol_in0"], Y["rol_in1"]), (Y["rol_out0"], Y["rol_out1"]))]
    # braço fixo (tubo de carbono 20 x 18), do soquete até a ponta, com um rolamento em cada ponta
    braco = corta(CY(P["braco_D"] / 2, Y["tubo0"], Y["tubo1"]), CY(P["braco_d"] / 2, Y["tubo0"] - 1, Y["tubo1"] + 1))

    # --------------------------- parte que gira -----------------------------
    ha0, ha1 = Y["braco_servo0"], Y["braco_servo1"]
    trap = lambda f: [(-3.15 - f, -f), (3.15 + f, -f), (2.45 + f, 10.0 + f), (-2.45 - f, 10.0 + f)]   # ESTIMATIVA
    braco_servo = corta(uniao(CY(4.0, ha0, ha1), prisma_xz(trap(0.0), ha1 - 2.0, ha1)),
                        CY(1.3, ha0 - 1, ha1 + 1),
                        *[CY(0.75, ha1 - 3, ha1 + 1, 0, r) for r in P["braco_servo_furos"]])
    re = P["eixo_D"] / 2 + 0.05
    y_pino = (Y["eixo0"] + Y["cubo1"] - 1.0) / 2
    def fazer_cubo(desloc):
        """desloc = 0: cubo do mestrado (centro do servo = rotor vertical).
        desloc > 0: cubo do tiltrotor: bolsão do braço e janela girados −desloc em relação ao pino;
        o centro do servo fica com o rotor desloc graus à frente e a janela continua no meio do curso."""
        c = uniao(CY(10.5, Y["cubo0"], Y["cubo_flange1"]),
                  CY(9.0, Y["cubo_flange1"], Y["cubo_janela1"]),
                  CY(8.5, Y["cubo_janela1"], Y["cubo1"] - 1.0),
                  CY(P["rol_ombro_r"], Y["cubo1"] - 1.0, Y["cubo1"]))
        bolsao = uniao(CY(4.3, Y["cubo0"] - 0.1, ha1), prisma_xz(trap(0.15), Y["cubo0"] - 0.1, ha1),
                       *[CY(0.55, ha1 - 0.1, Y["cubo_flange1"] + 0.1, 0, r) for r in P["braco_servo_furos"]])  # M1,4
        return corta(c,
                     CY(re, Y["eixo0"], Y["cubo1"] + 0.1),
                     CY(6.5, Y["cubo_flange1"], Y["cubo_janela1"]),
                     inclinar(B(-3.0, 3.0, Y["cubo_flange1"] + 0.6, Y["cubo_janela1"] - 0.6, -10, 10),
                              P["janela_ang"] - desloc),                                    # janela dos fios
                     CY(2.3, Y["cubo0"] - 0.1, Y["cubo_flange1"]),                            # cabeça do parafuso do servo
                     inclinar(bolsao, -desloc),                                               # bolsão do braço
                     CZ(1.0, -10, 10, 0, y_pino))                                             # pino vertical
    cubo = fazer_cubo(0.0)
    g["cubo_tiltrotor"] = fazer_cubo(P["tilt_desloc"])
    eixo = corta(CY(P["eixo_D"] / 2, Y["eixo0"], Y["eixo1"]),
                 CY(P["eixo_d"] / 2, Y["eixo0"] - 1, Y["eixo1"] + 1),
                 CZ(1.0, -7, 7, 0, y_pino))

    # suporte do motor (impresso): abraçadeira no eixo + prato do motor; encosta no anel interno do rolamento
    zp0 = P["eixo_D"] / 2 + 0.8                   # 0,8 mm de plástico entre o eixo e o prato: motor o mais baixo possível
    s0 = Y["suporte0"]
    suporte = uniao(CY(P["rol_ombro_r"], s0, s0 + 1.0),
                    RB(-8.0, 8.0, s0 + 1.0, Y["suporte1"], -12, zp0 + 0.5, 3.0, "Y"),
                    CZ(15.0, zp0, zp0 + 3.0, 0, y_m))
    furos_motor = [CZ(1.6, -1, zp0 + 4, sx * 8.0, y_m + sy * 8.0) for sx in (1, -1) for sy in (1, -1)]   # 16 x 16 M3
    suporte = corta(suporte,
                    CY(re, s0 - 0.1, Y["eixo1"]),
                    CY(4.5, Y["eixo1"] - 0.1, y_m + 13.0),                 # os fios saem pela ponta aberta do eixo...
                    CZ(2.5, 0, zp0 + 4, 0, y_m + 13.0),                     # ...e sobem pela borda do prato até o motor
                    B(-0.75, 0.75, s0 + 1.0, Y["eixo1"], -13, -5),
                    CX(1.6, -9, 9, y_m - 10, -9.0), CX(1.6, -9, 9, y_m + 3, -9.0),
                    CZ(4.5, zp0 - 1, zp0 + 4, 0, y_m),
                    *[CZ(2.6, zp0 - 1, zp0 + 4, sx * 10.5, y_m) for sx in (1, -1)],
                    *furos_motor)
    zm = zp0 + 3.0
    motor = uniao(CZ(12.5, zm, zm + 4.0, 0, y_m),
                  CZ(P["motor_D"] / 2, zm + 4.0, zm + P["motor_h"], 0, y_m),
                  CZ(2.5, zm + P["motor_h"], zm + P["motor_h"] + P["motor_eixo_h"], 0, y_m))
    z_hub0 = zm + P["motor_h"] + 0.3
    z_hel = z_hub0 + 3.5
    pas = []
    for k in range(3):
        a = math.radians(30 + 120 * k)
        perfil = [(6, -7.5), (R_PROP * 0.55, -9.0), (R_PROP - 2, -5.0), (R_PROP, 0), (R_PROP - 2, 4.0),
                  (R_PROP * 0.55, 7.0), (6, 6.5)]
        pa = cq.Workplane("XY").polyline(perfil).close().extrude(1.6).val()
        pa = pa.rotate(V(0, 0, 0), V(1, 0, 0), 8.0)          # passo (visual)
        pa = pa.rotate(V(0, 0, 0), V(0, 0, 1), math.degrees(a)).translate(V(0, y_m, z_hel - 0.8))
        pas.append(pa)
    helice = corta(uniao(CZ(6.5, z_hub0, z_hub0 + 7.0, 0, y_m), *pas), CZ(2.5, z_hub0 - 1, z_hub0 + 8, 0, y_m))
    porca = corta(CZ(4.5, z_hub0 + 7.0, z_hub0 + 11.5, 0, y_m), CZ(2.5, z_hub0 + 6.9, z_hub0 + 11.6, 0, y_m))
    g["z_helice"] = z_hel
    g["y_motor"] = y_m
    g["y_lateral"] = y_t1

    # ------------------------------- montagem -------------------------------
    fixas = [
        ("viga do eixo", "impressa", viga),
        ("corpo", "impressa", corpo),
        *[("pilar da bateria %d" % (i + 1), "mecanismo", pilar_tubo(x, y)) for i, (x, y) in enumerate(pilares)],
        *[("tampão do pilar %d" % (2 * i + k + 1), "impressa", tampao(z0, z0 + 8.0, x, y))
          for i, (x, y) in enumerate(pilares) for k, z0 in enumerate((zp_, zc0 - 8.0))],
        ("tampa dos servos", "impressa", tampa),
        ("patim da bateria", "impressa", patim),
        ("servo esq.", "servo", servo),
        ("servo dir.", "servo", espelha_y(servo)),
        ("bateria", "bateria", bateria),
        ("ESC", "eletronica", esc),
        ("controladora", "eletronica", fc),
        ("receptor", "eletronica", rx),
        ("capacitor", "eletronica", capacitor),
        ("XT60 e fios de potência", "miudezas", xt60),
        ("tubo do braço esq.", "mecanismo", braco), ("tubo do braço dir.", "mecanismo", espelha_y(braco)),
        ("rolamento int. esq.", "mecanismo", rol[0]), ("rolamento ext. esq.", "mecanismo", rol[1]),
        ("rolamento int. dir.", "mecanismo", espelha_y(rol[0])), ("rolamento ext. dir.", "mecanismo", espelha_y(rol[1])),
    ]
    gira_e = [
        ("braço do servo esq.", "mecanismo", braco_servo),
        ("cubo esq.", "impressa", cubo),
        ("eixo esq.", "mecanismo", eixo),
        ("suporte do motor esq.", "impressa", suporte),
        ("motor esq.", "propulsao", motor),
        ("hélice esq.", "propulsao", helice),
        ("porca esq.", "propulsao", porca),
    ]
    gira_d = [(n.replace("esq.", "dir."), gr, espelha_y(s)) for (n, gr, s) in gira_e]
    g["fixas"], g["gira_e"], g["gira_d"] = fixas, gira_e, gira_d
    g["z_servo"] = (z_base, z_topo)
    g["z_pes"] = z_pe
    # caminho dos fios do motor: sobem pelo furo do convés (lado de trás, perto do ESC) e correm no piso
    # da ponte até embaixo da janela do cubo
    g["fio"] = dict(furo=(-9.3, 25.0), y_janela=(Y["cubo_flange1"] + Y["cubo_janela1"]) / 2,
                    z_piso=-20.6, x_parede=12.0, z_parede=-4.0, r_cubo=9.0)
    return g


# ----------------------------------------------------------------------------
# Massas e inércias
# ----------------------------------------------------------------------------
def props_vol(s):
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(s.wrapped, p)
    c = p.CentreOfMass()
    M = p.MatrixOfInertia()
    I = [[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]
    return p.Mass(), (c.X(), c.Y(), c.Z()), I


def area(s):
    p = GProp_GProps()
    BRepGProp.SurfaceProperties_s(s.wrapped, p)
    return p.Mass()


MASSA_FIXA = {  # g; (valor, fonte, é estimativa?)
    "servo": (P["servo_m"], "ficha KST", False),
    "bateria": (P["bat_m"], "lojas (KiwiQuads, RaceDayQuads)", False),
    "ESC": (P["esc_m"], "Holybro", False),
    "controladora": (P["fc_m"], "Holybro (com placa USB)", False),
    "receptor": (P["rx_m"], "RaceDayQuads", False),
    "capacitor": (P["capacitor_m"], "estimativa", True),
    "XT60 e fios de potência": (P["fios_potencia_m"], "estimativa", True),
    "rolamento": (P["rol_m"], "Kugellager-Express e Enduro (3 g)", False),
    "braço do servo": (P["braco_servo_m"], "RJX (0,5 g inteiro; cortado)", True),
    "motor": (P["motor_m"], "iFlight", False),
    "hélice": (P["helice_m"], "GetFPV", False),
    "porca": (1.0, "estimativa", True),
}


def massa_da_peca(nome, grupo, s, vol, P):
    if grupo == "impressa":
        A = area(s)
        casca = min(vol, A * P["parede"])
        m = P["rho_petg"] * (casca + (vol - casca) * P["preenchimento"])
        return m, "CAD (PETG, 4 filetes, 30 %)", True
    if nome.startswith("tubo do braço"):
        L = vol / (math.pi / 4 * (P["braco_D"] ** 2 - P["braco_d"] ** 2))
        return P["braco_g_por_mm"] * L, "anúncio (45 g por 50 cm) x comprimento", False
    if nome.startswith("pilar"):
        L = vol / (math.pi / 4 * (P["pilar_D"] ** 2 - P["pilar_d"] ** 2))
        return P["pilar_g_por_mm"] * L, "anúncio (26 g por 50 cm, tubo 12 x 10) x comprimento", False
    if nome.startswith("eixo"):
        Ae = math.pi / 4 * (P["eixo_D"] ** 2 - P["eixo_d"] ** 2)
        L = (vol + 2.5 ** 2 * math.pi * 1.0 + 1.0 ** 2 * math.pi * 2.0) / Ae      # furos não mudam o comprimento
        return P["eixo_g_por_mm"] * L + P["fios_motor_m"], "anúncio (26 g por 50 cm) x comprimento + fios do motor (estimativa)", True
    for k, (m, fonte, est) in MASSA_FIXA.items():
        if nome.startswith(k):
            return m, fonte, est
    raise KeyError(nome)


def montar_massas(g, P):
    linhas = []
    for lado, lista in (("fixa", g["fixas"]), ("esq", g["gira_e"]), ("dir", g["gira_d"])):
        for (nome, grupo, s) in lista:
            vol, c, Iu = props_vol(s)
            m, fonte, est = massa_da_peca(nome, grupo, s, vol, P)
            rho = m / vol
            I = [[rho * v for v in row] for row in Iu]
            linhas.append(dict(nome=nome, grupo=grupo, lado=lado, massa_g=m, cg=c, I=I, fonte=fonte, estimativa=est))
    # miudezas distribuídas (estimativas): parafusos e cabos de sinal, espalhados pelo corpo
    for nome, m, c, dims in (("parafusos e porcas", P["parafusos_m"], (0, 0, -20), (60, 120, 40)),
                             ("cabos de sinal", P["fios_sinal_m"], (0, 0, -20), (40, 40, 30))):
        a, b, h = dims
        I = [[m * (b * b + h * h) / 12, 0, 0], [0, m * (a * a + h * h) / 12, 0], [0, 0, m * (a * a + b * b) / 12]]
        linhas.append(dict(nome=nome, grupo="miudezas", lado="fixa", massa_g=m, cg=c, I=I, fonte="estimativa", estimativa=True))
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


# ----------------------------------------------------------------------------
# Verificações
# ----------------------------------------------------------------------------
def distancia(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return d.Value()


def inclinar(s, ang):
    return s.rotate(V(0, 0, 0), V(0, 1, 0), ang)


def faixas_do_rotor(P):
    """curso do rotor (graus) com cada cubo. O disco entra no estriado 25T no dente mais perto do
    ângulo certo, então sobra um erro de até meio dente (7,2°), corrigido no TRIM: o envelope inclui."""
    dente = 360.0 / P["servo_dentes"]
    c, meio, desloc = P["servo_curso"], dente / 2, P["tilt_desloc"]
    us_por_grau = (2200.0 - 800.0) / (2 * c)                # pulso 800–2200 µs para ±70°
    q = lambda v: round(v, 1)
    return dict(
        dente_graus=q(dente), erro_estriado_graus=q(meio), deslocamento_tilt_graus=desloc,
        mestrado_graus=[-c, c], tiltrotor_graus=[q(desloc - c), q(desloc + c)],
        mestrado_envelope_graus=[q(-c - meio), q(c + meio)],
        tiltrotor_envelope_graus=[q(desloc - c - meio), q(desloc + c + meio)],
        # ESTIMATIVA (calibrar com o encoder): distância do centro do servo (1520 µs), em µs, de cada
        # posição do rotor com o cubo do tiltrotor (10 µs por grau). O sinal depende do lado do servo.
        tiltrotor_pulso_us={"vertical": q(desloc * us_por_grau), "frente_90": q((90 - desloc) * us_por_grau),
                            "tras_25": q((25 + desloc) * us_por_grau)},
        tiltrotor_sobra_graus={"frente": q(c - (90 - desloc)), "tras": q(c - (25 + desloc)),
                               "pior_caso": q(min(c - (90 - desloc), c - (25 + desloc)) - meio)},
    )


def checar_fio(g, angulos, cubo=None, janela=0.0, r_fio=1.5):
    """O fio do motor sai do piso da ponte e entra na janela do cubo. Para cada ângulo do rotor procura um
    trecho reto (do piso ou da parede até 2 mm da janela) que não encoste no cubo, no disco do servo,
    na viga nem no servo. Devolve a folga desse trecho, o ângulo de entrada na janela (0° = reto) e o
    comprimento de fio do furo do convés até a janela. janela = ângulo da janela no cubo (graus)."""
    f = g["fio"]
    yj = f["y_janela"]
    cubo = cubo if cubo is not None else [s for (n, gr, s) in g["gira_e"] if n.startswith("cubo")][0]
    gira = cq.Compound.makeCompound([cubo] + [s for (n, gr, s) in g["gira_e"] if n.startswith("braço do servo")])
    caixa_local = B(-16, 16, yj - 6, yj + 6, -24, 12)
    fixas = cq.Compound.makeCompound([s.intersect(caixa_local) for (n, gr, s) in g["fixas"]
                                      if n.startswith(("viga", "servo esq", "tampa"))])
    zc, xw = f["z_piso"] + r_fio, f["x_parede"] - r_fio
    cands = [(x, zc) for x in (-xw, -8.0, -4.0, 0.0, 4.0, 8.0, xw)] + \
            [(sx * xw, z) for sx in (-1, 1) for z in (-14.0, -9.0, f["z_parede"] - r_fio)]
    hx, hy = f["furo"]
    saida = []
    for a in angulos:
        phi = math.radians(a + janela)
        r = f["r_cubo"] + 2.0
        W = V(-r * math.sin(phi), yj, -r * math.cos(phi))
        n = V(-math.sin(phi), 0, -math.cos(phi))
        rot = inclinar(gira, a)
        melhor = None
        for (xa, za) in cands:
            A = V(xa, yj, za)
            d = W - A
            pedacos = [cq.Solid.makeCylinder(r_fio, d.Length, pnt=A, dir=d.normalized())]
            if za > zc + 0.01:   # sobe pela parede antes
                pedacos.append(cq.Solid.makeCylinder(r_fio, za - zc, pnt=V(xa, yj, zc), dir=V(0, 0, 1)))
            fio = cq.Compound.makeCompound(pedacos)
            folga = min(distancia(fio, rot), distancia(fio, fixas))
            entrada = math.degrees(math.acos(max(-1.0, min(1.0, (A - W).normalized().dot(n)))))
            comp = math.hypot(xa - hx, yj - hy) + (za - zc) + d.Length + 2.0
            cand = (folga, -entrada, dict(angulo=a, folga_mm=round(folga, 2), entrada_graus=round(entrada),
                                          comprimento_mm=round(comp, 1), ponto=[xa, round(za, 1)]))
            if melhor is None or cand[:2] > melhor[:2]:
                melhor = cand
        saida.append(melhor[2])
    return saida


def verificar(g):
    peca = lambda lista, n: [s for (nn, gr, s) in lista if nn.startswith(n)][0]
    fixas_sem_servo = cq.Compound.makeCompound([s for (n, gr, s) in g["fixas"]
                                               if not n.startswith("rolamento") and not n.startswith("servo")])
    y_m, zh = g["y_motor"], g["z_helice"]
    disco = CZ(R_PROP, zh - 4, zh + 4, 0, y_m)          # volume varrido pela hélice
    externos = cq.Compound.makeCompound([s for (n, gr, s) in g["gira_e"]
                                         if n.split()[0] in ("motor", "porca")] + [disco])
    suporte = peca(g["gira_e"], "suporte")
    internos = cq.Compound.makeCompound([peca(g["gira_e"], "cubo"), peca(g["gira_e"], "braço do servo")])
    viga = peca(g["fixas"], "viga do eixo")
    fx = faixas_do_rotor(P)
    m0, m1 = fx["mestrado_envelope_graus"]
    t0, t1 = fx["tiltrotor_envelope_graus"]
    angulos = sorted({m0, -70.0, -45.0, -25.0, 0.0, 25.0, 45.0, 70.0, m1, 90.0, t1})
    res = {"faixas": fx, "angulos": [], "folga_mm": [], "folga_suporte_mm": [], "folga_cubo_viga_mm": []}
    # fio do motor: com o cubo do mestrado no curso todo do servo; com o do tiltrotor, idem
    ang_m = [m0, -45.0, -25.0, 0.0, 25.0, 45.0, m1]
    ang_t = [t0, -25.0, 0.0, 32.5, 45.0, 70.0, 90.0, t1]
    res["fio_mestrado"] = checar_fio(g, ang_m, janela=P["janela_ang"])
    res["fio_tiltrotor"] = checar_fio(g, ang_t, cubo=g["cubo_tiltrotor"], janela=P["janela_ang"] - P["tilt_desloc"])
    uso_m = [c for c in res["fio_mestrado"] if -25 <= c["angulo"] <= 25]
    uso_t = [c for c in res["fio_tiltrotor"] if -25 <= c["angulo"] <= 90]
    comp = [c["comprimento_mm"] for c in res["fio_mestrado"] + res["fio_tiltrotor"]]
    res["fio_resumo"] = dict(
        mestrado_uso_folga_min_mm=min(c["folga_mm"] for c in uso_m),
        mestrado_uso_entrada_max_graus=max(c["entrada_graus"] for c in uso_m),
        tiltrotor_uso_folga_min_mm=min(c["folga_mm"] for c in uso_t),
        tiltrotor_uso_entrada_max_graus=max(c["entrada_graus"] for c in uso_t),
        fim_de_curso_folga_min_mm=min(c["folga_mm"] for c in res["fio_mestrado"] + res["fio_tiltrotor"]),
        comprimento_min_mm=min(comp), comprimento_max_mm=max(comp),
        sobra_de_fio_mm=round(max(comp) - min(comp), 1))
    viga_ = peca(g["fixas"], "viga do eixo")
    ct = cq.Compound.makeCompound([g["cubo_tiltrotor"], peca(g["gira_e"], "braço do servo")])
    res["cubo_tiltrotor_viga_mm"] = round(min(distancia(inclinar(ct, a), viga_) for a in (t0, 0.0, 90.0, t1)), 2)
    for a in angulos:
        res["angulos"].append(a)
        res["folga_mm"].append(round(distancia(inclinar(externos, a), fixas_sem_servo), 1))      # hélice e motor
        res["folga_suporte_mm"].append(round(distancia(inclinar(suporte, a), fixas_sem_servo), 2))
        res["folga_cubo_viga_mm"].append(round(distancia(inclinar(internos, a), viga), 2))
    res["cubo_viga_mm"] = min(res["folga_cubo_viga_mm"])
    res["suporte_braco_mm"] = round(distancia(peca(g["gira_e"], "suporte"), peca(g["fixas"], "tubo do braço esq")), 2)
    res["eixo_braco_mm"] = round(distancia(peca(g["gira_e"], "eixo"), peca(g["fixas"], "tubo do braço esq")), 2)
    res["helice_corpo_y_mm"] = round(distancia(disco, fixas_sem_servo), 1)
    res["helice_lateral_y_mm"] = round(y_m - R_PROP - g["y_lateral"], 1)
    return res


def caixa(s):
    bb = s.BoundingBox()
    return [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)]


# ----------------------------------------------------------------------------
# Exportação
# ----------------------------------------------------------------------------
CORES = {
    "impressa": (0.93, 0.47, 0.13), "servo": (0.78, 0.12, 0.12), "bateria": (0.12, 0.13, 0.15),
    "eletronica": (0.10, 0.42, 0.25), "mecanismo": (0.25, 0.27, 0.30), "propulsao": (0.18, 0.19, 0.21),
    "miudezas": (0.85, 0.75, 0.10),
}
COR_ESPECIAL = {"tubo": (0.06, 0.06, 0.07), "eixo": (0.10, 0.10, 0.11), "hélice": (0.55, 0.70, 0.95),
                "controladora": (0.10, 0.30, 0.65), "rolamento": (0.70, 0.72, 0.75), "braço do servo": (0.70, 0.72, 0.75),
                "pilar": (0.06, 0.06, 0.07), "tampão": (0.93, 0.47, 0.13),
                "motor": (0.20, 0.21, 0.24)}


def slug(nome):
    import unicodedata
    s = unicodedata.normalize("NFKD", nome).encode("ascii", "ignore").decode()
    return "_".join(s.lower().replace(".", "").split())


def cor(nome, grupo):
    for k, c in COR_ESPECIAL.items():
        if nome.startswith(k):
            return c
    return CORES[grupo]


STL = {  # arquivo: (nome da peça, quantidade, rotação para imprimir (eixo, ângulo) ou None)
    "viga_do_eixo": ("viga do eixo", 1, None),
    "corpo": ("corpo", 1, None),
    "tampa_dos_servos": ("tampa dos servos", 1, None),
    "patim_da_bateria": ("patim da bateria", 1, None),
    "tampao_do_pilar": ("tampão do pilar", 8, None),
    "suporte_da_gangorra": ("suporte da gangorra", 2, ((1, 0, 0), -90)),   # só para a gangorra (teste)
    "cubo_do_servo": ("cubo esq.", 2, ((1, 0, 0), 90)),
    "cubo_do_servo_tiltrotor": ("cubo tiltrotor", 2, ((1, 0, 0), 90)),     # só para o tiltrotor (futuro)
    "suporte_do_motor": ("suporte do motor esq.", 2, ((1, 0, 0), 180)),
}


def exportar(g, out):
    import trimesh
    import numpy as np
    os.makedirs(os.path.join(out, "stl"), exist_ok=True)
    # STEP do conjunto
    asm = cq.Assembly(name="bicoptero")
    for lado, lista in (("fixo", g["fixas"]), ("rotor_esq", g["gira_e"]), ("rotor_dir", g["gira_d"])):
        for (n, gr, s) in lista:
            asm.add(s, name=f"{lado}__{n}", color=cq.Color(*cor(n, gr)))
    asm.save(os.path.join(out, "bicoptero.step"))
    # STL das peças impressas, na posição de impressão (apoiadas em z = 0)
    todas = g["fixas"] + g["gira_e"] + [("cubo tiltrotor", "impressa", g["cubo_tiltrotor"]),
                                        ("suporte da gangorra", "impressa", g["suporte_gangorra"])]
    impressas = []
    for arq, (nome, q, rot) in STL.items():
        s = [s for (n, gr, s) in todas if n.startswith(nome)][0]
        if rot:
            s = s.rotate(V(0, 0, 0), V(*rot[0]), rot[1])
        bb = s.BoundingBox()
        s2 = s.translate(V(-bb.center.x, -bb.center.y, -bb.zmin))
        cq.exporters.export(s2, os.path.join(out, "stl", arq + ".stl"), tolerance=0.02, angularTolerance=0.1)
        impressas.append(dict(arquivo=f"stl/{arq}.stl", quantidade=q, caixa_mm=caixa(s2),
                              cabe_na_mesa=max(caixa(s2)[:2]) <= 220 and caixa(s2)[2] <= 220,
                              so_tiltrotor=nome == "cubo tiltrotor",
                              so_teste=nome == "suporte da gangorra"))
    # GLB para a página (Y para cima, em metros)
    cena = trimesh.Scene()
    to_gl = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)   # (x, y, z) -> (x, z, -y)
    cena.graph.update(frame_to="bicoptero", frame_from=cena.graph.base_frame, matrix=to_gl)
    for grupo_no in ("fixo", "rotor_esq", "rotor_dir"):
        cena.graph.update(frame_to=grupo_no, frame_from="bicoptero")
    for lado, lista in (("fixo", g["fixas"]), ("rotor_esq", g["gira_e"]), ("rotor_dir", g["gira_d"])):
        for (n, gr, s) in lista:
            vs, ts = s.tessellate(0.08, 0.25)
            m = trimesh.Trimesh(vertices=np.array([(v.x, v.y, v.z) for v in vs]) / 1000.0, faces=np.array(ts), process=True)
            c = [((v + 0.055) / 1.055) ** 2.4 for v in cor(n, gr)]     # sRGB -> linear (o glTF guarda cor linear)
            alpha = 150 if n.startswith("hélice") else 255
            m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=[int(255 * c[0]), int(255 * c[1]), int(255 * c[2]), alpha],
                metallicFactor=0.25 if gr in ("mecanismo", "propulsao") else 0.0,
                roughnessFactor=0.55, alphaMode="BLEND" if alpha < 255 else "OPAQUE", doubleSided=True))
            cena.add_geometry(m, node_name=f"{lado}__{slug(n)}", geom_name=f"{lado}__{slug(n)}", parent_node_name=lado)
    cena.export(os.path.join(out, "bicoptero.glb"))
    glb_para_json(os.path.join(out, "bicoptero.glb"), os.path.join(out, "bicoptero_gltf.json"))
    return impressas


def glb_para_json(glb, saida):
    """mesmo modelo em glTF de texto (buffer em base64), para servidores que não entregam .glb"""
    import base64, struct
    dados = open(glb, "rb").read()
    n_json = struct.unpack_from("<I", dados, 12)[0]
    doc = json.loads(dados[20:20 + n_json])
    n_bin = struct.unpack_from("<I", dados, 20 + n_json)[0]
    binario = dados[28 + n_json:28 + n_json + n_bin]
    doc["buffers"][0]["uri"] = "data:application/octet-stream;base64," + base64.b64encode(binario).decode()
    with open(saida, "w") as f:
        json.dump(doc, f, separators=(",", ":"))


# ----------------------------------------------------------------------------
def calcular(P):
    g = geometria(P)
    linhas = montar_massas(g, P)
    M, cg, I = somar(linhas)
    return g, linhas, M, cg, I


def main(out, exportar_arquivos=True):
    os.makedirs(out, exist_ok=True)
    # 1º passo: posição da bateria que põe o CG embaixo do eixo (X = 0) e altura do pino da gangorra
    g, linhas, M, cg, I = calcular(P)
    P["bateria_dx"] = round(P["bateria_dx"] - M * cg[0] / P["bat_m"], 1)
    g, linhas, M, cg, I = calcular(P)
    P["pino_z"] = round(cg[2], 1)
    g, linhas, M, cg, I = calcular(P)

    # as três alturas da bateria (com a mesma posição em X)
    # Braço de alavanca do empuxo para a arfagem: o eixo do motor cruza o eixo de inclinação (z = 0),
    # então a linha do empuxo sempre passa por ele e o braço é a distância do CG até esse eixo
    # (não até a hélice). Quando o rotor inclina, a massa que gira (motor, hélice, suporte) vai junto
    # para a frente e desloca o CG do drone; isso soma ao momento como se o braço fosse maior:
    # braço efetivo = −z_CG + 2·m_rotor·z_CG_rotor / M (para ângulos pequenos).
    def bracos(ls_, M_, cg_):
        Mr_, cgr_, _ = somar(ls_, lambda l: l["lado"] == "esq")
        return round(-cg_[2], 1), round(-cg_[2] + 2 * Mr_ * cgr_[2] / M_, 1)
    configs = []
    padrao = P["bateria_desce"]
    for d in (30.0, 45.0, 60.0):
        P["bateria_desce"] = d
        g_, ls_, M_, cg_, I_ = calcular(P)
        he, be = bracos(ls_, M_, cg_)
        configs.append(dict(bateria_desce_mm=d, pilar_comprimento_mm=round(g_["L_pilar"], 1),
                            vao_corpo_bateria_mm=round(g_["vao_corpo_bateria"], 1),
                            massa_g=round(M_, 1), cg_mm=[round(v, 1) for v in cg_],
                            H_mm=round(g_["z_helice"] - cg_[2], 1), H_eixo_mm=he, braco_empuxo_mm=be,
                            Ixx=I_[0][0] * 1e-9, Iyy=I_[1][1] * 1e-9, Izz=I_[2][2] * 1e-9))
    P["bateria_desce"] = padrao
    g, linhas, M, cg, I = calcular(P)

    ver = verificar(g)
    lado_e = lambda l: l["lado"] == "esq"
    Mr, cgr, Ir = somar(linhas, lado_e)                   # parte que gira (um lado), no próprio CG
    _, _, Ir_eixo = somar(linhas, lado_e, eixo_ref=[0.0, cgr[1], 0.0])   # em torno do eixo de inclinação
    k = 1e-9                                              # g·mm² -> kg·m²
    bb = cq.Compound.makeCompound([s for (_, _, s) in g["fixas"] + g["gira_e"] + g["gira_d"]]).BoundingBox()
    grupos = {}
    for l in linhas:
        grupos[l["grupo"]] = grupos.get(l["grupo"], 0.0) + l["massa_g"]
    impressas = exportar(g, out) if exportar_arquivos else []
    massa_imp = {}
    for l in linhas:
        if l["grupo"] == "impressa":
            base = l["nome"].replace(" esq.", "").replace(" dir.", "").rstrip("0123456789 ")
            massa_imp[base] = massa_imp.get(base, 0.0) + l["massa_g"]
    vt, _, _ = props_vol(g["cubo_tiltrotor"])
    massa_imp["cubo tiltrotor"] = 2 * massa_da_peca("cubo tiltrotor", "impressa", g["cubo_tiltrotor"], vt, P)[0]
    vg, _, _ = props_vol(g["suporte_gangorra"])
    massa_imp["suporte da gangorra"] = 2 * massa_da_peca("suporte da gangorra", "impressa", g["suporte_gangorra"], vg, P)[0]
    nome_base = {arq: nome.replace(" esq.", "") for arq, (nome, q, rot) in STL.items()}
    nome_base["tampao_do_pilar"] = "tampão do pilar"
    r = dict(
        versao="CAD v2.3 (15/12/2026): medidas oficiais do servo e da controladora, corpo de 27 mm, pilares de carbono na gaiola da bateria",
        massa_total_g=round(M, 1),
        massa_estimada_g=round(sum(l["massa_g"] for l in linhas if l["estimativa"]), 1),
        cg_mm=[round(v, 1) for v in cg],
        I_cg_kgm2={"Ixx_rolagem": I[0][0] * k, "Iyy_arfagem": I[1][1] * k, "Izz_guinada": I[2][2] * k,
                   "Ixy": I[0][1] * k, "Ixz": I[0][2] * k, "Iyz": I[1][2] * k},
        z_helice_mm=round(g["z_helice"], 1),
        H_mm=round(g["z_helice"] - cg[2], 1),                 # do CG até a hélice (só geometria)
        H_eixo_mm=bracos(linhas, M, cg)[0],                   # do CG até o eixo de inclinação
        braco_empuxo_mm=bracos(linhas, M, cg)[1],             # o que vale para a arfagem (ver bracos)
        y_motor_mm=g["y_motor"],
        y_lateral_mm=g["y_lateral"],
        z_pes_mm=round(g["z_pes"], 1),
        envergadura_mm=round(2 * (g["y_motor"] + R_PROP), 1), comprimento_mm=round(bb.xlen, 1), altura_mm=round(bb.zlen, 1),
        parte_que_gira={"massa_g": round(Mr, 1), "cg_mm": [round(v, 1) for v in cgr],
                        "Im_eixo_kgm2": Ir_eixo[1][1] * k,
                        "Im_motor_helice_sozinhos_kgm2": None},
        bateria_dx_mm=P["bateria_dx"], pino_gangorra_z_mm=P["pino_z"], bateria_desce_mm=P["bateria_desce"],
        pilar_comprimento_mm=round(g["L_pilar"], 1), vao_corpo_bateria_mm=round(g["vao_corpo_bateria"], 1),
        pilares_xy_mm=[[round(x, 1), y] for (x, y) in g["pilares_xy"]],
        configuracoes_bateria=configs,
        verificacoes=ver,
        massa_por_grupo_g={k2: round(v, 1) for k2, v in grupos.items()},
        pecas=[dict(id=slug(l["nome"]), nome=l["nome"], grupo=l["grupo"], massa_g=round(l["massa_g"], 2), fonte=l["fonte"],
                    estimativa=l["estimativa"], cg_mm=[round(v, 1) for v in l["cg"]]) for l in linhas],
        impressas=[dict(i, massa_g=round(massa_imp.get(nome_base[os.path.basename(i["arquivo"])[:-4]], 0.0), 1))
                   for i in impressas],
        parametros={k2: v for k2, v in P.items() if not isinstance(v, tuple)},
        cotas_y_mm=g["Y"],
    )
    sel = lambda l: l["lado"] == "esq" and l["grupo"] == "propulsao"
    _, _, Ipm = somar(linhas, sel, eixo_ref=[0.0, cgr[1], 0.0])
    r["parte_que_gira"]["Im_motor_helice_sozinhos_kgm2"] = Ipm[1][1] * k
    with open(os.path.join(out, "massas.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    return r


if __name__ == "__main__":
    print(json.dumps(main(sys.argv[1] if len(sys.argv) > 1 else "saida"), ensure_ascii=False, indent=1)[:3000])
