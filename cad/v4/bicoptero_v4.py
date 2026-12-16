"""
CAD paramétrico do bicóptero v4 (16/12/2026): "asa-longarina" monobloco sobre uma fuselagem em loft.
Documento de projeto: docs/superpowers/specs/2026-12-16-v4-asa-monobloco-design.md. Diário: docs/handoff/diario-v4.md.

O que muda em relação à v3.2 (cad/v32/bicoptero_v32.py) e por quê:
- o braço deixa de ser "soquete + tubo + carenagem + cápsula": vira UMA peça que atravessa o drone de um motor ao outro
  (a "asa"), como a asa de um aeromodelo parafusada em cima da fuselagem. A carga de um rotor vai direto para o outro
  rotor sem passar pela casca fina do corpo; não há mais luva curta nem "pescoço" (os pontos moles da v3.2);
- a asa é uma viga-caixão alta e estreita (17,4 mm de largura x 40,7 mm de altura): estreita vista de cima (pouca
  sombra embaixo da hélice) e alta no sentido do vento da hélice (rígida no sobe-desce). Imprime deitada, aberta para
  cima (sem suporte): metade de trás inteiriça + duas tampas na frente (uma por braço), que abrem servo, acoplamento e
  fios como um livro;
- duas fitas de carbono pultrudado 6 x 1 mm coladas em rasgos no topo e no fundo da viga (as "mesas" da longarina);
- os rolamentos ficam num nariz FECHADO (anel inteiro, não bipartido), com 12,5 mm entre centros (v3.2: 9);
- o servo é preso pelo corpo, apertado entre a asa e a tampa, com as orelhas em rasgos (na v3.2 os apoios das
  orelhas fechavam o caminho por onde o servo entrava: não dava para montar);
- fuselagem em loft (nariz em ogiva), impressa em pé; eletrônica num chassi removível (antepara + bandeja);
- patins ao longo do corpo (imprimem sem suporte); capota do nariz com espinha dorsal que cobre os fios.

Convenções da v3.x: mm e g; X para a frente, Y para a esquerda, Z para cima; origem na linha dos rotores (x = 0), no
plano de simetria, no topo do corpo (z = 0). Inclinação positiva = empuxo para a frente.
Toda medida tem fonte ou está marcada como ESTIMATIVA. Uso: python bicoptero_v4.py PASTA_DE_SAIDA
"""
import json, math, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, "..", "v3"))
sys.path.insert(0, os.path.join(AQUI, "..", "v32"))
import cadquery as cq
import bicoptero_v3 as b3
import bicoptero_v32 as b32
from bicoptero_v3 import B, CY, CZ, U, C, props_vol, area, distancia, interseccao_mm3, servo_solido, slug, somar

from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain

V = cq.Vector


def limpar(s):
    """Junta as faces e arestas que ficaram no mesmo plano depois de uma união ou corte (deixa o sólido com menos
    faces: malha e STL melhores). SEGURA: trabalha numa cópia funda e só aceita o resultado se ele for válido e tiver o
    mesmo volume; senão devolve o sólido como entrou.
    Porquê (achado em 16/12, scripts em cad/v4/diag): o clean() do CadQuery roda o ShapeUpgrade_UnifySameDomain do
    OpenCascade no PRÓPRIO sólido, cujas faces e arestas são compartilhadas com os sólidos que o geraram. Quando ele
    falha ("Courbes non jointives"), e às vezes sem avisar, deixa essas faces estragadas; a união seguinte sai inválida
    e as outras desandam (memória estourada, asa em pedaços: a v4.5 da madrugada). Numa cópia, a mesma limpeza dá certo."""
    try:
        c = BRepBuilderAPI_Copy(s.wrapped, True, False).Shape()
        up = ShapeUpgrade_UnifySameDomain(c, True, True, True)
        up.AllowInternalEdges(False)
        up.Build()
        r = cq.Shape.cast(up.Shape())
        v0, v1 = s.Volume(), r.Volume()
        if r.isValid() and abs(v1 - v0) <= 1e-6 * max(1.0, abs(v0)):
            return r
    except Exception:
        pass
    return s


def C(s, *ss):
    """corte, com limpeza segura no fim"""
    for o in ss:
        s = s.cut(o)
    return limpar(s)


def U(*ss):
    """união, com limpeza segura no fim"""
    s = ss[0]
    for o in ss[1:]:
        s = s.fuse(o)
    return limpar(s)


_DBG_T = [None]


def _dbg(nome, s=None):
    """diagnóstico da asa (V4_DIAG_ASA=1): depois de cada etapa, tempo, validade, nº de sólidos e volume. Serve para
    achar em que união ou corte o OpenCascade se perde quando uma cota muda (foi assim que a v4.5 foi fechada)."""
    if not os.environ.get("V4_DIAG_ASA"):
        return
    import time
    t = time.time()
    dt = 0.0 if _DBG_T[0] is None else t - _DBG_T[0]
    _DBG_T[0] = t
    if s is None:
        print(f"[asa] {nome}  (+{dt:.1f} s)", flush=True)
        return
    try:
        ns = len(s.Solids()); vol = s.Volume(); ok = s.isValid()
        bb = s.BoundingBox()
        print(f"[asa] {nome}: válido={ok} sólidos={ns} vol={vol:.1f} mm³ z=[{bb.zmin:.2f}, {bb.zmax:.2f}] y=[{bb.ymin:.2f}, {bb.ymax:.2f}]  (+{dt:.1f} s)", flush=True)
    except Exception as e:
        print(f"[asa] {nome}: ERRO ao medir: {e!r}  (+{dt:.1f} s)", flush=True)


P = dict(b32.P)
P.update(
    # --- propulsão ---
    # Gemfan F8041 de 2 pás: 7,79 g (GetFPV e RaceDayQuads, ficha da hélice de 2 pás). Os 11,6 g usados na v3.x são
    # da F8041 de 3 pás (flymod, BZB; a Lumenier repete 11,6 g na página da de 2 pás). Im é conferido com as duas.
    helice_m=7.79, helice_m_3pas=11.6,
    motor_corpo_h=19.7,                    # desenho da T-Motor (F90: 34,7 total; 19,7 do corpo; Ø19 4 x M3; M5)
    helice_acima_eixo=24.5,                # igual à v3.2: quem manda é a orelha do servo (ponto duro a +10,3 mm do eixo)
    folga_discos=46.0, z_R=46.0,
    # --- ponta: copo em balanço, eixo de alumínio 8 x 6 em 2 MR128ZZ num nariz fechado ---
    # cubo de 11 mm (v4.1: 6): o eixo entra 10,2 mm no copo. Com 5 mm o engaste eixo-copo era a "dobradiça" do modo
    # de sobe-desce (rigidez de giro do engaste ~ E·L³/12: dobrar L dá 8x). Rolamentos a 18 mm entre centros (v4.1:
    # 12,5; v3.2: 9): menos carga em cada um e menos jogo angular no eixo de inclinação (jogo radial / vão).
    cubo_L=11.0, rol_eixo_vao=18.0, acopl_L=6.5,
    copo_prato=3.5, copo_alma_z=-13.5,
    # --- asa (viga-caixão): meia largura, topo e fundo em relação ao eixo de inclinação, raio do bordo ---
    asa_hx=8.7, asa_zt=12.3, asa_zb=-33.0, asa_r=8.0,     # fundo 3,1 mm mais baixo que na v4.2: cabe a fita baixa sob a janela do servo
    asa_t=1.2, asa_teto=2.9, asa_piso=2.8,     # parede lateral (3 filetes), teto e piso (levam a fita de carbono)
    # fitas de carbono pultrudado achadas no Brasil (Mercado Livre, 16/12): 0,6 x 5 x 500 mm e 3 x 1 x 500 mm
    fita=(5.0, 1.2), fita_lado=(5.0, 1.0), rho_carbono=1.6e-3,   # 1,6 g/cm³ (ESTIMATIVA típica do pultrudado)
    asa_alfa=30.0, asa_ya=40.0, asa_Rc=50.0, asa_Rv=40.0,   # gaivota: rampa do topo, onde a rampa encontra o trecho reto, raios
    # raiz: a linha da raiz (58°) é FIXA em relação ao corpo: passa por y = raiz_y na altura raiz_zref (abaixo do eixo)
    # e morre na parede do corpo, logo abaixo do ombro. Se o fundo da asa (asa_zb) sobe ou desce, o ponto onde o fundo
    # reto acaba anda junto pela mesma linha (antes era raiz_y fixo: baixar o fundo empurrava a linha 5 mm para fora e
    # ela descia 8 mm a mais pela lateral do corpo, em lâmina).
    raiz_y=44.0, raiz_zref=-33.0, raiz_r=10.0, raiz_ang=58.0,
    pedestal_x=26.0,
    # --- corpo ---
    # casca de 1,2 mm (3 filetes; v3.2 e v4.1: 1,6): a carga dos rotores não passa mais pela casca (vai pela asa), o
    # piso tem os patins e as réguas como nervuras e o teto tem a sela da asa. Vale ~18 g (2,3 % do drone).
    corpo_parede=1.2, raio_topo=12.0, raio_baixo=6.0,
    bico_L=92.0, bico_n=2.2, bico_cai=6.0,     # nariz em ogiva (superelipse), a ponta cai 6 mm
    bico_corte=0.955,                          # a ogiva acaba numa face plana (Ø ~18 mm) onde a parede chegaria a 45°: imprime sem suporte
    linha_capota=-26.0,                        # a capota é a metade de cima do nariz (linha no equador: o chassi sai por cima)
    capota_bisel=64.0,                         # a partir daqui (mm à frente da antepara) a divisão desce a 45°: a ponta fica na capota
    rabo_L=32.0,
    patim_h=10.0, patim_w=4.5, patim_y=18.0,
    preenchimento=0.30,
    x_bat=-21.0,
)
if os.environ.get("V4_ZB"):                                   # experiência: fundo da asa em outra altura (todos os scripts seguem)
    P["asa_zb"] = float(os.environ["V4_ZB"])
R_PROP = P["helice_D"] / 2


# ----------------------------------------------------------------------------
# Ajudantes de desenho
# ----------------------------------------------------------------------------
def fio(p0, segs):
    """fio fechado a partir de p0 e de trechos ('L', p) ou ('A', p_meio, p) em coordenadas 3D"""
    arestas, cur = [], V(*p0)
    for s in segs:
        if (V(*s[-1]) - cur).Length < 1e-7:                   # trecho de comprimento zero: pula
            continue
        if s[0] == "L":
            nxt = V(*s[1]); arestas.append(cq.Edge.makeLine(cur, nxt))
        else:
            nxt = V(*s[2]); arestas.append(cq.Edge.makeThreePointArc(cur, V(*s[1]), nxt))
        cur = nxt
    return cq.Wire.assembleEdges(arestas)


def prisma(w, vec):
    return cq.Solid.extrudeLinear(w, [], V(*vec))


def perfil_asa(y, hx, zt, zb, r, z0=0.0):
    """seção da viga no plano y = const: bordo de cima e de baixo em arco (raio r) até 45° e depois um chanfro de 45°
    até a lateral. Deitada na mesa (lateral para baixo), nenhuma superfície fica a menos de 45° da mesa."""
    s, c = math.sin(math.radians(45)), math.cos(math.radians(45))
    s2, c2 = math.sin(math.radians(22.5)), math.cos(math.radians(22.5))
    xa, da = r * s, r * (1 - c)
    D = da + (hx - xa)
    T, Bz = zt + z0, zb + z0
    p = lambda x, z: (x, y, z)
    p0 = p(0, T)
    segs = [("A", p(r * s2, T - r * (1 - c2)), p(xa, T - da)), ("L", p(hx, T - D)), ("L", p(hx, Bz + D)), ("L", p(xa, Bz + da)),
            ("A", p(r * s2, Bz + r * (1 - c2)), p(0, Bz)), ("A", p(-r * s2, Bz + r * (1 - c2)), p(-xa, Bz + da)),
            ("L", p(-hx, Bz + D)), ("L", p(-hx, T - D)), ("L", p(-xa, T - da)), ("A", p(-r * s2, T - r * (1 - c2)), p0)]
    return fio(p0, segs)


def oct_xz(y, hx, zt, zb, ch, z0=0.0):
    """octógono no plano y = const (cavidade da viga): retângulo com os quatro cantos chanfrados a 45°"""
    T, Bz = zt + z0, zb + z0
    pts = [(hx - ch, T), (hx, T - ch), (hx, Bz + ch), (hx - ch, Bz), (-hx + ch, Bz), (-hx, Bz + ch), (-hx, T - ch), (-hx + ch, T)]
    p0 = (pts[0][0], y, pts[0][1])
    return fio(p0, [("L", (x, y, z)) for (x, z) in pts[1:] + pts[:1]])


def secao_corpo(x, w, h, rt, rb, zc):
    """seção da fuselagem no plano x = const: retângulo w x h centrado em (y = 0, z = zc), cantos de cima com raio rt
    e de baixo com raio rb. Sempre 8 arestas, na mesma ordem (para o loft)."""
    k = 1 - math.sqrt(0.5)
    y1, z1, z0 = w / 2, zc + h / 2, zc - h / 2
    p = lambda y, z: (x, y, z)
    p0 = p(y1 - rt, z1)
    segs = [("L", p(-y1 + rt, z1)), ("A", p(-y1 + rt * k, z1 - rt * k), p(-y1, z1 - rt)), ("L", p(-y1, z0 + rb)),
            ("A", p(-y1 + rb * k, z0 + rb * k), p(-y1 + rb, z0)), ("L", p(y1 - rb, z0)),
            ("A", p(y1 - rb * k, z0 + rb * k), p(y1, z0 + rb)), ("L", p(y1, z1 - rt)), ("A", p(y1 - rt * k, z1 - rt * k), p0)]
    return fio(p0, segs)


def losango_z(d, z0, z1, x, y):
    """ressalto de inserto ao longo de z com seção em losango (diagonal em x): impresso com x para cima, as faces de
    baixo ficam a 45° (sem suporte)"""
    s = cq.Solid.makeBox(d / math.sqrt(2), d / math.sqrt(2), z1 - z0, V(-d / math.sqrt(8), -d / math.sqrt(8), z0))
    return s.rotate(V(0, 0, 0), V(0, 0, 1), 45).translate(V(x, y, 0))


def cunha_x(x0, z0, x1, z1, y0, y1, zmax=200.0):
    """tudo o que está acima da reta (x0, z0)-(x1, z1), entre y0 e y1 (para cortar rampas)"""
    w = fio((x0, y0, z0), [("L", (x1, y0, z1)), ("L", (x1, y0, zmax)), ("L", (x0, y0, zmax)), ("L", (x0, y0, z0))])
    return prisma(w, (0, y1 - y0, 0))


# ----------------------------------------------------------------------------
# Ponta: o que gira (copo, motor, hélice, eixo, acoplamento), rolamentos e servo. Referencial do rotor.
# ----------------------------------------------------------------------------
def ponta_local(P, detalhe=True):
    rm, hz = P["motor_D"] / 2, P["motor_corpo_h"] / 2
    hm = P["helice_acima_eixo"] - (hz + 1.0 + P["helice_cubo_h"] / 2)
    ea, ei = P["eixo_D"] / 2, P["eixo_d"] / 2
    rbo, rbi, rbB = P["rol_eixo_D"] / 2, P["rol_eixo_d"] / 2, P["rol_eixo_B"]
    # ---------------- copo do motor (gira) ----------------
    zb1 = hm - hz                                             # fundo do motor
    zb0 = zb1 - P["copo_prato"]
    r_copo = rm + 0.6                                         # sem borda, o prato não precisa passar do motor
    base = CZ(r_copo, zb0, zb1)
    for ang in (45, 135, 225, 315):
        a = math.radians(ang)
        r0, r1 = P["motor_furo_r"]
        for r in [r0 + i * (r1 - r0) / 8 for i in range(9)]:
            base = base.cut(CZ(1.7, zb0 - 1, zb1 + 1, r * math.cos(a), r * math.sin(a)))
    base = base.cut(CZ(6.0, zb0 + 1.0, zb1 + 1))              # bolso de 2,5 mm para a ponta do eixo do motor (conferir no F90)
    # sem a borda de 2 mm da v3.2: com ela o assento do motor era impresso como uma ponte de 34 mm (fica torto); sem
    # ela o copo imprime com o assento do motor na mesa, plano, e a alma e o cubo para cima, sem suporte
    yh1 = -(rm + 0.6)
    yh0 = yh1 - P["cubo_L"]
    r_cubo = ea + 3.0
    cubo = CY(r_cubo, yh0, yh1)
    alma = B(-r_cubo, r_cubo, yh0, -(rm - 4.0), -r_cubo, zb1)
    # alma central embaixo do prato (|x| <= 3,2, entre as cabeças dos parafusos do motor): funda junto do cubo, onde o
    # momento do motor em balanço é maior, e morrendo depois do centro do motor. Na v4.1 o copo guardava 46 % da
    # energia de deformação do modo de sobe-desce (a "dobradiça" era o pescoço de 5,7 mm entre o cubo e o prato).
    # O copo imprime EM PÉ, como voa (as camadas ficam ao longo do braço: a flexão não tenta descolar camadas), com a
    # quilha na mesa e o assento do motor por cima. Para o prato não precisar de suporte: quilha de altura inteira até
    # depois do centro do motor e aletas a 45° (y = -13,2, 0 e +13,2, entre as cabeças dos parafusos do motor).
    zw = P["copo_alma_z"]
    xq = 2.5
    nerv = b3.prisma_yz([(yh0, zw), (13.8, zw), (r_copo, zw + (r_copo - 13.8)), (r_copo, zb0 + 0.5), (yh0, zb0 + 0.5)], -xq, xq)
    nerv = nerv.intersect(CZ(r_copo, zw - 1, zb1))
    pecas = [base, cubo, alma, nerv]
    for sx in (1, -1):
        # enchimento a 45° embaixo do bloco do cubo
        pecas.append(cq.Workplane("XZ", origin=(0, yh0, 0)).polyline([(sx * xq, -r_cubo), (sx * r_cubo, -r_cubo), (sx * xq, -r_cubo - (r_cubo - xq))])
                     .close().extrude(-(-(rm - 4.0) - yh0)).val())
        for yf_ in (-13.2, 0.0, 13.2):
            x0 = r_cubo if yf_ < -12.0 else xq
            a_ = min(math.sqrt(r_copo ** 2 - (abs(yf_) + 0.6) ** 2) - x0 - 0.3, zb0 - zw)
            pecas.append(cq.Workplane("XZ", origin=(0, yf_ + 0.6, 0)).polyline([(sx * x0, zb0 + 0.3), (sx * x0, zb0 - a_), (sx * (x0 + a_), zb0), (sx * (x0 + a_), zb0 + 0.3)])
                         .close().extrude(1.2).val())
    copo = U(*pecas)
    copo = C(copo, CY(ea, yh0 - 1.0, yh1 - 0.8))
    if detalhe:                                               # passagem dos fios do motor para dentro do eixo
        copo = C(copo, CY(ei, yh0 - 1.0, yh1 + 1.0), CZ(ei - 0.4, -r_cubo - 2.0, zb1 + 1.0, 0.0, yh1 - 1.9))
    motor = U(CZ(rm, hm - hz, hm + hz), CZ(2.0, hm + hz, hm - hz + P["motor_total_h"]))
    zh0 = hm + hz + 1.0
    zh1 = zh0 + P["helice_cubo_h"]
    helice = U(CZ(P["helice_cubo_D"] / 2, zh0, zh1),
               B(-R_PROP, R_PROP, -9.0, 9.0, (zh0 + zh1) / 2 - 1.5, (zh0 + zh1) / 2 + 1.5))
    disco = CZ(R_PROP, (zh0 + zh1) / 2 - 2.0, (zh0 + zh1) / 2 + 2.0)
    cubo_helice = CZ(P["helice_cubo_D"] / 2, zh0, zh1)
    # ---------------- rolamentos, eixo, acoplamento ----------------
    yc1 = yh0 - 0.6                                           # face do nariz da asa (0,6 mm do cubo: calço)
    yb1a = yc1 - 0.5; yb1b = yb1a - rbB                       # rolamento 1 (de fora): entra pela face do nariz
    yb2a = yb1a - P["rol_eixo_vao"]; yb2b = yb2a - rbB        # rolamento 2 (de dentro): entra pelo lado do servo
    rolamentos = U(C(CY(rbo, yb1b, yb1a), CY(rbi, yb1b - 0.1, yb1a + 0.1)),
                   C(CY(rbo, yb2b, yb2a), CY(rbi, yb2b - 0.1, yb2a + 0.1)))
    y_bloco = yb2b                                            # fim do nariz fechado (para dentro dele a asa é bipartida)
    yac1 = y_bloco - 0.6
    ya0 = yac1 - 3.0
    eixo = C(CY(ea, ya0, yh1 - 0.8), CY(ei, ya0 - 0.1, yh1))
    if detalhe:
        eixo = eixo.cut(B(-ei, ei, yb2a + 1.5, yb1b - 1.5, -ea - 1.0, -ei + 0.5)) # janela de baixo: saída dos fios
    rb = P["braco_servo_r"]
    r_ac = rb + 0.8
    y_f = yac1 - P["acopl_L"] - 0.6                          # topo do servo
    servo, sv = servo_solido(P, y_f)
    braco_servo = U(CY(4.0, y_f + 0.2, y_f + 2.4),
                    B(-3.15, 3.15, y_f + 0.2, y_f + 2.4, -rb, 0.0).intersect(CY(rb, y_f + 0.1, y_f + 2.5)))
    # acoplamento: abraçadeira partida (um M2 de aperto atravessado), sem folga no giro. O bolso tem a forma do braço
    # do servo; o rasgo de aperto e o parafuso não estão modelados (≈ 0,2 g).
    acopl = CY(r_ac, y_f + 0.6, yac1)
    acopl = C(acopl, CY(4.05, y_f, y_f + 2.8), CY(2.9, y_f, y_f + P["servo_estria_h"] + 0.5),
              B(-3.2, 3.2, y_f, y_f + 2.8, -rb - 0.3, 0.4), CY(ea, ya0 - 0.01, yac1 + 0.1))
    cotas = dict(y_f=y_f, hm=hm, hz=hz, z_helice=(zh0 + zh1) / 2, cubo_helice=cubo_helice, servo=sv, yc1=yc1,
                 y_bloco=y_bloco, yb=(yb1a, yb1b, yb2a, yb2b), y_rolamentos=((yb1a + yb1b) / 2, (yb2a + yb2b) / 2),
                 ya0=ya0, yac1=yac1, yh=(yh0, yh1), zb=(zb0, zb1), r_ac=r_ac, r_cubo=r_cubo,
                 eixo_furo_mm2=math.pi * ei ** 2, rbo=rbo, ea=ea, ei=ei)
    fixas = [("servo", servo), ("rolamentos do eixo", rolamentos)]
    gira = [("copo do motor", copo), ("motor", motor), ("hélice", helice), ("eixo", eixo), ("acoplamento", acopl),
            ("braço do servo", braco_servo)]
    return fixas, gira, disco, cotas


# ----------------------------------------------------------------------------
# Asa: viga-caixão de motor a motor, pedestal sobre o corpo, tampas da frente e fitas de carbono
# ----------------------------------------------------------------------------
def silhueta(P, cc, W, R, extra=6.0):
    """Contorno (y, z) da asa vista de frente, para y >= 0, de (0, vale do topo) até (0, dentro do corpo): asa de
    gaivota. Topo: vale no meio, rampa de asa_alfa graus, crista em arco, trecho reto sobre o servo e, sobre o nariz
    dos rolamentos, uma descida até quase o diâmetro do cubo do copo (a asa "morre" no eixo do rotor).
    Fundo: nariz em chanfro, fundo reto, arco da raiz e a linha da raiz, que morre no ombro do corpo."""
    zR, yR = R.z, R.y
    zt, zb = zR + P["asa_zt"], zR + P["asa_zb"]
    al = math.radians(P["asa_alfa"]); ya, Rc, Rv = P["asa_ya"], P["asa_Rc"], P["asa_Rv"]
    z0 = zt - math.tan(al) * ya
    Cv = (0.0, z0 + Rv / math.cos(al))
    Tv = (Rv * math.sin(al), Cv[1] - Rv * math.cos(al))
    Cc = (ya + Rc * math.tan(al / 2), zt - Rc)
    Tc1 = (Cc[0] - Rc * math.sin(al), Cc[1] + Rc * math.cos(al))
    Yn = yR + cc["yc1"]
    y_t0, z_n = yR + cc["y_bloco"] - 1.0, zR - (cc["rbo"] + 3.3)
    incl = (z_n - zb) / (Yn - y_t0)
    y_tb, z_tn = yR + cc["y_bloco"] + 1.0, zR + cc["rbo"] + 2.4      # o topo desce do começo do nariz até a face da ponta
    desc = (zt - z_tn) / (Yn - y_tb)
    rr = P["raiz_r"]
    fi = math.radians(P["raiz_ang"])
    yb0 = P["raiz_y"] - (P["raiz_zref"] - P["asa_zb"]) / math.tan(fi)      # onde a linha da raiz encontra o fundo reto
    d = (-math.cos(fi), -math.sin(fi))
    tl = rr * math.tan(fi / 2)
    cen = (yb0 + tl, zb - rr)
    T2 = (yb0 + d[0] * tl, zb + d[1] * tl)
    y_in = 18.0
    z_in = zb + d[1] * (yb0 - y_in) / math.cos(fi)
    p0 = (0.0, Cv[1] - Rv)
    pts = [("A", (Rv * math.sin(al / 2), Cv[1] - Rv * math.cos(al / 2)), Tv), ("L", Tc1),
           ("A", (Cc[0] - Rc * math.sin(al / 2), Cc[1] + Rc * math.cos(al / 2)), (Cc[0], zt)),
           ("L", (y_tb, zt)), ("L", (Yn + extra, z_tn - desc * extra)), ("L", (Yn + extra, z_n + incl * extra)), ("L", (y_t0, zb)),
           ("L", (yb0 + tl, zb)),
           ("A", (cen[0] - rr * math.sin(fi / 2), cen[1] + rr * math.cos(fi / 2)), T2), ("L", (y_in, z_in)), ("L", (0.0, z_in))]

    def topo(y):
        y = abs(y)
        if y <= Tv[0]:
            return Cv[1] - math.sqrt(Rv * Rv - y * y)
        if y <= Tc1[0]:
            return Tv[1] + math.tan(al) * (y - Tv[0])
        if y <= Cc[0]:
            return Cc[1] + math.sqrt(Rc * Rc - (y - Cc[0]) ** 2)
        if y <= y_tb:
            return zt
        return zt - desc * (y - y_tb)
    return p0, pts, dict(zv=p0[1], Yn=Yn, y_t0=y_t0, z_n=z_n, zt=zt, zb=zb, topo=topo)


def fio_yz(p0, pts, x0=0.0):
    """fio fechado no plano x = x0 a partir do meio contorno (y >= 0), espelhado em y"""
    esq = [(s[0],) + tuple((x0, q[0], q[1]) for q in s[1:]) for s in pts]
    cadeia = [(x0, p0[0], p0[1])] + [e[-1] for e in esq]
    dire = []
    for i in range(len(esq) - 1, -1, -1):
        s = esq[i]; dest = cadeia[i]
        if s[0] == "L":
            dire.append(("L", (x0, -dest[1], dest[2])))
        else:
            dire.append(("A", (x0, -s[1][1], s[1][2]), (x0, -dest[1], dest[2])))
    return fio((x0, p0[0], p0[1]), esq + dire)


def solido_yz(p0, pts, x0, x1):
    return prisma(fio_yz(p0, pts, x0), (x1 - x0, 0, 0))


def pilha(w0, niveis):
    """Meio sólido (x >= 0) a partir do fio w0 no plano x = 0: prismas empilhados, cada um afunilando até o recuo do
    nível seguinte. niveis: [(x, recuo)], começando em (0, 0). É o bordo arredondado em facetas: deitado na mesa
    (x para baixo), nenhuma faceta fica a menos de 45° da mesa."""
    partes, w = [], w0
    for (xa, ra), (xb, rb_) in zip(niveis[:-1], niveis[1:]):
        ang = math.degrees(math.atan2(rb_ - ra, xb - xa))
        f = cq.Face.makeFromWires(w)
        s = cq.Solid.extrudeLinear(f, V(xb - xa, 0, 0), taper=ang)
        if s.BoundingBox().xmin < xa - 1e-3:                  # a face estava virada para -x
            s = s.mirror("YZ", (xa, 0, 0))
        partes.append(s)
        w = cq.Workplane("XY").add(s).faces(">X").val().outerWire()
    return U(*partes) if len(partes) > 1 else partes[0]


def niveis_bordo(hx, r):
    s = math.sin(math.radians(45))
    xa = r * s
    rec = lambda x: r - math.sqrt(r * r - x * x)
    xs = [0.0, 0.44 * xa, 0.76 * xa, xa]
    return [(x, rec(x)) for x in xs] + [(hx, rec(xa) + hx - xa)]


def x_frente_tunel(P):
    """onde o teto do túnel acaba e a capota começa: no plano de encaixe do XT60, 0,5 mm atrás da metade fixa (ela fica
    na zona aberta por cima, para o chassi da eletrônica sair com o conector preso nele)"""
    x_g1 = P["x_bat"] + P["bolso"][0] / 2 + P["gaveta_t"]
    return x_g1 + P["xt60_zona"] / 2 + 2.0 - 0.5


def asa(P, cc, W, R, detalhe=True):
    """Asa-longarina em caixão FECHADO, de motor a motor, numa peça só. Devolve dict com: asa, tampa_e (a janela do
    servo, na face da frente), fitas, cotas.
    Por que fechada (v4.3): o torque do servo só chega ao corpo pela torção da asa. Um caixão fechado de 17 x 42 mm
    dá ~500 N·m/rad entre o servo e a raiz; as duas meias-canas da v4.2 (asa + tampa comprida), ~40 N·m/rad se a
    emenda escorregar: da ordem da rigidez do próprio servo, ou seja, folga e mola a mais no eixo que a pesquisa
    estuda. A janela do servo tem 42 mm: curta o bastante para o empenamento restringido segurar a torção.
    Fitas de carbono em rasgos POR FORA (coladas depois de imprimir, ficam à vista): uma no topo (2 lâminas de
    5 x 0,6, acompanha a gaivota) e duas baixas, na face da frente e na de trás (3 x 1, retas, de nariz a nariz), que
    são as mesas do sobe-desce (com a de cima) e do frente-trás (uma com a outra)."""
    hx, r = P["asa_hx"], P["asa_r"]
    t, tt, tp = P["asa_t"], P["asa_teto"], P["asa_piso"]
    zR, yR = R.z, R.y
    p0, pts, sc = silhueta(P, cc, W, R)
    Yn, zt, zbg = sc["Yn"], sc["zt"], sc["zb"]
    Yb = yR + cc["y_bloco"]
    H = P["bolso"][2] + P["gaveta_t"] + 1.0 + P["gaveta_folga"] + 2 * P["corpo_parede"]
    rt, rbx = P["raio_topo"], P["raio_baixo"]
    corpo_f = lambda folga, x0, x1: prisma(secao_corpo(x0, W + 2 * folga, H + 2 * folga, rt + folga, rbx + folga, -H / 2), (x1 - x0, 0, 0))
    sv = cc["servo"]
    sW = P["servo_W"] / 2
    y_f = yR + cc["y_f"]
    ys0 = y_f - P["servo_H"]
    zo = P["orelha_vao"] / 2 + 0.15
    # ---------------- sólido de fora: silhueta com o bordo em facetas, cortada no nariz e no corpo ----------------
    w0 = fio_yz(p0, pts)
    meio_f = pilha(w0, niveis_bordo(hx, r))
    viga = U(meio_f, meio_f.mirror("YZ"))
    viga = viga.intersect(B(-hx - 1, hx + 1, -Yn, Yn, -40, 200))
    _dbg("viga (silhueta com bordo em facetas)", viga)
    # bolhas das orelhas: a orelha de cima do servo (12 mm de largura, até +10,3 mm do eixo) não cabe debaixo do bordo
    # arredondado; duas quinas baixas a cobrem com 0,42 mm de casca (um filete) (mais alto que isso entra nos 10 mm da hélice)
    zbo = zR + sv["zc"] + zo + 0.42
    ye0, ye1 = yR + sv["yo0"] - 0.9, yR + sv["yo1"] + 0.9
    bolha = prisma(fio((-6.6, ye0, zR + 5.0), [("L", (-6.6, ye0, zbo - 0.5)), ("L", (-6.1, ye0, zbo)), ("L", (6.1, ye0, zbo)),
                                               ("L", (6.6, ye0, zbo - 0.5)), ("L", (6.6, ye0, zR + 5.0)), ("L", (-6.6, ye0, zR + 5.0))]),
                   (0, ye1 - ye0, 0))
    # faixa lateral das fitas baixas (frente e trás) e janela dos fios, logo acima da fita da frente
    zs0 = zbg + 5.5; zs1 = zs0 + P["fita_lado"][0] + 0.2
    Ys = sc["y_t0"] - 0.5
    zw0, zw1 = zs1 + 1.8, zs1 + 8.3
    # espinha: bandeja na frente da torre do meio, assentada no teto do corpo; leva os fios para a capota
    # v4.4: a espinha virou CARENAGEM DA RAIZ, larga (40 mm no pé) e fechada. O pilone de 17 mm que liga a asa ao corpo
    # era a mola dos dois modos de frente-trás (torção em z no antissimétrico, flexão em y no simétrico: 74 % e 29 % da
    # energia de deformação da asa estavam ali); com a carenagem a caixa de torção do pilone passa de 17 x 72 para
    # 39 x 40-72 mm. Fica sobre o corpo: não faz sombra nova nas hélices. Termina na seção da espinha da capota.
    xp, z_p1, z_p0 = round(x_frente_tunel(P) - 0.3, 2), 8.0, zw1 + 1.6

    def trap(x, yb_, zb_, yt_, zt_):
        return fio((x, -yb_, zb_), [("L", (x, yb_, zb_)), ("L", (x, yt_, zt_)), ("L", (x, -yt_, zt_)), ("L", (x, -yb_, zb_))])
    # teto a 45° (a asa imprime com x para cima: mais deitado que isso fica pendurado por dentro)
    esp = cq.Solid.makeLoft([trap(hx - 2.0, 20.0, -9.0, 11.0, z_p1 + (xp - hx + 2.0)), trap(xp, 13.0, -3.0, 9.0, z_p1)], True)
    contato = "desenho" if detalhe else P.get("fe_contato", "colado")
    # nos elementos finitos "colado" a asa entra 0,4 mm na casca do corpo (volumes sobrepostos malham bem; superfícies
    # curvas quase coincidentes, não)
    fg = {"desenho": 0.15, "colado": -0.4, "parafusos": 0.45}[contato]
    fora = C(U(viga, esp, bolha, bolha.mirror("XZ")), corpo_f(fg, -60, 60))
    _dbg("fora (viga + carenagem + bolhas - corpo)", fora)
    # ---------------- cavidades ----------------
    hxi = hx - t
    d_in = 2.85
    w_in = w0.offset2D(-d_in, "arc")
    w_in = max(w_in, key=lambda w: cq.Face.makeFromWires(w).Area())
    oco_m = pilha(w_in, [(0.0, 0.0), (hxi - 3.2, 0.0), (hxi, 3.2)])
    oco_t = U(oco_m, oco_m.mirror("YZ"))
    oco_m2 = pilha(w_in, [(0.0, 0.0), (hxi - 4.6, 0.0), (hxi, 4.6)])      # quilha: teto mais em "V" (ponte curta na impressão)
    oco_t2 = U(oco_m2, oco_m2.mirror("YZ"))
    oco = oco_t.intersect(B(-hx, hx, -Yb, Yb, zbg + tp, 200))                       # acima do convés
    oco_q = C(oco_t2.intersect(B(-hx, hx, -80, 80, -40, zbg)), corpo_f(fg + 1.6, -60, 60))   # quilha, abaixo do convés
    _dbg("oco (acima do convés)", oco); _dbg("oco_q (quilha)", oco_q)
    yb1a, yb1b, yb2a, yb2b = cc["yb"]
    furos = [CY(cc["rbo"], yR + yb1b, Yn + 0.1, 0, zR), CY(cc["rbo"], Yb - 0.1, yR + yb2a, 0, zR),
             CY(cc["ea"] + 1.0, yR + yb2a - 0.1, yR + yb1b + 0.1, 0, zR)]
    if detalhe:
        furos.append(B(-cc["ei"], cc["ei"], yR + yb2a + 1.5, yR + yb1b - 1.5, zR - 12.0, zR - cc["ea"] + 0.2))
    # v4.4: o alívio debaixo dos rolamentos virou um canal de 11 mm (paredes de 3,2 mm, maciças; por ele descem os fios do motor): o nariz oco de parede fina
    # guardava 35 % da energia de deformação da asa no frente-trás simétrico
    alivio = oco_t.intersect(B(-5.5, 5.5, Yb - 0.1, yR + yb1b - 1.0, -40, zR - (cc["rbo"] + 2.4)))
    nariz_e = U(*furos, alivio)
    _dbg("nariz_e", nariz_e)
    # espinha oca, aberta na frente e para dentro da torre
    zi_boca = z_p1 - 2.0                                       # teto de dentro: 2 mm abaixo do de fora na vertical (1,4 mm de parede)
    esp_o = cq.Solid.makeLoft([trap(hxi - 0.5, 18.4, -9.0, 9.4, zi_boca + (xp - hxi + 0.5)),
                               trap(xp + 1.0, 11.4, -9.0, 7.7, zi_boca - 1.0)], True)
    esp_o = C(esp_o, corpo_f(fg + 1.6, -60, 60), B(hxi - 1, hx, -40, 40, -40, zbg + tp))
    _dbg("esp_o (oco da carenagem)", esp_o)
    # ---------------- rasgos das fitas, por fora ----------------
    fw, ft = P["fita"]                                         # fita de cima: 2 lâminas de 5 x 0,6 coladas no lugar
    fl_w, fl_t = P["fita_lado"]                                # fitas baixas: 3 x 1
    afund = r - math.sqrt(r * r - (fw / 2 + 0.1) ** 2)
    prof = afund + ft + 0.1                                    # fundo do rasgo: a fita fica rente nas bordas e 0,4 mm abaixo no meio
    Yft = yR + sv["yo0"] - 0.9 - 1.0
    w_f = max(w0.offset2D(-prof, "arc"), key=lambda w: cq.Face.makeFromWires(w).Area())
    w_a = max(w0.offset2D(-afund, "arc"), key=lambda w: cq.Face.makeFromWires(w).Area())
    zona_t = B(-fw / 2 - 0.1, fw / 2 + 0.1, -Yft, Yft, zbg + tp + 6.0, 200)
    rasgo_t = C(prisma(w0, (fw + 0.2, 0, 0)).translate(V(-fw / 2 - 0.1, 0, 0)), prisma(w_f, (fw + 0.4, 0, 0)).translate(V(-fw / 2 - 0.2, 0, 0))).intersect(zona_t)
    fita_t = C(prisma(w_a, (fw, 0, 0)).translate(V(-fw / 2, 0, 0)), prisma(w_f, (fw + 0.2, 0, 0)).translate(V(-fw / 2 - 0.1, 0, 0))).intersect(
        B(-fw / 2, fw / 2, -Yft + 0.3, Yft - 0.3, zbg + tp + 6.0, 200))
    rasgo_f = B(hx - fl_t - 0.1, hx + 0.2, -Ys, Ys, zs0, zs1)
    rasgo_r = B(-hx - 0.2, -hx + fl_t + 0.1, -Ys, Ys, zs0, zs1)
    fita_f = B(hx - fl_t - 0.05, hx - 0.05, -Ys + 0.3, Ys - 0.3, zs0 + 0.1, zs0 + 0.1 + fl_w)
    fita_r = B(-hx + 0.05, -hx + fl_t + 0.05, -Ys + 0.3, Ys - 0.3, zs0 + 0.1, zs0 + 0.1 + fl_w)
    casca = C(fora, oco, oco_q, nariz_e, nariz_e.mirror("XZ"), esp_o)
    _dbg("casca 1 (fora - ocos)", casca)
    # ---------------- reforços por dentro (lado esquerdo; espelha) ----------------
    add = []
    for zc_ in (sv["z1"] - 3.0, sv["zc"], sv["z0"] + 3.0):   # réguas de aperto do servo (as da frente saem com a tampa)
        add.append(B(-hx, hx, ys0 + 1.0, y_f - 8.4, zR + zc_ - 1.2, zR + zc_ + 1.2))
    zduto = zR + sv["zc"] - P["orelha_vao"] / 2 - 0.6

    def caverna(y0, y1, z0=-40.0, z1=200.0):
        return B(-hx, hx, y0, y1, z0, z1)
    add.append(caverna(ys0 - 1.6, ys0 - 0.4, zduto))
    for (y0, y1) in ((yR + sv["yo0"] - 1.5, yR + sv["yo0"] - 0.25), (yR + sv["yo1"] + 0.25, yR + sv["yo1"] + 1.5)):
        add.append(caverna(y0, y1, zR + sv["z1"] + 0.3))
        add.append(caverna(y0, y1, zduto, zR + sv["z0"] - 0.3))
    y_torre = 13.5
    add.append(caverna(y_torre - 1.2, y_torre, zbg + tp + 5.5))   # parede da torre do meio (os fios passam por baixo)
    # cavernas em anel: apoiam a parede da frente, que é impressa por último, como ponte (a asa imprime deitada)
    y_jan0 = ys0 - 6.7
    for yc_ in (21.3, 28.6):
        if yc_ < y_jan0 - 2.0:
            zc1 = sc["topo"](yc_) - tt - 2.6
            add.append(C(caverna(yc_ - 0.4, yc_ + 0.4), B(-(hxi - 2.6), hxi - 2.6, yc_ - 1, yc_ + 1, zbg + tp + 2.6, zc1)))
    # calço por dentro dos rasgos das fitas baixas (a parede tem 1,2 mm e o rasgo, 1,1)
    add.append(B(hxi - 1.2, hxi + 0.01, 0.0, Ys + 1.0, zs0 - 1.0, zs1 + 1.0))
    add.append(B(-hxi - 0.01, -hxi + 1.2, 0.0, Ys + 1.0, zs0 - 1.0, zs1 + 1.0))
    # parede de trás do pilone (abaixo do convés): 1,2 -> 1,8 mm (é a caixa de torção do frente-trás). Só a de trás:
    # a asa imprime com a face de trás na mesa, e um calço na parede da frente ficaria pendurado (576 mm² no verificador).
    # (nenhuma face do calço coincide com uma face da casca: faces coplanares deixam a união do OpenCascade instável)
    add.append(B(-hxi - 0.3, -hxi + 0.6, -1.0, 46.0, -40.0, zbg + tp - 0.7))
    # parede de trás do painel de fora (a da frente tem a janela do servo): 1,2 -> 1,6 mm
    add.append(B(-hxi - 0.3, -hxi + 0.4, 40.0, Yb + 0.6, zbg + 1.0, 200.0))
    reforco = U(*add).intersect(fora)
    meio_anel = C(caverna(-0.4, 0.4), B(-(hxi - 2.6), hxi - 2.6, -1, 1, zbg + tp + 2.6, sc["topo"](0.0) - tt - 2.6)).intersect(fora)
    livre = U(B(-sW - 0.02, sW + 0.02, ys0 - 0.3, y_f + 0.2, zR + sv["z0"] - 0.15, zR + sv["z1"] + 0.15),
              B(-sW - 0.1, sW + 0.1, yR + sv["yo0"] - 0.15, yR + sv["yo1"] + 0.15, zR + sv["zc"] - zo, zR + sv["zc"] + zo),
              CY(cc["r_ac"] + 0.4, y_f - 0.1, Yb + 0.1, 0, zR), CY(3.2, y_f - 0.5, y_f + 4.2, 0, zR))
    reforco = C(reforco, livre)
    _dbg("reforco", reforco); _dbg("meio_anel", meio_anel)
    casca = U(casca, reforco, reforco.mirror("XZ"), meio_anel)
    _dbg("casca 2 (+ reforços)", casca)
    # ---------------- parafusos ----------------
    furos_corpo_xy = [(-4.3, 12.5), (-4.3, -12.5), (19.0, 12.5), (19.0, -12.5)]
    pos = [(ys0 - 3.6, zR + 2.0), (ys0 - 3.6, zR - 15.0), (y_f + 3.9, zR - 14.0)]      # 3 x M2,5 da tampa do servo
    if contato == "parafusos":                                # elementos finitos, hipótese pessimista: só encosta em volta dos parafusos
        # os 4 calços entram numa união só: unidos um de cada vez, o OpenCascade dava o 4º (19; -12,5) como "todo dentro"
        # da casca depois de unir o 3º e o calço sumia de um lado (achado pelo teste de simetria, cad/v4/diag/teste_asa.py)
        casca = U(casca, cq.Compound.makeCompound([CZ(5.0, 0.0, fg + 1.0, x, y) for (x, y) in furos_corpo_xy]))
    if detalhe:
        ress = U(*[cq.Solid.makeCylinder(3.0, 2 * hx, V(-hx, y, z), V(1, 0, 0)) for (y, z) in pos]).intersect(fora)
        casca = C(U(casca, ress, ress.mirror("XZ")), livre, livre.mirror("XZ"))
        _dbg("  casca + ressaltos da tampa", casca)
        furos_p = []
        for (y, z) in pos:
            for sy in (1, -1):
                furos_p.append(cq.Solid.makeCylinder(1.35, 30, V(-0.1, sy * y, z), V(1, 0, 0)))             # passagem
                furos_p.append(cq.Solid.makeCylinder(2.5, 1.3, V(hx - 1.2, sy * y, z), V(1, 0, 0)))         # cabeça escareada
                furos_p.append(cq.Solid.makeCylinder(1.8, 4.6, V(-4.5, sy * y, z), V(1, 0, 0)))             # inserto M2,5
        for (x, y) in furos_corpo_xy:                         # asa x corpo: 4 x M3 por dentro do túnel
            casca = casca.fuse(losango_z(7.6, 0.15, 7.0, x, y).cut(corpo_f(fg, -60, 60)))
            _dbg(f"  casca + ressalto do inserto ({x}, {y})", casca)
            furos_p.append(CZ(2.0, -3.0, 5.8, x, y))
        casca = limpar(casca)
        _dbg("  casca limpa", casca)
        casca = C(casca, *furos_p)
        _dbg("  casca - furos dos parafusos", casca)
        # (a passagem dos fios torre -> carenagem é a própria boca da carenagem, acima do convés e da fita da frente)
        for sy in (1, -1):                                    # pino da gangorra (Ø4 x 20), na raiz da asa, na altura do CG
            casca = casca.cut(CY(2.0, min(sy * 24.6, sy * 46.0), max(sy * 24.6, sy * 46.0), 0.0, P.get("pino_z_v4", -4.0)))
            _dbg(f"  casca - furo do pino da gangorra ({sy})", casca)
    casca = C(casca, rasgo_t, rasgo_f, rasgo_r)
    _dbg("casca 3 (parafusos e rasgos das fitas)", casca)
    # ---------------- a janela do servo (tampa) ----------------
    zona_e = B(sW + 0.05, hx + 0.1, y_jan0, Yb - 0.01, zR + sv["zc"] - zo - 0.1, zR + sv["zc"] + zo + 0.1)
    fgt = 0.1 if detalhe else 0.0
    tampa_e = casca.intersect(B(sW + 0.05, hx + 0.1, y_jan0 + fgt, Yb - 0.01 - fgt, zR + sv["zc"] - zo - 0.1 + fgt, zR + sv["zc"] + zo + 0.1 - fgt))
    asa_s = C(casca, zona_e, zona_e.mirror("XZ"))
    _dbg("tampa_e (bruta)", tampa_e); _dbg("asa_s (bruta)", asa_s)

    def so_o_maior(sol, nome):                                # tira lascas soltas (< 5 mm³) que sobram dos cortes
        ps = sorted(sol.Solids(), key=lambda q: -q.Volume())
        resto = sum(q.Volume() for q in ps[1:])
        assert resto < 30.0, f"{nome}: {len(ps)} sólidos, {resto:.1f} mm³ fora do maior"
        return ps[0]
    asa_s, tampa_e = so_o_maior(asa_s, "asa"), so_o_maior(tampa_e, "tampa do servo")
    assert asa_s.isValid() and tampa_e.isValid(), "asa ou tampa do servo inválida (rodar cad/v4/diag/asa_zb.py para achar a etapa)"
    cot = dict(Yn=Yn, Yb=Yb, zbg=zbg, ztg=zt, hx=hx, zv=sc["zv"], furos_corpo=furos_corpo_xy, z_p1=z_p1, xp=xp,
               L_fita_t=round(2 * Yft - 0.6, 1), L_fita_lado=round(2 * Ys - 0.6, 1), y_torre=y_torre, janela=(y_jan0, Yb, zR + sv["zc"] - zo - 0.1, zR + sv["zc"] + zo + 0.1),
               z_fita_lado=(zs0, zs1))
    fe = dict(fita_t=rasgo_t, fita_f=rasgo_f.intersect(fora), fita_r=rasgo_r.intersect(fora))
    return dict(asa=asa_s, tampa_e=tampa_e, fita_t=fita_t, fita_f=fita_f, fita_r=fita_r, cotas=cot, fora=fora, fe=fe)


# ----------------------------------------------------------------------------
# Fuselagem em loft, capota, chassi da eletrônica, gaveta
# ----------------------------------------------------------------------------
def corpo_e_gaveta(P, furos_asa=(), detalhe=True):
    """Fuselagem (túnel fechado + banheira do nariz), capota (metade de cima do nariz + a ponta), chassi da eletrônica
    (sai por cima com tudo preso nele) e gaveta (bandeja + cauda aparafusada).
    detalhe=False (elementos finitos): sem aba, ressaltos, cavernas e folgas; as peças encostam e a malha as cola."""
    t = P["corpo_parede"]
    bl, bw, bh = P["bolso"]
    gt, gf = P["gaveta_t"], P["gaveta_folga"]
    gw = bw + 2 * gt
    tw = gw + 2 * gf
    W = tw + 2 * t
    tz_in = gt + bh + 1.0 + gf
    H = tz_in + 2 * t
    rt, rbx = P["raio_topo"], P["raio_baixo"]
    xb = P["x_bat"]
    x_g1 = xb + bl / 2 + gt
    x_g0 = xb - bl / 2 - gt
    x_ant = x_g1 + P["xt60_zona"]
    x_c = x_frente_tunel(P)
    Ln, uc = P["bico_L"], P["bico_corte"]
    x_nariz = x_ant + Ln * uc
    zl = P["linha_capota"]
    x_b = x_ant + P["capota_bisel"]
    fino = detalhe
    zf = -H + t
    # Nos elementos finitos a gaveta é desenhada 1,2 mm menor dos lados e por baixo e encosta no túnel só onde encosta
    # de verdade (réguas, calços, testeira): uma fresta de 0,3 mm entre superfícies curvas não dá para malhar.
    ins = 0.0 if fino else 1.2

    # ---------------- casca: túnel prismático + nariz em ogiva truncada ----------------
    def lei(u):
        return (1.0 - u ** P["bico_n"]) ** (1.0 / P["bico_n"])

    def secoes(dt, us, alto=None):
        ws = []
        for u in us:
            s = lei(u)
            w, h = W * s - 2 * dt, H * s - 2 * dt
            zc = -H / 2 - P["bico_cai"] * u * u
            m = min(w, h)
            r1 = max(min((rt - dt) * s + (0.49 * m - (rt - dt) * s) * u ** 3, 0.49 * m), 0.4)
            r2 = max(min((rbx - dt) * s + (0.49 * m - (rbx - dt) * s) * u ** 3, 0.49 * m), 0.4)
            if alto is None:
                ws.append(secao_corpo(x_ant + Ln * u, w, h, r1, r2, zc))
            else:                                             # "poço": mesma largura, altura sobrando (projeção vertical)
                ws.append(secao_corpo(x_ant + Ln * u, w, alto, 0.5, 0.5, -40.0))
        return ws

    def teto_dentro(x):
        u = max(0.0, (x - x_ant) / Ln)
        return -H / 2 - P["bico_cai"] * u * u + H * lei(u) / 2 - t

    us_f = [0.0, 0.10, 0.25, 0.42, 0.58, 0.72, 0.84, 0.92, uc]
    us_d = [0.0, 0.10, 0.25, 0.42, 0.58, 0.72, 0.84, 0.92, uc - t / Ln]

    memo = {}

    def interior(dt):
        """sólido por dentro da casca, a dt da superfície de fora (túnel + nariz)"""
        k = round(dt, 3)
        if k not in memo:
            x0 = x_g0 - 1.0
            tun = prisma(secao_corpo(x0, W - 2 * dt, H - 2 * dt, rt - dt, max(rbx - dt, 0.5), -H / 2), (x_ant - x0 + 0.02, 0, 0))
            memo[k] = U(tun, cq.Solid.makeLoft(secoes(dt, us_d)))
        return memo[k]

    def banda(d0, d1, caixa):
        return C(interior(d0), interior(d1)).intersect(caixa)

    tunel_f = prisma(secao_corpo(x_g0, W, H, rt, rbx, -H / 2), (x_ant - x_g0 + 0.01, 0, 0))
    nariz_f = cq.Solid.makeLoft(secoes(0.0, us_f))
    casca = C(U(tunel_f, nariz_f), interior(t))
    # patins ao longo do corpo, com as pontas em rampa de 45° (imprimem em pé, sem suporte)
    x_p0, x_p1 = x_g0 + 10.0, x_ant + 30.0
    for sy in (1, -1):
        y0 = sy * P["patim_y"] - P["patim_w"] / 2
        pt = B(x_p0, x_p1, y0, y0 + P["patim_w"], -H - P["patim_h"], -H + 1.2)
        pt = C(pt, cunha_x(x_p0 + P["patim_h"], -H - P["patim_h"] - 0.01, x_p0 - 0.1, -H + 0.01, y0 - 1, y0 + 6, zmax=-H - P["patim_h"] - 30),
               cunha_x(x_p1 + 0.1, -H + 0.01, x_p1 - P["patim_h"], -H - P["patim_h"] - 0.01, y0 - 1, y0 + 6, zmax=-H - P["patim_h"] - 30))
        casca = casca.fuse(C(pt, interior(t)))
        # régua de apoio da gaveta no piso do túnel (enche a folga de baixo)
        casca = casca.fuse(B(x_g0 + 6.0, x_g1 - 6.0, sy * 13.0 - 2.0, sy * 13.0 + 2.0, zf - 0.05, zf + gf + (-0.05 if fino else ins)))
    casca = limpar(casca)
    # ---------------- divisão: corpo (túnel + banheira) e capota (metade de cima + ponta, em bisel de 45°) ----------------
    zmin = -H - 30.0
    bisel = prisma(fio((x_b, -W, zl), [("L", (x_nariz + 40.0, -W, zl)), ("L", (x_nariz + 40.0, -W, zmin)),
                                         ("L", (x_b + (zl - zmin), -W, zmin)), ("L", (x_b, -W, zl))]), (0, 2 * W, 0))
    zona_capota = U(B(x_c, x_nariz + 5.0, -W, W, zl, 30.0), bisel)
    capota = casca.intersect(zona_capota)
    corpo = limpar(casca.cut(zona_capota))
    xe = x_ant + 2.4 + 4.0 + P["esc"][0] / 2
    zt0 = zf + 5.0 + P["esc"][2] + 3.0                          # bandeja 3 mm acima do ESC
    x_pe = xe + P["fc"][0] / 2 + 1.0
    xs, zs = x_c + 4.2, zl + 2.5                               # parafusos de trás da capota (radiais, M2,5)
    if fino:
        # cavernas que seguram a antepara (embaixo da aba), aba de centragem da capota e ressaltos dos insertos
        for (x0, x1) in ((x_ant - 1.2, x_ant), (x_ant + 2.3, x_ant + 3.5)):
            corpo = corpo.fuse(banda(t - 0.1, t + 3.0, B(x0, x1, -W, W, -H, zl - 3.5)))
        cx0, cx1 = x_c + 0.6, x_b - 1.0
        corpo = corpo.fuse(U(banda(t - 0.1, t + 1.35, B(cx0, cx1, -W, W, zl - 3.0, zl)),
                             banda(t + 0.15, t + 1.35, B(cx0, cx1, -W, W, zl - 0.01, zl + 5.0))))
        for sy in (1, -1):
            ya, yb_ = min(0.0, sy * 40.0), max(0.0, sy * 40.0)
            res = U(banda(t - 0.1, t + 3.9, B(xs - 3.2, xs + 3.2, ya, yb_, zl - 3.0, zl)),
                    banda(t + 0.15, t + 3.9, B(xs - 3.2, xs + 3.2, ya, yb_, zl - 0.01, zl + 5.0)))
            for k in (1, 2, 3):                                 # degraus de 45° por baixo (o corpo imprime em pé: x para cima)
                cx = B(xs - 3.2 - 0.95 * k, xs - 3.2 - 0.95 * (k - 1) + 0.01, ya, yb_, zl - 3.0, zl + 5.0)
                res = U(res, banda(t - 0.1, t + 3.9 - 0.95 * k, cx.intersect(B(-500, 500, -W, W, zl - 3.0, zl))),
                        banda(t + 0.15, t + 3.9 - 0.95 * k, cx.intersect(B(-500, 500, -W, W, zl - 0.01, zl + 5.0))))
            corpo = corpo.fuse(res)
            corpo = corpo.cut(cq.Solid.makeCylinder(1.7, 4.3, V(xs, sy * (W / 2 - t - 0.1 - 4.2), zs), V(0, sy, 0)))      # inserto M2,5
            capota = capota.cut(cq.Solid.makeCylinder(1.4, t + 2.0, V(xs, sy * (W / 2 - t - 1.0), zs), V(0, sy, 0)))      # passagem
        corpo = limpar(corpo)
        for (x, y) in furos_asa:                                # parafusos da asa no teto do túnel
            corpo = corpo.cut(CZ(1.7, -t - 1, 1.0, x, y))
    # capota: espinha dorsal (cobre os fios que vêm da asa), nervuras que abraçam o topo da antepara, furo do parafuso da frente
    z_p1 = 8.0
    x_e1 = x_c + 26.0
    esp_f = b3.prisma_yz([(-13.0, -3.0), (13.0, -3.0), (9.0, z_p1 + 0.2), (-9.0, z_p1 + 0.2)], x_c, x_e1)
    esp_d = b3.prisma_yz([(-11.4, -4.0), (11.4, -4.0), (7.9, z_p1 - 1.4), (-7.9, z_p1 - 1.4)], x_c - 1.0, x_e1 - 3.0)
    rampa = cunha_x(x_c + 14.0, z_p1 + 0.21, x_e1 + 0.01, -0.3, -20, 20)
    rampa_d = cunha_x(x_c + 13.0, z_p1 - 1.39, x_e1 - 2.0, -1.7, -20, 20)
    espinha = C(C(esp_f, rampa), C(esp_d, rampa_d), interior(t))
    capota = U(capota, espinha)
    if fino:
        for (x0, x1) in ((x_ant - 1.45, x_ant - 0.25), (x_ant + 2.55, x_ant + 3.75)):
            capota = capota.fuse(banda(t - 0.1, t + 3.0, B(x0, x1, -W, W, zl + 5.6, 5.0)))
        capota = capota.cut(B(x_c + 1.5, x_c + 13.0, -7.5, 7.5, -t - 3.6, 0.6))    # os fios descem da espinha para o nariz
        capota = capota.cut(CZ(1.4, -30.0, 30.0, x_pe + 1.0, 0.0))                 # parafuso da frente (M2,5, no mastro do chassi)
        capota = limpar(capota)
    # ---------------- chassi da eletrônica: antepara + bandeja + pé + mastro + berço do capacitor (imprime de lado) ----------------
    zg0 = -H + t + gf
    z_x = zg0 + gt + bh - 8.0
    fch = 0.25 if fino else 0.0
    e_fe = 0.0 if fino else 0.6                                 # elementos finitos: o chassi entra 0,6 mm na casca (colado)
    cav = interior(t + fch - e_fe)
    ant = prisma(secao_corpo(x_ant + 0.05, W - 2 * t - 2 * fch + 2 * e_fe, H - 2 * t - 2 * fch + 2 * e_fe, rt - t + e_fe, max(rbx - t, 0.5) + e_fe, -H / 2), (2.2, 0, 0))
    ant = C(ant, B(x_ant - 1, x_ant + 4, -8.0, 8.0, z_x - 4.3, z_x + 4.3),              # janela do XT60 de painel
            B(x_ant - 1, x_ant + 4, -17.0, 17.0, zf + 3.0, z_x - 9.0),                 # passagem dos fios do ESC e do ar
            B(x_ant - 1, x_ant + 4, -30.0, 30.0, -4.0, 10.0))
    if fino:
        ant = C(ant, *[cq.Solid.makeCylinder(1.3, 5.0, V(x_ant - 1.0, sy * 10.25, z_x), V(1, 0, 0)) for sy in (1, -1)])
    bandeja = B(x_ant + 2.0, xe + P["fc"][0] / 2 + 3.0, -21.0, 21.0, zt0, zt0 + 2.0)
    bandeja = C(bandeja, B(xe - 12.0, xe + 12.0, -9.0, 9.0, zt0 - 1, zt0 + 3))          # janela central (cabo FC-ESC, ar)
    pe = C(B(x_pe, x_pe + 2.0, -19.0, 19.0, zf - 3.0, zt0 + 0.1), B(x_pe - 1, x_pe + 3, -13.0, 13.0, zf + 5.0, zt0 - 3.0))
    z_teto = teto_dentro(x_pe + 1.0)
    mastro = U(B(x_pe, x_pe + 2.0, -4.0, 4.0, zt0, z_teto + 3.0), B(x_pe - 2.0, x_pe + 4.0, -4.0, 4.0, z_teto - 6.5, z_teto + 3.0))
    zcap = zt0 + 6.0
    berco = B(x_pe + 1.9, x_pe + 13.0, -6.0, 6.0, zcap - 6.5, zcap - 5.1)
    chassi = U(ant, bandeja, pe, mastro, berco).intersect(cav)
    if fino:
        poco = U(prisma(secao_corpo(x_c + 0.3, W - 2 * (t + 1.6), 200.0, 0.5, 0.5, -40.0), (x_ant - x_c - 0.28, 0, 0)),
                 cq.Solid.makeLoft(secoes(t + 1.6, us_d, alto=200.0)))
        chassi = chassi.intersect(poco)
        chassi = chassi.cut(CZ(1.7, z_teto - 5.5, z_teto + 4.0, x_pe + 1.0, 0.0))        # inserto M2,5 do parafuso da frente
    chassi = limpar(chassi)
    # ESC pendurado embaixo da bandeja (4 espaçadores), controladora em cima (4 amortecedores de silicone M2)
    esc = B(xe - P["esc"][0] / 2, xe + P["esc"][0] / 2, -P["esc"][1] / 2, P["esc"][1] / 2, zt0 - 3.0 - P["esc"][2], zt0 - 3.0)
    fc_z0 = zt0 + 2.0 + 4.0
    fc = B(xe - P["fc"][0] / 2, xe + P["fc"][0] / 2, -P["fc"][1] / 2, P["fc"][1] / 2, fc_z0, fc_z0 + P["fc"][2])
    cap = cq.Solid.makeCylinder(5.0, 24.0, V(x_pe + 7.5, -12.0, zcap), V(0, 1, 0))      # capacitor atravessado, no berço
    rx = B(xe - 21.0, xe - 8.0, -5.5, 5.5, fc_z0 + P["fc"][2] + 0.5, fc_z0 + P["fc"][2] + 3.5)
    xg = xe - 4.0                                                # GPS/bússola (reserva): colado por dentro do teto da capota
    zg1 = teto_dentro(xg + P["gps"][0]) - 0.6
    gps = B(xg, xg + P["gps"][0], -P["gps"][1] / 2, P["gps"][1] / 2, zg1 - P["gps"][2], zg1)
    # ---------------- gaveta: bandeja (imprime deitada) + cauda (imprime de ponta para baixo), 2 x M2,5 ----------------
    hg = gt + bh
    gav = (cq.Workplane("XY").box(x_g1 - x_g0, gw - 2 * ins, hg - ins, centered=(False, True, False)).translate((x_g0, 0, zg0 + ins))
           .edges("|X and >Z").fillet(P["bolso_r"] + gt - ins).edges("|X and <Z").chamfer(3.0).val())
    bolso = (cq.Workplane("XY").box(bl, bw - 2 * ins, bh - ins, centered=(True, True, False)).translate((xb, 0, zg0 + gt + ins))
             .edges("|X").fillet(P["bolso_r"] - ins).val())
    gav = C(gav, bolso, B(x_g0 - 1, x_g1 - gt, -gw, gw, zg0 + gt + 34.0, 1.0))
    z_par = zg0 + gt + 17.0
    # calços laterais na ponta de lâminas flexíveis (rasgo em U na parede): apertam a gaveta contra as paredes do túnel
    for sy in (1, -1):
        for xc in (x_g0 + 16.0, x_g1 - 16.0):
            y0, y1 = (gw / 2 - ins - 0.05, gw / 2 + gf) if sy > 0 else (-gw / 2 - gf, -gw / 2 + ins + 0.05)
            gav = gav.fuse(B(xc - 3.0, xc + 3.0, y0, y1, zg0 + 20.0, zg0 + 26.0))
            if fino:
                yw0, yw1 = (gw / 2 - gt - 0.1, gw / 2 + 0.1) if sy > 0 else (-gw / 2 - 0.1, -gw / 2 + gt + 0.1)
                for cx0, cx1, cz0, cz1 in ((xc - 5.0, xc - 4.2, zg0 + 12.0, zg0 + 30.0), (xc + 4.2, xc + 5.0, zg0 + 12.0, zg0 + 30.0),
                                           (xc - 5.0, xc + 5.0, zg0 + 29.2, zg0 + 30.0)):
                    gav = gav.cut(B(cx0, cx1, yw0, yw1, cz0, cz1))
        # calço de cima na parede da frente: enche a folga do teto (a gaveta não sobe nem bate)
        gav = gav.fuse(B(x_g1 - gt - 5.0, x_g1, sy * 4.5 - 2.5, sy * 4.5 + 2.5, zg0 + hg - 0.05, zg0 + hg + (1.0 + gf if not fino else 0.85)))
        # canal por onde passam as cabeças dos parafusos da asa (M3 abaulado, 1,65 mm para dentro do teto) quando a gaveta corre
        gav = gav.cut(B(x_g1 - gt - 6.0, x_g1 + 3.2, sy * 12.5 - 3.7, sy * 12.5 + 3.7, -t - 2.05, 2.0))
        if fino:
            gav = gav.cut(cq.Solid.makeCylinder(1.4, gt + 2.0, V(x_g0 - 1.0, sy * 17.0, z_par), V(1, 0, 0)))
    bat = (cq.Workplane("XY").box(76.0, 43.0, 43.0, centered=(True, True, False))
           .translate((x_g1 - gt - 38.0 - 2.0, 0, zg0 + gt + 1.0 + ins / 2)).edges("|X").fillet(10.0 - ins).val())
    Lx, wx, hx_ = P["xt60"]
    x_meio = x_g1 + (x_ant - x_g1) / 2.0 + 2.0
    xt_fixo = B(x_meio, x_ant, -wx / 2, wx / 2, z_x - hx_ / 2, z_x + hx_ / 2)
    xt_gav = B(x_g1, x_meio, -wx / 2, wx / 2, z_x - hx_ / 2, z_x + hx_ / 2)
    zq = z_x - hx_ / 2 - 2
    moldura = U(B(x_g1, x_g1 + 3.0, -wx / 2 - 2, wx / 2 + 2, zq, z_x + hx_ / 2 + 2),
                b3.prisma_yz([(-wx / 2 - 2, zq), (wx / 2 + 2, zq), (wx / 2 + 2, zq - 3.0), (-wx / 2 - 2, zq - 3.0)], x_g1, x_g1 + 3.0)
                .intersect(cunha_x(x_g1 - 0.01, zq - 3.01, x_g1 + 3.01, zq + 0.01, -30, 30)))
    gav = U(gav, moldura.cut(xt_gav))
    # cauda: carenagem de trás da gaveta, com a lingueta da trava, a testeira que centra na boca do túnel e 2 orelhas
    Lr = P["rabo_L"]
    esc_r = [(0.0, 1.0, 0.0), (0.33, 0.90, 0.8), (0.67, 0.70, 2.2), (1.0, 0.42, 4.0)]     # (posição, escala, subida do centro)
    tc = 0.8                                                    # casca da cauda: 2 filetes (é carenagem e puxador)

    def secoes_r(dt, x_ini, x_fim):
        ws = []
        for i_, (u, e, c) in enumerate(esc_r):
            x = x_g0 - Lr * u
            x = x_ini if i_ == 0 else (x_fim if i_ == len(esc_r) - 1 else x)
            w_, h_ = (W - 0.4) * e - 2 * dt, (H - 0.4) * e - 2 * dt
            ws.append(secao_corpo(x, w_, h_, max(rt * e - dt, 0.6), max(rbx * e - dt, 0.6), -H / 2 + c))
        return ws
    rab = cq.Solid.makeLoft(secoes_r(0.0, x_g0, x_g0 - Lr), True)       # facetado: inclinação garantida < 45° (imprime de ponta para baixo)
    rab_d = cq.Solid.makeLoft(secoes_r(tc, x_g0 + 0.01, x_g0 - Lr + 1.2), True)
    cauda = C(rab, rab_d)
    for sy in (1, -1):                                          # orelhas dos parafusos (por baixo em rampa de 45°)
        ya, yb_ = (14.0, 30.0) if sy > 0 else (-30.0, -14.0)
        pts = [(x_g0, sy * 14.0), (x_g0, sy * 30.0), (x_g0 - 26.0, sy * 30.0), (x_g0 - 10.0, sy * 14.0)]
        ore = cq.Workplane("XY", origin=(0, 0, z_par - 3.5)).polyline(pts).close().extrude(7.0).val().intersect(rab)
        cauda = cauda.fuse(ore)
        if fino:
            cauda = cauda.cut(cq.Solid.makeCylinder(1.7, 6.0, V(x_g0 - 5.9, sy * 17.0, z_par), V(1, 0, 0)))
    trava = U(B(x_g0, x_g0 + P["trava_L"], -6.0, 6.0, 0.0, 1.6),
              b3.prisma_yz([(-6.0, -0.4), (6.0, -0.4), (6.0, -3.0), (-6.0, -3.0)], x_g0 - 3.6, x_g0 + 0.01),
              cq.Workplane("XZ", origin=(0, 6.0, 0)).polyline([(x_g0 - 3.6, -0.5), (x_g0 - 1.5, 1.6), (x_g0 + 0.01, 1.6), (x_g0 + 0.01, -0.5)]).close().extrude(12.0).val())
    ft_ = 0.3 if fino else -0.8
    testeira = C(prisma(secao_corpo(x_g0 - 0.01, W - 2 * t - ft_, H - 2 * t - ft_, rt - t, max(rbx - t, 0.5), -H / 2), (4.0, 0, 0)),
                 prisma(secao_corpo(x_g0 - 0.5, W - 2 * t - ft_ - 2.4, H - 2 * t - ft_ - 2.4, rt - t - 1.2, 0.5, -H / 2), (5.0, 0, 0)))
    testeira = testeira.intersect(B(x_g0 - 1, x_g0 + 5, -W, W, zg0 + gt + 35.0, 5.0))
    cauda = U(cauda, trava, testeira)
    return dict(corpo=corpo, capota=capota, chassi=chassi, gaveta=gav, cauda=cauda, bolso=bolso, bateria=bat, xt_fixo=xt_fixo,
                xt_gav=xt_gav, esc=esc, fc=fc, cap=cap, rx=rx, gps=gps, W=W, H=H, x_ant=x_ant, x_nariz=x_nariz, x_g0=x_g0,
                x_g1=x_g1, x_meio=x_meio, z_x=z_x, zg0=zg0, zt0=zt0, xe=xe, zf=zf, x_c=x_c, x_b=x_b, zl=zl, x_pe=x_pe,
                z_par=z_par, xs=xs, zs=zs)


def geometria(P, detalhe=True):
    g = {}
    fix_l, gira_l, disco_l, cc = ponta_local(P, detalhe)
    y_r = (P["helice_D"] + P["folga_discos"]) / 2
    z_R = P["z_R"]
    R = V(0.0, y_r, z_R)
    t = P["corpo_parede"]
    W = P["bolso"][1] + 2 * P["gaveta_t"] + 2 * P["gaveta_folga"] + 2 * t
    A = asa(P, cc, W, R, detalhe)
    cg_ = corpo_e_gaveta(P, A["cotas"]["furos_corpo"], detalhe)
    H = cg_["H"]
    esp = lambda s: s.mirror("XZ")
    fix_e = [(n, s.translate(R)) for (n, s) in fix_l]
    gira_e = [(n, s.translate(R)) for (n, s) in gira_l]
    disco_e = disco_l.translate(R)
    fixas = ([("corpo", "impressa", cg_["corpo"]), ("capota", "impressa", cg_["capota"]),
              ("chassi da eletrônica", "impressa", cg_["chassi"]), ("asa", "impressa", A["asa"]),
              ("tampa do servo esq.", "impressa", A["tampa_e"]), ("tampa do servo dir.", "impressa", esp(A["tampa_e"])),
              ("fita de cima", "mecanismo", A["fita_t"]), ("fita da frente", "mecanismo", A["fita_f"]), ("fita de trás", "mecanismo", A["fita_r"]),
              ("controladora", "eletronica", cg_["fc"]), ("ESC", "eletronica", cg_["esc"]),
              ("capacitor", "eletronica", cg_["cap"]), ("receptor", "eletronica", cg_["rx"]),
              ("GPS (reserva)", "eletronica", cg_["gps"]), ("XT60 fixo", "miudezas", cg_["xt_fixo"]),
              ("cabeças dos parafusos da asa", "miudezas",
               U(*[CZ(2.85, -t - 1.65, -t, x, y) for (x, y) in A["cotas"]["furos_corpo"]]))]
             + [(n + " esq.", grp(n), s) for (n, s) in fix_e]
             + [(n + " dir.", grp(n), esp(s)) for (n, s) in fix_e])
    gaveta = [("gaveta", "impressa", cg_["gaveta"]), ("cauda da gaveta", "impressa", cg_["cauda"]), ("bateria", "bateria", cg_["bateria"]),
              ("XT60 da bateria", "miudezas", cg_["xt_gav"])]
    forma = {"corpo": "arco", "capota": "arco", "asa": "arco", "tampa do servo esq.": "arco", "tampa do servo dir.": "arco",
             "fita de cima": "arco"}
    eixo = (lambda c: ((c.x, c.y, c.z), (1.0, 0.0, 0.0)))
    cx = V(cg_["x_meio"], 0.0, cg_["z_x"])
    g.update(dict(
        fixas=fixas + gaveta,
        gira_e=[(n + " esq.", grp(n), s) for (n, s) in gira_e],
        gira_d=[(n + " dir.", grp(n), esp(s)) for (n, s) in gira_e],
        disco_e=disco_e, disco_d=esp(disco_e), R_e=R, R_d=V(0.0, -y_r, z_R),
        cubo_e=cc["cubo_helice"].translate(R), cubo_d=esp(cc["cubo_helice"].translate(R)),
        y_r=y_r, z_R=z_R, z_helice=z_R + cc["z_helice"], cotas=cc, cotas_asa=A["cotas"], H=H, W=W,
        gaveta=gaveta, bolso_gaveta=cg_["bolso"],
        xt60_fixo=(cg_["xt_fixo"], eixo(cx)), xt60_gaveta=(cg_["xt_gav"], eixo(cx)),
        guiado_antes_do_engate_mm=round((cg_["x_g1"] - cg_["x_g0"]) - P["xt60_engate"], 1),
        eixo_ponta_furo_mm2=min(cc["eixo_furo_mm2"], 2 * cc["ei"] * (P["rol_eixo_vao"] - P["rol_eixo_B"] - 3.0),
                                (2 * (P["asa_hx"] - P["asa_t"])) * 4.5),
        forma=forma, encaixe={"braço do servo": ["servo"], "eixo": ["rolamentos do eixo"]},
        corpo_info=cg_, asa_fora=A["fora"], fitas_fe=A["fe"],
    ))
    return g


def grp(n):
    return {"servo": "servo", "rolamentos do eixo": "mecanismo", "copo do motor": "impressa", "motor": "propulsao",
            "hélice": "propulsao", "braço do servo": "mecanismo", "eixo": "mecanismo", "acoplamento": "impressa"}[n]


# ----------------------------------------------------------------------------
# Massas
# ----------------------------------------------------------------------------
MASSA_FIXA = dict(b32.MASSA_FIXA)
MASSA_FIXA.update({
    "cabeças dos parafusos da asa": (0.0, "já contadas em 'parafusos, insertos e pinos' (aqui só o volume, para o verificador)", True),
    "hélice": (P["helice_m"], "Gemfan F8041 de 2 pás: 7,79 g (GetFPV, RaceDayQuads)", False),
})

GRAFITE, LARANJA = (0.22, 0.24, 0.27), (0.96, 0.42, 0.06)
COR_ESPECIAL = {"corpo": GRAFITE, "asa": GRAFITE, "tampa do servo": GRAFITE, "capota": (0.30, 0.32, 0.36), "acoplamento": GRAFITE,
                "gaveta": LARANJA, "cauda": LARANJA, "copo do motor": LARANJA, "fita": (0.05, 0.05, 0.06), "chassi": (0.60, 0.62, 0.66)}


def cor(nome, grupo):
    for k, c in COR_ESPECIAL.items():
        if nome.startswith(k):
            return c
    return b3.cor(nome, grupo)


def massa_da_peca(nome, grupo, s, vol):
    if grupo == "impressa":
        A = area(s)
        casca = min(vol, A * P["parede"])
        return P["rho_petg"] * (casca + (vol - casca) * P["preenchimento"]), "CAD (PETG, 4 filetes, 30 %)", True
    if nome.startswith("fita"):
        return P["rho_carbono"] * vol, "fita de carbono pultrudado (1,6 g/cm³, estimativa) x volume", True
    if nome.startswith("eixo"):
        return P["rho_aluminio"] * vol, "alumínio 6061 (2,70 g/cm³) x volume do CAD", False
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
            ("parafusos, insertos e pinos", P["parafusos_m"], (0, 0, -5), (150, 120, 40), "estimativa")):
        a, b, h = dims
        I = [[m * (b * b + h * h) / 12, 0, 0], [0, m * (a * a + h * h) / 12, 0], [0, 0, m * (a * a + b * b) / 12]]
        linhas.append(dict(nome=nome, grupo="miudezas", lado="fixa", massa_g=m, cg=c, I=I, fonte=fonte, estimativa=True))
    for s, lado in ((1, "esq"), (-1, "dir")):
        linhas.append(dict(nome=f"fios do motor {lado}.", grupo="miudezas", lado="fixa", massa_g=P["fios_motor_m"],
                           cg=(0, s * (g["y_r"] - 60), g["z_R"] - 24), I=[[0.0] * 3 for _ in range(3)],
                           fonte="estimativa (extensão dos fios)", estimativa=True))
    return linhas


def calcular(detalhe=True):
    g = geometria(P, detalhe)
    linhas = montar_massas(g)
    M, cg, I = somar(linhas)
    return g, linhas, M, cg, I


def ajustar(detalhe=True):
    """A posição da bateria (e do corpo inteiro, que anda com ela) em x põe o CG na linha dos rotores; o pino da
    gangorra vai para a altura do CG."""
    for det in (False, detalhe):                              # 1ª volta com a geometria simples (rápida), 2ª com a de verdade
        g, linhas, M, cg, I = calcular(det)
        do_corpo = ("corpo", "capota", "chassi", "controladora", "ESC", "capacitor", "receptor", "GPS", "XT60", "gaveta",
                    "cauda", "bateria", "cabos de sinal")
        m_mov = sum(l["massa_g"] for l in linhas if l["nome"].startswith(do_corpo))
        P["x_bat"] = round(P["x_bat"] - M * cg[0] / m_mov, 2)
        P["pino_z_v4"] = round(cg[2], 1)
    return calcular(detalhe)


# ----------------------------------------------------------------------------
# Exportação
# ----------------------------------------------------------------------------
STL = {  # arquivo: (peça, quantidade, rotação para imprimir (eixo, graus), como imprimir)
    "fuselagem": ("corpo", 1, ((0, 1, 0), -90), "em pé sobre a boca de trás do túnel (nariz para cima), sem suporte, com aba (brim) de 5 mm"),
    "capota": ("capota", 1, ((0, 1, 0), -90), "em pé sobre a borda de trás (ponta para cima), sem suporte, com aba (brim)"),
    "chassi_da_eletronica": ("chassi da eletrônica", 1, ((1, 0, 0), 90), "de lado, sem suporte"),
    "gaveta": ("gaveta", 2, None, "deitada, com o piso na mesa, sem suporte; uma por bateria"),
    "cauda_da_gaveta": ("cauda da gaveta", 2, ((0, 1, 0), -90), "de ponta para baixo (lingueta para cima), sem suporte, com aba (brim)"),
    "asa": ("asa", 1, ((0, 1, 0), -90), "deitada com a face de trás na mesa, sem suporte (a face da frente fecha em ponte sobre as cavernas: ligar a detecção de pontes)"),
    "tampa_do_servo_esq": ("tampa do servo esq.", 1, ((0, 1, 0), 90), "face de fora na mesa, sem suporte"),
    "tampa_do_servo_dir": ("tampa do servo dir.", 1, ((0, 1, 0), 90), "face de fora na mesa, sem suporte"),
    "copo_do_motor": ("copo do motor esq.", 2, None, "em pé, como voa: quilha na mesa e assento do motor por cima, sem suporte, com aba (brim); passar o ferro (ironing) no assento"),
    "acoplamento": ("acoplamento esq.", 2, ((1, 0, 0), 90), "em pé, sem suporte"),
}


def exportar(g, out, nome="bicoptero_v4"):
    import trimesh
    import numpy as np
    os.makedirs(os.path.join(out, "stl"), exist_ok=True)
    asm = cq.Assembly(name=nome)
    for lado, lista in (("fixo", g["fixas"]), ("rotor_esq", g["gira_e"]), ("rotor_dir", g["gira_d"])):
        for (n, gr, s) in lista:
            asm.add(s, name=f"{lado}__{slug(n)}", color=cq.Color(*cor(n, gr)))
    asm.save(os.path.join(out, nome + ".step"))
    todas = g["fixas"] + g["gira_e"]
    impressas = []
    for arq, (pn, q, rot, como) in STL.items():
        s = [s for (n, gr, s) in todas if n == pn][0]
        if rot:
            s = s.rotate(V(0, 0, 0), V(*rot[0]), rot[1])
        bb = s.BoundingBox()
        s2 = s.translate(V(-bb.center.x, -bb.center.y, -bb.zmin))
        cq.exporters.export(s2, os.path.join(out, "stl", arq + ".stl"), tolerance=0.02, angularTolerance=0.1)
        cx = b3.caixa(s2)
        impressas.append(dict(arquivo=f"stl/{arq}.stl", quantidade=q, caixa_mm=cx, como_imprimir=como,
                              cabe_na_mesa=max(cx[:2]) <= 220 and cx[2] <= 250))
    exportar_glb(g, out, nome)
    return impressas


def malha_com_normais(s, tol, ang):
    """Triângulos de cada face com as normais da superfície exata do CAD, sem juntar vértices de faces diferentes:
    no visualizador as curvas ficam lisas e as quinas entre faces continuam vivas. (Sem normais no glTF, o three.js
    pinta cada triângulo chapado e as peças curvas parecem facetadas.)"""
    import numpy as np
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location
    from OCP.BRepLib import BRepLib_ToolTriangulatedShape
    from OCP.TopAbs import TopAbs_REVERSED
    BRepMesh_IncrementalMesh(s.wrapped, tol, False, ang, True)
    Vs, Ns, Ts, o = [], [], [], 0
    for f in s.Faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if tri is None or tri.NbTriangles() == 0:
            continue
        BRepLib_ToolTriangulatedShape.ComputeNormals_s(f.wrapped, tri)
        tr = loc.Transformation()
        v = np.array([(lambda q: (q.X(), q.Y(), q.Z()))(tri.Node(i).Transformed(tr)) for i in range(1, tri.NbNodes() + 1)])
        nn = np.array([(lambda d: (d.X(), d.Y(), d.Z()))(tri.Normal(i).Transformed(tr)) for i in range(1, tri.NbNodes() + 1)])
        t = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
        if f.wrapped.Orientation() == TopAbs_REVERSED:
            t = t[:, [0, 2, 1]]
        # normal dos vértices no mesmo sentido da face (para fora): confere contra a normal geométrica dos triângulos
        gn = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]).sum(axis=0)
        if np.dot(gn, nn[t].sum(axis=(0, 1))) < 0:
            nn = -nn
        Vs.append(v); Ns.append(nn); Ts.append(t + o); o += len(v)
    return np.vstack(Vs), np.vstack(Ns), np.vstack(Ts)


def exportar_glb(g, out, nome="bicoptero_v4"):
    import trimesh
    import numpy as np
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
            fino_ = n.startswith(("corpo", "capota", "asa", "cauda"))
            vs, ns, ts = malha_com_normais(s, 0.04 if fino_ else 0.08, 0.10 if fino_ else 0.25)
            m = trimesh.Trimesh(vertices=vs / 1000.0 - piv[lado], faces=ts, vertex_normals=ns, process=False)
            c = [((v + 0.055) / 1.055) ** 2.4 for v in cor(n, gr)]
            alpha = 150 if n.startswith("hélice") else 255
            m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=[int(255 * c[0]), int(255 * c[1]), int(255 * c[2]), alpha],
                metallicFactor=0.25 if gr in ("mecanismo", "propulsao") else 0.0, roughnessFactor=0.55,
                alphaMode="BLEND" if alpha < 255 else "OPAQUE", doubleSided=True))
            cena.add_geometry(m, node_name=f"{lado}__{slug(n)}", geom_name=f"{lado}__{slug(n)}", parent_node_name=lado)
    cena.export(os.path.join(out, nome + ".glb"), include_normals=True)


def resumo(g, linhas, M, cg, I, impressas=()):
    k = 1e-9
    lado_e = lambda l: l["lado"] == "esq"
    Mr, cgr, _ = somar(linhas, lado_e)
    R = g["R_e"]
    _, _, Ir_eixo = somar(linhas, lado_e, eixo_ref=[R.x, cgr[1], R.z])
    # Im com a hélice de 3 pás (11,6 g): mesma geometria, só a massa e a inércia da hélice mudam
    D = P["helice_D"]; dm = P["helice_m_3pas"] - P["helice_m"]
    zh = g["z_helice"] - g["z_R"]
    Im3 = Ir_eixo[1][1] + dm * (D * D / 24 + zh * zh)
    H_eixo = g["z_R"] - cg[2]
    braco = H_eixo + 2 * Mr * (cgr[2] - g["z_R"]) / M
    grupos = {}
    for l in linhas:
        grupos[l["grupo"]] = grupos.get(l["grupo"], 0.0) + l["massa_g"]
    bb = cq.Compound.makeCompound([s for (_, _, s) in g["fixas"] + g["gira_e"] + g["gira_d"]]).BoundingBox()
    return dict(
        versao="CAD v4 (16/12/2026): asa-longarina monobloco de motor a motor, fuselagem em loft, chassi da eletrônica",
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
        parte_que_gira={"massa_g": round(Mr, 1), "cg_mm": [round(v, 1) for v in cgr],
                        "cg_acima_do_eixo_mm": round(cgr[2] - g["z_R"], 1), "Im_eixo_kgm2": Ir_eixo[1][1] * k,
                        "Im_eixo_kgm2_helice_3_pas": Im3 * k},
        bateria_x_mm=P["x_bat"],
        massa_por_grupo_g={k2: round(v, 1) for k2, v in grupos.items()},
        pecas=[dict(id=slug(l["nome"]), nome=l["nome"], grupo=l["grupo"], massa_g=round(l["massa_g"], 2), fonte=l["fonte"],
                    estimativa=l["estimativa"], cg_mm=[round(v, 1) for v in l["cg"]]) for l in linhas],
        impressas=list(impressas),
        parametros={k2: v for k2, v in P.items()},
    )


def main(out, exportar_arquivos=True):
    os.makedirs(out, exist_ok=True)
    g, linhas, M, cg, I = ajustar()
    impressas = exportar(g, out) if exportar_arquivos else []
    r = resumo(g, linhas, M, cg, I, impressas)
    with open(os.path.join(out, "massas_v4.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    return r, g, linhas


if __name__ == "__main__":
    r, g, linhas = main(sys.argv[1] if len(sys.argv) > 1 else "saida")
    print(json.dumps({k: v for k, v in r.items() if k not in ("pecas", "parametros", "impressas")}, ensure_ascii=False, indent=1))
