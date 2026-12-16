"""
Diagnóstico fino: captura os sólidos intermediários da asa (pelo gancho _dbg) e refaz, um passo de cada vez e SEM a
limpeza automática, as operações do bloco dos parafusos, para ver qual delas devolve um sólido inválido e onde.
Uso: python cad/v4/diag/asa_etapas.py ZB [chave=valor ...]
"""
import math, os, resource, sys, time
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
resource.setrlimit(resource.RLIMIT_AS, (int(float(os.environ.get("V4_MEM_GB", "5")) * 1024 ** 3),) * 2)
os.environ["V4_DIAG_ASA"] = "1"
import cadquery as cq
import bicoptero_v4 as m4
from OCP.BRepCheck import BRepCheck_Analyzer

P = m4.P
P["asa_zb"] = float(sys.argv[1])
for k, v in [a.split("=") for a in sys.argv[2:]]:
    P[k] = float(v)
fix_l, gira_l, disco_l, cc = m4.ponta_local(P, True)
R = m4.V(0.0, (P["helice_D"] + P["folga_discos"]) / 2, P["z_R"])
W = P["bolso"][1] + 2 * P["gaveta_t"] + 2 * P["gaveta_folga"] + 2 * P["corpo_parede"]


class Pare(Exception):
    pass


guard = {}


def pega(nome, s=None):
    if s is not None:
        guard[nome.strip()] = s
    if nome.strip().startswith("casca 2"):
        raise Pare()


m4._dbg = pega
try:
    m4.asa(P, cc, W, R, True)
except Pare:
    pass
casca2, fora = guard["casca 2 (+ reforços)"], guard["fora (viga + carenagem + bolhas - corpo)"]


def rel(nome, s):
    ana = BRepCheck_Analyzer(s.wrapped)
    ok = ana.IsValid()
    print(f"{nome}: válido={ok} sólidos={len(s.Solids())} faces={len(s.Faces())} vol={s.Volume():.1f}", flush=True)
    if not ok:
        n = 0
        for f in s.Faces():
            if not ana.IsValid(f.wrapped):
                b = f.BoundingBox(); n += 1
                if n <= 12:
                    print(f"     face ruim {f.geomType()}: x[{b.xmin:.2f},{b.xmax:.2f}] y[{b.ymin:.2f},{b.ymax:.2f}] z[{b.zmin:.2f},{b.zmax:.2f}] área={f.Area():.3f}")
        ne = sum(1 for e in s.Edges() if not ana.IsValid(e.wrapped))
        print(f"     faces ruins: {n}; arestas ruins: {ne}")
    return ok


hx = P["asa_hx"]; zR, yR = R.z, R.y
sv = cc["servo"]; sW = P["servo_W"] / 2
y_f = yR + cc["y_f"]; ys0 = y_f - P["servo_H"]; Yb = yR + cc["y_bloco"]
zo = P["orelha_vao"] / 2 + 0.15
B, CY = m4.B, m4.CY
pos = [(ys0 - 3.6, zR + 2.0), (ys0 - 3.6, zR - 15.0), (y_f + 3.9, zR - 14.0)]
print("ressaltos (y, z):", [(round(a, 2), round(b, 2)) for a, b in pos])
livre = m4.U(B(-sW - 0.02, sW + 0.02, ys0 - 0.3, y_f + 0.2, zR + sv["z0"] - 0.15, zR + sv["z1"] + 0.15),
             B(-sW - 0.1, sW + 0.1, yR + sv["yo0"] - 0.15, yR + sv["yo1"] + 0.15, zR + sv["zc"] - zo, zR + sv["zc"] + zo),
             CY(cc["r_ac"] + 0.4, y_f - 0.1, Yb + 0.1, 0, zR), CY(3.2, y_f - 0.5, y_f + 4.2, 0, zR))
rel("casca 2", casca2)
rel("livre", livre)
cils = [cq.Solid.makeCylinder(3.0, 2 * hx, m4.V(-hx, y, z), m4.V(1, 0, 0)) for (y, z) in pos]
for i, c in enumerate(cils):
    r1 = c.intersect(fora)
    rel(f"ressalto {i} ∩ fora", r1)
    a = casca2.fuse(r1)
    ok = rel(f"   casca 2 + ressalto {i} (sem limpar)", a)
    if ok:
        rel(f"   casca 2 + ressalto {i} (limpo)", a.clean())
ress = cils[0].fuse(cils[1]).fuse(cils[2])
rel("3 cilindros unidos (sem limpar)", ress)
ress_l = ress.clean(); rel("3 cilindros unidos (limpo)", ress_l)
ri = ress_l.intersect(fora); rel("ress ∩ fora", ri)
a = casca2.fuse(ri); rel("casca 2 + ress (sem limpar)", a)
a = a.fuse(ri.mirror("XZ")); rel("  + espelho (sem limpar)", a)
al = a.clean(); rel("  limpo", al)
b = a.cut(livre); rel("  (sem limpar) - livre", b)
b = b.cut(livre.mirror("XZ")); rel("  (sem limpar) - livre espelhado", b)
bl = b.clean(); rel("  limpo no fim", bl)
