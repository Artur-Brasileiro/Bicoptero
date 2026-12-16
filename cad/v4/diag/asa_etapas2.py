"""
Diagnóstico fino 2: por que a união da casca com um ressalto cilíndrico sai inválida, e se sumindo com as faces
coplanares (tampas do cilindro no mesmo plano da face lateral da asa) o problema some.
Uso: python cad/v4/diag/asa_etapas2.py ZB [chave=valor ...]
"""
import os, resource, sys, time
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
resource.setrlimit(resource.RLIMIT_AS, (int(float(os.environ.get("V4_MEM_GB", "5")) * 1024 ** 3),) * 2)
os.environ["V4_DIAG_ASA"] = "1"
import cadquery as cq
import bicoptero_v4 as m4
from OCP.BRepCheck import BRepCheck_Analyzer, BRepCheck_ListOfStatus
from OCP.TopAbs import TopAbs_WIRE, TopAbs_EDGE, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer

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


def estados(ana, sub, dentro=None):
    r = ana.Result(sub)
    try:
        lst = r.Status() if dentro is None else r.StatusOnShape(dentro)
        return [str(x).split(".")[-1] for x in lst]
    except Exception as e:
        return [f"?{e!r}"]


def rel(nome, s, detalhe=False):
    t = time.time()
    ana = BRepCheck_Analyzer(s.wrapped)
    ok = ana.IsValid()
    print(f"{nome}: válido={ok} sólidos={len(s.Solids())} faces={len(s.Faces())} vol={s.Volume():.1f}  ({time.time() - t:.1f} s)", flush=True)
    if not ok:
        n = 0
        for f in s.Faces():
            if not ana.IsValid(f.wrapped):
                b = f.BoundingBox(); n += 1
                if n <= 4:
                    print(f"     face ruim {f.geomType()}: x[{b.xmin:.2f},{b.xmax:.2f}] y[{b.ymin:.2f},{b.ymax:.2f}] z[{b.zmin:.2f},{b.zmax:.2f}] área={f.Area():.3f}")
                    if detalhe:
                        print("        estado da face:", estados(ana, f.wrapped))
                        for w in f.Wires():
                            print(f"        fio com {len(w.Edges())} arestas:", estados(ana, w.wrapped, f.wrapped))
                            for e in w.Edges():
                                st = estados(ana, e.wrapped, f.wrapped)
                                if st != ["BRepCheck_NoError"]:
                                    b2 = e.BoundingBox()
                                    print(f"           aresta {e.geomType()} L={e.Length():.4f} x[{b2.xmin:.2f},{b2.xmax:.2f}] y[{b2.ymin:.2f},{b2.ymax:.2f}] z[{b2.zmin:.2f},{b2.zmax:.2f}]: {st}")
        print(f"     faces ruins: {n}")
    return ok


def limpa(nome, s):
    try:
        t = time.time(); c = s.clean()
        rel(f"{nome} (limpo, {time.time() - t:.1f} s)", c)
        return c
    except Exception as e:
        print(f"{nome}: a limpeza FALHOU: {str(e)[:80]}")
        return s


hx = P["asa_hx"]; zR, yR = R.z, R.y
sv = cc["servo"]; sW = P["servo_W"] / 2
y_f = yR + cc["y_f"]; ys0 = y_f - P["servo_H"]; Yb = yR + cc["y_bloco"]
zo = P["orelha_vao"] / 2 + 0.15
B, CY, V = m4.B, m4.CY, m4.V
pos = [(ys0 - 3.6, zR + 2.0), (ys0 - 3.6, zR - 15.0), (y_f + 3.9, zR - 14.0)]
livre = m4.U(B(-sW - 0.02, sW + 0.02, ys0 - 0.3, y_f + 0.2, zR + sv["z0"] - 0.15, zR + sv["z1"] + 0.15),
             B(-sW - 0.1, sW + 0.1, yR + sv["yo0"] - 0.15, yR + sv["yo1"] + 0.15, zR + sv["zc"] - zo, zR + sv["zc"] + zo),
             CY(cc["r_ac"] + 0.4, y_f - 0.1, Yb + 0.1, 0, zR), CY(3.2, y_f - 0.5, y_f + 4.2, 0, zR))
rel("casca 2", casca2)
print("--- como está hoje: cilindro de -hx a +hx (tampas no plano da face lateral)")
c1 = cq.Solid.makeCylinder(3.0, 2 * hx, V(-hx, pos[1][0], pos[1][1]), V(1, 0, 0)).intersect(fora)
rel("casca 2 + ressalto 1 (sem limpar)", casca2.fuse(c1), detalhe=True)
print("--- hipótese H1: cilindro 0,05 mm mais curto de cada lado (as tampas ficam DENTRO da parede)")
d = 0.05
cur = [cq.Solid.makeCylinder(3.0, 2 * hx - 2 * d, V(-hx + d, y, z), V(1, 0, 0)).intersect(fora) for (y, z) in pos]
for i, c in enumerate(cur):
    rel(f"casca 2 + ressalto curto {i} (sem limpar)", casca2.fuse(c))
a = casca2
for c in cur:
    a = a.fuse(c)
rel("casca 2 + 3 ressaltos curtos", a)
for c in cur:
    a = a.fuse(c.mirror("XZ"))
rel("  + 3 espelhados", a)
b = a.cut(livre); rel("  - livre", b)
b = b.cut(livre.mirror("XZ")); rel("  - livre espelhado", b)
bl = limpa("  resultado", b)
print("--- a limpeza da casca 2 sozinha:")
limpa("casca 2", casca2)
