"""
Diagnóstico fino 3: a limpeza do OpenCascade (clean = ShapeUpgrade_UnifySameDomain) que FALHA estraga o sólido de
entrada? E limpar uma CÓPIA, sem emendar curvas B-spline, funciona?
Uso: python cad/v4/diag/asa_etapas3.py ZB
"""
import os, resource, sys, time
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
resource.setrlimit(resource.RLIMIT_AS, (int(float(os.environ.get("V4_MEM_GB", "5")) * 1024 ** 3),) * 2)
os.environ["V4_DIAG_ASA"] = "1"
import cadquery as cq
import bicoptero_v4 as m4
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy

P = m4.P
P["asa_zb"] = float(sys.argv[1])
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
casca2 = guard["casca 2 (+ reforços)"]


def copia(s):
    return cq.Shape.cast(BRepBuilderAPI_Copy(s.wrapped, True, False).Shape())


def st(nome, s):
    print(f"{nome}: válido={s.isValid()} sólidos={len(s.Solids())} faces={len(s.Faces())} arestas={len(s.Edges())} vol={s.Volume():.1f}", flush=True)


def unificar(s, arestas, faces, bsplines):
    up = ShapeUpgrade_UnifySameDomain(s.wrapped, arestas, faces, bsplines)
    up.AllowInternalEdges(False)
    up.Build()
    return cq.Shape.cast(up.Shape())


st("casca 2 antes de tudo", casca2)
guarda = copia(casca2)
st("cópia funda da casca 2", guarda)
print("--- (a) limpar uma CÓPIA, com as 3 opções ligadas (é o que o clean() do CadQuery faz):")
try:
    r = unificar(copia(casca2), True, True, True); st("   resultado", r)
except Exception as e:
    print("   FALHOU:", str(e)[:80])
st("   casca 2 depois (era para estar intacta)", casca2)
print("--- (b) limpar uma cópia SEM emendar B-splines:")
try:
    r = unificar(copia(casca2), True, True, False); st("   resultado", r)
except Exception as e:
    print("   FALHOU:", str(e)[:80])
print("--- (c) limpar uma cópia só as faces (sem unir arestas):")
try:
    r = unificar(copia(casca2), False, True, False); st("   resultado", r)
except Exception as e:
    print("   FALHOU:", str(e)[:80])
print("--- (d) clean() do CadQuery direto na casca 2 (sem cópia), como o código faz hoje:")
try:
    casca2.clean(); st("   resultado", casca2)
except Exception as e:
    print("   FALHOU:", str(e)[:80])
st("   casca 2 DEPOIS da limpeza que falhou", casca2)
st("   a cópia guardada antes", guarda)
