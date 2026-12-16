"""
A asa é simétrica (esquerda = direita)? Compara o sólido com o seu espelho e classifica pontos de teste.
Uso: python simetria.py A.brep [B.brep ...]
"""
import resource, sys
resource.setrlimit(resource.RLIMIT_AS, (5 * 1024 ** 3,) * 2)
import cadquery as cq
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT, TopAbs_ON

NOME = {TopAbs_IN: "DENTRO do material", TopAbs_OUT: "fora (vazio)", TopAbs_ON: "na superfície"}
PONTOS = [(-6.0, 25.0, 30.0), (-6.0, -25.0, 30.0), (6.0, 25.0, 30.0), (6.0, -25.0, 30.0), (0.0, 25.0, 30.0), (0.0, -25.0, 30.0),
          (0.0, 25.0, 49.0), (0.0, -25.0, 49.0), (-8.0, 25.0, 30.0), (-8.0, -25.0, 30.0), (-6.0, 21.3, 30.0), (-6.0, -21.3, 30.0)]
for arq in sys.argv[1:]:
    a = cq.Shape.importBrep(arq)
    m = a.mirror("XZ")
    d1, d2 = a.cut(m), m.cut(a)
    print(f"{arq.split('/')[-1]}: vol={a.Volume():.1f}; só de um lado: {d1.Volume():.1f} mm³; só do outro: {d2.Volume():.1f} mm³")
    for nome, d in (("a - espelho", d1), ("espelho - a", d2)):
        for q in sorted(d.Solids(), key=lambda q: -q.Volume())[:6]:
            if q.Volume() < 0.5:
                continue
            bb = q.BoundingBox()
            print(f"    {nome}: {q.Volume():8.1f} mm³  x[{bb.xmin:6.2f},{bb.xmax:6.2f}] y[{bb.ymin:7.2f},{bb.ymax:7.2f}] z[{bb.zmin:6.2f},{bb.zmax:6.2f}]")
    for (x, y, z) in PONTOS:
        c = BRepClass3d_SolidClassifier(a.wrapped, gp_Pnt(x, y, z), 1e-6)
        print(f"    ponto ({x:5.1f}, {y:6.1f}, {z:5.1f}): {NOME.get(c.State(), c.State())}")
