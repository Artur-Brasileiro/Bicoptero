"""
Gera a asa com um dado código (pasta do bicoptero_v4.py) e um dado fundo e grava em BREP; ou compara duas asas gravadas
e mostra onde uma tem material que a outra não tem.
Uso: python gera_asa.py gerar PASTA_DO_MODULO ZB SAIDA.brep [chave=valor ...]
     python gera_asa.py comparar A.brep B.brep
"""
import os, resource, sys
resource.setrlimit(resource.RLIMIT_AS, (5 * 1024 ** 3,) * 2)
import cadquery as cq

if sys.argv[1] == "gerar":
    sys.path.insert(0, sys.argv[2])
    import bicoptero_v4 as m4
    P = m4.P
    P["asa_zb"] = float(sys.argv[3])
    for k, v in [a.split("=") for a in sys.argv[5:]]:
        P[k] = float(v)
    fix_l, gira_l, disco_l, cc = m4.ponta_local(P, True)
    R = m4.V(0.0, (P["helice_D"] + P["folga_discos"]) / 2, P["z_R"])
    W = P["bolso"][1] + 2 * P["gaveta_t"] + 2 * P["gaveta_folga"] + 2 * P["corpo_parede"]
    A = m4.asa(P, cc, W, R, True)
    A["asa"].exportBrep(sys.argv[4])
    print("gravado", sys.argv[4], "vol", round(A["asa"].Volume(), 1), "válida", A["asa"].isValid())
else:
    a = cq.Shape.importBrep(sys.argv[2]); b = cq.Shape.importBrep(sys.argv[3])
    print(f"A: vol={a.Volume():.1f} válida={a.isValid()} | B: vol={b.Volume():.1f} válida={b.isValid()}")
    for nome, d in (("só em B (B - A)", b.cut(a)), ("só em A (A - B)", a.cut(b))):
        ps = sorted(d.Solids(), key=lambda q: -q.Volume())
        print(f"{nome}: {len(ps)} pedaços, {sum(q.Volume() for q in ps):.1f} mm³")
        for q in ps[:14]:
            bb = q.BoundingBox()
            print(f"    {q.Volume():8.1f} mm³  x[{bb.xmin:6.2f},{bb.xmax:6.2f}] y[{bb.ymin:7.2f},{bb.ymax:7.2f}] z[{bb.zmin:6.2f},{bb.zmax:6.2f}]")
