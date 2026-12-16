"""
Modos de vibração do CORPO da v3.2 com a bateria na gaveta, por elementos finitos 3D (gmsh + scikit-fem, P2), com o
corpo livre no ar, como em voo. Uso: python modos_corpo_v32.py PASTA_DE_SAIDA

Modelo:
- corpo (com os soquetes dos braços), tampa do nariz e gaveta, impressos (PETG), colados onde se tocam. A gaveta é
  tratada como presa no túnel: no desenho, ela leva calços de PETG que encostam nas paredes do túnel com pré-carga
  (sem isso, os 0,3 mm de folga deixariam a bateria bater; ver o registro do plano);
- bateria como bloco de 300 g, E = 10 GPa (ESTIMATIVA: latas de aço), numa espuma que enche o bolso em volta dela
  (2 mm dos lados, 1 mm embaixo, 2–3 mm nas pontas; em cima, a fita). Espuma macia (0,5 MPa) e firme (5 MPa),
  ESTIMATIVAS;
- cada braço com o rotor (~137 g) como massa espalhada no soquete (o braço já foi analisado em modos_v32.py);
- controladora e ESC sobre amortecedores: acima da frequência dos amortecedores, desligados do corpo (não entram);
  GPS e receptor somados à tampa do nariz.
Malha mais grossa que a da v3.1 (na v3.1, a de 3,2 mm ficou sem memória): elementos de 1,5 a 5 mm.
"""
import json, os, sys
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(AQUI, "..", "v3"))
FAIXA = (115.0, 610.0)


def malhar(corpos, h, hmin, pasta):
    import gmsh
    os.makedirs(pasta, exist_ok=True)
    arqs = {}
    for n, s in corpos.items():
        arqs[n] = os.path.join(pasta, f"fe_{n}.brep")
        s.exportBrep(arqs[n])
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("corpo")
    tags = {}
    for n, f in arqs.items():
        tags[n] = [t for (d, t) in gmsh.model.occ.importShapes(f) if d == 3]
    gmsh.model.occ.synchronize()
    ordem = [(3, t) for n in corpos for t in tags[n]]
    nome_de = {t: n for n, ts in tags.items() for t in ts}
    out, mapa = gmsh.model.occ.fragment(ordem[:1], ordem[1:])
    gmsh.model.occ.synchronize()
    dono = {}
    for (dt, filhos) in zip(ordem, mapa):
        for (d, t) in filhos:
            if d == 3:
                dono.setdefault(t, nome_de[dt[1]])
    grupos = {}
    for t, n in dono.items():
        grupos.setdefault(n, []).append(t)
    nomes = list(grupos.keys())
    for i, n in enumerate(nomes):
        gmsh.model.addPhysicalGroup(3, grupos[n], i + 1, name=n)
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", hmin)
    gmsh.option.setNumber("Mesh.MinimumCirclePoints", 6)
    for alg in (10, 1, 4):
        gmsh.option.setNumber("Mesh.Algorithm3D", alg)
        try:
            gmsh.model.mesh.clear()
            gmsh.model.mesh.generate(3)
            break
        except Exception as ex:
            if alg == 4:
                raise
            print(f"malha falhou com {alg} ({ex})", file=sys.stderr)
    msh = os.path.join(pasta, "corpo_v32.msh")
    gmsh.write(msh)
    gmsh.finalize()
    return msh, nomes


def solidos(g, P, linhas):
    import bicoptero_v32 as m32
    fix = {n: s for (n, _, s) in g["fixas"]}
    m = {l["nome"]: l["massa_g"] for l in linhas}
    bolso, bat = g["bolso_gaveta"], fix["bateria"]
    bb = bat.BoundingBox()
    espuma = bolso.cut(bat).cut(m32.B(bb.xmin - 10, bb.xmax + 10, -40, 40, bb.zmax, bb.zmax + 20)).clean()
    corpos = {"corpo": fix["corpo"], "tampa": fix["tampa do bico"], "gaveta": fix["gaveta"], "bateria": bat,
              "espuma": espuma}
    lado = sum(v for k, v in m.items() if k.endswith(" esq.") and not k.startswith("fios")) + m["fios do motor esq."]
    massas = {"corpo": m["corpo"], "tampa": m["tampa do bico"] + m["GPS (reserva)"] + m["receptor"],
              "gaveta": m["gaveta"], "bateria": m["bateria"], "espuma": 2.0}
    return corpos, massas, lado


def modos(mesh, sub, massas, mat, lado_g, W, n_modos=16):
    import skfem
    from skfem.helpers import ddot, sym_grad, trace, dot
    from scipy.sparse.linalg import eigsh
    nel = mesh.t.shape[1]
    E = np.zeros(nel); nu = np.zeros(nel); rho = np.zeros(nel)
    b0 = skfem.Basis(mesh, skfem.ElementTetP0(), intorder=4)
    vol = skfem.Functional(lambda w: 1.0 + 0.0 * w.x[0]).elemental(b0)
    cen = mesh.p[:, mesh.t].mean(axis=1) * 1e3
    for n, idx in sub.items():
        E[idx], nu[idx] = mat[n]
        rho[idx] = massas[n] * 1e-3 / vol[idx].sum()
    soq = {}
    for s in (+1, -1):
        idx = sub["corpo"][(s * cen[1, sub["corpo"]] > W / 2 + 0.5)]
        rho[idx] += lado_g * 1e-3 / vol[idx].sum()
        soq[s] = idx
    e = skfem.ElementVector(skfem.ElementTetP2())
    ib = skfem.Basis(mesh, e, intorder=4)
    Ef, nuf, rhof = b0.interpolate(E), b0.interpolate(nu), b0.interpolate(rho)

    @skfem.BilinearForm
    def rig(u, v, w):
        lam = w.E * w.nu / ((1 + w.nu) * (1 - 2 * w.nu)); mu = w.E / (2 * (1 + w.nu))
        eu, ev = sym_grad(u), sym_grad(v)
        return 2 * mu * ddot(eu, ev) + lam * trace(eu) * trace(ev)

    @skfem.BilinearForm
    def mas(u, v, w):
        return w.rho * dot(u, v)

    K = rig.assemble(ib, E=Ef, nu=nuf); M = mas.assemble(ib, rho=rhof)
    w2, Vm = eigsh(K, k=n_modos, M=M, sigma=-(2 * np.pi * 5.0) ** 2, which="LM")
    o = np.argsort(w2); w2 = w2[o]; Vm = Vm[:, o]
    f = np.sqrt(np.abs(w2)) / (2 * np.pi)
    regioes = dict(sub)
    regioes["corpo"] = np.setdiff1d(sub["corpo"], np.concatenate(list(soq.values())))
    regioes["soquetes (braços)"] = np.concatenate(list(soq.values()))
    res = []
    for i in range(len(f)):
        if f[i] < 20.0:
            continue
        ue = Vm[:, i][ib.element_dofs]
        en = {k: float((rho[idx] * vol[idx] * (ue[:, idx] ** 2).mean(axis=0)).sum()) for k, idx in regioes.items()}
        tot = sum(en.values())
        fi = float(f[i])
        res.append(dict(f_Hz=round(fi, 1), quem_se_mexe_pct={k: round(100 * v / tot) for k, v in
                                                               sorted(en.items(), key=lambda kv: -kv[1]) if v / tot > 0.08},
                        na_faixa=bool(FAIXA[0] <= fi <= FAIXA[1])))
    return res, int(K.shape[0])


def rodar(out, h=5.0, hmin=1.5):
    import bicoptero_v32 as m32
    g, linhas, M, cg, I = m32.ajustar()
    corpos, massas, lado = solidos(g, m32.P, linhas)
    msh, nomes = malhar(corpos, h, hmin, os.path.join(out, "fe_corpo_v32"))
    from modos_v3 import montar
    mesh, sub, ncomp = montar(msh, nomes, massas)
    r = dict(malha=dict(elementos=int(mesh.t.shape[1]), pecas_soltas=ncomp - 1, tamanho_mm=[hmin, h]),
             massas_g={k: round(v, 1) for k, v in massas.items()}, massa_de_cada_braco_g=round(lado, 1),
             faixa_Hz=list(FAIXA), casos={})
    for nome, (Ep, Ee) in {"espuma macia (0,5 MPa), PETG 1,5 GPa": (1.5e9, 0.5e6),
                           "espuma macia (0,5 MPa), PETG 2,1 GPa": (2.1e9, 0.5e6),
                           "espuma firme (5 MPa), PETG 1,5 GPa": (1.5e9, 5e6),
                           "espuma firme (5 MPa), PETG 2,1 GPa": (2.1e9, 5e6)}.items():
        mat = {"corpo": (Ep, 0.38), "tampa": (Ep, 0.38), "gaveta": (Ep, 0.38), "bateria": (10e9, 0.30), "espuma": (Ee, 0.30)}
        md, ndof = modos(mesh, sub, massas, mat, lado, g["W"])
        r["casos"][nome] = md
        r["graus_de_liberdade"] = ndof
        print(nome, [(x["f_Hz"], list(x["quem_se_mexe_pct"])[:2], x["na_faixa"]) for x in md[:8]], flush=True)
    r["passa"] = not any(x["na_faixa"] for c in r["casos"].values() for x in c)
    with open(os.path.join(out, "modos_corpo_v32.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    return r


if __name__ == "__main__":
    print("passa:", rodar(sys.argv[1] if len(sys.argv) > 1 else "saida")["passa"])
