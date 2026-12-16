"""
Exporta formas de modo da meia asa da v4 (modelo "asa" de modos_v4.py: meia asa com o rotor, presa no teto do corpo)
para a animação 3D da página (assets/v4/v4-3d.js, cena "modos").

Um caso de material só, o do meio: PETG 2,1 GPa, fita de carbono 135 GPa, servo "médio" (20 N·m/rad, ESTIMATIVA),
com simetria (rotores em fase) e antissimetria (em oposição). Sai a superfície da meia asa (só os vértices dos
tetraedros) e o deslocamento de cada vértice em cada modo, em binário base64 (Int16/Uint16/Uint8) para caber na página.
O navegador espelha a metade (y -> -y): no simétrico u_y troca de sinal; no antissimétrico trocam u_x e u_z.
Uso: python modos_para_pagina.py PASTA_DE_TRABALHO SAIDA.json
"""
import base64, json, math, os, sys, time
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import fe_v4
import modos_v4 as M4

CASO = ("PETG 2,1 GPa, fita 135 GPa, servo médio", 2.1e9, 135e9, 20.0)
N_MODOS = 8


def b64(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()


def main(pasta, saida, h=4.2, hmin=1.0):
    import bicoptero_v4 as m4
    t0 = time.time()
    g, linhas, Mtot, cg, I = m4.ajustar(detalhe=False)
    corpos, massas, tam = M4.solidos(g, m4.P, linhas, "asa", m4)
    msh, nomes = fe_v4.malhar(corpos, h, hmin, os.path.join(pasta, "fe_asa"), tam, nome="asa")
    mesh, sub, ncomp = fe_v4.carregar(msh, nomes)
    mod = fe_v4.Modelo(mesh, sub, M4.NU)
    print(f"malha {mesh.t.shape[1]} elementos, {mod.N} graus de liberdade, {time.time() - t0:.0f} s", flush=True)
    R = g["R_e"]; Rc = [R.x, R.y, R.z]
    X = mod.X
    yb = [R.y + v for v in g["cotas"]["yb"]]
    mod.molas_rolamento("rol_i", "rol_o", Rc, 4.9, 5.5, [(yb[1], yb[0]), (yb[3], yb[2])], 8e6, 2e6)
    # superfície: faces de contorno; peça de cada face pelo elemento vizinho
    bf = mesh.boundary_facets()
    tri = mesh.facets[:, bf].T
    el = mesh.f2t[0, bf]
    peca_el = np.zeros(mesh.t.shape[1], dtype=np.uint8)
    for i, (n, idx) in enumerate(sub.items()):
        peca_el[idx] = i
    peca_tri = peca_el[el]
    usados = np.unique(tri)
    novo = -np.ones(mesh.p.shape[1], dtype=int); novo[usados] = np.arange(len(usados))
    tri = novo[tri]
    P = mesh.p[:, usados].T * 1e3                                 # mm, eixos do CAD
    nd = mod.ib.nodal_dofs[:, usados]                             # graus de liberdade (x, y, z) de cada vértice
    no_plano = np.abs(X[1]) < 1e-6
    _, _, _, Ec_dummy = CASO
    nome, Ep, Ec, ks = CASO
    J, L = math.pi * 5.0 ** 4 / 32 * 1e-12, 3.3e-3
    E_estria = ks * L / J * 2 * (1 + M4.NU["estria"])
    E = {"asa": Ep, "tampa": Ep, "copo": Ep, "acopl": Ep, "corpo": Ep, "capota": Ep, "gaveta": Ep, "chassi": Ep,
         "fita_t": Ec, "fita_f": Ec, "fita_r": Ec, "rol_i": 200e9, "rol_o": 200e9, "eixo": 70e9, "rotor": 70e9, "helice": 200e9,
         "servo": 3e9, "estria": E_estria, "bateria": 10e9, "espuma": 2e6, "eletronica": 20e9, "coxins": M4.E_COXIM}
    modos = []
    for sim in ("simétrico", "antissimétrico"):
        presos = np.zeros(mod.N, dtype=bool)
        presos |= no_plano & ((mod.comp == 1) if sim == "simétrico" else (mod.comp != 1))
        presos |= (X[2] < 0.4) & np.isin(np.arange(mod.N), mod.dofs_de("asa"))
        f, U, md = mod.resolver({n: E[n] for n in sub}, massas, presos, n_modos=N_MODOS)
        for i, x in enumerate(md):
            if x["f_Hz"] < 2.0:
                continue
            rb = mod.corpo_rigido(U[:, i], "rotor", Rc)
            u = np.stack([U[nd[0], i], U[nd[1], i], U[nd[2], i]], axis=1)
            u = u / np.abs(u).max()
            modos.append(dict(f_Hz=x["f_Hz"], simetria=sim, rotor_principal=fe_v4.nome_do_movimento(rb),
                              quem_se_mexe_pct=x["quem_se_mexe_pct"], onde_deforma_pct=x["onde_deforma_pct"],
                              u_b64=b64(np.round(u * 32767).astype(np.int16))))
        print(sim, [x["f_Hz"] for x in md], f"{time.time() - t0:.0f} s", flush=True)
    modos.sort(key=lambda m: m["f_Hz"])
    escala = float(np.abs(P).max()) / 32767
    out = dict(descricao="Meia asa da v4 com o rotor, presa no teto do corpo (cad/v4/modos_v4.py, modelo 'asa'), caso " + nome +
               ". Elementos finitos (scikit-fem, tetraedros de 2ª ordem); aqui só os vértices da superfície. Rigidez do servo e dos rolamentos: ESTIMATIVAS.",
               caso=nome, pecas=list(sub.keys()), n_vertices=int(len(P)), n_triangulos=int(len(tri)), escala_mm=escala,
               p_b64=b64(np.round(P / escala).astype(np.int16)), tri_b64=b64(tri.astype(np.uint16 if len(P) < 65536 else np.uint32)),
               tri_uint32=bool(len(P) >= 65536), peca_b64=b64(peca_tri.astype(np.uint8)), modos=modos)
    with open(saida, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, separators=(",", ":"))
    print("vértices", len(P), "triângulos", len(tri), "modos", len(modos), f"{os.path.getsize(saida) / 1e6:.2f} MB", flush=True)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
