"""
Modos de vibração do CORPO da v3.1 com a bateria dentro (o braço já foi feito em modos_v3.py), por elementos
finitos 3D: gmsh + scikit-fem (ElementTetP2), corpo livre no ar (sem apoio), como em voo.
Uso: python modos_corpo_v31.py PASTA_DE_SAIDA

Modelo:
- corpo, tampa e escotilha impressos (PETG), colados onde se tocam (a escotilha, na realidade, tem 2 parafusos de
  mão: colada é o caso mais rígido);
- bateria Li-ion (4 células 21700 em pacote) como bloco de 300 g, E = 10 GPa (ESTIMATIVA: latas de aço);
- espuma em volta da bateria: 1 mm embaixo (sobre a escotilha), 3,5 mm nas pontas (até as divisórias) e
  5,3 mm dos lados (até as paredes). O CAD deixa esses vãos para a espuma; a espuma dos lados é proposta nova.
  Duas espumas: macia (E = 0,5 MPa) e firme (E = 5 MPa), ESTIMATIVAS (EVA e borrachas de célula fechada ficam
  nessa faixa); ν = 0,3;
- braços com o rotor (~138 g por lado) como massa espalhada nas placas da dobradiça (o braço em si já foi
  analisado com o corpo rígido; aqui interessa o que o corpo faz);
- controladora e ESC ficam sobre amortecedores: acima da frequência dos amortecedores eles se desligam do corpo,
  então não entram; GPS e receptor somados à tampa.
Faixas a evitar (propulsao_v3_cad.json): rotação ~131 a ~273 Hz; passagem das pás ~262 a ~545 Hz.
"""
import json, os, sys
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)


def solidos(g, P, linhas):
    import bicoptero_v3 as b3
    B = b3.B
    fix = {n: s for (n, _, s) in g["fixas"]}
    m = {l["nome"]: l["massa_g"] for l in linhas}
    bl, bw, bh = P["bat"]; H = P["corpo_H"]; W = P["corpo_W"]; t = P["corpo_parede"]
    dx = P["bateria_dx"]
    x0, x1 = -bl / 2 + dx, bl / 2 + dx
    z0, z1 = -H + 1.0, -H + 1.0 + bh
    bx = bl / 2 + 3.5
    yi = W / 2 - t
    esp = [B(x0, x1, -bw / 2, bw / 2, -H, z0),                       # embaixo, sobre a escotilha
           B(x1, bx, -bw / 2, bw / 2, z0, z1), B(-bx, x0, -bw / 2, bw / 2, z0, z1),   # pontas, até as divisórias
           B(x0, x1, bw / 2, yi, z0, z1), B(x0, x1, -yi, -bw / 2, z0, z1)]            # lados, até as paredes
    espuma = esp[0]
    for e in esp[1:]:
        espuma = espuma.fuse(e)
    corpos = {"corpo": fix["corpo"], "tampa": fix["tampa"], "escotilha": fix["escotilha"],
              "bateria": fix["bateria"], "espuma": espuma.clean()}
    lado = sum(v for k, v in m.items() if k.endswith(" esq.") and not k.startswith("fios"))
    lado += m.get("fios do motor esq.", 0.0)
    massas = {"corpo": m["corpo"], "tampa": m["tampa"] + m["GPS (reserva)"] + m["receptor"],
              "escotilha": m["escotilha"], "bateria": m["bateria"], "espuma": 2.0}
    return corpos, massas, lado


def modos(mesh, sub, massas, mat, lado_g, P, n_modos=18):
    import skfem
    from skfem.helpers import ddot, sym_grad, trace, dot
    from scipy.sparse.linalg import eigsh
    nel = mesh.t.shape[1]
    E = np.zeros(nel); nu = np.zeros(nel); rho = np.zeros(nel)
    b0 = skfem.Basis(mesh, skfem.ElementTetP0(), intorder=4)
    vol = skfem.Functional(lambda w: 1.0 + 0.0 * w.x[0]).elemental(b0)
    cen = mesh.p[:, mesh.t].mean(axis=1) * 1e3                        # centro dos elementos, mm
    for n, idx in sub.items():
        E[idx], nu[idx] = mat[n]
        rho[idx] = massas[n] * 1e-3 / vol[idx].sum()
    # massa dos braços nas placas da dobradiça (elementos do corpo fora das paredes, |y| > W/2)
    W = P["corpo_W"]
    for s in (+1, -1):
        idx = sub["corpo"][(s * cen[1, sub["corpo"]] > W / 2 + 0.5)]
        rho[idx] += lado_g * 1e-3 / vol[idx].sum()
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
    sig = -(2 * np.pi * 5.0) ** 2                                       # corpo livre: desloca para fugir do zero
    w2, Vm = eigsh(K, k=n_modos, M=M, sigma=sig, which="LM")
    o = np.argsort(w2); w2 = w2[o]; Vm = Vm[:, o]
    f = np.sqrt(np.abs(w2)) / (2 * np.pi)
    # quem se mexe em cada modo: energia cinética por região (a massa diagonal por elemento basta para isso)
    regioes = dict(sub)
    pl = np.concatenate([sub["corpo"][(np.abs(cen[1, sub["corpo"]]) > W / 2 + 0.5)]])
    regioes["corpo"] = np.setdiff1d(sub["corpo"], pl); regioes["dobradiças (braços)"] = pl
    res = []
    for i in range(len(f)):
        if f[i] < 20.0:
            continue                                                   # os 6 de corpo rígido (~0 Hz)
        u = Vm[:, i]
        ue = u[ib.element_dofs]                                        # (ndof_el, nel)
        en = {}
        for nome, idx in regioes.items():
            en[nome] = float((rho[idx] * vol[idx] * (ue[:, idx] ** 2).mean(axis=0)).sum())
        tot = sum(en.values())
        frac = {k: round(100 * v / tot) for k, v in sorted(en.items(), key=lambda kv: -kv[1]) if v / tot > 0.08}
        res.append(dict(f_Hz=round(float(f[i]), 1), quem_se_mexe_pct=frac))
    return res, int(K.shape[0])


def faixa(f):
    if 131 <= f <= 273:
        return "dentro da faixa de rotação (1 por volta)"
    if 262 <= f <= 545:
        return "dentro da faixa de passagem das pás (2 por volta)"
    return "fora das faixas"


def rodar(out, h=3.2):
    import bicoptero_v3 as b3
    from modos_v3 import malhar, montar
    g, linhas, M, cg, I = b3.ajustar()
    corpos, massas, lado = solidos(g, b3.P, linhas)
    msh, nomes = malhar(corpos, h, os.path.join(out, "fe_corpo"))
    mesh, sub, ncomp = montar(msh, nomes, massas)
    casos = {
        "espuma macia (0,5 MPa), PETG 1,5 GPa": (1.5e9, 0.5e6),
        "espuma macia (0,5 MPa), PETG 2,1 GPa": (2.1e9, 0.5e6),
        "espuma firme (5 MPa), PETG 1,5 GPa": (1.5e9, 5e6),
        "espuma firme (5 MPa), PETG 2,1 GPa": (2.1e9, 5e6),
    }
    r = dict(malha=dict(elementos=int(mesh.t.shape[1]), nos=int(mesh.p.shape[1]), pecas_soltas=ncomp - 1, tamanho_mm=h),
             massas_g={k: round(v, 1) for k, v in massas.items()}, massa_de_cada_braco_g=round(lado, 1),
             faixas_Hz={"rotacao": [131, 273], "passagem_das_pas": [262, 545]}, casos={})
    for nome, (Ep, Ee) in casos.items():
        mat = {"corpo": (Ep, 0.38), "tampa": (Ep, 0.38), "escotilha": (Ep, 0.38), "bateria": (10e9, 0.30),
               "espuma": (Ee, 0.30)}
        md, ndof = modos(mesh, sub, massas, mat, lado, b3.P)
        for x in md:
            x["onde"] = faixa(x["f_Hz"])
        r["casos"][nome] = md
        r["graus_de_liberdade"] = ndof
        print(nome, [(x["f_Hz"], list(x["quem_se_mexe_pct"])[:2]) for x in md[:8]], flush=True)
    with open(os.path.join(out, "modos_corpo_v31.json"), "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    return r


if __name__ == "__main__":
    rodar(sys.argv[1] if len(sys.argv) > 1 else "saida")
