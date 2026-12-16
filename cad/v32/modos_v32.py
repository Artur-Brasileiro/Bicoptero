"""
Modos de vibração do braço da v3.2 (tubo de carbono + cápsula com quilha + rotor), por elementos finitos 3D:
gmsh + scikit-fem (ElementTetP2), reaproveitando malhar() e montar() de cad/v3/modos_v3.py.
Uso: python modos_v32.py PASTA_DE_SAIDA

Modelo (lado esquerdo; o direito é o espelho):
- cápsula impressa (PETG) com o servo como bloco (preso pelas orelhas) e os 2 rolamentos MR128ZZ do eixo;
- parte que gira: motor (bloco de 70 GPa), copo e acoplamento impressos (PETG), eixo e braço do servo de alumínio;
  presa nos 2 rolamentos e, no giro, pelo braço do servo no rasgo do acoplamento (contato tratado como colado);
- pás como duas barras em cruz (ou, no caso "hélice concentrada", a massa delas no rotor);
- tubo de carbono 20 x 18 do soquete do corpo até o queixo da cápsula; a carenagem entra só como massa no tubo;
- raiz: dois casos, porque a rigidez real do soquete não se calcula bem:
  "soquete rígido": o tubo preso em todo o comprimento dentro do soquete;
  "soquete de PETG": o soquete impresso entra na malha, preso só onde encosta na parede do corpo.
- materiais (faixas): PETG 1,5 a 2,1 GPa, ν 0,38; carbono 40 a 90 GPa; servo 3 GPa (ESTIMATIVA); rotor 70 GPa.
Faixa a evitar (documento v3.2): 115 a 610 Hz (rotação 131–273 Hz e passagem das pás 262–545 Hz, com ~12% de folga).
"""
import json, math, os, sys
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(AQUI, "..", "v3"))
FAIXA = (115.0, 610.0)


def solidos_fe(g, P, linhas, com_soquete):
    import cadquery as cq
    import bicoptero_v32 as m32
    B, CY, U = m32.B, m32.CY, m32.U
    fix = {n: s for (n, _, s) in g["fixas"]}
    gir = {n: s for (n, _, s) in g["gira_e"]}
    m = {l["nome"]: l["massa_g"] for l in linhas}
    R = g["R_e"]; cc = g["cotas"]
    p0, p1 = g["tubo_p0"], g["tubo_p1"]
    # tubo colado (epóxi) na luva do queixo e apertado no soquete: na malha ele tem o diâmetro do furo (20,2 mm), para
    # as superfícies coincidirem e a malha ligar as peças. Com a folga de 0,1 mm do desenho ele ficaria solto e as
    # superfícies quase coincidentes cruzam na discretização. A massa é a do tubo real (massas["tubo"]).
    dd = (p1 - p0).normalized()
    tubo = m32.cil(P["tubo_D"] / 2 + 0.1, p0, p1).cut(m32.cil(P["tubo_d"] / 2, p0 - dd, p1 + dd))
    # parte que gira: copo + motor + eixo + acoplamento + braço do servo. O rasgo do acoplamento (folga em volta da pá
    # do braço do servo) é cheio na malha: o servo segura o giro por ali (contato, tratado como colado).
    y_f = R.y + cc["y_f"]
    rb = P["braco_servo_r"]
    dente = B(-3.45, 3.45, y_f + 0.2, y_f + 2.8, -rb - 0.5 + R.z, 0.4 + R.z).intersect(CY(rb + 0.8, y_f + 0.2, y_f + 2.8, 0.0, R.z))
    cubo_bs = CY(4.4, y_f + 0.2, y_f + 2.8, 0.0, R.z)
    rotor = U(gir["motor esq."], g["cubo_e"])                 # motor e cubo da hélice (metal)
    acopl = U(gir["acoplamento esq."], dente, cubo_bs)         # acoplamento impresso, com o rasgo cheio
    zc = R.z + cc["z_helice"]; Rp = P["helice_D"] / 2
    pas = U(B(-Rp, Rp, R.y - 9, R.y + 9, zc - 1.0, zc + 1.0), B(-9, 9, R.y - Rp, R.y + Rp, zc - 1.0, zc + 1.0)).cut(g["cubo_e"])
    servo = fix["servo esq."].cut(gir["braço do servo esq."]).cut(acopl)
    braco = fix["braço esq."].cut(tubo)
    mh = m["hélice esq."]
    massas = {"braco": m["braço esq."], "tampa": m["tampa do servo esq."], "tubo": m["tubo do braço esq."],
              "carenagem": m["carenagem esq."], "servo": m["servo esq."], "rolamentos": m["rolamentos do eixo esq."],
              "rotor": m["motor esq."] + 0.3 * mh, "copo": m["copo do motor esq."], "eixo": m["eixo esq."],
              "acopl": m["acoplamento esq."], "braco_servo": m["braço do servo esq."], "pas": 0.7 * mh}
    # a carenagem (2 filetes, 10 %, furo com 0,1-0,15 mm de folga no tubo e na luva) não entra na malha: a massa dela
    # vai para o tubo, que a carrega; a rigidez dela fica de fora (do lado seguro).
    massas["tubo"] += massas.pop("carenagem")
    corpos = {"rotor": rotor, "pas": pas, "copo": gir["copo do motor esq."], "eixo": gir["eixo esq."], "acopl": acopl,
              "braco_servo": gir["braço do servo esq."], "servo": servo, "rolamentos": fix["rolamentos do eixo esq."],
              "tubo": tubo, "braco": braco, "tampa": fix["tampa do servo esq."]}
    if com_soquete:
        W = g["W"]
        regiao = B(-30, 30, W / 2 - P["corpo_parede"], W / 2 + 30, p0.z - 30, p0.z + 30)
        soq = fix["corpo"].intersect(regiao).cut(tubo)
        corpos["soquete"] = soq
        vol = m32.props_vol(soq)[0]
        massas["soquete"] = P["rho_petg"] * vol * 0.6                    # ESTIMATIVA (casca + preenchimento)
    if os.environ.get("HELICE_CONCENTRADA"):
        massas["rotor"] += massas["pas"]
        massas["pas"] = 1e-6
    return corpos, massas


def modos(mesh, sub, massas, mat, presos_fn, g, n_modos=8):
    import skfem
    from skfem.helpers import ddot, sym_grad, trace, dot
    from scipy.sparse.linalg import eigsh
    nel = mesh.t.shape[1]
    E = np.zeros(nel); nu = np.zeros(nel); rho = np.zeros(nel)
    b0 = skfem.Basis(mesh, skfem.ElementTetP0(), intorder=4)
    vol = skfem.Functional(lambda w: 1.0 + 0.0 * w.x[0]).elemental(b0)
    for n, idx in sub.items():
        E[idx], nu[idx] = mat[n]
        rho[idx] = massas[n] * 1e-3 / vol[idx].sum()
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
    Ms, Ks = {}, {}
    for n, idx in sub.items():                    # massa e rigidez de cada peça: quem se mexe e onde deforma
        r_ = np.zeros(nel); r_[idx] = rho[idx]
        Ms[n] = mas.assemble(ib, rho=b0.interpolate(r_))
        e_ = np.zeros(nel); e_[idx] = E[idx]
        Ks[n] = rig.assemble(ib, E=b0.interpolate(e_), nu=nuf)
    X = ib.doflocs * 1e3
    D = np.where(presos_fn(X, ib, sub))[0]
    livres = np.setdiff1d(np.arange(K.shape[0]), D)
    w2, Vm = eigsh(K[livres][:, livres], k=n_modos, M=M[livres][:, livres], sigma=0.0, which="LM")
    o = np.argsort(w2); w2 = w2[o]; Vm = Vm[:, o]
    f = np.sqrt(np.abs(w2)) / (2 * np.pi)
    R = g["R_e"]; Rc = np.array([R.x, R.y, R.z])
    comp_de = np.zeros(K.shape[0], dtype=int)
    for c in range(3):
        comp_de[ib.nodal_dofs[c]] = c
        if hasattr(ib, "edge_dofs") and ib.edge_dofs.size:
            comp_de[ib.edge_dofs[c]] = c
    sel = np.where(np.isin(np.arange(K.shape[0]), np.unique(ib.element_dofs[:, sub["rotor"]])))[0]
    pos = X[:, sel].T - Rc
    res = []
    nomes = ["sobe-desce (z)", "frente-trás (x)", "ao longo do braço (y)",
             "gira em torno do braço (inclina o rotor como o servo)", "tomba para o lado", "gira em torno do motor"]
    for i in range(len(f)):
        u = np.zeros(K.shape[0]); u[livres] = Vm[:, i]
        A = np.zeros((len(sel), 6)); b = u[sel]
        for k, j in enumerate(sel):
            c = comp_de[j]; r = pos[k]
            A[k, c] = 1.0
            if c == 0: A[k, 4], A[k, 5] = r[2], -r[1]
            if c == 1: A[k, 5], A[k, 3] = r[0], -r[2]
            if c == 2: A[k, 3], A[k, 4] = r[1], -r[0]
        x, *_ = np.linalg.lstsq(A, b, rcond=None)
        t = x[:3]; th = x[3:] * 30.0
        val = [abs(t[2]), abs(t[0]), abs(t[1]), abs(th[1]), abs(th[0]), abs(th[2])]
        fi = float(f[i])
        ke = {n: float(u @ (Ms[n] @ u)) for n in Ms}
        tot = sum(ke.values()) or 1.0
        mexe = {n: round(100 * v / tot, 1) for n, v in sorted(ke.items(), key=lambda kv: -kv[1]) if v / tot >= 0.02}
        se = {n: float(u @ (Ks[n] @ u)) for n in Ks}
        tse = sum(se.values()) or 1.0
        deforma = {n: round(100 * v / tse, 1) for n, v in sorted(se.items(), key=lambda kv: -kv[1]) if v / tse >= 0.03}
        res.append(dict(f_Hz=round(fi, 1), rotor_principal=nomes[int(np.argmax(val))], quem_se_mexe_pct=mexe,
                        onde_deforma_pct=deforma, na_faixa=bool(FAIXA[0] <= fi <= FAIXA[1])))
    return res, int(K.shape[0])


def rodar(out, h=3.2):
    import bicoptero_v32 as m32
    from modos_v3 import malhar, montar
    g, linhas, M, cg, I = m32.ajustar()
    P = m32.P
    p0, p1 = g["tubo_p0"], g["tubo_p1"]
    d = (p1 - p0).normalized()
    resultado = dict(faixa_Hz=list(FAIXA), casos={})
    for com_soquete in (False, True):
        corpos, massas = solidos_fe(g, P, linhas, com_soquete)
        msh, nomes = malhar(corpos, h, os.path.join(out, "fe_v32" + ("_soq" if com_soquete else "")))
        mesh, sub, ncomp = montar(msh, nomes, massas)
        W = g["W"]

        def presos(X, ib, sub, com_soquete=com_soquete):
            if com_soquete:                                      # soquete preso onde encosta na parede do corpo
                no_soq = np.isin(np.arange(X.shape[1]), np.unique(ib.element_dofs[:, sub["soquete"]]))
                return no_soq & (X[1] < W / 2 + 0.05)
            # tubo preso em todo o comprimento dentro do soquete (até soquete_L a partir de p0)
            rel = X.T - np.array([p0.x, p0.y, p0.z])
            s_ = rel @ np.array([d.x, d.y, d.z])
            no_tubo = np.isin(np.arange(X.shape[1]), np.unique(ib.element_dofs[:, sub["tubo"]]))
            return no_tubo & (s_ <= P["soquete_L"])
        for (Ep, Ec) in ((2.1e9, 90e9), (1.5e9, 40e9)):
            nome = (("soquete de PETG" if com_soquete else "soquete rígido") + f", PETG {Ep / 1e9:.1f} GPa, carbono {Ec / 1e9:.0f} GPa")
            mat = {"braco": (Ep, 0.38), "tampa": (Ep, 0.38), "soquete": (Ep, 0.38), "copo": (Ep, 0.38),
                   "acopl": (Ep, 0.38), "tubo": (Ec, 0.30), "servo": (3e9, 0.35), "rolamentos": (200e9, 0.30),
                   "eixo": (70e9, 0.33), "braco_servo": (70e9, 0.33), "rotor": (70e9, 0.33), "pas": (70e9, 0.33)}
            mat = {k: v for k, v in mat.items() if k in sub}
            md, ndof = modos(mesh, sub, massas, mat, presos, g)
            resultado["casos"][nome] = md
            print(nome, flush=True)
            for x in md:
                print("   ", x["f_Hz"], x["rotor_principal"], "| mexe", x["quem_se_mexe_pct"], "| deforma", x["onde_deforma_pct"],
                      "NA FAIXA" if x["na_faixa"] else "", flush=True)
        resultado.setdefault("malhas", []).append(dict(soquete=com_soquete, elementos=int(mesh.t.shape[1]),
                                                       pecas_soltas=ncomp - 1, graus_de_liberdade=ndof))
    resultado["passa"] = not any(x["na_faixa"] for c in resultado["casos"].values() for x in c)
    resultado["helice"] = ("massa das pás no rotor" if os.environ.get("HELICE_CONCENTRADA") else "pás como barras em cruz")
    nome_arq = "modos_v32_helice_concentrada.json" if os.environ.get("HELICE_CONCENTRADA") else "modos_v32.json"
    with open(os.path.join(out, nome_arq), "w", encoding="utf-8") as f:
        json.dump(resultado, f, ensure_ascii=False, indent=1)
    return resultado


if __name__ == "__main__":
    r = rodar(sys.argv[1] if len(sys.argv) > 1 else "saida")
    print("passa:", r["passa"])
