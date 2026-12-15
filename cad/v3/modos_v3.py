"""
Modos de vibração do braço da v3 (Tarefa 4 do plano), por elementos finitos 3D: gmsh (malha de tetraedros)
+ scikit-fem (deslocamento quadrático, ElementTetP2). Uso: python modos_v3.py PASTA_DE_SAIDA

Modelo (lado esquerdo; o direito é o espelho):
- braço impresso (PETG), com a alma de tubo de carbono 20 x 18 colada na luva;
- v3.1, ponta fechada: servo como bloco preso pelas orelhas nos apoios da caixa (na realidade, 4 parafusos M2);
  parte que gira (berço + motor + cubo + braço do servo + espaçador) como corpo quase rígido, apoiada no
  rolamento 6803 (ressalto fixo) e no 683 (parede de fora, pelo parafuso M3), e presa no giro pelo braço do
  servo encaixado no dente do berço; as pás vão como duas barras em cruz (mesma inércia média da hélice
  girando);
- articulação da dobradiça, dois casos (a rigidez real não se calcula bem):
  "teto": faces de cima e de baixo da articulação presas (placas apertadas pelo pino e pela trava);
  "piso": só as paredes dos furos do pino e da trava presas (placas sem aperto).
- materiais (faixas): PETG impresso E = 1,5 a 2,1 GPa (casca + 30 % de preenchimento), ν = 0,38; carbono
  E = 40 a 90 GPa; servo E = 3 GPa (ESTIMATIVA); parte que gira 70 GPa (quase rígida).
- massas: as do CAD, distribuídas pelo volume de cada corpo.
- corpo do drone tratado como rígido (o que a dobradiça prende não se mexe).
Excitação a evitar (propulsao_v3_cad.json): rotação do motor de ~131 Hz (pairado) a ~273 Hz (acelerador cheio,
bateria cheia) e passagem das 2 pás, o dobro: ~262 a ~545 Hz.
"""
import json, math, os, sys
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)


def solidos_fe(g, P, linhas):
    """corpos do lado esquerdo para a malha: {nome: (sólido)}, massas; superfícies que se tocam ficam coladas.
    v3.1 (ponta fechada): o berço gira em dois rolamentos (6803 no ressalto fixo, 683 na parede de fora); o
    servo só segura o giro, pelo braço dele encaixado no dente do berço (contato tratado como colado: a folga
    do encaixe não entra)."""
    import cadquery as cq
    import bicoptero_v3 as b3
    fix = {n: s for (n, _, s) in g["fixas"]}
    gir = {n: s for (n, _, s) in g["gira_e"]}
    m = {l["nome"]: l["massa_g"] for l in linhas}
    R = g["R_e"]; cc = g["cotas"]
    p0, p1 = g["tubo_p0"], g["tubo_p1"]
    eixo = (p1 - p0)
    cil = lambda r: cq.Solid.makeCylinder(r, eixo.Length, p0, eixo.normalized())
    tubo = cil(P["tubo_D"] / 2 + 0.1).cut(cil(P["tubo_d"] / 2))
    yf = R.y + cc["y_f"]
    # ligações: dente cheio (braço do servo colado no berço) e o parafuso M3 que é o eixo do lado de fora
    dente = b3.CY(P["ressalto_furo_r"] - 0.6, yf + 2.2, R.y + cc["yw"][0], 0.0, R.z)
    parafuso = b3.CY(1.6, R.y + cc["yb_out"][0] - 4.0, R.y + cc["y_po1"], 0.0, R.z)
    rotor = b3.U(gir["berço esq."], gir["motor esq."], gir["braço do servo esq."], gir["espaçador esq."],
                 g["cubo_e"], dente, parafuso)
    zc = R.z + cc["z_helice"]; Rp = P["helice_D"] / 2
    pas = b3.U(b3.B(-Rp, Rp, R.y - 9, R.y + 9, zc - 1.0, zc + 1.0), b3.B(-9, 9, R.y - Rp, R.y + Rp, zc - 1.0, zc + 1.0))
    pas = pas.cut(g["cubo_e"])
    servo = fix["servo esq."].cut(rotor)
    braco = fix["braço esq."].cut(tubo)
    mh = m["hélice esq."]
    massas = {"braco": m["braço esq."], "tampa": m["tampa do servo esq."], "tubo": m["tubo do braço esq."],
              "servo": m["servo esq."], "rolamento": m["rolamento esq."], "rolamento_grande": m["rolamento grande esq."],
              "rotor": m["berço esq."] + m["motor esq."] + m["braço do servo esq."] + m["espaçador esq."] + 0.3 * mh,
              "pas": 0.7 * mh}
    corpos = {"rotor": rotor, "pas": pas, "servo": servo, "rolamento": fix["rolamento esq."],
              "rolamento_grande": fix["rolamento grande esq."], "tubo": tubo, "braco": braco, "tampa": fix["tampa do servo esq."]}
    if os.environ.get("HELICE_CONCENTRADA"):
        # a hélice e o sino giram soltos no eixo do motor: o giro deles em torno do eixo do motor não entra num
        # modo da estrutura. Aqui a massa das pás vai para o corpo do rotor (sem a inércia em torno do eixo do
        # motor, mas também sem a inércia de tombar da hélice: os modos de tombar saem um pouco altos)
        # (as pás continuam na malha, com massa quase nula, para a malha ser a mesma do outro caso)
        massas["rotor"] += massas["pas"]
        massas["pas"] = 1e-6
    return corpos, massas


def malhar(corpos, h, pasta):
    import gmsh
    import cadquery as cq
    os.makedirs(pasta, exist_ok=True)
    arqs = {}
    for n, s in corpos.items():
        arqs[n] = os.path.join(pasta, f"fe_{n}.brep")
        s.exportBrep(arqs[n])
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("braco")
    tags = {}
    for n, f in arqs.items():
        ents = gmsh.model.occ.importShapes(f)
        tags[n] = [t for (d, t) in ents if d == 3]
    gmsh.model.occ.synchronize()
    ordem = [(3, t) for n in corpos for t in tags[n]]
    nome_de = {t: n for n, ts in tags.items() for t in ts}
    out, mapa = gmsh.model.occ.fragment(ordem[:1], ordem[1:])
    gmsh.model.occ.synchronize()
    dono = {}
    for (dt, filhos) in zip(ordem, mapa):
        for (d, t) in filhos:
            if d == 3:
                dono.setdefault(t, nome_de[dt[1]])           # sobreposição: fica com o primeiro da ordem
    grupos = {}
    for t, n in dono.items():
        grupos.setdefault(n, []).append(t)
    nomes = list(grupos.keys())
    for i, n in enumerate(nomes):
        gmsh.model.addPhysicalGroup(3, grupos[n], i + 1, name=n)
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.8)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)          # HXT: mais robusto com as paredes finas da v3.1
    gmsh.option.setNumber("Mesh.MinimumCirclePoints", 8)
    gmsh.option.setNumber("Mesh.ElementOrder", 1)
    for alg in (10, 1, 4):                                  # HXT; se falhar, Delaunay; depois Frontal
        gmsh.option.setNumber("Mesh.Algorithm3D", alg)
        try:
            gmsh.model.mesh.clear()
            gmsh.model.mesh.generate(3)
            break
        except Exception as ex:
            if alg == 4:
                raise
            print(f"malha 3D falhou com o algoritmo {alg} ({ex}); tentando outro", file=sys.stderr)
    msh = os.path.join(pasta, "braco_v3.msh")
    gmsh.write(msh)
    gmsh.finalize()
    return msh, nomes


def montar(msh, nomes, massas):
    import meshio
    import skfem
    mm = meshio.read(msh)
    tet = np.vstack([c.data for c in mm.cells if c.type == "tetra"])
    tag = np.concatenate([mm.cell_data["gmsh:physical"][i] for i, c in enumerate(mm.cells) if c.type == "tetra"])
    usados = np.unique(tet)
    novo = -np.ones(len(mm.points), dtype=int); novo[usados] = np.arange(len(usados))
    mesh = skfem.MeshTet(mm.points[usados].T * 1e-3, novo[tet].T)       # metros
    sub = {n: np.where(tag == i + 1)[0] for i, n in enumerate(nomes)}
    # peças soltas? (componentes conexos da malha)
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    t = mesh.t
    lin = np.concatenate([t[0], t[1], t[2], t[0], t[0], t[1]]); col = np.concatenate([t[1], t[2], t[3], t[2], t[3], t[3]])
    A = coo_matrix((np.ones(len(lin)), (lin, col)), shape=(mesh.p.shape[1],) * 2)
    ncomp, _ = connected_components(A, directed=False)
    return mesh, sub, ncomp


def modos(mesh, sub, massas, mat, apoio, P, g, n_modos=6):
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
    X = ib.doflocs * 1e3                                   # mm
    yh, tdx = P["dobra_y"], P["trava_dx"]; zd0, zd1 = P["dobra_z"]
    zk0, zk1 = zd0 + 5.5, zd1 - 5.5
    rp = np.hypot(X[0], X[1] - yh); rt = np.hypot(X[0] - tdx, X[1] - yh)
    nos_furo = ((rp < 1.85) | (rt < 1.85)) & (X[2] > zk0 - 0.2) & (X[2] < zk1 + 0.2)
    if apoio == "teto":
        face = ((np.abs(X[2] - zk0) < 0.05) | (np.abs(X[2] - zk1) < 0.05)) & (X[1] < yh + 6.5) & (X[0] > -6.5) & (X[0] < tdx + 6.5)
        presos = nos_furo | face
    else:
        presos = nos_furo
    D = np.where(presos)[0]
    livres = np.setdiff1d(np.arange(K.shape[0]), D)
    w2, Vm = eigsh(K[livres][:, livres], k=n_modos, M=M[livres][:, livres], sigma=0.0, which="LM")
    ordem = np.argsort(w2); w2 = w2[ordem]; Vm = Vm[:, ordem]
    f = np.sqrt(np.abs(w2)) / (2 * np.pi)
    # movimento do rotor em cada modo: ajuste de corpo rígido (translação + rotação) nos nós do rotor
    R = g["R_e"]; Rc = np.array([R.x, R.y, R.z])
    comp_de = np.zeros(K.shape[0], dtype=int)
    for c in range(3):
        comp_de[ib.nodal_dofs[c]] = c
        if hasattr(ib, "edge_dofs") and ib.edge_dofs.size:
            comp_de[ib.edge_dofs[c]] = c
    no_rotor = np.isin(np.arange(K.shape[0]), np.unique(ib.element_dofs[:, sub["rotor"]]))
    sel = np.where(no_rotor)[0]
    pos = X[:, sel].T - Rc
    res = []
    for i in range(len(f)):
        u = np.zeros(K.shape[0]); u[livres] = Vm[:, i]
        # u_comp = t_c + (θ × r)_c  -> linhas da regressão por grau de liberdade
        A = np.zeros((len(sel), 6)); b = u[sel]
        for k, j in enumerate(sel):
            c = comp_de[j]; r = pos[k]
            A[k, c] = 1.0
            # θ × r : x: θy rz − θz ry ; y: θz rx − θx rz ; z: θx ry − θy rx
            if c == 0: A[k, 4], A[k, 5] = r[2], -r[1]
            if c == 1: A[k, 5], A[k, 3] = r[0], -r[2]
            if c == 2: A[k, 3], A[k, 4] = r[1], -r[0]
        x, *_ = np.linalg.lstsq(A, b, rcond=None)
        t = x[:3]; th = x[3:] * 30.0                      # rotação vezes 30 mm (mesma escala da translação)
        nomes = ["sobe-desce (z)", "frente-trás (x)", "ao longo do braço (y)",
                 "gira em torno do braço (inclina o rotor como o servo)", "tomba para o lado", "gira em torno do motor"]
        val = [abs(t[2]), abs(t[0]), abs(t[1]), abs(th[1]), abs(th[0]), abs(th[2])]
        res.append(dict(f_Hz=round(float(f[i]), 1), rotor_principal=nomes[int(np.argmax(val))]))
    return res, int(K.shape[0])


def faixa(f):
    if 131 <= f <= 273:
        return "dentro da faixa de rotação (1 por volta)"
    if 262 <= f <= 545:
        return "dentro da faixa de passagem das pás (2 por volta)"
    return "fora das faixas"


def rodar(out, h=3.2):
    import bicoptero_v3 as b3
    g, linhas, M, cg, I = b3.ajustar()
    corpos, massas = solidos_fe(g, b3.P, linhas)
    msh, nomes = malhar(corpos, h, os.path.join(out, "fe"))
    mesh, sub, ncomp = montar(msh, nomes, massas)
    casos = {
        "teto (dobradiça apertada, PETG 2,1 GPa, carbono 90 GPa)": ("teto", 2.1e9, 90e9),
        "meio (dobradiça apertada, PETG 1,5 GPa, carbono 40 GPa)": ("teto", 1.5e9, 40e9),
        "piso (só os pinos, PETG 1,5 GPa, carbono 40 GPa)": ("piso", 1.5e9, 40e9),
    }
    resultado = dict(malha=dict(elementos=int(mesh.t.shape[1]), nos=int(mesh.p.shape[1]), pecas_soltas=ncomp - 1,
                                tamanho_mm=h), massas_g={k: round(v, 2) for k, v in massas.items()},
                     faixas_Hz={"rotacao": [131, 273], "passagem_das_pas": [262, 545]}, casos={})
    for nome, (apoio, Ep, Ec) in casos.items():
        mat = {"braco": (Ep, 0.38), "tampa": (Ep, 0.38), "tubo": (Ec, 0.30), "servo": (3e9, 0.35),
               "rolamento": (200e9, 0.30), "rolamento_grande": (200e9, 0.30), "rotor": (70e9, 0.33), "pas": (70e9, 0.33)}
        mat = {k: v for k, v in mat.items() if k in sub}
        md, ndof = modos(mesh, sub, massas, mat, apoio, b3.P, g)
        for x in md:
            x["onde"] = faixa(x["f_Hz"])
        resultado["casos"][nome] = md
        resultado["graus_de_liberdade"] = ndof
    nome_arq = "modos_v3_helice_concentrada.json" if os.environ.get("HELICE_CONCENTRADA") else "modos_v3.json"
    resultado["helice"] = ("massa das pás no rotor, sem a inércia de giro em torno do eixo do motor"
                           if os.environ.get("HELICE_CONCENTRADA") else "pás como duas barras em cruz coladas no rotor")
    with open(os.path.join(out, nome_arq), "w", encoding="utf-8") as f:
        json.dump(resultado, f, ensure_ascii=False, indent=1)
    return resultado


if __name__ == "__main__":
    print(json.dumps(rodar(sys.argv[1] if len(sys.argv) > 1 else "saida"), ensure_ascii=False, indent=1))
