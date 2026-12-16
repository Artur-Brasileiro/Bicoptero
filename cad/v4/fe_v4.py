"""
Elementos finitos 3D para a v4 (gmsh + scikit-fem, tetraedros P2): malha de várias peças coladas onde se tocam,
rigidez e massa montadas UMA vez por peça (K = soma de E_peça x K_peça), de modo que trocar a hipótese de material
não refaz a montagem. Devolve frequências, quem se mexe, onde deforma e o movimento de corpo rígido de peças
escolhidas (rotor, controladora), que alimenta o diagrama de Campbell (campbell_v4.py).
"""
import json, os, sys, time
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
for p in (AQUI, os.path.join(AQUI, "..", "v3"), os.path.join(AQUI, "..", "v32")):
    if p not in sys.path:
        sys.path.insert(0, p)


def malhar(corpos, h, hmin, pasta, tamanhos=None, nome="malha"):
    """corpos: dict nome -> sólido CadQuery (a ordem decide quem fica com as sobreposições: o primeiro).
    tamanhos: dict nome -> tamanho máximo do elemento naquela peça (opcional)."""
    import gmsh
    os.makedirs(pasta, exist_ok=True)
    arqs = {}
    for n, s in corpos.items():
        arqs[n] = os.path.join(pasta, f"fe_{n}.brep")
        s.exportBrep(arqs[n])
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add(nome)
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
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    if tamanhos:
        campos = []
        for n, hh in tamanhos.items():
            if n not in grupos:
                continue
            f = gmsh.model.mesh.field.add("Constant")
            gmsh.model.mesh.field.setNumber(f, "VIn", hh)
            gmsh.model.mesh.field.setNumber(f, "VOut", h)
            gmsh.model.mesh.field.setNumbers(f, "VolumesList", grupos[n])
            campos.append(f)
        if campos:
            fm = gmsh.model.mesh.field.add("Min")
            gmsh.model.mesh.field.setNumbers(fm, "FieldsList", campos)
            gmsh.model.mesh.field.setAsBackgroundMesh(fm)
    for alg in (10, 1, 4):
        gmsh.option.setNumber("Mesh.Algorithm3D", alg)
        try:
            gmsh.model.mesh.clear()
            gmsh.model.mesh.generate(3)
            break
        except Exception as ex:
            if alg == 4:
                gmsh.finalize()
                raise
            print(f"malha 3D falhou com o algoritmo {alg} ({ex}); tentando outro", file=sys.stderr, flush=True)
    msh = os.path.join(pasta, nome + ".msh")
    gmsh.write(msh)
    gmsh.finalize()
    return msh, nomes


def carregar(msh, nomes):
    import meshio, skfem
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    mm = meshio.read(msh)
    tet = np.vstack([c.data for c in mm.cells if c.type == "tetra"])
    tag = np.concatenate([mm.cell_data["gmsh:physical"][i] for i, c in enumerate(mm.cells) if c.type == "tetra"])
    usados = np.unique(tet)
    novo = -np.ones(len(mm.points), dtype=int); novo[usados] = np.arange(len(usados))
    mesh = skfem.MeshTet(np.ascontiguousarray(mm.points[usados].T * 1e-3), np.ascontiguousarray(novo[tet].T))
    sub = {n: np.where(tag == i + 1)[0] for i, n in enumerate(nomes)}
    t = mesh.t
    lin = np.concatenate([t[0], t[1], t[2], t[0], t[0], t[1]]); col = np.concatenate([t[1], t[2], t[3], t[2], t[3], t[3]])
    A = coo_matrix((np.ones(len(lin)), (lin, col)), shape=(mesh.p.shape[1],) * 2)
    ncomp, _ = connected_components(A, directed=False)
    return mesh, sub, ncomp


class Modelo:
    """Rigidez e massa por peça. nu por peça é fixo (entra na montagem); E e a massa entram na combinação."""

    def __init__(self, mesh, sub, nu):
        import skfem
        from skfem.helpers import ddot, sym_grad, trace, dot
        self.mesh, self.sub = mesh, sub
        self.nu = nu
        e = skfem.ElementVector(skfem.ElementTetP2())
        self.ib = skfem.Basis(mesh, e, intorder=4)
        self.N = self.ib.N
        self.X = self.ib.doflocs * 1e3                        # mm
        self.Kb, self.Mb, self.vol = {}, {}, {}
        self.K_molas = None

        @skfem.BilinearForm
        def rig(u, v, w):
            lam = w.nu / ((1 + w.nu) * (1 - 2 * w.nu)); mu = 1.0 / (2 * (1 + w.nu))
            eu, ev = sym_grad(u), sym_grad(v)
            return 2 * mu * ddot(eu, ev) + lam * trace(eu) * trace(ev)

        @skfem.BilinearForm
        def mas(u, v, w):
            return dot(u, v)

        @skfem.Functional
        def um(w):
            return 1.0 + 0.0 * w.x[0]
        for n, idx in sub.items():
            bs = skfem.Basis(mesh, e, intorder=4, elements=idx)
            self.Kb[n] = rig.assemble(bs, nu=nu.get(n, 0.35) + 0.0 * bs.global_coordinates().value[0]).tocsr()
            self.Mb[n] = mas.assemble(bs).tocsr()
            self.vol[n] = float(um.assemble(skfem.Basis(mesh, skfem.ElementTetP0(), intorder=2, elements=idx)))
        self.comp = np.zeros(self.N, dtype=int)
        for c in range(3):
            self.comp[self.ib.nodal_dofs[c]] = c
            if self.ib.edge_dofs.size:
                self.comp[self.ib.edge_dofs[c]] = c

    def energia_elementos(self, u, n):
        """energia de deformação por elemento da peça n (para E = 1) e centro de cada elemento (mm): diagnóstico"""
        import skfem
        from skfem.helpers import ddot, sym_grad, trace
        bs = skfem.Basis(self.mesh, skfem.ElementVector(skfem.ElementTetP2()), intorder=4, elements=self.sub[n])
        nu = self.nu.get(n, 0.35)

        @skfem.Functional
        def en(w):
            lam = nu / ((1 + nu) * (1 - 2 * nu)); mu = 1.0 / (2 * (1 + nu))
            eu = sym_grad(w["u"])
            return 2 * mu * ddot(eu, eu) + lam * trace(eu) ** 2
        val = en.elemental(bs, u=bs.interpolate(u))
        cent = self.mesh.p[:, self.mesh.t[:, self.sub[n]]].mean(axis=1).T * 1e3
        return np.asarray(val), cent

    def dofs_de(self, n):
        return np.unique(self.ib.element_dofs[:, self.sub[n]])

    def pontos_de(self, n):
        """pontos (nós e meios de aresta) da peça n: (coordenadas em mm [k,3], graus de liberdade [k,3] = x, y, z)"""
        ds = self.dofs_de(n)
        d0 = ds[self.comp[ds] == 0]
        # no elemento vetorial os 3 componentes do mesmo ponto são consecutivos na numeração de cada nó/aresta
        tri = {}
        for c in range(3):
            for arr in (self.ib.nodal_dofs, self.ib.edge_dofs):
                if arr.size:
                    for k, d in enumerate(arr[c]):
                        tri.setdefault((id(arr), k), [None, None, None])[c] = d
        mapa = {t[0]: t for t in tri.values()}
        T = np.array([mapa[d] for d in d0])
        return self.X[:, T[:, 0]].T.copy(), T

    def molas_rolamento(self, n_dentro, n_fora, eixo_p, r_in, r_out, faixas_y, K_r, K_a, tol=0.25):
        """Rolamento de esferas: liga o deslocamento MÉDIO do anel de dentro (colado ao eixo) ao do anel de fora (colado
        ao assento) com rigidez radial K_r (x e z) e axial K_a (y), em N/m, por rolamento. Os pesos da média são
        ajustados para o centro ponderado dos nós cair no centro do rolamento nos dois anéis; assim um giro do eixo
        dentro do rolamento e qualquer movimento de corpo rígido do conjunto não esticam a mola (a 1ª versão, com molas
        nó a nó, segurava o giro do drone inteiro com ~7 N·m/rad: aparecia como um "modo" falso de 5 a 13 Hz).
        Cada rolamento sozinho é uma rótula; o par, afastado no eixo, dá o binário. Soma em self.K_molas."""
        from scipy.sparse import coo_matrix
        Xi, Ti = self.pontos_de(n_dentro); Xo, To = self.pontos_de(n_fora)
        ri = np.hypot(Xi[:, 0] - eixo_p[0], Xi[:, 2] - eixo_p[2]); ro = np.hypot(Xo[:, 0] - eixo_p[0], Xo[:, 2] - eixo_p[2])
        rows, cols, vals = [], [], []
        n_pares = []

        def pesos(X, yc):
            n = len(X)
            Cm = np.vstack([np.ones(n), X[:, 0] - eixo_p[0], X[:, 1] - yc, X[:, 2] - eixo_p[2]])
            w0 = np.full(n, 1.0 / n)
            return w0 - Cm.T @ np.linalg.solve(Cm @ Cm.T, Cm @ w0 - np.array([1.0, 0.0, 0.0, 0.0]))
        for (y0, y1) in faixas_y:
            mi = (np.abs(ri - r_in) < tol) & (Xi[:, 1] > y0 - 0.05) & (Xi[:, 1] < y1 + 0.05)
            mo = (np.abs(ro - r_out) < tol) & (Xo[:, 1] > y0 - 0.05) & (Xo[:, 1] < y1 + 0.05)
            TA, TB = Ti[mi], To[mo]
            yc = 0.5 * (y0 + y1)
            wa, wb = pesos(Xi[mi], yc), pesos(Xo[mo], yc)
            n_pares.append((int(mi.sum()), int(mo.sum())))
            for c_, k in ((0, K_r), (1, K_a), (2, K_r)):
                idx = np.concatenate([TA[:, c_], TB[:, c_]]); w = np.concatenate([wa, -wb])
                Kb = k * np.outer(w, w)
                rows.append(np.repeat(idx, len(idx))); cols.append(np.tile(idx, len(idx))); vals.append(Kb.ravel())
        Ks = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(self.N, self.N)).tocsr()
        self.K_molas = Ks if getattr(self, "K_molas", None) is None else self.K_molas + Ks
        return n_pares

    def resolver(self, E, massas, presos, n_modos=12, sigma_hz=3.0):
        """E: dict peça -> Pa; massas: dict peça -> kg; presos: máscara booleana dos graus de liberdade presos."""
        from scipy.sparse.linalg import eigsh
        K = None; M = None
        for n in self.sub:
            rho = massas[n] / self.vol[n]
            K = E[n] * self.Kb[n] if K is None else K + E[n] * self.Kb[n]
            M = rho * self.Mb[n] if M is None else M + rho * self.Mb[n]
        if getattr(self, "K_molas", None) is not None:
            K = K + self.K_molas
        livres = np.where(~presos)[0]
        Kf, Mf = K[livres][:, livres].tocsc(), M[livres][:, livres].tocsc()
        sigma = -(2 * np.pi * sigma_hz) ** 2
        try:                                                  # PARDISO (MKL): fatoração ~10x mais rápida que a do SciPy
            import pypardiso
            from scipy.sparse.linalg import LinearOperator
            A = (Kf - sigma * Mf).tocsr()
            sol = pypardiso.PyPardisoSolver()
            sol.factorize(A)
            op = LinearOperator(A.shape, matvec=lambda b: sol.solve(A, np.ascontiguousarray(b, dtype=float)), dtype=float)
            w2, Vm = eigsh(Kf, k=n_modos, M=Mf, sigma=sigma, which="LM", OPinv=op)
            sol.free_memory()
        except ImportError:
            w2, Vm = eigsh(Kf, k=n_modos, M=Mf, sigma=sigma, which="LM")
        o = np.argsort(w2); w2 = w2[o]; Vm = Vm[:, o]
        f = np.sqrt(np.abs(w2)) / (2 * np.pi)
        U = np.zeros((self.N, len(f))); U[livres] = Vm
        res = []
        for i in range(len(f)):
            u = U[:, i]
            ke = {n: (massas[n] / self.vol[n]) * float(u @ (self.Mb[n] @ u)) for n in self.sub}
            se = {n: E[n] * float(u @ (self.Kb[n] @ u)) for n in self.sub}
            tk, ts = sum(ke.values()) or 1.0, sum(se.values()) or 1.0
            res.append(dict(f_Hz=round(float(f[i]), 1),
                            quem_se_mexe_pct={n: round(100 * v / tk, 1) for n, v in sorted(ke.items(), key=lambda kv: -kv[1]) if v / tk >= 0.02},
                            onde_deforma_pct={n: round(100 * v / ts, 1) for n, v in sorted(se.items(), key=lambda kv: -kv[1]) if v / ts >= 0.03}))
        return f, U, res

    def corpo_rigido(self, u, n, centro_mm):
        """movimento de corpo rígido (tx, ty, tz em m; rx, ry, rz em rad) da peça n no modo u (deslocamentos em m),
        por mínimos quadrados, em torno de centro_mm"""
        sel = self.dofs_de(n)
        r = (self.X[:, sel].T - np.asarray(centro_mm)) * 1e-3
        c = self.comp[sel]
        A = np.zeros((len(sel), 6)); b = u[sel]
        A[np.arange(len(sel)), c] = 1.0
        m0, m1, m2 = c == 0, c == 1, c == 2
        A[m0, 4], A[m0, 5] = r[m0, 2], -r[m0, 1]
        A[m1, 5], A[m1, 3] = r[m1, 0], -r[m1, 2]
        A[m2, 3], A[m2, 4] = r[m2, 1], -r[m2, 0]
        x, *_ = np.linalg.lstsq(A, b, rcond=None)
        return x


def nome_do_movimento(x, braco_m=0.03):
    """rótulo do movimento do rotor a partir de (tx, ty, tz, rx, ry, rz); rotações pesadas por 30 mm"""
    t, th = x[:3], x[3:] * braco_m
    nomes = ["frente-trás (x)", "ao longo da asa (y)", "sobe-desce (z)", "tomba para o lado (gira em x)",
             "inclina como o servo (gira em y)", "gira em torno do motor (z)"]
    val = [abs(t[0]), abs(t[1]), abs(t[2]), abs(th[0]), abs(th[1]), abs(th[2])]
    return nomes[int(np.argmax(val))]
