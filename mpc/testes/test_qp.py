"""O ADMM em C (mpc_qp_admm) resolve QPs pequenos como um resolvedor de referência (SLSQP do scipy).

200 problemas aleatórios  min ½zᵀHz + fᵀz  sujeito a  lo ≤ Cz ≤ hi, com C = [I; linhas gerais] (o mesmo formato do MPC:
caixa em cada variável + restrições de velocidade). Com iterações suficientes, a solução fica a ≤ 1e-3 da referência
e viola as restrições em ≤ 1e-4. Também confere o caso sem restrição ativa contra a solução exata −H⁻¹f.
"""
import ctypes as C, os, sys
import numpy as np
from scipy.optimize import minimize
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import simular as S

if not hasattr(S.LIB, "mpc_qp_admm"):
    print("FALHA: mpc_qp_admm não existe na biblioteca")
    sys.exit(1)
F = C.POINTER(C.c_float)
S.LIB.mpc_qp_admm.restype = None
S.LIB.mpc_qp_admm.argtypes = [C.c_int, C.c_int, F, F, F, F, F, C.c_float, C.c_float, C.c_float, C.c_int, F, F, F]


def admm(H, f, Cm, lo, hi, rho=1.0, sigma=1e-6, alfa=1.6, iters=5000):
    nz, m = H.shape[0], Cm.shape[0]
    Kinv = np.linalg.inv(H + sigma * np.eye(nz) + rho * Cm.T @ Cm)
    a32 = lambda v: np.ascontiguousarray(v, dtype=np.float32)
    Kinv, Cm32, f32, lo32, hi32 = a32(Kinv), a32(Cm), a32(f), a32(lo), a32(hi)
    x, zc, y = np.zeros(nz, np.float32), np.zeros(m, np.float32), np.zeros(m, np.float32)
    p = lambda v: v.ctypes.data_as(F)
    S.LIB.mpc_qp_admm(nz, m, p(Kinv), p(Cm32), p(f32), p(lo32), p(hi32), rho, sigma, alfa, iters, p(x), p(zc), p(y))
    return x.astype(float), zc.astype(float)


rng = np.random.default_rng(3)
falhas = 0
pior_x, pior_v = 0.0, 0.0
for i in range(200):
    nz = int(rng.integers(3, 13))
    extra = int(rng.integers(0, 2 * nz))
    A = rng.normal(size=(nz + 2, nz))
    H = A.T @ A + 0.05 * np.eye(nz)
    f = rng.normal(size=nz) * 3
    Cm = np.vstack([np.eye(nz), rng.normal(size=(extra, nz))])
    x0 = rng.uniform(-0.5, 0.5, nz)                      # ponto viável garantido
    folga = rng.uniform(0.05, 1.0, Cm.shape[0])
    lo, hi = Cm @ x0 - folga, Cm @ x0 + folga
    x, zc = admm(H, f, Cm, lo, hi)
    cons = [{"type": "ineq", "fun": lambda z, C_=Cm, l=lo: C_ @ z - l},
            {"type": "ineq", "fun": lambda z, C_=Cm, h=hi: h - C_ @ z}]
    ref = minimize(lambda z: 0.5 * z @ H @ z + f @ z, x0, jac=lambda z: H @ z + f, constraints=cons, method="SLSQP",
                   options={"ftol": 1e-14, "maxiter": 500})
    ex = np.max(np.abs(x - ref.x))
    viol = max(0.0, np.max(Cm @ x - hi), np.max(lo - Cm @ x))
    pior_x, pior_v = max(pior_x, ex), max(pior_v, viol)
    if ex > 1e-3 or viol > 1e-4:
        falhas += 1
        print(f"FALHA problema {i}: nz {nz}, linhas {Cm.shape[0]}, |x − ref| {ex:.2e}, violação {viol:.2e}")
print(f"{'ok    ' if falhas == 0 else 'FALHA '}200 QPs aleatórios: maior |x − ref| {pior_x:.1e}, maior violação {pior_v:.1e}")

# sem restrição ativa: igual a −H⁻¹f
nz = 8
A = rng.normal(size=(10, nz)); H = A.T @ A + 0.1 * np.eye(nz); f = rng.normal(size=nz) * 0.1
xs = -np.linalg.solve(H, f)
x, _ = admm(H, f, np.eye(nz), xs - 10, xs + 10, iters=3000)
e = np.max(np.abs(x - xs))
ok = e < 1e-4
falhas += (not ok)
print(f"{'ok    ' if ok else 'FALHA '}sem restrição ativa: |x − (−H⁻¹f)| = {e:.1e}")
print("FALHAS: " + ("nenhuma" if falhas == 0 else str(falhas)))
sys.exit(1 if falhas else 0)
