"""Ajuste conjunto do PID de rolagem e de guinada (modelo linear de simulacoes/linear_rg.py).

Para cada opção de hélice e cada atraso do servo: busca os 6 ganhos (Kang, Kp, Kd de cada eixo; Ki = Kp,
como no resto do projeto) que minimizam IAE de rolagem + guinada (degrau de 10° e rajada de 0,02 N·m),
exigindo estabilidade nominal e com os ganhos de taxa ×1,6 em cada eixo e nos dois.
Nelder–Mead em log10 dos ganhos, partindo de vários pontos; o melhor vale.
Uso: python3 simulacoes/ajuste_rg.py <opção> [<opção> ...] > saída.json   (opções de simulacoes/plantas_rg.json)
"""
import json, math, os, sys, time
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # 1 linha por processo: sem isso os processos brigam pelos 2 núcleos
import numpy as np
from scipy.optimize import minimize

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import linear_rg as L

SERVOS = {"5 ms": (0.020, 0.005), "10 ms": (0.020, 0.010), "20 ms": (0.020, 0.020), "30 ms": (0.020, 0.030),
          "40 ms": (0.020, 0.040), "literatura 30 ms + τ 33 ms": (0.033, 0.030)}
LO = np.log10([0.3, 1e-3, 1e-4, 0.1, 1e-3, 1e-4])
HI = np.log10([40, 1.0, 3e-2, 30, 2.0, 3e-2])


def ganhos(v):
    v = np.clip(v, LO, HI)
    k = 10 ** v
    return {"r": {"Kang": k[0], "Kp": k[1], "Ki": k[1], "Kd": k[2]},
            "y": {"Kang": k[3], "Kp": k[4], "Ki": k[4], "Kd": k[5]}}


PARTIDAS = [
    [18, 0.0355, 0.001, 1.5, 0.063, 0.001],    # ganhos da rodada eixo a eixo (servo de 20 ms)
    [18, 0.0355, 0.001, 0.5, 0.02, 0.0003],
    [9, 0.05, 0.002, 1.0, 0.04, 0.001],
    [24, 0.03, 0.0005, 3.0, 0.1, 0.002],
    [6, 0.02, 0.0005, 0.3, 0.01, 0.0001],
    [12, 0.04, 0.001, 0.7, 0.03, 0.0005],
    [12, 0.06, 0.002, 2.0, 0.02, 0.0002],
    [18, 0.025, 0.0005, 1.0, 0.015, 0.0001],
]


def ajustar(pl, tau, delay, max_aval=500, extra=None, prazo_s=420):
    """extra: ganhos (vetor log10) achados no atraso vizinho, usados como mais uma partida"""
    mod = L.Modelo(pl, tau, delay)
    cache = {}
    t0 = time.time()

    class Prazo(Exception):
        pass

    def custo(v):
        key = tuple(np.round(np.clip(v, LO, HI), 4))
        if key not in cache:
            if time.time() - t0 > prazo_s:
                raise Prazo()
            c, info = L.avaliar(mod, ganhos(np.array(key)))
            cache[key] = (c, info)
        return cache[key][0]

    partidas = [np.log10(p) for p in PARTIDAS] + ([np.asarray(extra)] if extra is not None else [])
    cands = sorted((custo(p), i) for i, p in enumerate(partidas))
    for _, i in cands[:3]:
        x0 = partidas[i]
        try:
            r = minimize(custo, x0, method="Nelder-Mead", options={"maxfev": max_aval, "xatol": 0.01, "fatol": 0.01})
            minimize(custo, r.x, method="Nelder-Mead", options={"maxfev": max_aval // 2, "xatol": 0.005, "fatol": 0.005})
        except Prazo:
            break
    key, (c, info) = min(cache.items(), key=lambda kv: kv[1][0])
    v = np.array(key)
    g = ganhos(v)
    base = {"avaliacoes": len(cache), "v": [float(x) for x in v], "ganhos": g, "rho": info.get("rho"), "rho_16": info.get("rho_16")}
    if c >= 500:
        return {"estavel_com_margem": False, "custo": c, **base}
    return {"estavel_com_margem": True, "J_total": c, "J_rolagem": info["J_rolagem"], "J_guinada": info["J_guinada"],
            "testes": info["testes"], **base}


if __name__ == "__main__":
    plantas = json.load(open(__file__.rsplit("/", 1)[0] + "/plantas_rg.json"))
    out = {}
    for op in sys.argv[1:]:
        out[op] = {"nome": plantas[op]["nome"], "planta": plantas[op]["planta"], "casos": {}}
        extra = None
        for nome, (tau, delay) in SERVOS.items():
            t0 = time.time()
            r = ajustar(plantas[op]["planta"], tau, delay, extra=extra)
            if r["estavel_com_margem"]:
                extra = r["v"]
            r["tempo_s"] = round(time.time() - t0, 1)
            out[op]["casos"][nome] = r
            sys.stderr.write(f"{op} {nome}: {'ok' if r['estavel_com_margem'] else 'SEM PID'} "
                             f"{r.get('J_total', r.get('custo')):.2f} ({r['avaliacoes']} aval., {r['tempo_s']} s)\n")
            sys.stderr.flush()
    print(json.dumps(out, indent=1, ensure_ascii=False, default=float))
