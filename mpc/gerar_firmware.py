"""Gera firmware/AC_CustomControl_MPC/AC_CustomControl_MPC_dados.h: as matrizes do MPC, um conjunto por servo suposto,
com os pesos escolhidos em mpc/resultados/comparacao_v4.json (regras R1–R3). CC3_CASO escolhe o conjunto.
Uso: python3 mpc/gerar_firmware.py
"""
import json, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import comparar as K

RAIZ = os.path.dirname(AQUI)
SAIDA = os.path.join(RAIZ, "firmware", "AC_CustomControl_MPC", "AC_CustomControl_MPC_dados.h")
def _f(x):
    """número em float literal de C/C++ válido (sempre com ponto ou expoente)"""
    t = f"{float(x):.9g}"
    if not any(c in t for c in ".en"):
        t += ".0"
    return t + "f"


CAMPOS = ("Ao", "G0", "G1", "L", "Co", "Fxi", "Fr", "Kinv", "W1", "Cq", "Pa")


# Conjuntos extras (diagnóstico do SITL): mesmos pesos, supondo atraso a mais no caminho do sinal (s).
EXTRAS = [("30 ms", 0.0025), ("30 ms", 0.005), ("40 ms", 0.0025), ("40 ms", 0.005)]


def gerar(arq_resultados=os.path.join(AQUI, "resultados", "comparacao_v4.json"), saida=SAIDA):
    res = json.load(open(arq_resultados))
    linhas = ["/* Gerado por mpc/gerar_firmware.py a partir de mpc/resultados/comparacao_v4.json — não editar à mão.",
              "   Um conjunto de matrizes por servo suposto; o parâmetro CC3_CASO escolhe (0 = primeiro). */",
              "#pragma once", '#include "mpc_nucleo.h"', ""]
    nomes = []
    for i, nome in enumerate(K.CASOS):
        par = res["casos"][nome]["mpc"]["parametros"]
        m = K.mpc_de(par, K.servo(nome))
        v = f"mpc_c{i}"
        linhas.append(f"/* CC3_CASO = {i}: servo {nome}; pesos {par} */")
        for k in CAMPOS:
            arr = m._arr[k]
            linhas.append(f"static const float {v}_{k}[{arr.size}] = {{" + ", ".join(_f(x) for x in arr) + "};")
        linhas.append(f"static const mpc_dados {v} = {{7, {m.nb}, {m.nz}, {m.m}, {m.n_atraso}, "
                      + ", ".join(f"{v}_{k}" for k in CAMPOS)
                      + f", {_f(m.umax)}, {_f(m.lim_vel)}, {_f(m.rho)}, {_f(m.sigma)}, {_f(m.alfa)}, {m.iters}, "
                        f"{_f(m.gh)}}};")
        linhas.append("")
        nomes.append(v)
    for j, (nome, extra) in enumerate(EXTRAS):
        i = len(nomes)
        par = res["casos"][nome]["mpc"]["parametros"]
        m = K.mpc_de(par, K.servo(nome, extra))
        v = f"mpc_c{i}"
        linhas.append(f"/* CC3_CASO = {i}: servo {nome} + {1000 * extra:.1f} ms de atraso a mais no modelo; pesos {par} */")
        for k in CAMPOS:
            arr = m._arr[k]
            linhas.append(f"static const float {v}_{k}[{arr.size}] = {{" + ", ".join(_f(x) for x in arr) + "};")
        linhas.append(f"static const mpc_dados {v} = {{7, {m.nb}, {m.nz}, {m.m}, {m.n_atraso}, "
                      + ", ".join(f"{v}_{k}" for k in CAMPOS)
                      + f", {_f(m.umax)}, {_f(m.lim_vel)}, {_f(m.rho)}, {_f(m.sigma)}, {_f(m.alfa)}, {m.iters}, "
                        f"{_f(m.gh)}}};")
        linhas.append("")
        nomes.append(v)
    linhas.append(f"#define MPC_N_CASOS {len(nomes)}")
    linhas.append("static const mpc_dados *const MPC_CASOS[MPC_N_CASOS] = {" + ", ".join("&" + n for n in nomes) + "};")
    os.makedirs(os.path.dirname(saida), exist_ok=True)
    open(saida, "w").write("\n".join(linhas) + "\n")
    return saida


if __name__ == "__main__":
    print(gerar())
