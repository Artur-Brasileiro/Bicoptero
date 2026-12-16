"""Testes da Tarefa 3 (vibração e resistência da v3.2). Uso: python3 cad/v32/testes/test_t3.py [--rodar]
Lê os resultados em cad/v32/saida (com --rodar, roda as análises antes). Regra do documento: nenhum modo da
estrutura entre 115 e 610 Hz, em todas as hipóteses; tensões <= 1/3 da resistência; trava da gaveta >= 15 N."""
import os, subprocess, sys, json
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", ".."))
SAIDA = os.path.join(RAIZ, "cad", "v32", "saida")
FAIXA = (115.0, 610.0)


def rodar(script, env=None):
    p = subprocess.run([sys.executable, os.path.join(RAIZ, "cad", "v32", script), SAIDA], capture_output=True, text=True,
                       env={**os.environ, **(env or {})})
    assert p.returncode == 0, (script, p.stdout[-1500:], p.stderr[-1500:])


def fora_da_faixa(arq):
    r = json.load(open(os.path.join(SAIDA, arq)))
    ruins = [(caso, x["f_Hz"]) for caso, lista in r["casos"].items() for x in lista if FAIXA[0] <= x["f_Hz"] <= FAIXA[1]]
    assert not ruins, (arq, ruins)
    assert r["casos"], arq


def test_braco_fora_da_faixa():
    fora_da_faixa("modos_v32.json")
    fora_da_faixa("modos_v32_helice_concentrada.json")


def test_corpo_fora_da_faixa():
    fora_da_faixa("modos_corpo_v32.json")


def test_resistencia():
    r = json.load(open(os.path.join(SAIDA, "resistencia_v32.json")))
    ruins = [c for c in r["casos"] if ("carga_N" in c and c["carga_N"] > c["limite_N"] / 3.0)
             or ("tensao_MPa" in c and c["tensao_MPa"] > c["limite_MPa"] / 3.0)]
    assert not ruins, ruins
    assert r["trava_N"] >= 15.0, r["trava_N"]


if __name__ == "__main__":
    if "--rodar" in sys.argv:
        rodar("modos_v32.py"); rodar("modos_v32.py", {"HELICE_CONCENTRADA": "1"})
        rodar("modos_corpo_v32.py"); rodar("resistencia_v32.py")
    test_braco_fora_da_faixa(); print("ok test_braco_fora_da_faixa")
    test_corpo_fora_da_faixa(); print("ok test_corpo_fora_da_faixa")
    test_resistencia(); print("ok test_resistencia")
    print("T3: todos os testes passaram")
