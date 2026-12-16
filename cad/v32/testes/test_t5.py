"""Testes da Tarefa 5 (controle da v3.2). Uso: python3 cad/v32/testes/test_t5.py
Gangorra com os números da v3.2; ajuste conjunto de rolagem e guinada estável com folga (ganhos x1,6) em todos os
atrasos, conferido no modelo não linear; carga no servo <= 3,7/2,5 = 1,48 kgf·cm na rolagem de 30°."""
import os, sys, json
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", ".."))
V32 = os.path.join(RAIZ, "cad", "v32")
ATRASOS = ["5 ms", "10 ms", "20 ms", "30 ms", "40 ms", "literatura 30 ms + τ 33 ms"]


def test_gangorra():
    r = json.load(open(os.path.join(V32, "conferir_v32.json")))["v3.2"]["melhor_IAE_grade_ampliada"]
    assert all(r[a] is not None for a in ATRASOS), r


def test_ajuste_conjunto():
    r = json.load(open(os.path.join(V32, "ajuste_rg_v32.json")))["v32"]["casos"]
    assert all(r[a]["estavel_com_margem"] for a in ATRASOS), {a: r[a].get("estavel_com_margem") for a in ATRASOS}


def test_conferencia_nao_linear_e_servo():
    r = json.load(open(os.path.join(V32, "conferir_rg_v32.json")))["v32"]
    for a in ATRASOS:
        c = r[a]
        assert c is not None and c["estavel_com_margem"], (a, c)
        assert c["rolagem_30"]["estavel"] and not c["turbulencia"]["diverge"], (a, c)
        assert c["rolagem_30"]["servo_kgfcm"] <= 3.7 / 2.5, (a, c["rolagem_30"])


if __name__ == "__main__":
    test_gangorra(); print("ok test_gangorra")
    test_ajuste_conjunto(); print("ok test_ajuste_conjunto")
    test_conferencia_nao_linear_e_servo(); print("ok test_conferencia_nao_linear_e_servo")
    print("T5: todos os testes passaram")
