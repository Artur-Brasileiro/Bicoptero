"""Testes da Tarefa 4 (aerodinâmica e propulsão da v3.2). Uso: python3 cad/v32/testes/test_t4.py"""
import os, subprocess, sys, json
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", ".."))
ARQ = os.path.join(RAIZ, "cad", "analises", "aero_propulsao_v32.json")


def test_aero_propulsao():
    p = subprocess.run([sys.executable, os.path.join(RAIZ, "cad", "v32", "aero_propulsao_v32.py"), ARQ],
                       capture_output=True, text=True)
    assert p.returncode == 0, p.stderr[-1500:]
    r = json.load(open(ARQ))
    assert r["sombra_alto"]["perda_pct"] <= 5.0, r["sombra_alto"]["perda_pct"]
    assert r["sombra_baixo"]["perda_pct"] <= r["sombra_alto"]["perda_pct"]
    assert r["pairado_sem_perda"]["pairado_min"] >= 27.0, r["pairado_sem_perda"]
    assert r["pairado_com_perda_alta"]["pairado_min"] >= 25.0, r["pairado_com_perda_alta"]
    assert r["empuxo_peso_fim"] >= 2.0, r["empuxo_peso_fim"]
    assert r["passa"] is True


if __name__ == "__main__":
    test_aero_propulsao(); print("ok test_aero_propulsao")
    print("T4: todos os testes passaram")
