"""Testes da Tarefa 1 (regras novas do verificador). Uso: python3 cad/v32/testes/test_t1.py
Roda contra a v3.1: as regras novas precisam reprovar a v3.1 pelos motivos certos."""
import os, subprocess, sys, json, math, tempfile
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", ".."))
sys.path.insert(0, os.path.join(RAIZ, "cad", "v3"))
sys.path.insert(0, os.path.join(RAIZ, "cad", "v32"))


def test_sombra_v31():
    import bicoptero_v3 as b3, aero
    g, *_ = b3.ajustar()
    alto, baixo = aero.sombra(g, b3.P, "alto"), aero.sombra(g, b3.P, "baixo")
    # a v3.1 já foi medida por outro caminho (analise_v31.py, união das projeções): 13,3% da coroa
    assert 12.8 <= alto["area_pct"] <= 13.8, alto["area_pct"]
    # sem forma declarada, tudo é placa: perda = área x 1,28 (alto) e x 1,0 (baixo)
    assert abs(alto["perda_pct"] - 1.28 * alto["area_pct"]) < 0.1, alto
    assert abs(baixo["perda_pct"] - 1.00 * baixo["area_pct"]) < 0.1, baixo
    # o corpo é a peça que mais aparece (6,2% na medição anterior, que não descontava o que fica por baixo)
    assert "corpo" in alto["por_parte"] or "tampa" in alto["por_parte"]
    return g


def test_zbuffer_peca_mais_alta(aero_mod=None):
    """uma barra longa inclinada (baixa perto da placa, alta na outra ponta: o triângulo de cima dela tem z máximo
    maior que a placa) e uma placa pequena acima da parte baixa da barra. Embaixo da placa quem leva o vento é a
    placa, não a barra (um pintor que ordena triângulos pelo z máximo erra isso)."""
    import cadquery as cq
    aero = aero_mod or __import__("aero")
    V = cq.Vector
    barra = cq.Solid.makeBox(4.0, 160.0, 2.0, V(-2.0, 40.0, 0.0)).rotate(V(0, 40, 0), V(1, 40, 0), 25.0)
    placa = cq.Solid.makeBox(20.0, 20.0, 1.0, V(-10.0, 50.0, 30.0))
    g = dict(fixas=[("placa", "x", placa), ("barra", "x", barra)], gira_e=[], gira_d=[], R_e=V(0, 120.0, 40.0),
             z_helice=100.0, forma={"placa": "carenado"})
    s = aero.sombra(g, {"helice_D": 203.3}, "alto")
    coroa = 3.14159 * (101.65 ** 2 - 20.33 ** 2)
    assert s["por_parte"]["placa"]["area_pct"] > 0.9 * 100.0 * 400.0 / coroa, s       # a placa inteira aparece
    assert s["por_parte"]["barra"]["area_pct"] < 100.0 * (418.0 - 0.6 * 80.0) / coroa, s  # a barra some embaixo dela


def test_areas_v31(g):
    import aero
    a = aero.areas(g)
    assert 146.0 <= a["frente_cm2"] <= 150.5, a          # analise_v31.json: 148,2 cm²
    assert a["cima_cm2"] > a["frente_cm2"], a


def test_regra_furo():
    import checar_v32 as c
    precisa = 1.3 * (3 * math.pi * 1.0 ** 2 + 3 * math.pi * 0.6 ** 2)
    assert c.falha_furo(precisa - 0.1) and not c.falha_furo(precisa + 0.1)


def test_checar_v31_reprova():
    with tempfile.TemporaryDirectory() as tmp:
        p = subprocess.run([sys.executable, os.path.join(RAIZ, "cad", "v32", "checar_v32.py"), "--v31", tmp],
                           capture_output=True, text=True)
        assert p.returncode == 1, (p.returncode, p.stdout[-2000:], p.stderr[-2000:])
        res = json.load(open(os.path.join(tmp, "checagem_v32.json")))
    ids = [f.split(":")[0] for f in res["falhas"]]
    for esperado in ("sombra_ponderada", "massa", "dobradica"):
        assert esperado in ids, (esperado, res["falhas"])
    assert "inercia_servo" not in ids and "braco_empuxo" not in ids, res["falhas"]   # a v3.1 passa nesses


if __name__ == "__main__":
    test_regra_furo(); print("ok test_regra_furo")
    test_zbuffer_peca_mais_alta(); print("ok test_zbuffer_peca_mais_alta")
    g = test_sombra_v31(); print("ok test_sombra_v31")
    test_areas_v31(g); print("ok test_areas_v31")
    test_checar_v31_reprova(); print("ok test_checar_v31_reprova")
    print("T1: todos os testes passaram")
