"""Testes da Tarefa 2 (CAD v3.2). Uso: python3 cad/v32/testes/test_t2.py
O CAD v3.2 tem de gerar os arquivos no esquema da v3.1 e passar em todas as regras do verificador."""
import os, subprocess, sys, json
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", ".."))
SAIDA = os.path.join(RAIZ, "cad", "v32", "saida")
sys.path.insert(0, os.path.join(RAIZ, "cad", "v3"))
sys.path.insert(0, os.path.join(RAIZ, "cad", "v32"))


def test_geometria_tem_as_chaves_novas():
    import bicoptero_v32 as m
    g, linhas, M, cg, I = m.ajustar()
    for k in ("fixas", "gira_e", "gira_d", "R_e", "R_d", "disco_e", "disco_d", "cubo_e", "z_R", "z_helice",
              "gaveta", "bolso_gaveta", "xt60_fixo", "xt60_gaveta", "forma", "encaixe", "eixo_ponta_furo_mm2",
              "guiado_antes_do_engate_mm"):
        assert k in g, k
    nomes = [n for (n, _, _) in g["fixas"]]
    assert not any(n.startswith("dobradiça") for n in nomes)
    assert abs(g["R_e"].z - g["R_d"].z) < 1e-6 and abs(g["R_e"].x) < 1e-6   # eixo de inclinação horizontal (y)


def test_verificador_aprova_v32():
    p = subprocess.run([sys.executable, os.path.join(RAIZ, "cad", "v32", "checar_v32.py"), SAIDA],
                       capture_output=True, text=True)
    res = json.load(open(os.path.join(SAIDA, "checagem_v32.json")))
    assert p.returncode == 0 and not res["falhas"], res["falhas"]


def test_massas_no_esquema_da_v31():
    m = json.load(open(os.path.join(SAIDA, "massas_v32.json")))
    for k in ("massa_total_g", "cg_mm", "I_cg_kgm2", "braco_empuxo_mm", "H_eixo_mm", "y_motor_mm", "pecas", "impressas"):
        assert k in m, k
    assert "Im_eixo_kgm2" in m["parte_que_gira"]
    assert all(i["cabe_na_mesa"] for i in m["impressas"])


if __name__ == "__main__":
    test_geometria_tem_as_chaves_novas(); print("ok test_geometria_tem_as_chaves_novas")
    test_verificador_aprova_v32(); print("ok test_verificador_aprova_v32")
    test_massas_no_esquema_da_v31(); print("ok test_massas_no_esquema_da_v31")
    print("T2: todos os testes passaram")
