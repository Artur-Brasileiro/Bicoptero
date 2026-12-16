# Figura: o firmware real (ArduCopter 4.7.3 no SITL) contra o nosso modelo, rajada de 0,02 N·m por 1,5 s.
# Methods:
# 1. Para cada atraso do servo (5 a 40 ms e o servo da literatura), o ArduCopter 4.7.3 compilado para o SITL voou a
#    física da v4 (sitl/fisica_v4.py) com os ganhos do nosso ajuste para esse atraso, em ALT_HOLD a 5 m.
# 2. Uma rajada de torque de 0,02 N·m por 1,5 s foi aplicada em cada eixo; mede-se o maior desvio do ângulo
#    (o estado verdadeiro do modelo, não o do filtro do ArduPilot).
# 3. "Nosso modelo": o mesmo teste no modelo de 1 eixo (arfagem, cad/v4/conferir_v4.json) e no ajuste conjunto de
#    rolagem e guinada (cad/v4/ajuste_rg_v4.json), com o ArduPilot simplificado.
import glob, json, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RAIZ = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CASOS = ["5 ms", "10 ms", "20 ms", "30 ms", "40 ms", "literatura 30 ms + τ 33 ms"]
ROT = ["5", "10", "20", "30", "40", "lit."]
saida = sys.argv[1] if len(sys.argv) > 1 else "sitl_contra_modelo_v4.png"

ref_p = json.load(open(os.path.join(RAIZ, "cad/v4/conferir_v4.json")))["v4"]["melhor_IAE_grade_ampliada"]
ref_rg = json.load(open(os.path.join(RAIZ, "cad/v4/ajuste_rg_v4.json")))["v4"]["casos"]
sitl = {}
for f in glob.glob(os.path.join(RAIZ, "sitl/saida/*_nosso_flte0_2pas/resumo.json")):
    r = json.load(open(f))
    sitl[r["caso"]] = r

paineis = [("Arfagem (servos juntos)", "rajada_arfagem", lambda c: ref_p[c]["desvio_rajada_graus"]),
           ("Rolagem (motores)", "rajada_rolagem", lambda c: ref_rg[c]["testes"]["rolagem_rajada"]["desvio_max_graus"]),
           ("Guinada (servos opostos)", "rajada_guinada", lambda c: ref_rg[c]["testes"]["guinada_rajada"]["desvio_max_graus"])]
fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.6), sharey=False)
x = list(range(len(CASOS)))
for ax, (titulo, teste, ref) in zip(axs, paineis):
    y_ap = [sitl[c]["testes"][teste]["desvio_max_graus"] if c in sitl else float("nan") for c in CASOS]
    y_md = [ref(c) for c in CASOS]
    ax.plot(x, y_ap, "o-", color="#1f5fa8", lw=1.6, ms=4, label="ArduPilot real (SITL)")
    ax.plot(x, y_md, "s--", color="#8a8a8a", lw=1.2, ms=3.5, mfc="white", label="nosso modelo")
    ax.set_xticks(x, ROT)
    ax.set_title(titulo, loc="left", fontsize=9)
    ax.set_xlabel("atraso do servo (ms)", fontsize=8)
    ax.set_ylim(0, max(max(y_ap), max(y_md)) * 1.25)
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(labelsize=7)
axs[0].set_ylabel("maior desvio na rajada (graus)", fontsize=8)
axs[0].legend(frameon=False, fontsize=7, loc="upper left")
fig.tight_layout()
fig.savefig(saida, dpi=300, bbox_inches="tight")
plt.close(fig)
print("salvo", saida)
