"""Figuras de peso, equilíbrio e aerodinâmica da v3.1, a partir de cad/analises/analise_v31.json e das silhuetas
salvas por analise_v31.py. Uso: python figuras_analise_v31.py PASTA_SILHUETAS PESO.png EQUILIBRIO.png"""
import json, math, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.join(AQUI, "..", "..")

import glob as _glob, pathlib
_plugins = os.environ.get("CS_PLUGINS") or (os.environ["CS_WORKDIR"].rpartition("/claude-science-work/")[0] if os.environ.get("CS_WORKDIR") else os.environ.get("HOME", "")) + "/.claude/plugins/synced/*"
try:
    _helper_files = [f for g in ("", "~g*") for f in _glob.glob(_plugins + "/claude-science" + g + "/skills/sci-core-figure-style/kernel.py") if os.path.isfile(f) and os.access(f, os.R_OK) and (_plugins == os.environ.get("CS_PLUGINS") or os.name == "posix" and all(not s.st_mode & (0o22 if s.st_gid else 2) and s.st_uid in (0, os.getuid()) for s in map(os.stat, [f, *list(pathlib.Path(f).parents)[:8]])))]
    exec(pathlib.Path(max(_helper_files, key=os.path.getctime) if len({f.rpartition("/claude-science")[0] for f in _helper_files}) == 1 else "/helpers-not-found").read_text(encoding="utf-8"))
except OSError:
    print("figure helpers not loaded")
    apply_figure_style = lambda **k: None
    set_frame = panel_letter = goodness_arrow = lambda *a, **k: None
    panel_crops = lambda *a, **k: {}
    render_check = lambda *a, **k: dict.fromkeys(("overlaps", "outside", "cut", "small", "on_data"), ())

COR = {"bateria": "#343A40", "impressa": "#E8741E", "propulsao": "#1971C2", "miudezas": "#C9A100",
       "eletronica": "#2F9E44", "servo": "#C92A2A", "mecanismo": "#868E96"}
NOME = {"bateria": "bateria", "impressa": "peças impressas", "propulsao": "motores e hélices", "miudezas": "fios e parafusos",
        "eletronica": "eletrônica", "servo": "servos", "mecanismo": "carbono, rolamentos"}
br = lambda x, d=0: f"{x:.{d}f}".replace(".", ",")


def peso(r, saida):
    apply_figure_style(sizes=(9, 8, 7))
    p = r["peso"]
    pecas = [x for x in p["por_peca"] if x["massa_g"] >= 1.0]
    outras = sum(x["massa_g"] for x in p["por_peca"] if x["massa_g"] < 1.0)
    fig, (a, b) = plt.subplots(1, 2, figsize=(6.3, 4.4), gridspec_kw=dict(width_ratios=[1.45, 1.0], wspace=0.35))
    ys = np.arange(len(pecas) + 1)[::-1]
    for y, x in zip(ys, pecas):
        rot = x["nome"] + (f" (×{x['qtd']})" if x["qtd"] > 1 else "")
        a.barh(y, x["massa_g"], color=COR[x["grupo"]], hatch="////" if x["estimativa"] else None,
               edgecolor="white" if x["estimativa"] else COR[x["grupo"]], lw=0, height=0.72)
        a.text(x["massa_g"] + 4, y, br(x["massa_g"]), va="center", fontsize=7)
    a.barh(ys[-1], outras, color="#ADB5BD", height=0.72)
    a.text(outras + 4, ys[-1], br(outras, 1), va="center", fontsize=7)
    a.set_yticks(ys, [x["nome"] + (f" (×{x['qtd']})" if x["qtd"] > 1 else "") for x in pecas] + ["outras (< 1 g cada)"])
    a.set_xlabel("massa (g)")
    a.set_xlim(0, 345)
    a.set_title(f"a  Peça por peça: {br(p['total_g'], 1)} g", loc="left")
    a.legend(handles=[Patch(facecolor="#868E96", label="com fonte (ficha, loja)"),
                      Patch(facecolor="#868E96", hatch="////", edgecolor="white", label="estimada (CAD ou chute)")],
             loc="lower right", fontsize=7)
    # b: por grupo, v2.3 x v3.1
    ordem = ["bateria", "impressa", "propulsao", "eletronica", "miudezas", "servo", "mecanismo"]
    for y, (rot, gr, tot) in enumerate([("v3.1", p["por_grupo_g"], p["total_g"]), ("v2.3", p["v23_por_grupo_g"], p["v23_total_g"])][::-1]):
        x0 = 0.0
        for k in ordem:
            v = gr.get(k, 0.0)
            b.barh(y, v, left=x0, color=COR[k], height=0.55, edgecolor="white", lw=0.6)
            if v >= 90:
                b.text(x0 + v / 2, y, br(v), ha="center", va="center", fontsize=7, color="white")
            x0 += v
        b.text(x0 + 10, y, f"{br(tot)} g", va="center", fontsize=7)
    b.set_yticks([0, 1], ["v2.3", "v3.1"])
    b.set_xlim(0, 900); b.set_xlabel("massa (g)")
    b.set_title("b  Onde foi o peso", loc="left")
    b.set_ylim(-0.45, 1.45)
    b.legend(handles=[Patch(facecolor=COR[k], label=NOME[k]) for k in ordem], loc="center",
             bbox_to_anchor=(0.5, 0.5), ncol=2, fontsize=7, handlelength=1.2, columnspacing=0.8)
    # Methods: peso_v31.png
    # 1. Massas peça por peça do CAD paramétrico v3.1 (cad/v3/saida/massas_v3.json): compradas pela ficha ou loja; impressas pelo volume do CAD em PETG (4 filetes, 30 % de preenchimento); o resto estimado.
    # 2. Peças iguais dos dois lados somadas; peças com menos de 1 g juntadas em "outras".
    # 3. Em b, os mesmos grupos na v2.3 (cad/massas.json).
    fig.savefig(saida, dpi=300, bbox_inches="tight")
    print("peso:", {k: v for k, v in render_check(fig, final_width_in=7.2, min_pt=7).items() if v} or "ok")
    plt.close(fig)


def equilibrio(r, sil, saida):
    apply_figure_style(sizes=(9, 8, 7))
    eq, ae = r["equilibrio"], r["aerodinamica"]
    S = np.load(sil)
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 3.1), gridspec_kw=dict(width_ratios=[1.35, 1.0, 1.0], wspace=0.08))
    cg = S["cg"]; z0 = float(S["zmin"])
    cinza = matplotlib.colors.ListedColormap(["#FFFFFF", "#CED4DA"])
    # a: de frente (y, z), olhando de frente: +y à direita
    a = axs[0]; lf = S["lim_frente"]
    a.imshow(S["frente"], cmap=cinza, extent=(lf[0], lf[1], lf[2], lf[3]), interpolation="nearest")
    a.axhline(z0, color="#495057", lw=0.8)
    ya = eq["apoio_no_chao_mm"]["y"][1]
    a.plot([cg[1], ya], [cg[2], z0], color="#C2255C", lw=0.9)
    a.plot([ya, ya], [z0, cg[2]], color="#C2255C", lw=0.5, ls=":")
    a.plot(cg[1], cg[2], "o", ms=4, color="#C2255C")
    a.text(cg[1] - 6, cg[2] + 6, "CG", ha="right", fontsize=7, color="#C2255C")
    a.text(ya + 4, z0 + 4, f"tomba de lado a {br(eq['tomba_com']['lado_graus'])}°", fontsize=7, va="bottom")
    a.set_title(f"a  De frente: área {br(ae['area_frente_cm2'])} cm²", loc="left")
    # b: de lado (x, z), nariz à direita
    b = axs[1]; ll = S["lim_lado"]
    b.imshow(S["lado"], cmap=cinza, extent=(ll[0], ll[1], ll[2], ll[3]), interpolation="nearest")
    b.axhline(z0, color="#495057", lw=0.8)
    xa = eq["apoio_no_chao_mm"]["x"][1]
    b.plot([cg[0], xa], [cg[2], z0], color="#C2255C", lw=0.9)
    b.plot(cg[0], cg[2], "o", ms=4, color="#C2255C")
    b.text(xa, z0 - 6, f"tomba para a frente a {br(eq['tomba_com']['frente_graus'])}°", fontsize=7, ha="right", va="top")
    b.set_title("b  De lado (frente à direita)", loc="left")
    for ax in (a, b):
        ax.set_xlim(*ax.get_xlim()); ax.set_ylim(z0 - 30, ax.get_ylim()[1])
    # c: de cima, uma hélice: o que fica embaixo do disco
    c = axs[2]; lc = S["lim_cima"]
    som, cor_ = S["sombra"], S["coroa"]
    img = np.ones(som.shape + (3,))
    img[cor_] = matplotlib.colors.to_rgb("#D0EBFF")
    img[som & ~cor_] = matplotlib.colors.to_rgb("#CED4DA")
    img[som & cor_] = matplotlib.colors.to_rgb("#E03131")
    c.imshow(img, extent=(lc[0], lc[1], lc[2], lc[3]), interpolation="nearest")
    c.set_title(f"c  De cima: peça embaixo de {br(ae['sombra_na_helice_pct'])}%", loc="left")
    c.legend(handles=[Patch(facecolor="#D0EBFF", label="disco da hélice (de 0,2R a R)"),
                      Patch(facecolor="#E03131", label="corpo, braço ou caixa embaixo")], loc="upper center",
             bbox_to_anchor=(0.5, -0.02), fontsize=7)
    for ax in axs:
        ax.set_aspect("equal"); ax.set_axis_off()
    # Methods: equilibrio_aero_v31.png
    # 1. Silhuetas do drone completo v3.1 (CAD cad/v3/bicoptero_v3.py, sem as pás) projetadas de frente, de lado e de cima, a 0,25 mm.
    # 2. CG do arquivo de massas; apoio no chão = os dois patins embaixo do corpo; ângulo para tombar = arco-tangente da distância do CG até a borda do apoio sobre a altura do CG.
    # 3. Em c, a coroa do disco da hélice esquerda (de 0,2 a 1 raio, 203 mm de diâmetro) e a parte dela que tem corpo, braço, caixa do servo ou berço embaixo; o lado direito é o espelho.
    fig.savefig(saida, dpi=300, bbox_inches="tight")
    print("equilibrio:", {k: v for k, v in render_check(fig, final_width_in=7.2, min_pt=7).items() if v} or "ok")
    plt.close(fig)


if __name__ == "__main__":
    r = json.load(open(os.path.join(RAIZ, "cad", "analises", "analise_v31.json")))
    peso(r, sys.argv[2])
    equilibrio(r, os.path.join(sys.argv[1], "silhuetas.npz"), sys.argv[3])
