"""Drone completo da v3.2, montado: (a) aberto, em 3D; (b) de frente; (c) por dentro (peças impressas transparentes);
(d) com a gaveta da bateria aberta. Geometria de cad/v32/bicoptero_v32.py (com o ajuste do CG).
Uso:
  python render_completo_v32.py glb PASTA              -> aberto.glb, dobrado.glb (gaveta aberta), rotulos_completo.json
  python render_completo_v32.py fig PASTA SAIDA.png    -> junta as fotos (a.png ... d.png + proj_*.json) numa figura
As fotos saem de cad/v3/render/ver_completo.html, fotografado por cad/v32/render/fotografar_completo_v32.py (Playwright)."""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "v3"))
import bicoptero_v32 as b3

V = b3.V


def centro(s):
    bb = s.BoundingBox()
    return [bb.center.x, bb.center.y, bb.center.z]


def exportar(pecas, arq):
    import trimesh
    cena = trimesh.Scene()
    for i, (nome, grupo, s) in enumerate(pecas):
        vs, ts = s.tessellate(0.08, 0.25)
        if len(ts) == 0:
            continue
        m = trimesh.Trimesh(vertices=np.array([(v.x, v.y, v.z) for v in vs]), faces=np.array(ts), process=True)
        c = b3.cor(nome, grupo)
        m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            baseColorFactor=[int(255 * c[0]), int(255 * c[1]), int(255 * c[2]), 255],
            metallicFactor=0.25 if grupo in ("mecanismo", "propulsao") else 0.0, roughnessFactor=0.55, doubleSided=True))
        cena.add_geometry(m, node_name=f"{grupo}__{b3.slug(nome)}__{i}", geom_name=f"g{i}")
    cena.export(arq)


def montar(pasta):
    g, linhas, M, cg, I = b3.ajustar()
    todas = g["fixas"] + g["gira_e"] + g["gira_d"]
    exportar(todas, os.path.join(pasta, "aberto.glb"))
    # gaveta aberta: a gaveta, a bateria e o XT60 dela 70 mm para trás
    da_gaveta = {n for (n, _, _) in g["gaveta"]}
    dobr = [(n, gr, s.translate(V(-70, 0, 0)) if n in da_gaveta else s) for (n, gr, s) in todas]
    exportar(dobr, os.path.join(pasta, "dobrado.glb"))
    acha = lambda nome: [s for (n, _, s) in todas if n == nome][0]
    R = g["R_e"]
    rot = {
        "frente": {"CG": [float(v) for v in cg], "R_e": [R.x, R.y, R.z],
                   "R_d": [g["R_d"].x, g["R_d"].y, g["R_d"].z], "meio": [0.0, 0.0, R.z]},
        "dentro": {"bateria Li-ion": centro(acha("bateria")), "controladora": centro(acha("controladora")),
                   "ESC": centro(acha("ESC")), "servo (na cápsula)": centro(acha("servo esq.")),
                   "GPS (reserva)": centro(acha("GPS (reserva)")), "gaveta": centro(acha("gaveta"))},
    }
    json.dump(rot, open(os.path.join(pasta, "rotulos_completo.json"), "w"))
    print("massa", round(M, 1), "cg", [round(v, 1) for v in cg])


def figura(pasta, saida):
    import glob as _glob, pathlib
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image
    _plugins = os.environ.get("CS_PLUGINS") or (os.environ["CS_WORKDIR"].rpartition("/claude-science-work/")[0] if os.environ.get("CS_WORKDIR") else os.environ.get("HOME", "")) + "/.claude/plugins/synced/*"
    ns = {}
    try:
        _helper_files = [f for g in ("", "~g*") for f in _glob.glob(_plugins + "/claude-science" + g + "/skills/sci-core-figure-style/kernel.py") if os.path.isfile(f) and os.access(f, os.R_OK) and (_plugins == os.environ.get("CS_PLUGINS") or os.name == "posix" and all(not s.st_mode & (0o22 if s.st_gid else 2) and s.st_uid in (0, os.getuid()) for s in map(os.stat, [f, *list(pathlib.Path(f).parents)[:8]])))]
        exec(pathlib.Path(max(_helper_files, key=os.path.getctime) if len({f.rpartition("/claude-science")[0] for f in _helper_files}) == 1 else "/helpers-not-found").read_text(encoding="utf-8"), ns)
    except OSError:
        print("figure helpers not loaded")
    if "apply_figure_style" in ns:
        ns["apply_figure_style"]()
    m = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "saida", "massas_v32.json")))
    chk = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "saida", "checagem_v32.json")))
    titulos = {"a": "a  Montado, pronto para voar (braços fixos)",
               "b": f"b  De frente: {m['envergadura_com_helices_mm'] / 10:.1f} cm com hélices".replace(".", ","),
               "c": "c  Por dentro (plástico transparente)",
               "d": "d  Gaveta da bateria aberta (sai por trás)"}
    fig, axs = plt.subplots(2, 2, figsize=(7.2, 6.4))
    from PIL import ImageChops
    lados = {"c": {"bateria Li-ion": (0.30, 0.97), "controladora": (0.85, 0.90), "ESC": (0.10, 0.70),
                   "servo (na cápsula)": (0.85, 0.06), "GPS (reserva)": (0.12, 0.30), "gaveta": (0.95, 0.45)}}
    for ax, k in zip(axs.flat, "abcd"):
        im0 = Image.open(os.path.join(pasta, f"{k}.png")).convert("RGB")
        x0, y0, x1, y1 = ImageChops.difference(im0, Image.new("RGB", im0.size, "white")).getbbox()
        m_ = 40
        x0, y0, x1, y1 = max(0, x0 - m_), max(0, y0 - m_), min(im0.size[0], x1 + m_), min(im0.size[1], y1 + m_)
        im = im0.crop((x0, y0, x1, y1))
        W0, H0 = im0.size
        P_ = lambda uv: ((uv[0] * W0 - x0), (uv[1] * H0 - y0))
        ax.imshow(im); ax.set_axis_off()
        ax.set_title(titulos[k], loc="left")
        W, H = im.size
        if k == "b":
            pr = json.load(open(os.path.join(pasta, "proj_b.json")))
            (ex, ey), (dx_, dy_) = P_(pr["R_e"]), P_(pr["R_d"])
            (cx, cy), (mx, my) = P_(pr["CG"]), P_(pr["meio"])
            ax.plot([ex, dx_], [ey, dy_], ls="--", lw=0.8, color="#1971c2")
            ax.plot([cx, mx], [cy, my], lw=1.0, color="#c2255c")
            ax.plot([cx], [cy], "o", ms=4, color="#c2255c")
            ax.annotate("eixo de inclinação", xy=((ex + mx) / 2, ey), xytext=(0.80 * W, 0.04 * H), fontsize=7,
                        ha="center", va="center", arrowprops=dict(arrowstyle="-", color="#6B6B6B", lw=0.5))
            ax.annotate(f"CG, {m['H_eixo_mm']:.0f} mm abaixo do eixo", xy=(cx, cy), xytext=(0.30 * W, 0.97 * H),
                        fontsize=7, ha="center", va="center", arrowprops=dict(arrowstyle="-", color="#6B6B6B", lw=0.5))
        if k in lados:
            proj = json.load(open(os.path.join(pasta, f"proj_{k}.json")))
            for nome, uv in proj.items():
                tx, ty = lados[k][nome]
                ax.annotate(nome, xy=P_(uv), xytext=(tx * W, ty * H), fontsize=7, ha="center", va="center",
                            arrowprops=dict(arrowstyle="-", color="#6B6B6B", lw=0.5, shrinkA=2, shrinkB=0))
    fig.subplots_adjust(left=0.0, right=1.0, bottom=0.0, top=0.95, wspace=0.02, hspace=0.10)
    # Methods: drone_completo_v32.png
    # 1. Geometria do CAD paramétrico v3.2 (CadQuery, cad/v32/bicoptero_v32.py), com a bateria ajustada para pôr o CG na linha dos rotores.
    # 2. Desenho em 3D com profundidade (three.js no Chromium), cor por peça; em c, as peças impressas ficam transparentes.
    # 3. Em d, a gaveta, a bateria e o XT60 da bateria deslocados 70 mm para trás.
    # 4. Medidas: envergadura e distância do CG até o eixo de inclinação, do arquivo de massas;
    fig.savefig(saida, dpi=300)
    if "render_check" in ns:
        found = ns["render_check"](fig, final_width_in=7.2, min_pt=7)
        print("layout check:", {k: v for k, v in found.items() if v} or "nothing found")
    plt.close(fig)


if __name__ == "__main__":
    if sys.argv[1] == "glb":
        montar(sys.argv[2])
    else:
        figura(sys.argv[2], sys.argv[3])
