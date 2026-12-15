"""Figura da ponta fechada da v3.1: (a) por fora; (b) cortada ao meio (plano x = 0), mostrando o servo dentro da
caixa e os dois rolamentos. Geometria de cad/v3/bicoptero_v3.py (lado esquerdo), sem as pás da hélice.
Uso: python render_ponta_v31.py SAIDA.png"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import bicoptero_v3 as b3

CORES = {"braço": (0.93, 0.47, 0.13), "tampa do servo": (0.98, 0.62, 0.30), "tubo do braço": (0.12, 0.12, 0.13),
         "servo": (0.78, 0.12, 0.12), "rolamento": (0.62, 0.64, 0.68), "rolamento grande": (0.62, 0.64, 0.68),
         "berço": (0.99, 0.75, 0.45), "motor": (0.25, 0.26, 0.29), "braço do servo": (0.75, 0.77, 0.80),
         "espaçador": (0.98, 0.62, 0.30), "cubo": (0.45, 0.60, 0.90)}
LUZ = np.array([0.45, -0.35, 0.82]); LUZ /= np.linalg.norm(LUZ)


def malha(s, tol=0.12):
    vs, ts = s.tessellate(tol, 0.25)
    V = np.array([(v.x, v.y, v.z) for v in vs]); T = np.array(ts)
    return V, T


def desenhar(ax, pecas, luz=LUZ):
    tris, cores = [], []
    for nome, s in pecas:
        try:
            V, T = malha(s)
        except Exception:
            continue
        if len(T) == 0:
            continue
        P = V[T]
        n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        k = 0.42 + 0.58 * np.clip(np.abs(n @ luz), 0, 1)
        c = np.array(CORES[nome])
        tris.extend(P); cores.extend(np.clip(c[None, :] * k[:, None], 0, 1))
    pc = Poly3DCollection(tris, facecolors=cores, edgecolors="none", linewidths=0)
    ax.add_collection3d(pc)
    A = np.vstack(tris).reshape(-1, 3)
    lo, hi = A.min(axis=0), A.max(axis=0)
    c = (lo + hi) / 2; r = (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.set_axis_off()


def exportar_glb(pecas, arq):
    import trimesh
    cena = trimesh.Scene()
    for i, (nome, s) in enumerate(pecas):
        try:
            V, T = malha(s, 0.08)
        except Exception:
            continue
        if len(T) == 0:
            continue
        m = trimesh.Trimesh(vertices=V, faces=T, process=True)
        c = CORES[nome]
        m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            baseColorFactor=[int(255 * c[0]), int(255 * c[1]), int(255 * c[2]), 255], metallicFactor=0.0,
            roughnessFactor=0.6, doubleSided=True))
        cena.add_geometry(m, node_name=f"p{i}", geom_name=f"p{i}")
    cena.export(arq)


def pecas_da_ponta():
    g = b3.geometria(b3.P)
    R = g["R_e"]
    fixas = [(n, s) for (n, s) in g["braco_l"]]
    gira = [(n, s) for (n, s) in g["gira_l"] if not n.startswith("hélice")] + [("cubo", g["cubo_e"])]
    janela = b3.B(-60, 60, R.y - 75, R.y + 45, R.z - 70, R.z + 45)
    ponta = [(n, s.intersect(janela)) for (n, s) in fixas + gira]
    meio = b3.B(-60, 0.0, R.y - 75, R.y + 45, R.z - 70, R.z + 45)       # fica a metade de trás (x ≤ 0)
    corte = [(n, s.intersect(meio)) for (n, s) in fixas + gira]
    cc = g["cotas"]; yf = R.y + cc["y_f"]
    rotulos = {"servo": (0, yf - 14, R.z - 6), "rolamento 6703": (0, yf + 4.5, R.z + 10),
               "rolamento 683": (0, R.y + cc["y_po"] + 2.5, R.z + 2.5), "berço (gira)": (0, R.y + 10, R.z - 6),
               "viga oca (fios)": (0, R.y + 5, R.z + cc["zv0"] + 3), "tubo de carbono": (0, R.y - 52, R.z - 54)}
    return ponta, corte, rotulos, (R.x, R.y, R.z)


def figura(png_fora, png_corte, proj, saida):
    import json
    from PIL import Image
    import glob as _glob, pathlib
    _plugins = os.environ.get("CS_PLUGINS") or (os.environ["CS_WORKDIR"].rpartition("/claude-science-work/")[0] if os.environ.get("CS_WORKDIR") else os.environ.get("HOME", "")) + "/.claude/plugins/synced/*"
    ns = {}
    try:
        _helper_files = [f for g in ("", "~g*") for f in _glob.glob(_plugins + "/claude-science" + g + "/skills/sci-core-figure-style/kernel.py") if os.path.isfile(f) and os.access(f, os.R_OK) and (_plugins == os.environ.get("CS_PLUGINS") or os.name == "posix" and all(not s.st_mode & (0o22 if s.st_gid else 2) and s.st_uid in (0, os.getuid()) for s in map(os.stat, [f, *list(pathlib.Path(f).parents)[:8]])))]
        exec(pathlib.Path(max(_helper_files, key=os.path.getctime) if len({f.rpartition("/claude-science")[0] for f in _helper_files}) == 1 else "/helpers-not-found").read_text(encoding="utf-8"), ns)
    except OSError:
        print("figure helpers not loaded")
    if "apply_figure_style" in ns:
        ns["apply_figure_style"]()
    proj = json.load(open(proj))
    A, Bm = Image.open(png_fora), Image.open(png_corte)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 3.3))
    a1.imshow(A); a2.imshow(Bm)
    for ax in (a1, a2):
        ax.set_axis_off()
    a1.set_title("a  Por fora: o servo fica todo dentro", loc="left")
    a2.set_title("b  Cortada ao meio: servo e rolamentos", loc="left")
    W, H = Bm.size
    lados = {"servo": (0.10, 0.10), "rolamento 6703": (0.40, 0.04), "rolamento 683": (0.88, 0.10),
             "berço (gira)": (0.86, 0.92), "viga oca (fios)": (0.50, 0.96), "tubo de carbono": (0.10, 0.90)}
    for nome, (u, v) in proj.items():
        tx, ty = lados[nome]
        a2.annotate(nome, xy=(u * W, v * H), xytext=(tx * W, ty * H), fontsize=7, color="black",
                    ha="center", va="center", arrowprops=dict(arrowstyle="-", color="#6B6B6B", lw=0.5,
                                                             shrinkA=2, shrinkB=0))
    fig.subplots_adjust(left=0.0, right=1.0, bottom=0.0, top=0.92, wspace=0.02)
    # Methods: ponta_fechada_v31.png
    # 1. Geometria do CAD paramétrico v3.1 (CadQuery, cad/v3/bicoptero_v3.py): braço esquerdo e rotor, sem as pás.
    # 2. Peças cortadas numa janela em volta da ponta; no painel b, só a metade com x ≤ 0 (plano do eixo do motor).
    # 3. Desenho em 3D com profundidade (three.js no Chromium, luz de ambiente), cor por peça, como o modelo 3D da página.
    fig.savefig(saida, dpi=300)
    if "render_check" in ns:
        found = ns["render_check"](fig, final_width_in=7.2, min_pt=7)
        print("layout check:", {k: v for k, v in found.items() if v} or "nothing found")
    plt.close(fig)


if __name__ == "__main__":
    import json
    modo = sys.argv[1]
    if modo == "glb":
        pasta = sys.argv[2]
        ponta, corte, rotulos, R = pecas_da_ponta()
        exportar_glb(ponta, os.path.join(pasta, "ponta_fora.glb"))
        exportar_glb(corte, os.path.join(pasta, "ponta_corte.glb"))
        json.dump({"rotulos": rotulos, "R": R}, open(os.path.join(pasta, "rotulos.json"), "w"))
    else:
        figura(*sys.argv[2:6])
