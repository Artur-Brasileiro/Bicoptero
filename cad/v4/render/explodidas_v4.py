"""
Gera os modelos 3D das vistas explodidas da v4 (braço esquerdo, gaveta da bateria, eletrônica) em cad/v4/versoes/.
Uso: python cad/v4/render/explodidas_v4.py
"""
import os, sys
RAIZ = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
for p in ("cad/v4", "cad/v32", "cad/v3"):
    sys.path.insert(0, os.path.join(RAIZ, p))
import numpy as np, trimesh, cadquery as cq
import bicoptero_v4 as m4
V = cq.Vector


def exportar_cena(pecas, caminho):
    cena = trimesh.Scene()
    to_gl = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)
    cena.graph.update(frame_to="bicoptero", frame_from=cena.graph.base_frame, matrix=to_gl)
    for i, (n, gr, s, d) in enumerate(pecas):
        fino_ = n.startswith(("corpo", "capota", "asa", "cauda"))
        vs, ts = s.tessellate(0.04 if fino_ else 0.08, 0.10 if fino_ else 0.25)
        m = trimesh.Trimesh(vertices=(np.array([(v.x, v.y, v.z) for v in vs]) + np.array(d)) / 1000.0, faces=np.array(ts), process=True)
        c = [((v + 0.055) / 1.055) ** 2.4 for v in m4.cor(n, gr)]
        alpha = 150 if n.startswith("hélice") else 255
        m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            baseColorFactor=[int(255 * c[0]), int(255 * c[1]), int(255 * c[2]), alpha],
            metallicFactor=0.25 if gr in ("mecanismo", "propulsao") else 0.0, roughnessFactor=0.55,
            alphaMode="BLEND" if alpha < 255 else "OPAQUE", doubleSided=True))
        cena.add_geometry(m, node_name=f"p{i}__{m4.slug(n)}", geom_name=f"p{i}__{m4.slug(n)}", parent_node_name="bicoptero")
    cena.export(caminho)


def main():
    os.chdir(RAIZ)
    g, linhas, M, cg, I = m4.ajustar()
    fx = {n: (gr, s) for (n, gr, s) in g["fixas"]}
    ge = {n: (gr, s) for (n, gr, s) in g["gira_e"]}
    out = os.path.join(RAIZ, "cad", "v4", "versoes")
    os.makedirs(out, exist_ok=True)
    # 1) braço esquerdo: só o que fica em y > 18 mm, cada peça afastada na direção em que sai
    meia = cq.Solid.makeBox(400, 400, 400, V(-200, 18.0, -200))
    pe = []
    def add(n, d, src=fx, corta=False):
        gr, s = src[n]
        pe.append((n, gr, s.intersect(meia) if corta else s, d))
    add("asa", (0, 0, 0), corta=True)
    add("fita de cima", (0, 0, 22), corta=True); add("fita da frente", (22, 0, 0), corta=True); add("fita de trás", (-22, 0, 0), corta=True)
    add("tampa do servo esq.", (48, 0, 0))
    add("servo esq.", (80, 0, 0)); add("rolamentos do eixo esq.", (0, 0, 0))
    for n in ge:
        d = {"eixo": (0, 38, 0), "acoplamento": (80, 14, 0), "braço do servo": (80, 6, 0), "copo do motor": (0, 62, 0),
             "motor": (0, 62, 26), "hélice": (0, 62, 52)}.get(n.rsplit(" ", 1)[0], (0, 0, 0))
        add(n, d, src=ge)
    exportar_cena(pe, os.path.join(out, "explodida_braco.glb"))
    # 2) gaveta: bandeja com a bateria puxada para trás, bateria levantada, cauda mais atrás
    pg = [(n, gr, s, (0, 0, 0)) for (n, gr, s) in g["fixas"]
          if n not in ("gaveta", "bateria", "XT60 da bateria", "cauda da gaveta", "cabeças dos parafusos da asa")]
    pg += [(n, gr, s, (0, 0, 0)) for src in (g["gira_e"], g["gira_d"]) for (n, gr, s) in src]
    pg += [("gaveta", *fx["gaveta"], (-125, 0, 0)), ("bateria", *fx["bateria"], (-125, 0, 62)),
           ("XT60 da bateria", *fx["XT60 da bateria"], (-125, 0, 0)), ("cauda da gaveta", *fx["cauda da gaveta"], (-185, 0, 0))]
    exportar_cena(pg, os.path.join(out, "explodida_gaveta.glb"))
    # 3) eletrônica: capota levantada e chassi saindo por cima com as placas
    elet = ("chassi da eletrônica", "controladora", "ESC", "capacitor", "receptor", "XT60 fixo")
    pc = []
    for (n, gr, s) in g["fixas"]:
        if n.startswith("cabeças"):
            continue
        d = (0, 0, 95) if n in ("capota", "GPS (reserva)") else ((0, 0, 48) if n in elet else (0, 0, 0))
        pc.append((n, gr, s, d))
    pc += [(n, gr, s, (0, 0, 0)) for src in (g["gira_e"], g["gira_d"]) for (n, gr, s) in src]
    exportar_cena(pc, os.path.join(out, "explodida_eletronica.glb"))
    print("ok", [round(os.path.getsize(os.path.join(out, f)) / 1e6, 2) for f in ("explodida_braco.glb", "explodida_gaveta.glb", "explodida_eletronica.glb")])


if __name__ == "__main__":
    main()
