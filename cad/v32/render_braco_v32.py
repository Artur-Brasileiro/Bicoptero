"""Braço esquerdo da v3.2, montado e explodido, para explicar as peças (pergunta do Artur, 15/12 21h51:
"O braço é dividido em duas partes? Tem uma dobradiça no meio do braço?" — não: tubo reto colado nas duas pontas).
Uso:
  python render_braco_v32.py glb PASTA              -> montado.glb, explodido.glb, rotulos_braco.json
  python render_braco_v32.py fotos PASTA PORTA      -> a.png, b.png e proj_*.json (Playwright, servidor na raiz do repo)
  python render_braco_v32.py fig PASTA SAIDA.png    -> figura com as duas vistas e os nomes das peças
"""
import json, os, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI); sys.path.insert(0, os.path.join(AQUI, "..", "v3"))

CAMERA = "0.95,0.7,0.45"


def deslocamentos(g, P):
    import math
    import cadquery as cq
    V = cq.Vector
    a = math.radians(P["braco_ang"])
    d = V(0.0, math.cos(a), math.sin(a))
    tubo = d * 30.0
    caps = d * 70.0
    return {
        "tubo do braço esq.": tubo,
        "carenagem esq.": tubo + V(0, 0, -55.0),
        "braço esq.": caps, "tampa do servo esq.": caps + V(0, -35.0, 0.0),
        "servo esq.": caps + V(0, -25.0, 45.0),
        "rolamentos do eixo esq.": caps + V(0, 30.0, 40.0), "eixo esq.": caps + V(0, 45.0, 40.0),
        "acoplamento esq.": caps + V(0, 10.0, 40.0), "braço do servo esq.": caps + V(0, 2.0, 40.0),
        "copo do motor esq.": caps + V(0, 70.0, 40.0), "motor esq.": caps + V(0, 70.0, 75.0),
    }


def montar(pasta):
    import bicoptero_v32 as m
    from render_completo_v32 import exportar, centro
    os.makedirs(pasta, exist_ok=True)
    g, linhas, M, cg, I = m.ajustar()
    P = m.P
    todas = [(n, gr, s) for (n, gr, s) in g["fixas"] + g["gira_e"]
             if not n.endswith(" dir.") and not n.startswith("hélice")]
    desl = deslocamentos(g, P)
    exportar(todas, os.path.join(pasta, "montado.glb"))
    expl = [(n, gr, s.translate(desl[n]) if n in desl else s) for (n, gr, s) in todas]
    exportar(expl, os.path.join(pasta, "explodido.glb"))
    acha = {n: s for (n, _, s) in expl}
    W = g["W"]; p0 = g["tubo_p0"]
    rot = {"explodido": {
        "soquete\n(parte do corpo)": [0.0, W / 2 + 5.0, p0.z + 9.0],
        "tubo de carbono 20 × 18\n(reto, colado nas 2 pontas)": centro(acha["tubo do braço esq."]),
        "carenagem\n(só dá forma, não segura nada)": centro(acha["carenagem esq."]),
        "cápsula (uma peça só, fixa):\nservo e 2 rolamentos dentro": centro(acha["braço esq."]),
        "tampa da cápsula": centro(acha["tampa do servo esq."]),
        "servo": centro(acha["servo esq."]),
        "2 rolamentos MR128ZZ": centro(acha["rolamentos do eixo esq."]),
        "eixo de alumínio 8 × 6\n(fios do motor por dentro)": centro(acha["eixo esq."]),
        "acoplamento\n(o servo só dá o torque)": centro(acha["acoplamento esq."]),
        "copo do motor\n(gira ±25° com o eixo)": centro(acha["copo do motor esq."]),
        "motor": centro(acha["motor esq."]),
    }}
    json.dump(rot, open(os.path.join(pasta, "rotulos_braco.json"), "w"), ensure_ascii=False)
    print("ok", round(M, 1))


def fotos(pasta, porta):
    import asyncio
    from playwright.async_api import async_playwright

    async def main():
        async with async_playwright() as p:
            b = await p.chromium.launch(args=["--use-gl=swiftshader", "--enable-webgl", "--ignore-gpu-blocklist"])
            pg = await b.new_page(viewport={"width": 1200, "height": 1000})
            erros = []
            pg.on("pageerror", lambda e: erros.append(str(e)))
            for k, glb, chave in (("a", "montado.glb", ""), ("b", "explodido.glb", "explodido")):
                url = (f"http://localhost:{porta}/cad/v3/render/ver_completo.html?glb=/{pasta}/{glb}&dir={CAMERA}&raiox=0"
                       f"&rot=/{pasta}/rotulos_braco.json&chave={chave}")
                await pg.goto(url)
                await pg.wait_for_function("window.pronto === true", timeout=90000)
                await pg.locator("canvas").screenshot(path=f"{pasta}/{k}.png")
                json.dump(await pg.evaluate("window.proj"), open(f"{pasta}/proj_{k}.json", "w"), ensure_ascii=False)
            print("erros:", erros)
            await b.close()
    asyncio.run(main())


def figura(pasta, saida):
    import glob as _glob, pathlib
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image, ImageChops
    _plugins = os.environ.get("CS_PLUGINS") or (os.environ["CS_WORKDIR"].rpartition("/claude-science-work/")[0] if os.environ.get("CS_WORKDIR") else os.environ.get("HOME", "")) + "/.claude/plugins/synced/*"
    ns = {}
    try:
        _helper_files = [f for g in ("", "~g*") for f in _glob.glob(_plugins + "/claude-science" + g + "/skills/sci-core-figure-style/kernel.py") if os.path.isfile(f) and os.access(f, os.R_OK) and (_plugins == os.environ.get("CS_PLUGINS") or os.name == "posix" and all(not s.st_mode & (0o22 if s.st_gid else 2) and s.st_uid in (0, os.getuid()) for s in map(os.stat, [f, *list(pathlib.Path(f).parents)[:8]])))]
        exec(pathlib.Path(max(_helper_files, key=os.path.getctime) if len({f.rpartition("/claude-science")[0] for f in _helper_files}) == 1 else "/helpers-not-found").read_text(encoding="utf-8"), ns)
    except OSError:
        print("figure helpers not loaded")
    if "apply_figure_style" in ns:
        ns["apply_figure_style"]()
    fig = plt.figure(figsize=(7.2, 8.4))
    axa = fig.add_axes([0.20, 0.64, 0.60, 0.33])
    axb = fig.add_axes([0.25, 0.02, 0.50, 0.58])   # nomes em duas linhas: cabem nas margens
    for ax, k, tit in ((axa, "a", "a  Braço montado: copo do motor preso de um lado só"),
                       (axb, "b", "b  As mesmas peças separadas")):
        im0 = Image.open(os.path.join(pasta, f"{k}.png")).convert("RGB")
        x0, y0, x1, y1 = ImageChops.difference(im0, Image.new("RGB", im0.size, "white")).getbbox()
        mg = 20
        x0, y0, x1, y1 = max(0, x0 - mg), max(0, y0 - mg), min(im0.size[0], x1 + mg), min(im0.size[1], y1 + mg)
        im = im0.crop((x0, y0, x1, y1))
        W0, H0 = im0.size
        ax.imshow(im); ax.set_axis_off()
        ax.set_title(tit, loc="left", x=(-0.30 if k == "a" else -0.48))
        if k == "b":
            W, H = im.size
            proj = json.load(open(os.path.join(pasta, "proj_b.json")))
            pts = {n: ((uv[0] * W0 - x0), (uv[1] * H0 - y0)) for n, uv in proj.items()}
            lado_esq = lambda n: pts[n][0] < W / 2 or n in ("servo", "tampa da cápsula")   # o servo fica à esquerda do motor
            esq = sorted([n for n in pts if lado_esq(n)], key=lambda n: pts[n][1])
            dire = sorted([n for n in pts if not lado_esq(n)], key=lambda n: pts[n][1])
            def cruza(p1, p2, q1, q2):
                o = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
                return o(p1, p2, q1) * o(p1, p2, q2) < 0 and o(q1, q2, p1) * o(q1, q2, p2) < 0
            for lado, nomes in ((-0.04, esq), (1.04, dire)):
                # cada nome na altura do seu ponto, empurrando os vizinhos só o necessário (linhas quase retas)
                ax.apply_aspect()
                dy = abs(ax.transData.transform((0, 1))[1] - ax.transData.transform((0, 0))[1])   # pontos de tela por pixel
                linha = 7 * 1.25 * fig.dpi / 72.0 / dy                                             # altura de uma linha
                alt = {n: (n.count("\n") + 1) * linha for n in nomes}
                ty = {n: pts[n][1] for n in nomes}
                for _ in range(200):
                    mexeu = False
                    ordem = sorted(nomes, key=lambda n: ty[n])
                    for i in range(len(ordem) - 1):
                        a_, b_ = ordem[i], ordem[i + 1]
                        gap = (alt[a_] + alt[b_]) / 2 + 0.4 * linha
                        if ty[b_] - ty[a_] < gap:
                            dlt = (gap - (ty[b_] - ty[a_])) / 2
                            ty[a_] -= dlt; ty[b_] += dlt; mexeu = True
                    for n in nomes:
                        ty[n] = min(max(ty[n], alt[n] / 2), H - alt[n] / 2)
                    if not mexeu:
                        break
                for n in nomes:
                    ax.annotate(n, xy=pts[n], xytext=(lado * W, ty[n]), fontsize=7, ha="right" if lado < 0.5 else "left",
                                va="center", annotation_clip=False,
                                arrowprops=dict(arrowstyle="-", color="#6B6B6B", lw=0.5, shrinkA=2, shrinkB=0))
                    ax.plot(*pts[n], "o", ms=2.2, color="#343a40")
    # Methods: braco_explodido_v32.png
    # 1. Geometria do CAD paramétrico v3.2 (CadQuery, cad/v32/bicoptero_v32.py): corpo e braço esquerdo, sem as hélices.
    # 2. Desenho em 3D com profundidade (three.js no Chromium), cor por peça.
    # 3. Em b, cada peça deslocada para fora do lugar (o tubo ao longo dele mesmo; a carenagem para baixo; o servo e a parte que gira para cima).
    fig.savefig(saida, dpi=300)
    if "render_check" in ns:
        found = ns["render_check"](fig, final_width_in=7.2, min_pt=7)
        print("layout check:", {k: v for k, v in found.items() if v} or "nothing found")
    plt.close(fig)


if __name__ == "__main__":
    if sys.argv[1] == "glb":
        montar(sys.argv[2])
    elif sys.argv[1] == "fotos":
        fotos(sys.argv[2], sys.argv[3])
    else:
        figura(sys.argv[2], sys.argv[3])
