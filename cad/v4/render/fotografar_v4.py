"""Fotografa cad/v4/render/ver.html (three.js no Chromium, por Playwright).
Uso: python3 cad/v4/render/fotografar_v4.py PORTA LISTA.json
LISTA.json: [{"saida": "x.png", "glb": "/cad/.../a.glb", "dir": "0.85,-0.75,0.55", ...outros parâmetros de ver.html}]
O servidor http (python3 -m http.server PORTA) tem de estar rodando na raiz do repositório."""
import asyncio, json, sys, urllib.parse
from playwright.async_api import async_playwright
porta, lista = sys.argv[1], json.load(open(sys.argv[2]))


async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=swiftshader", "--enable-webgl", "--ignore-gpu-blocklist"])
        erros = []
        for it in lista:
            w, h = int(it.get("w", 1600)), int(it.get("h", 1200))
            pg = await b.new_page(viewport={"width": w, "height": h})
            pg.on("pageerror", lambda e: erros.append(str(e)))
            pg.on("console", lambda m: erros.append(m.text) if m.type == "error" else None)
            par = {k: v for k, v in it.items() if k not in ("saida", "proj")}
            url = f"http://localhost:{porta}/cad/v4/render/ver.html?" + urllib.parse.urlencode(par)
            await pg.goto(url)
            await pg.wait_for_function("window.pronto === true", timeout=180000)
            await pg.locator("canvas").screenshot(path=it["saida"])
            if it.get("proj"):
                json.dump(await pg.evaluate("window.proj"), open(it["proj"], "w"))
            await pg.close()
            print("ok", it["saida"], flush=True)
        print("erros:", erros)
        await b.close()
asyncio.run(main())
