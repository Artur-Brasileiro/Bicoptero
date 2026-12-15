"""Fotografa ver.html (three.js) para cada GLB. Uso: python fotografar.py PASTA PORTA"""
import asyncio, json, sys
from playwright.async_api import async_playwright
pasta, porta = sys.argv[1], sys.argv[2]
async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=swiftshader", "--enable-webgl", "--ignore-gpu-blocklist"])
        pg = await b.new_page(viewport={"width": 1200, "height": 1000})
        erros = []
        pg.on("pageerror", lambda e: erros.append(str(e)))
        pg.on("console", lambda m: erros.append(m.text) if m.type == "error" else None)
        for vista, glb in (("fora", "ponta_fora.glb"), ("corte", "ponta_corte.glb")):
            url = f"http://localhost:{porta}/cad/v3/render/ver.html?glb=/{pasta}/{glb}&rot=/{pasta}/rotulos.json&vista={vista}"
            await pg.goto(url)
            await pg.wait_for_function("window.pronto === true", timeout=60000)
            await pg.locator("canvas").screenshot(path=f"{pasta}/{vista}.png")
            if vista == "corte":
                json.dump(await pg.evaluate("window.proj"), open(f"{pasta}/proj.json", "w"))
        print("erros:", erros)
        await b.close()
asyncio.run(main())
