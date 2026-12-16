"""Fotografa cad/v3/render/ver_completo.html para a v3.2: a (montado, 3D), b (frente), c (por dentro), d (gaveta aberta, de trás).
Uso: python cad/v32/render/fotografar_completo_v32.py PASTA PORTA   (servidor http na raiz do repositório)"""
import asyncio, json, sys
from playwright.async_api import async_playwright
pasta, porta = sys.argv[1], sys.argv[2]
VISTAS = {  # nome: (glb, direção da câmera, raio-x, chave dos rótulos)
    "a": ("aberto.glb", "0.85,-0.75,0.55", 0, ""),
    "b": ("aberto.glb", "1,0,0.02", 0, "frente"),
    "c": ("aberto.glb", "0.3,-0.35,1.0", 1, "dentro"),
    "d": ("dobrado.glb", "-0.85,-0.8,0.55", 0, ""),   # v3.2: de trás, para ver a gaveta aberta
}
async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=swiftshader", "--enable-webgl", "--ignore-gpu-blocklist"])
        pg = await b.new_page(viewport={"width": 1200, "height": 1000})
        erros = []
        pg.on("pageerror", lambda e: erros.append(str(e)))
        pg.on("console", lambda m: erros.append(m.text) if m.type == "error" else None)
        for k, (glb, d, rx, chave) in VISTAS.items():
            url = (f"http://localhost:{porta}/cad/v3/render/ver_completo.html?glb=/{pasta}/{glb}&dir={d}&raiox={rx}"
                   f"&rot=/{pasta}/rotulos_completo.json&chave={chave}")
            await pg.goto(url)
            await pg.wait_for_function("window.pronto === true", timeout=90000)
            await pg.locator("canvas").screenshot(path=f"{pasta}/{k}.png")
            json.dump(await pg.evaluate("window.proj"), open(f"{pasta}/proj_{k}.json", "w"))
        print("erros:", erros)
        await b.close()
asyncio.run(main())
