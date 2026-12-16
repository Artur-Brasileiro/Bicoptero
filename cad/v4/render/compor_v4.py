"""
Recorta as fotos da v4 (tira a margem branca) e monta as imagens de comparação de docs/handoff/imagens-v4.
Antes: python3 -m http.server 8765 (na raiz) e
       python3 cad/v4/render/fotografar_v4.py 8765 cad/v4/render/listas/vistas.json
       python3 cad/v4/render/fotografar_v4.py 8765 cad/v4/render/listas/explodidas.json
       mkdir -p cad/v4/render/tmp && python3 cad/v4/render/fotografar_v4.py 8765 cad/v4/render/listas/comparacoes.json
Uso:   python3 cad/v4/render/compor_v4.py          (na raiz do repositório)
As massas e áreas dos títulos vêm dos arquivos de resultado (massas_*.json, aero_propulsao_*.json).
"""
import json, os
from PIL import Image, ImageChops, ImageDraw, ImageFont

D, T = "docs/handoff/imagens-v4/", "cad/v4/render/tmp/"
FONTE = "/usr/share/fonts/truetype/dejavu/DejaVuSans{}.ttf"


def recorta(im, margem=40):
    rgb = im.convert("RGB")
    bb = ImageChops.difference(rgb, Image.new("RGB", rgb.size, (255, 255, 255))).point(lambda v: 255 if v > 6 else 0).getbbox()
    return rgb.crop((max(0, bb[0] - margem), max(0, bb[1] - margem), min(rgb.width, bb[2] + margem), min(rgb.height, bb[3] + margem)))


def grade(itens, colunas, saida, larg=850, alt=560, titulo_h=64):
    linhas = (len(itens) + colunas - 1) // colunas
    tela = Image.new("RGB", (colunas * larg, linhas * (alt + titulo_h)), (255, 255, 255)); d = ImageDraw.Draw(tela)
    for i, (arq, tit, sub) in enumerate(itens):
        im = recorta(Image.open(arq), 20)
        k = min((larg - 30) / im.width, (alt - 20) / im.height)
        im = im.resize((int(im.width * k), int(im.height * k)), Image.LANCZOS)
        cx, cy = (i % colunas) * larg, (i // colunas) * (alt + titulo_h)
        d.text((cx + 24, cy + 12), tit, font=ImageFont.truetype(FONTE.format("-Bold"), 24), fill=(30, 32, 36))
        d.text((cx + 24, cy + 42), sub, font=ImageFont.truetype(FONTE.format(""), 17), fill=(95, 98, 104))
        tela.paste(im, (cx + (larg - im.width) // 2, cy + titulo_h + (alt - im.height) // 2))
    tela.save(saida); print(saida, tela.size)


def br(x, casas=1):
    return f"{x:.{casas}f}".replace(".", ",")


if __name__ == "__main__":
    for f in ("v4_frente_34.png", "v4_lado.png", "v4_tras_34.png", "v4_frente.png", "explodida_braco.png", "explodida_gaveta.png", "explodida_eletronica.png"):
        im = Image.open(D + f)
        if im.size[0] >= 1600:                                  # só as fotos recém-tiradas (inteiras) são recortadas
            recorta(im).save(D + f)
    le = lambda p: json.load(open(p, encoding="utf-8"))
    m32, m4, m45 = le("cad/v32/saida/massas_v32.json"), le("cad/v4/saida/massas_v4.json"), le("cad/v4/versoes/massas_v4.5.json")
    a4, a45 = le("cad/analises/aero_propulsao_v4.json"), le("cad/v4/versoes/aero_propulsao_v4.5.json")
    grade([(T + "ver_v32.png", "v3.2 (ponto de partida)", f"cápsula + tubo + copo; {br(m32['massa_total_g'])} g"),
           (T + "ver_v42.png", "v4.2", "asa em duas cascas; 764,9 g"),
           (T + "ver_final.png", "v4 (a que vale), asa corrigida", f"asa em caixão fechado, carenagem da raiz; {br(m4['massa_total_g'])} g"),
           (T + "ver_v45.png", "v4.5 (medida e descartada)", f"fundo da asa 8 mm mais baixo; {br(m45['massa_total_g'])} g")], 2, D + "versoes_lado_a_lado.png")
    grade([(T + "frente_v4.png", "v4 (a que vale), de frente", f"fundo da asa 13 mm acima do teto do corpo; área de frente {br(a4['areas']['frente_cm2'])} cm²"),
           (T + "frente_v45.png", "v4.5 (descartada), de frente", f"fundo da asa 5 mm acima do teto do corpo; área de frente {br(a45['areas']['frente_cm2'])} cm²")],
          1, D + "v4_contra_v45_de_frente.png", larg=1500, alt=520)
    grade([(T + "tras_manha.png", "Asa entregue de madrugada", "lado direito, vista por trás: a fresta junto ao corpo é a faixa de casca que faltava"),
           (T + "tras_corrigida.png", "Asa corrigida", "mesma vista: parede inteira")], 2, D + "defeito_da_asa_3d.png", larg=900, alt=620)
