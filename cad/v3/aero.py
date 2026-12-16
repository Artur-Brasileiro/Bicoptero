"""Aerodinâmica do drone a partir da geometria do CAD (v3.1 e v3.2).

- areas(g): áreas vistas de frente, de lado e de cima (projeções da malha rasterizadas a 0,25 mm), sem as pás.
- sombra(g, P, cd): quanto da coroa do disco da hélice esquerda (de 0,2R a R) tem peça embaixo, e a perda de empuxo
  estimada ponderando cada ponto pelo coeficiente de arrasto (Cd) da peça mais alta ali (é nela que o vento da
  hélice bate primeiro). O lado direito é o espelho.

Cd por forma, no vento que desce (faixas de referência, ESTIMATIVAS; ordem de grandeza de Hoerner, "Fluid-Dynamic
Drag"): placa (superfície plana de frente para o vento) 1,0-1,28; cilindro 0,8-1,2; arco (topo arredondado) 0,5-0,8;
carenado (perfil alongado no sentido do vento) 0,1-0,3. Cada peça declara a forma em g["forma"][nome]; sem
declaração vale "placa", o caso mais pessimista.
"""
import numpy as np
from PIL import Image, ImageDraw

ESC = 4.0                       # pixels por mm
CD = {"placa": (1.0, 1.28), "cilindro": (0.8, 1.2), "arco": (0.5, 0.8), "carenado": (0.1, 0.3)}


def _tri(s):
    vs, ts = s.tessellate(0.1, 0.3)
    V = np.array([(v.x, v.y, v.z) for v in vs]); T = np.array(ts)
    return V[T] if len(T) else np.zeros((0, 3, 3))


def _pecas(g):
    return [(n, _tri(s)) for (n, _, s) in g["fixas"] + g["gira_e"] + g["gira_d"] if not n.startswith("hélice")]


def _raster(tris, eixos, lim):
    a0, a1, b0, b1 = lim
    w, h = int((a1 - a0) * ESC) + 1, int((b1 - b0) * ESC) + 1
    im = Image.new("1", (w, h), 0); d = ImageDraw.Draw(im)
    i, j = eixos
    for t in tris:
        d.polygon([((p[i] - a0) * ESC, (b1 - p[j]) * ESC) for p in t], fill=1)
    return np.array(im, dtype=bool)


def areas(g):
    T = np.concatenate([t for (_, t) in _pecas(g) if len(t)])
    mn, mx = T.reshape(-1, 3).min(axis=0) - 2, T.reshape(-1, 3).max(axis=0) + 2
    fr = _raster(T, (1, 2), (mn[1], mx[1], mn[2], mx[2])).sum() / ESC ** 2
    la = _raster(T, (0, 2), (mn[0], mx[0], mn[2], mx[2])).sum() / ESC ** 2
    ci = _raster(T, (0, 1), (mn[0], mx[0], mn[1], mx[1])).sum() / ESC ** 2
    return dict(frente_cm2=round(fr / 100, 1), lado_cm2=round(la / 100, 1), cima_cm2=round(ci / 100, 1))


def sombra(g, P, cd="alto"):
    k = 1 if cd == "alto" else 0
    forma = g.get("forma", {})
    Rp = P["helice_D"] / 2
    R = g["R_e"]
    a0, a1, b0, b1 = R.x - Rp - 2, R.x + Rp + 2, R.y - Rp - 2, R.y + Rp + 2
    w, h = int((a1 - a0) * ESC) + 1, int((b1 - b0) * ESC) + 1
    X, Y = np.meshgrid(a0 + np.arange(w) / ESC, b1 - np.arange(h) / ESC)
    rr = np.hypot(X - R.x, Y - R.y)
    coroa = (rr >= 0.2 * Rp) & (rr <= Rp)
    pecas = _pecas(g)
    tris, dono = [], []
    for i, (n, t) in enumerate(pecas):
        if len(t):
            tris.append(t); dono.append(np.full(len(t), i))
    tris = np.concatenate(tris); dono = np.concatenate(dono)
    ordem = np.argsort(tris[:, :, 2].max(axis=1))                 # pintor: do mais baixo para o mais alto
    im = Image.new("I", (w, h), -1); d = ImageDraw.Draw(im)
    for t, i in zip(tris[ordem], dono[ordem]):
        if t[:, 2].min() > g["z_helice"]:
            continue                                                # acima do disco (porca, ponta do eixo)
        d.polygon([((p[0] - a0) * ESC, (b1 - p[1]) * ESC) for p in t], fill=int(i))
    rotulo = np.array(im, dtype=np.int64)
    A = coroa.sum()
    por_parte, perda, area = {}, 0.0, 0.0
    for i, (n, _) in enumerate(pecas):
        px = int(((rotulo == i) & coroa).sum())
        if px == 0:
            continue
        f = forma.get(n, "placa")
        c = CD[f][k]
        a = 100.0 * px / A
        por_parte[n] = dict(area_pct=round(a, 2), forma=f, cd=c, perda_pct=round(a * c, 2))
        perda += a * c; area += a
    por_parte = dict(sorted(por_parte.items(), key=lambda kv: -kv[1]["perda_pct"]))
    return dict(area_pct=round(area, 2), perda_pct=round(perda, 2), cd=cd, por_parte=por_parte)
