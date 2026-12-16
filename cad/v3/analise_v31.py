"""Peso, equilíbrio e aerodinâmica da v3.1 (drone completo), a partir do CAD paramétrico.
Uso: python analise_v31.py SAIDA_JSON PASTA_FIGURAS
- peso: massas peça por peça (as com fonte e as estimadas) e por grupo, contra a v2.3;
- equilíbrio: CG, apoio no chão (patins), ângulo para tombar de lado e para a frente/trás, efeito de tirar o GPS,
  quanto o servo precisa inclinar por milímetro de CG fora do lugar, pino da gangorra;
- aerodinâmica: áreas vistas de frente, de lado e de cima (projeções da malha, rasterizadas a 0,25 mm),
  arrasto (Cd de 1,0 a 1,28, corpo rombudo), velocidade máxima com os rotores a 25°, e quanto de cada disco de
  hélice tem peça embaixo (sombra), com o efeito no tempo de pairado (modelo de propulsão de propulsao_v3_cad.js).
Ar de Uberlândia: 1,067 kg/m³ (ISA a ~870 m e 25 °C)."""
import json, math, os, subprocess, sys
import numpy as np
from PIL import Image, ImageDraw

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.join(AQUI, "..", "..")
sys.path.insert(0, AQUI)
import bicoptero_v3 as b3

G, RHO, ESC = 9.81, 1.067, 4.0          # px por mm


def tri(s):
    vs, ts = s.tessellate(0.1, 0.3)
    V = np.array([(v.x, v.y, v.z) for v in vs]); T = np.array(ts)
    return V[T] if len(T) else np.zeros((0, 3, 3))


def raster(tris, eixos, lim):
    """máscara da projeção dos triângulos no plano dos eixos (0=x,1=y,2=z); lim = (a0, a1, b0, b1) em mm"""
    a0, a1, b0, b1 = lim
    w, h = int((a1 - a0) * ESC) + 1, int((b1 - b0) * ESC) + 1
    im = Image.new("1", (w, h), 0); d = ImageDraw.Draw(im)
    i, j = eixos
    for t in tris:
        pts = [((p[i] - a0) * ESC, (b1 - p[j]) * ESC) for p in t]
        d.polygon(pts, fill=1)
    return np.array(im, dtype=bool)


def propulsao(massa_g, perda):
    js = r"""
const path=require('path'),fs=require('fs');const raiz=process.argv[1];
let src=fs.readFileSync(path.join(raiz,'assets/sim.js'),'utf8');src=src.replace('return { DEG, AMP,','return { atThrust, atVoltage, DEG, AMP,');
const SIM=new Function(src+'\nreturn SIM;')();const G=9.81,rho=1.067,D=8*0.0254,CT=0.1143,CP=0.0481;
const prop={kT:CT*rho*D**4/(4*Math.PI**2),kQ:CP*rho*D**5/(8*Math.PI**3)};const mot=SIM.MOTORS['F90 1500KV'];
const [m,f]=JSON.parse(process.argv[2]);const h=SIM.atThrust(mot,prop,m/1000*G/2/(1-f));const P=2*h.Pb+6.0;
const mx=SIM.atVoltage(mot,prop,0.775*12.8);
console.log(JSON.stringify({potencia_W:+P.toFixed(1),pairado_min:+(0.8*72/P*60).toFixed(1),empuxo_peso_fim:+(2*mx.T*(1-f)/(m/1000*G)).toFixed(2)}));"""
    out = subprocess.run(["node", "-e", js, os.path.abspath(RAIZ), json.dumps([massa_g, perda])], capture_output=True, text=True, check=True)
    return json.loads(out.stdout)


def main(saida, pasta_fig):
    g, linhas, M, cg, I = b3.ajustar()
    P = b3.P
    r = {"versao": "v3.1 (15/12/2026)", "ar_kg_m3": RHO}

    # ---------------- peso ----------------
    juntas = {}
    for l in linhas:
        n = l["nome"].replace(" esq.", "").replace(" dir.", "")
        j = juntas.setdefault(n, dict(massa_g=0.0, grupo=l["grupo"], estimativa=l["estimativa"], qtd=0, fonte=l["fonte"]))
        j["massa_g"] += l["massa_g"]; j["qtd"] += 1
    r["peso"] = dict(total_g=round(M, 1), estimado_g=round(sum(l["massa_g"] for l in linhas if l["estimativa"]), 1),
                     por_peca=sorted([dict(nome=k, **{kk: (round(vv, 1) if isinstance(vv, float) else vv) for kk, vv in v.items()})
                                      for k, v in juntas.items()], key=lambda d: -d["massa_g"]))
    grupos = {}
    for l in linhas:
        grupos[l["grupo"]] = grupos.get(l["grupo"], 0.0) + l["massa_g"]
    v23 = json.load(open(os.path.join(RAIZ, "cad", "massas.json")))
    r["peso"]["por_grupo_g"] = {k: round(v, 1) for k, v in grupos.items()}
    r["peso"]["v23_por_grupo_g"] = v23["massa_por_grupo_g"]; r["peso"]["v23_total_g"] = v23["massa_total_g"]

    # ---------------- geometria em triângulos ----------------
    todas = g["fixas"] + g["gira_e"] + g["gira_d"]
    sem_helice = [(n, gr, s) for (n, gr, s) in todas if not n.startswith("hélice")]
    T = {n: tri(s) for (n, gr, s) in sem_helice}
    allT = np.concatenate([v for v in T.values() if len(v)])
    zmin = allT[:, :, 2].min()

    # ---------------- equilíbrio ----------------
    pts = allT.reshape(-1, 3)
    chao = pts[pts[:, 2] < zmin + 0.3][:, :2]
    from scipy.spatial import ConvexHull
    hull = chao[ConvexHull(chao).vertices]
    hcg = cg[2] - zmin
    xlo, xhi, ylo, yhi = hull[:, 0].min(), hull[:, 0].max(), hull[:, 1].min(), hull[:, 1].max()
    tomb = dict(lado_graus=round(math.degrees(math.atan(min(yhi - cg[1], cg[1] - ylo) / hcg)), 1),
                frente_graus=round(math.degrees(math.atan((xhi - cg[0]) / hcg)), 1),
                tras_graus=round(math.degrees(math.atan((cg[0] - xlo) / hcg)), 1))
    gps = [l for l in linhas if l["nome"].startswith("GPS")][0]
    M2 = M - gps["massa_g"]
    cg2 = (np.array(cg) * M - np.array(gps["cg"]) * gps["massa_g"]) / M2
    H_eixo = g["z_R"] - cg[2]
    zp = min(P["pino_z"], -4.5)
    d_pino = cg[2] - zp                                               # >0: CG acima do pino
    Iyy = I[1][1] * 1e-9
    k_neg = M * 1e-3 * G * d_pino * 1e-3
    r["equilibrio"] = dict(
        cg_mm=[round(float(v), 1) for v in cg], altura_do_cg_acima_do_chao_mm=round(float(hcg), 1),
        apoio_no_chao_mm=dict(x=[round(float(xlo), 1), round(float(xhi), 1)], y=[round(float(ylo), 1), round(float(yhi), 1)]),
        tomba_com=tomb,
        cg_sem_gps_mm=[round(float(v), 1) for v in cg2],
        servo_graus_por_mm_de_cg_fora=round(math.degrees(math.atan(1.0 / H_eixo)), 2),
        bateria_desliza_mm=2.0, cg_corrigido_pela_bateria_mm=round(2.0 * P["bat_m"] / M, 2),
        pino_gangorra_z_mm=zp, cg_acima_do_pino_mm=round(float(d_pino), 1),
        gangorra_rigidez_negativa_Nm_rad=round(k_neg, 4),
        gangorra_divergencia_rad_s=round(math.sqrt(k_neg / (Iyy + M * 1e-3 * (d_pino * 1e-3) ** 2)), 2) if d_pino > 0 else 0.0,
        helice_acima_do_chao_mm=round(float(g["z_helice"] - zmin), 1),
    )

    # ---------------- aerodinâmica ----------------
    mn, mx = allT.reshape(-1, 3).min(axis=0) - 2, allT.reshape(-1, 3).max(axis=0) + 2
    frente = raster(allT, (1, 2), (mn[1], mx[1], mn[2], mx[2]))
    lado = raster(allT, (0, 2), (mn[0], mx[0], mn[2], mx[2]))
    A_fr = frente.sum() / ESC ** 2; A_la = lado.sum() / ESC ** 2
    CdA = [A_fr * 1e-6 * 1.0, A_fr * 1e-6 * 1.28]
    F25 = M * 1e-3 * G * math.tan(math.radians(25))
    arr = {f"{v} m/s": [round(0.5 * RHO * v ** 2 * c, 2) for c in CdA] for v in (10, 15)}
    vmax = [round(math.sqrt(2 * F25 / (RHO * c)), 1) for c in CdA[::-1]]
    # sombra nas hélices: projeção de cima de tudo que fica embaixo do disco (as duas hélices sem as pás)
    Rp = P["helice_D"] / 2
    R_e = g["R_e"]
    lim = (R_e.x - Rp - 2, R_e.x + Rp + 2, R_e.y - Rp - 2, R_e.y + Rp + 2)
    wpx, hpx = int((lim[1] - lim[0]) * ESC) + 1, int((lim[3] - lim[2]) * ESC) + 1
    X, Y = np.meshgrid(lim[0] + np.arange(wpx) / ESC, lim[3] - np.arange(hpx) / ESC)
    rr = np.hypot(X - R_e.x, Y - R_e.y)
    coroa = (rr >= 0.2 * Rp) & (rr <= Rp)
    cats = {"corpo": lambda n: n in ("corpo", "tampa", "escotilha", "GPS (reserva)", "receptor"),
            "braço e caixa do servo": lambda n: n.endswith((" esq.", " dir.")) and not n.startswith("braço do servo")
            and n.split(" ")[0] in ("braço", "tubo", "servo", "tampa", "rolamento"),
            "rotor (berço, motor)": lambda n: n.split(" ")[0] in ("berço", "motor", "espaçador") or n.startswith("braço do servo")}
    sombra, pc = np.zeros_like(coroa), {}
    for cat, f in cats.items():
        tt = [T[n] for (n, gr, s) in sem_helice if f(n) and len(T[n])]
        if not tt:
            continue
        msk = raster(np.concatenate(tt), (0, 1), lim)
        pc[cat] = round(100 * (msk & coroa).sum() / coroa.sum(), 1)
        sombra |= msk
    frac = (sombra & coroa).sum() / coroa.sum()
    prop0 = propulsao(M, 0.0); prop1 = propulsao(M, frac)
    r["aerodinamica"] = dict(
        area_frente_cm2=round(A_fr / 100, 1), area_lado_cm2=round(A_la / 100, 1),
        CdA_m2=[round(c, 4) for c in CdA], arrasto_N=arr, forca_com_rotores_a_25_graus_N=round(F25, 2),
        velocidade_maxima_m_s=vmax,
        sombra_na_helice_pct=round(100 * frac, 1), sombra_por_parte_pct=pc,
        distancia_abaixo_da_helice_mm={"tampa do corpo": round(float(g["z_helice"]), 1)},
        pairado_sem_perda=prop0, pairado_perda_igual_a_sombra=prop1,
    )
    with open(saida, "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    np.savez_compressed(os.path.join(pasta_fig, "silhuetas.npz"), frente=frente, lado=lado, sombra=sombra, coroa=coroa,
                        lim_frente=np.array([mn[1], mx[1], mn[2], mx[2]]), lim_lado=np.array([mn[0], mx[0], mn[2], mx[2]]),
                        lim_cima=np.array(lim), hull=hull, cg=np.array(cg), zmin=zmin, Re=np.array([R_e.x, R_e.y]), Rp=Rp)
    print(json.dumps({k: v for k, v in r.items() if k != "peso"}, ensure_ascii=False, indent=1))
    print("peso:", r["peso"]["total_g"], r["peso"]["por_grupo_g"])


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
