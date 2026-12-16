"""
Diagnóstico da asa com o fundo em outra altura (a v4.5). Roda só a asa, etapa por etapa, com teto de memória (o
OpenCascade, quando se perde numa união, come a memória toda e derruba a máquina) e imprime as cotas que mudam com asa_zb.
Uso: python cad/v4/diag/asa_zb.py ZB [detalhe=1|0] [contato]     (ZB em mm em relação ao eixo: -33 = v4, -41 = v4.5)
"""
import math, os, resource, sys, time
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
GB = 1024 ** 3
resource.setrlimit(resource.RLIMIT_AS, (int(float(os.environ.get("V4_MEM_GB", "7")) * GB),) * 2)
os.environ.setdefault("V4_DIAG_ASA", "1")
import bicoptero_v4 as m4

zb = float(sys.argv[1]); det = (sys.argv[2] != "0") if len(sys.argv) > 2 else True
P = m4.P
P["asa_zb"] = zb
if len(sys.argv) > 3:
    P["fe_contato"] = sys.argv[3]
for k, v in [a.split("=") for a in sys.argv[4:]]:
    P[k] = float(v)
fix_l, gira_l, disco_l, cc = m4.ponta_local(P, det)
R = m4.V(0.0, (P["helice_D"] + P["folga_discos"]) / 2, P["z_R"])
W = P["bolso"][1] + 2 * P["gaveta_t"] + 2 * P["gaveta_folga"] + 2 * P["corpo_parede"]
H = P["bolso"][2] + P["gaveta_t"] + 1.0 + P["gaveta_folga"] + 2 * P["corpo_parede"]
p0, pts, sc = m4.silhueta(P, cc, W, R)
fi = math.radians(P["raiz_ang"]); zbg = sc["zb"]
yb0 = P["raiz_y"] - (P["raiz_zref"] - P["asa_zb"]) / math.tan(fi)
print(f"asa_zb={zb}  detalhe={det}  W={W:.2f} (meia {W/2:.2f})  H={H:.2f}  raio do ombro={P['raio_topo']}")
print(f"fundo da asa z={zbg:.2f}; topo z={sc['zt']:.2f}; nariz: y_t0={sc['y_t0']:.2f} Yn={sc['Yn']:.2f} z_n={sc['z_n']:.2f} "
      f"-> rampa do nariz {math.degrees(math.atan2(sc['z_n'] - zbg, sc['Yn'] - sc['y_t0'])):.1f}° com a horizontal")
y_no_teto = yb0 - zbg / math.tan(fi)
yc, zc, rt = W / 2 - P["raio_topo"], -P["raio_topo"], P["raio_topo"]
# distância do centro do ombro do corpo à linha da raiz (que passa por (yb0, zbg) com direção (-cos, -sin))
z_morre = zbg - math.tan(fi) * (yb0 - W / 2)
print(f"linha da raiz ({P['raiz_ang']}°): encontra o fundo reto em y={yb0:.2f}; cruza z=0 em y={y_no_teto:.2f}; morre na parede do corpo em z={z_morre:.2f}")
sv = cc["servo"]
print(f"servo: z0={R.z + sv['z0']:.2f} z1={R.z + sv['z1']:.2f}; fita baixa z={zbg + 5.5:.2f}..{zbg + 5.5 + P['fita_lado'][0] + 0.2:.2f}; convés z={zbg:.2f}..{zbg + P['asa_piso']:.2f}")
t0 = time.time()
try:
    A = m4.asa(P, cc, W, R, det)
    a, tp = A["asa"], A["tampa_e"]
    esp = a.mirror("XZ")
    assim = a.cut(esp).Volume() + esp.cut(a).Volume()
    print(f"FIM: asa válida={a.isValid()} sólidos={len(a.Solids())} vol={a.Volume():.0f} mm³; tampa válida={tp.isValid()} vol={tp.Volume():.0f} mm³; "
          f"assimetria={assim:.1f} mm³; {time.time() - t0:.0f} s")
except BaseException as e:
    print(f"FALHOU depois de {time.time() - t0:.0f} s: {type(e).__name__}: {str(e)[:300]}")
    sys.exit(2)
