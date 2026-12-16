"""Aerodinâmica e propulsão da v4 (mesmo método da v3.2, para comparar lado a lado). Uso: python aero_propulsao_v4.py SAIDA_JSON
- áreas vistas de frente, de lado e de cima (cad/v3/aero.py);
- sombra nas hélices: área e perda de empuxo estimada com o Cd baixo e o alto de cada forma (cad/v3/aero.py);
- arrasto de frente (Cd do corpo inteiro de 1,0 a 1,28, corpo rombudo) a 10 e 15 m/s, e velocidade máxima teórica
  com os rotores a 25° (força para a frente = peso x tan 25°);
- pairado e empuxo/peso no fim da bateria pelo modelo validado (assets/sim.js), sem perda e com a perda estimada alta:
  o empuxo que cada hélice precisa fazer cresce para compensar a perda.
Ar de Uberlândia 1,067 kg/m³; Li-ion 72 Wh, 80% usável; aviônicos 6 W."""
import json, math, os, subprocess, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", ".."))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(AQUI, "..", "v3"))
sys.path.insert(0, os.path.join(AQUI, "..", "v32"))
G, RHO = 9.81, 1.067

JS = r"""
const path=require('path'),fs=require('fs');const raiz=process.argv[1];
let src=fs.readFileSync(path.join(raiz,'assets/sim.js'),'utf8');src=src.replace('return { DEG, AMP,','return { atThrust, atVoltage, DEG, AMP,');
const SIM=new Function(src+'\nreturn SIM;')();const G=9.81,rho=1.067,D=8*0.0254,CT=0.1143,CP=0.0481;
const prop={kT:CT*rho*D**4/(4*Math.PI**2),kQ:CP*rho*D**5/(8*Math.PI**3)};const mot=SIM.MOTORS['F90 1500KV'];
const [m,f]=JSON.parse(process.argv[2]);const h=SIM.atThrust(mot,prop,m/1000*G/2/(1-f));const P=2*h.Pb+6.0;
const mx=SIM.atVoltage(mot,prop,0.775*12.8);
console.log(JSON.stringify({potencia_W:+P.toFixed(1),pairado_min:+(0.8*72/P*60).toFixed(1),empuxo_peso_fim:+(2*mx.T*(1-f)/(m/1000*G)).toFixed(2),rpm_pairado:Math.round(h.w*60/(2*Math.PI))}));"""


JS_FOLGA = r"""
const path=require('path'),fs=require('fs');const raiz=process.argv[1];
let src=fs.readFileSync(path.join(raiz,'assets/sim.js'),'utf8');src=src.replace('return { DEG, AMP,','return { atThrust, atVoltage, DEG, AMP,');
const SIM=new Function(src+'\nreturn SIM;')();const G=9.81,rho=1.067,D=8*0.0254,CT=0.1143,CP=0.0481;
const prop={kT:CT*rho*D**4/(4*Math.PI**2),kQ:CP*rho*D**5/(8*Math.PI**3)};const mot=SIM.MOTORS['F90 1500KV'];
const [m,f]=JSON.parse(process.argv[2]);const W=m/1000*G;const h=SIM.atThrust(mot,prop,W/2/(1-f));
const out={pairado:{empuxo_por_motor_N:+(W/2/(1-f)).toFixed(2),corrente_por_motor_A:+h.Im.toFixed(2),tensao_no_motor_V:+h.Vm.toFixed(2),
  potencia_por_motor_W:+(h.Vm*h.Im).toFixed(1),rpm:Math.round(h.w*60/(2*Math.PI))},baterias:{}};
for(const [nome,V] of [['cheia 16,8 V',16.8],['meio 14,4 V',14.4],['fim 12,8 V',12.8]]){
  const mx=SIM.atVoltage(mot,prop,0.775*V);const tw=2*mx.T*(1-f)/W;
  out.baterias[nome]={acelerador_no_pairado_pct:+(100*h.Vm/(0.775*V)).toFixed(0),empuxo_max_por_motor_N:+mx.T.toFixed(2),
    corrente_max_por_motor_A:+mx.Im.toFixed(1),potencia_max_por_motor_W:+(0.775*V*mx.Im).toFixed(0),empuxo_peso:+tw.toFixed(2),
    empuxo_peso_vertical_a_25_graus:+(tw*Math.cos(25*Math.PI/180)).toFixed(2),
    massa_maxima_com_empuxo_peso_2_g:Math.round(2*mx.T*(1-f)/(2*G)*1000)};
  // limite da bateria (e do MOT_BAT_CURR_MAX do ArduPilot): 50 A no total = 25 A por motor, medidos do lado da bateria
  let lo=0.2,hi=mx.T;const ib=T=>SIM.atThrust(mot,prop,T).Pb/V;
  if(ib(hi)>25){for(let i=0;i<40;i++){const md=(lo+hi)/2;if(ib(md)>25)hi=md;else lo=md;}}
  const TL=Math.min(hi,mx.T);
  out.baterias[nome].corrente_da_bateria_no_maximo_A=+(2*ib(mx.T)).toFixed(1);
  out.baterias[nome].empuxo_por_motor_com_50A_na_bateria_N=+TL.toFixed(2);
  out.baterias[nome].empuxo_peso_com_50A_na_bateria=+(2*TL*(1-f)/W).toFixed(2);}
out.pairado.corrente_da_bateria_A=+((2*h.Pb+6.0)/14.4).toFixed(1);
console.log(JSON.stringify(out));"""


def folga_dos_motores(massa_g, perda):
    """Quanto sobra de motor: corrente, potência e empuxo no pairado e no máximo, com a bateria cheia, no meio e no fim,
    contra os limites da ficha do T-Motor F90 1500KV (pico de 60 s: 47,4 A e 1089 W; GetFPV e loja da T-Motor)."""
    out = subprocess.run(["node", "-e", JS_FOLGA, RAIZ, json.dumps([massa_g, perda])], capture_output=True, text=True, check=True)
    r = json.loads(out.stdout)
    LIM_A, LIM_W = 47.4, 1089.0
    r["limite_da_bateria"] = {"corrente_continua_A": 50.0, "nota": "pack Li-ion 4S1P de 21700 (45 a 50 A conforme a célula) e MOT_BAT_CURR_MAX = 50 A"}
    r["limites_da_ficha_do_motor"] = {"corrente_de_pico_60s_A": LIM_A, "potencia_maxima_60s_W": LIM_W,
                                      "fonte": "T-Motor F90 KV1500 (store.tmotor.com; getfpv.com)"}
    pior = max(b["corrente_max_por_motor_A"] for b in r["baterias"].values())
    r["uso_do_motor"] = {"corrente_no_pairado_pct_do_pico": round(100 * r["pairado"]["corrente_por_motor_A"] / LIM_A, 1),
                         "corrente_maxima_pct_do_pico": round(100 * pior / LIM_A, 1),
                         "potencia_maxima_pct_do_limite": round(100 * max(b["potencia_max_por_motor_W"] for b in r["baterias"].values()) / LIM_W, 1)}
    return r


def propulsao(massa_g, perda):
    out = subprocess.run(["node", "-e", JS, RAIZ, json.dumps([massa_g, perda])], capture_output=True, text=True, check=True)
    return json.loads(out.stdout)


def rodar(saida):
    import bicoptero_v4 as m32
    import aero
    g, linhas, M, cg, I = m32.ajustar()
    A = aero.areas(g)
    baixo, alto = aero.sombra(g, m32.P, "baixo"), aero.sombra(g, m32.P, "alto")
    CdA = [A["frente_cm2"] * 1e-4 * c for c in (1.0, 1.28)]
    F25 = M * 1e-3 * G * math.tan(math.radians(25))
    r = dict(
        massa_g=round(M, 1), areas=A, sombra_baixo=baixo, sombra_alto=alto,
        arrasto_N={f"{v} m/s": [round(0.5 * RHO * v * v * c, 2) for c in CdA] for v in (10, 15)},
        vmax_m_s=[round(math.sqrt(2 * F25 / (RHO * c)), 1) for c in CdA[::-1]],
        pairado_sem_perda=propulsao(M, 0.0),
        pairado_com_perda_baixa=propulsao(M, baixo["perda_pct"] / 100.0),
        pairado_com_perda_alta=propulsao(M, alto["perda_pct"] / 100.0),
    )
    r["empuxo_peso_fim"] = r["pairado_com_perda_alta"]["empuxo_peso_fim"]
    r["folga_dos_motores"] = folga_dos_motores(M, alto["perda_pct"] / 100.0)
    r["passa"] = bool(alto["perda_pct"] <= 5.0 and r["pairado_sem_perda"]["pairado_min"] >= 27.0
                      and r["pairado_com_perda_alta"]["pairado_min"] >= 25.0 and r["empuxo_peso_fim"] >= 2.0)
    with open(saida, "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in r.items() if k not in ("sombra_baixo", "sombra_alto", "folga_dos_motores")}, ensure_ascii=False, indent=1))
    print("folga dos motores:", json.dumps(r["folga_dos_motores"], ensure_ascii=False))
    print("sombra alta:", alto["area_pct"], "% de área,", alto["perda_pct"], "% de perda;",
          {k: v["perda_pct"] for k, v in list(alto["por_parte"].items())[:8]})
    return r


if __name__ == "__main__":
    rodar(sys.argv[1] if len(sys.argv) > 1 else os.path.join(RAIZ, "cad", "analises", "aero_propulsao_v4.json"))
