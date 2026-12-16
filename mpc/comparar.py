"""Comparação PID × MPC na gangorra v4 (mesma planta, mesmos testes, MESMAS regras de ajuste para os dois).

Ajuste (o mesmo procedimento para o PID e para o MPC): grade e depois busca local a partir do melhor ponto da grade.
Regras de ajuste (iguais para o PID e para o MPC; a melhor é a de menor J = IAE do degrau de 10° + IAE da rajada de
0,02 N·m por 1,5 s, entre as que passam em tudo):
  R1  estável também com o servo inclinando 1,6× o pedido (a folga de ganho que já se exigia do PID);
  R2  estável com ruído de sensor (ESTIMATIVA: 0,11° no ângulo, 2,9°/s no giroscópio) e sem fazer o servo
      "tremer": esforço médio ≤ 300 °/s (≈ ¼ da velocidade máxima do servo, o tempo todo);
  R3  estável se o servo real tiver 10 ms de atraso a mais ou a menos do que o projeto supõe (o servo ainda não foi
      medido; a identificação na bancada deve errar menos que isso).
A primeira rodada (só R1, PID com os ganhos antigos) ficou em resultados/comparacao_v4_so_margem_ganho.json: o MPC
ganhava em J, mas tremia o servo com ruído e não aguentava erro de atraso — por isso as regras R2 e R3.
Uso: python3 mpc/comparar.py  → mpc/resultados/comparacao_v4.json
"""
import itertools, json, os, sys, time
import numpy as np
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import simular as S
import projeto_mpc as P

RAIZ = os.path.dirname(AQUI)
REF = json.load(open(os.path.join(RAIZ, "cad/v4/conferir_v4.json")))["v4"]
PL = S.Planta(M=REF["M_kg"], H=REF["H_m"], Ib=REF["Ib_kgm2"], Im=REF["Im_kgm2"])
CASOS = {"5 ms": (0.020, 0.005), "10 ms": (0.020, 0.010), "20 ms": (0.020, 0.020), "30 ms": (0.020, 0.030),
         "40 ms": (0.020, 0.040), "literatura 30 ms + τ 33 ms": (0.033, 0.030)}
RUIDO = dict(ruido_th=0.002, ruido_g=0.05)        # ESTIMATIVA de nível (vibração incluída)
ESFORCO_MAX = 300.0                                # °/s
ERRO_ATRASO = 0.010                                # s
GRADE_MPC = dict(horizonte=(0.1, 0.15, 0.25, 0.4, 0.6), Qq=(0.0003, 0.001, 0.003, 0.01, 0.03),
                 Rdu=(1.0, 3.0, 10.0, 30.0, 100.0, 300.0), w_d=(0.03, 0.1, 0.3, 1.0), ruido_obs=(0.25, 1.0, 4.0))
# (as rodadas anteriores escolheram pesos na borda da grade — Rdu = 1 e depois Rdu = 10 —, então a grade foi ampliada
#  até a escolha ficar no meio)
GRADE_PID = dict(Kang=(1.5, 2, 3, 4.5, 6, 9, 12, 15, 18), Kp=tuple(10 ** (-3 + 3 * i / 60) for i in range(61)),
                 Kd=(0, 0.001, 0.002, 0.005, 0.01, 0.02))      # a mesma grade de cad/v4/conferir_v4.js


def servo(nome, atraso_extra=0.0):
    tau, d = CASOS[nome]
    return S.Servo(tau=tau, atraso=max(0.0, d + atraso_extra))


def avaliar(ctrl, sv, pl=PL, ganho=1.0, ruido=None):
    kw = ruido or {}
    a = S.simular(ctrl, sv, pl, S.Teste(**{**S.DEGRAU.__dict__, **kw}), ganho_servo=ganho)
    b = S.simular(ctrl, sv, pl, S.Teste(**{**S.rajada(0.02).__dict__, **kw}), ganho_servo=ganho)
    return dict(J=a.iae + b.iae, iae_degrau=a.iae, iae_rajada=b.iae, desvio_rajada=b.desvio_max,
                sobressinal=max(0.0, a.desvio_max - 10.0) / 10.0, estavel=a.estavel and b.estavel,
                batente=max(a.frac_lim, b.frac_lim), esforco=(a.esforco + b.esforco) / 2)


def passa_regras(ctrl, nome):
    sv = servo(nome)
    if not avaliar(ctrl, sv, ganho=1.6)["estavel"]:
        return False, "R1"
    rr = avaliar(ctrl, sv, ruido=RUIDO)
    if not rr["estavel"] or rr["esforco"] > ESFORCO_MAX:
        return False, "R2"
    for d in (-ERRO_ATRASO, +ERRO_ATRASO):
        if not avaliar(ctrl, servo(nome, d))["estavel"]:
            return False, "R3"
    return True, ""


def ajustar(nome, construir, grade):
    sv = servo(nome)
    melhor, n, reprov = None, 0, {"R1": 0, "R2": 0, "R3": 0}
    for vals in itertools.product(*grade.values()):
        par = dict(zip(grade, vals))
        ctrl = construir(par, sv)
        r = avaliar(ctrl, sv); n += 1
        if not r["estavel"] or (melhor and r["J"] >= melhor["J"]):
            continue
        ok, regra = passa_regras(ctrl, nome)
        if not ok:
            reprov[regra] += 1
            continue
        melhor = dict(**r, parametros=par)
    melhor["testados"], melhor["melhores_reprovados_por"] = n, reprov
    return melhor


LIMITES_PID = dict(Kang=(0.5, 60.0), Kp=(1e-4, 3.0), Ki=(1e-4, 30.0), Kd=(0.0, 0.2))
LIMITES_MPC = dict(horizonte=(0.05, 0.6), Qq=(1e-6, 1.0), Rdu=(1e-3, 1e5), w_d=(1e-3, 10.0), ruido_obs=(0.05, 100.0))


def refinar(nome, construir, inicio, limites, fatores=(3.0, 1.7, 1.3, 1.12)):
    """Busca local a partir do melhor ponto da grade (igual para PID e MPC): multiplica/divide um parâmetro por vez,
    aceita se J cai e o controlador continua passando em R1–R3; diminui o passo quando nada melhora."""
    sv = servo(nome)
    par = dict(inicio["parametros"])
    if "Ki" in limites and "Ki" not in par:
        par["Ki"] = par["Kp"]
    melhor = dict(inicio)
    for f in fatores:
        mudou = True
        while mudou:
            mudou = False
            for k, (lo, hi) in limites.items():
                for mult in (f, 1 / f):
                    v = par[k] * mult if par[k] > 0 else (0.0005 if mult > 1 else 0.0)
                    v = min(hi, max(lo, v))
                    if v == par[k]:
                        continue
                    cand = {**par, k: v}
                    try:
                        ctrl = construir(cand, sv)
                    except (AssertionError, np.linalg.LinAlgError, ValueError):
                        continue
                    r = avaliar(ctrl, sv)
                    if not r["estavel"] or r["J"] >= melhor["J"] - 1e-9:
                        continue
                    if not passa_regras(ctrl, nome)[0]:
                        continue
                    par, melhor, mudou = cand, dict(**r, parametros=cand), True
    melhor["testados"] = inicio["testados"]
    melhor["melhores_reprovados_por"] = inicio["melhores_reprovados_por"]
    melhor["grade"] = {k: v for k, v in inicio.items() if k in ("J", "parametros")}
    return melhor


def pid_de(par, sv=None):
    """I = P na grade (convenção do ajuste antigo); na busca local o I fica livre, como a velocidade do
    "integrador" do MPC (w_d) também é livre."""
    return S.PID(Kang=par["Kang"], Kp=par["Kp"], Ki=par.get("Ki", par["Kp"]), Kd=par["Kd"])


def mpc_de(par, sv):
    k = par.get("ruido_obs", 1.0)
    return P.MPC(PL, sv, pesos=dict(horizonte=par["horizonte"], Qq=par["Qq"], Rdu=par["Rdu"]),
                 obs=dict(w_d=par["w_d"], sig_th=RUIDO["ruido_th"] * k, sig_g=RUIDO["ruido_g"] * k))


def bissecao(estavel, lo, hi, n=14):
    if not estavel(lo):
        return None
    if estavel(hi):
        return hi
    for _ in range(n):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if estavel(mid) else (lo, mid)
    return lo


def turbulencia(ctrl, sv, sementes=(1, 2, 3), ruido=None):
    kw = ruido or {}
    rs = [S.simular(ctrl, sv, PL, S.Teste(**{**S.turbulencia(semente=s).__dict__, **kw})) for s in sementes]
    return dict(rms=float(np.mean([r.rms for r in rs])), desvio_max=float(max(r.desvio_max for r in rs)),
                esforco=float(np.mean([r.esforco for r in rs])), estavel=all(r.estavel for r in rs))


def main(saida=os.path.join(AQUI, "resultados", "comparacao_v4.json")):
    t0 = time.time()
    out = dict(planta=dict(M=PL.M, H=PL.H, Ib=PL.Ib, Im=PL.Im), regras=dict(R1="ganho ×1,6",
               R2=f"ruído {RUIDO}, esforço ≤ {ESFORCO_MAX} °/s", R3=f"atraso ±{1000 * ERRO_ATRASO:.0f} ms"),
               grade_mpc=GRADE_MPC, casos={})
    ctrls = {}
    for nome in CASOS:
        sv = servo(nome)
        aj = {"pid": refinar(nome, pid_de, ajustar(nome, pid_de, GRADE_PID), LIMITES_PID),
              "mpc": refinar(nome, mpc_de, ajustar(nome, mpc_de, GRADE_MPC), LIMITES_MPC)}
        c = {}
        for k, construir in (("pid", pid_de), ("mpc", mpc_de)):
            ctrl = construir(aj[k]["parametros"], sv)
            ctrls[(nome, k)] = ctrl
            c[k] = aj[k]
            c[k]["margem_ganho"] = bissecao(lambda g: avaliar(ctrl, sv, ganho=g)["estavel"], 1.0, 4.0)
            mais = bissecao(lambda d: avaliar(ctrl, servo(nome, d))["estavel"], 0.0, 0.08)
            menos = bissecao(lambda d: avaliar(ctrl, servo(nome, -d))["estavel"], 0.0, CASOS[nome][1])
            c[k]["atraso_tolerado_ms"] = dict(a_mais=None if mais is None else 1000 * mais,
                                             a_menos=None if menos is None else 1000 * menos)
            c[k]["turbulencia"] = turbulencia(ctrl, sv)
            c[k]["turbulencia_com_ruido"] = turbulencia(ctrl, sv, ruido=RUIDO)
            c[k]["com_ruido"] = avaliar(ctrl, sv, ruido=RUIDO)
        m = ctrls[(nome, "mpc")]
        c["mpc"]["tamanho"] = dict(fila=m.nb, blocos=m.nz, restricoes=m.m, horizonte_passos=m.N)
        out["casos"][nome] = c
        print(f"{nome}: PID J {c['pid']['J']:.2f} desvio {c['pid']['desvio_rajada']:.1f}° | MPC J {c['mpc']['J']:.2f} "
              f"desvio {c['mpc']['desvio_rajada']:.1f}°  ({time.time() - t0:.0f} s)", flush=True)
    # projetados para 20 ms, voando com os outros servos
    out["projetado_20ms"] = {nome: {k: avaliar(ctrls[("20 ms", k)], servo(nome)) for k in ("pid", "mpc")}
                             for nome in CASOS}
    out["inercia"] = {}
    for nome in ("20 ms", "40 ms"):
        for f in (0.8, 1.2):
            pl = S.Planta(M=PL.M, H=PL.H, Ib=PL.Ib * f, Im=PL.Im * f)
            out["inercia"][f"{nome}, inércia ×{f}"] = {k: avaliar(ctrls[(nome, k)], servo(nome), pl)
                                                        for k in ("pid", "mpc")}
    out["tempo_s"] = time.time() - t0
    os.makedirs(os.path.dirname(saida), exist_ok=True)
    json.dump(out, open(saida, "w"), indent=1, ensure_ascii=False)
    return out, ctrls


if __name__ == "__main__":
    main()
