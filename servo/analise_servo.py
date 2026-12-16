"""Análise da medição do servo na bancada (KST DS215MG ou outro) -> parâmetros para as simulações e para o ArduPilot.

Uso: python3 servo/analise_servo.py medicao.csv [saida.json]
CSV: t_s, teste, cmd_us, ang_deg (formato e roteiro em servo/medicao_falsa.py e docs/handoff/servo-analise.md).

O que sai, e de qual ensaio:
- escala (°/µs) e centro (µs): reta pelos pontos parados de todos os degraus -> SERVOn_MIN/MAX/TRIM para ±25°;
- atraso puro e τ: ajuste de "atraso + 2ª ordem (ζ = 1, wn = 2,15/τ)" a cada degrau pequeno que vem no mesmo
  sentido do anterior (assim a folga não atrapalha). O degrau cai em qualquer ponto do quadro de 3 ms do pulso, então o
  atraso medido de cada degrau é o atraso puro + a espera pelo quadro; tira-se a espera média (1,5 ms), como nas
  simulações (que já seguram o pulso a 333 Hz);
- velocidade máxima (t60): maior inclinação (janela de 8 ms) nos degraus grandes em que o servo bateu no limite;
- resposta em frequência: ganho e fase de cada senoide, comparados com o modelo ajustado (só onde a saída anda mais
  de 5× a folga + a zona morta: abaixo disso o servo deixa de ser linear e a comparação não vale);
- zona morta: na escada de 0,5 µs, de quantos em quantos µs a saída anda;
- folga: largura do laço do triângulo lento, menos o que a zona morta explica.
E diz qual conjunto de ganhos do nosso ajuste usar (o caso de atraso mais perto).
"""
import csv, json, math, os, sys
import numpy as np
from scipy.optimize import least_squares

QUADRO = 0.003
CASOS = {"5 ms": (0.005, 0.020), "10 ms": (0.010, 0.020), "20 ms": (0.020, 0.020), "30 ms": (0.030, 0.020),
         "40 ms": (0.040, 0.020), "literatura 30 ms + τ 33 ms": (0.030, 0.033)}


def ler(arq):
    t, lab, cmd, ang = [], [], [], []
    for r in csv.DictReader(open(arq)):
        t.append(float(r["t_s"])); lab.append(r["teste"]); cmd.append(float(r["cmd_us"])); ang.append(float(r["ang_deg"]))
    return np.array(t), np.array(lab), np.array(cmd), np.array(ang)


def trechos(lab, cmd, nomes):
    """Índices [i0, i1) de cada trecho de comando constante dentro dos rótulos pedidos."""
    out, i0 = [], 0
    for i in range(1, len(cmd) + 1):
        if i == len(cmd) or cmd[i] != cmd[i - 1] or lab[i] != lab[i - 1]:
            if lab[i0] in nomes:
                out.append((i0, i))
            i0 = i
    return out


def resposta(tt, d, wn, A):
    x = np.clip(tt - d, 0, None)
    return A * (1 - (1 + wn * x) * np.exp(-wn * x))


def analisar(arq):
    t, lab, cmd, ang = ler(arq)
    # --- 1. escala e centro (pontos parados: fim de cada degrau)
    pts = []
    for i0, i1 in trechos(lab, cmd, {"degrau_pequeno", "degrau_grande"}):
        n = i1 - i0
        if n > 100:
            pts.append((cmd[i0], ang[i0 + int(0.6 * n):i1].mean()))
    pts = np.array(pts)
    k, b0 = np.polyfit(pts[:, 0], pts[:, 1], 1)
    centro = -b0 / k
    # --- 2. degraus pequenos no mesmo sentido: atraso e τ
    tr = trechos(lab, cmd, {"degrau_pequeno"})
    ajustes = []
    for j in range(1, len(tr)):
        (a0, a1), (p0, p1) = tr[j], tr[j - 1]
        passo, anterior = cmd[a0] - cmd[p0], cmd[p0] - (cmd[tr[j - 2][0]] if j >= 2 else cmd[p0 - 1])
        if a0 != p1 or np.sign(passo) != np.sign(anterior) or passo == 0:
            continue
        base = ang[max(p0, a0 - 40):a0].mean()
        sel = slice(a0, min(a1, a0 + 400))                              # 200 ms depois do degrau
        tt, yy = t[sel] - t[a0], ang[sel] - base
        A0 = k * passo
        res = least_squares(lambda p: resposta(tt, p[0], p[1], p[2]) - yy, [0.02, 2.15 / 0.025, A0],
                            bounds=([0, 5, -abs(A0) * 2], [0.15, 2000, abs(A0) * 2]))
        ajustes.append((res.x[0], 2.15 / res.x[1]))
    aj = np.array(ajustes)
    atraso_total = float(aj[:, 0].mean())
    atraso = atraso_total - QUADRO / 2
    tau = float(np.median(aj[:, 1]))
    # --- 3. velocidade máxima: meio do curso dos degraus grandes
    # só vale um degrau em que o servo bateu no limite de velocidade: a inclinação do meio do curso fica abaixo do que
    # a 2ª ordem sozinha daria (A·wn/e); senão o número é só um "pelo menos"
    wn = 2.15 / tau
    vel, vel_livre = [], []
    for i0, i1 in trechos(lab, cmd, {"degrau_grande"}):
        if i0 == 0:
            continue
        ini, fim = ang[max(0, i0 - 40):i0].mean(), ang[i1 - 100:i1].mean()
        y, ty = ang[i0:i1], t[i0:i1]
        # maior inclinação numa janela de 8 ms que anda (a desaceleração começa antes do meio do curso)
        n = max(5, int(round(0.008 / np.median(np.diff(ty)))))
        v = max(abs(np.polyfit(ty[j:j + n], y[j:j + n], 1)[0]) for j in range(0, len(y) - n, max(1, n // 4)))
        (vel if v < 0.85 * abs(fim - ini) * wn / math.e else vel_livre).append(v)
    limitado = len(vel) > 0
    wmax = float(np.median(vel)) if limitado else float(max(vel_livre))
    t60 = 60.0 / wmax
    # --- 4. resposta em frequência
    bode = []
    for nome in sorted({l for l in lab if l.startswith("seno_")}, key=lambda s: float(s[5:])):
        f = float(nome[5:])
        idx = np.where(lab == nome)[0]
        tt = t[idx] - t[idx[0]]
        m = tt > max(1.0, 2 / f)
        w = 2 * math.pi * f
        M = np.column_stack([np.sin(w * tt[m]), np.cos(w * tt[m]), np.ones(m.sum())])
        cu = np.linalg.lstsq(M, k * (cmd[idx][m] - centro), rcond=None)[0]
        cy = np.linalg.lstsq(M, ang[idx][m], rcond=None)[0]
        G = complex(cy[0], cy[1]) / complex(cu[0], cu[1])
        Hm = np.exp(-1j * w * atraso_total) * (wn / (1j * w + wn)) ** 2
        bode.append({"f_hz": f, "amplitude_saida_graus": round(abs(complex(cy[0], cy[1])), 3),
                     "ganho": round(abs(G), 3), "fase_graus": round(math.degrees(np.angle(G)), 1),
                     "fase_modelo_graus": round(math.degrees(np.angle(Hm)), 1),
                     "erro_fase_graus": round(abs(math.degrees(np.angle(G / Hm))), 1)})
    # --- 5. zona morta: escada de 0,5 µs
    nivel, cmds = [], []
    for i0, i1 in trechos(lab, cmd, {"escada"}):
        n = i1 - i0
        nivel.append(ang[i0 + n // 2:i1].mean()); cmds.append(cmd[i0])
    nivel, cmds = np.array(nivel), np.array(cmds)
    salto = np.diff(nivel)
    limiar = 0.5 * abs(k) * 0.5
    andou = np.where(np.abs(salto) > limiar)[0]
    zona = float(np.median(np.diff(cmds[andou + 1]))) if len(andou) > 2 else float("nan")
    # --- 6. folga: laço do triângulo
    idx = np.where(lab == "triangulo")[0]
    c, a = cmd[idx], ang[idx]
    dc = np.gradient(c)
    sobe, desce = dc > 0, dc < 0
    meio = np.linspace(np.percentile(c, 25), np.percentile(c, 75), 30)
    def ramo(sel):
        o = np.argsort(c[sel]); return np.interp(meio, c[sel][o], a[sel][o])
    largura = float(np.median(ramo(sobe) - ramo(desce)))
    folga = max(0.0, abs(largura) - abs(k) * zona)
    # o modelo linear só vale quando a saída anda bem mais que a folga + a zona morta (5×)
    valido = [b for b in bode if b["amplitude_saida_graus"] > 5 * (folga + abs(k) * zona)]
    # --- 7. recomendação
    caso = min(CASOS, key=lambda c_: abs(CASOS[c_][0] - atraso) + 0.3 * abs(CASOS[c_][1] - tau))
    return {"graus_por_us": float(k), "centro_us": float(centro),
            "servo_ardupilot_25_graus": {"TRIM": round(centro), "MIN": round(centro - 25 / abs(k)), "MAX": round(centro + 25 / abs(k)),
                                         "REVERSED": int(k < 0)},
            "atraso_s": float(atraso), "atraso_total_medio_s": atraso_total, "atraso_por_degrau_ms": [round(1000 * x, 2) for x in aj[:, 0]],
            "tau_s": tau, "t60_s": float(t60), "vel_max_graus_s": wmax, "velocidade_limite_alcancada": limitado,
            "zona_morta_us": zona, "folga_graus": folga, "laco_triangulo_graus": largura,
            "bode": {"pontos": bode, "erro_fase_max_graus": max(b["erro_fase_graus"] for b in valido),
                     "f_max_hz": max(b["f_hz"] for b in valido)},
            "caso_de_ganhos": caso,
            "para_as_simulacoes": {"atraso_s": round(float(atraso), 4), "tau_s": round(tau, 4), "t60_s": round(float(t60), 4)}}


if __name__ == "__main__":
    r = analisar(sys.argv[1])
    if len(sys.argv) > 2:
        json.dump(r, open(sys.argv[2], "w"), ensure_ascii=False, indent=1)
    s = r["servo_ardupilot_25_graus"]
    print(f"escala {r['graus_por_us']:.4f} °/µs, centro {r['centro_us']:.1f} µs -> SERVO_TRIM {s['TRIM']}, MIN {s['MIN']}, MAX {s['MAX']}"
          + (", REVERSED 1" if s["REVERSED"] else ""))
    print(f"atraso puro {1000*r['atraso_s']:.1f} ms (total com a espera do quadro: {1000*r['atraso_total_medio_s']:.1f} ms), "
          f"τ {1000*r['tau_s']:.1f} ms, velocidade {r['vel_max_graus_s']:.0f} °/s ({r['t60_s']:.3f} s/60°)")
    print(f"zona morta {r['zona_morta_us']:.1f} µs, folga {r['folga_graus']:.2f}°")
    print(f"resposta em frequência: maior diferença de fase para o modelo {r['bode']['erro_fase_max_graus']:.1f}° até {r['bode']['f_max_hz']:g} Hz")
    print(f"use os ganhos do caso '{r['caso_de_ganhos']}' (cad/v4/conferir_v4.json e cad/v4/ajuste_rg_v4.json)")
