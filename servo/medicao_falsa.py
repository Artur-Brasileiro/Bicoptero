"""Gera uma medição FALSA da bancada do servo, com parâmetros conhecidos, para testar servo/analise_servo.py.

A bancada (quando as peças chegarem): ESP32 gera o pulso do servo a 333 Hz e lê o encoder no eixo de saída a 2 kHz;
grava um CSV com t_s, teste, cmd_us (o pulso pedido naquele instante) e ang_deg (o ângulo medido).

O servo inventado segue o mesmo modelo das simulações (assets/sim3d.js, sitl/fisica_v4.py), mais o que só a bancada
mostra:
  pulso lido a cada 3 ms (333 Hz) -> zona morta (ignora mudança menor que z µs) -> atraso puro -> 2ª ordem
  (ζ = 1, wn = 2,15/τ) com limite de velocidade (t60 = tempo para 60°) e de aceleração -> folga nas engrenagens
  -> encoder (resolução e ruído).

O roteiro de ensaios (o mesmo que o ESP32 vai rodar) está em roteiro(); cada trecho tem um rótulo na coluna "teste".
"""
import math, random
from dataclasses import dataclass


@dataclass
class ServoFalso:
    atraso_s: float = 0.020
    tau_s: float = 0.020
    t60_s: float = 0.050
    folga_graus: float = 0.2
    zona_morta_us: float = 1.0
    graus_por_us: float = 0.100        # 10 µs/° (a ESTIMATIVA usada nos parâmetros)
    centro_us: float = 1520.0          # neutro dos servos KST


def roteiro(k_nominal=0.1, centro=1520.0, semente=3):
    """Lista de (rótulo, duração_s, função cmd(t_local) em µs). Os comandos usam a escala NOMINAL (10 µs/°)."""
    rnd = random.Random(semente)
    us = lambda graus: centro + graus / k_nominal
    seg = []
    # 1. degraus pequenos no MESMO sentido (a folga fica sempre do mesmo lado): escada para cima e para baixo
    for sentido in (+1, -1):
        seg.append(("posiciona", 0.6, (lambda g: (lambda t: us(g)))(-12 * sentido)))
        g = -12.0 * sentido
        for passo in (2, 3, 4, 5, 2, 3, 4, 5):
            g += passo * sentido
            dur = 0.35 + rnd.uniform(0, 0.003)                      # o degrau cai em qualquer ponto do quadro de 3 ms
            seg.append(("degrau_pequeno", dur, (lambda gg: (lambda t: us(gg)))(g)))
    # 2. degraus grandes (velocidade máxima)
    for _ in range(3):
        for a in (20, 30, 40):
            seg.append(("degrau_grande", 0.6 + rnd.uniform(0, 0.003), (lambda gg: (lambda t: us(gg)))(-a / 2)))
            seg.append(("degrau_grande", 0.6 + rnd.uniform(0, 0.003), (lambda gg: (lambda t: us(gg)))(+a / 2)))
    seg.append(("posiciona", 0.6, lambda t: us(0)))
    # 3. senoides de 5° (resposta em frequência)
    for f in (0.5, 1, 2, 3, 5, 7, 10, 14, 20):
        dur = max(3.0, 6 / f)
        seg.append((f"seno_{f:g}", dur, (lambda ff: (lambda t: us(5 * math.sin(2 * math.pi * ff * t))))(f)))
    seg.append(("posiciona", 0.6, lambda t: us(-3)))
    # 4. triângulo lento de ±3° (folga)
    seg.append(("triangulo", 20.0, lambda t: us(-3 + 6 * (1 - abs(((t / 10.0) % 2) - 1)))))
    # 5. escada de 0,5 µs para cima (zona morta)
    seg.append(("posiciona", 0.6, lambda t: centro - 12))
    for i in range(49):
        seg.append(("escada", 0.30, (lambda ii: (lambda t: centro - 12 + 0.5 * ii))(i)))
    return seg


def gerar_csv(sv, arquivo, encoder_graus=0.088, ruido_graus=0.03, semente=7, h=0.00025, amostra=0.0005):
    rnd = random.Random(semente)
    seg = roteiro()
    wmax = math.radians(60) / sv.t60_s
    amax = wmax / 0.01125
    wn = 2.15 / sv.tau_s
    fase = rnd.uniform(0, 0.003)
    T, t, prox_quadro, prox_amostra = 0.003, 0.0, fase, 0.0
    aceito = sv.centro_us
    fila = []                                   # (instante em que vale, alvo em rad)
    alvo, th, thd, saida = 0.0, 0.0, 0.0, 0.0
    alvo_atual = 0.0
    with open(arquivo, "w") as f:
        f.write("t_s,teste,cmd_us,ang_deg\n")
        for rot, dur, cmd in seg:
            t0 = t
            while t < t0 + dur:
                c = cmd(t - t0)
                if t >= prox_quadro:                                    # o servo lê o pulso
                    if abs(c - aceito) >= sv.zona_morta_us - 1e-9:
                        aceito = c
                    fila.append((t + sv.atraso_s, math.radians(sv.graus_por_us * (aceito - sv.centro_us))))
                    prox_quadro += T
                while fila and fila[0][0] <= t:
                    alvo_atual = fila.pop(0)[1]
                a = wn * wn * (alvo_atual - th) - 2 * wn * thd
                a = max(-amax, min(amax, a))
                thd = max(-wmax, min(wmax, thd + a * h))
                th += thd * h
                b = math.radians(sv.folga_graus) / 2                     # folga: a saída só anda quando a engrenagem encosta
                if th - saida > b:
                    saida = th - b
                elif saida - th > b:
                    saida = th + b
                if t >= prox_amostra:
                    m = math.degrees(saida) + rnd.gauss(0, ruido_graus)
                    m = round(m / encoder_graus) * encoder_graus
                    f.write(f"{t:.5f},{rot},{c:.2f},{m:.4f}\n")
                    prox_amostra += amostra
                t += h
