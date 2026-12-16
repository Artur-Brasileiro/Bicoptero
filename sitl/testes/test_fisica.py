"""Testes da física do SITL (sem o ArduPilot): equilíbrio no pairado, sentidos do misturador e contraesterço."""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from fisica_v4 import BicopteroV4, DEG

falhas = []


def confere(nome, ok, info):
    print(("ok   " if ok else "FALHA ") + nome + ": " + info)
    if not ok:
        falhas.append(nome)


def pwm_pairado(sim):
    """Acelerador que segura o peso (busca por bisseção no regime permanente de um motor)."""
    lo, hi = 1000.0, 2000.0
    P = sim.p
    for _ in range(40):
        mid = (lo + hi) / 2
        x = (mid - 1000) / 1000
        # regime: V x = w/KV + R kQ w² KV, com V = Voc − Rbat·I_bat
        w = 0.0
        for _ in range(60):
            I = P["kQ"] * w * w * P["KV"]
            V = P["Voc"] - P["Rbat"] * 2 * I * x
            a, b, c = P["Rm"] * P["kQ"] * P["KV"], 1 / P["KV"], -V * x
            w = (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)
        T = P["kT"] * w * w
        if 2 * T > P["M"] * 9.81:
            hi = mid
        else:
            lo = mid
    return mid, w


def no_ar(sim, pwm_m, w):
    sim.pos[2] = -5.0
    sim.wm = [w, w]
    sim.no_chao = False
    return [pwm_m, 0, pwm_m, 0, 1500, 1500] + [0] * 10


# 1. pairado: rotação igual à do modelo de propulsão (8267 rpm com a perda alta) e o drone fica parado
sim = BicopteroV4(atraso=0.020, tau=0.020)
pm, w = pwm_pairado(sim)
rpm = w * 60 / 2 / math.pi
confere("rotação de pairado", abs(rpm - 8267) / 8267 < 0.01, f"{rpm:.0f} rpm (aero_propulsao_v4: 8267), PWM {pm:.0f}")
pwm = no_ar(sim, pm, w)
for _ in range(2000):          # 1 s
    sim.passo(pwm)
phi, th, psi = sim.euler()
confere("pairado parado", abs(sim.vel[2]) < 0.05 and abs(th) < 0.5 * DEG and abs(phi) < 0.5 * DEG,
        f"vz {sim.vel[2]:+.3f} m/s, arfagem {th/DEG:+.3f}°, rolagem {phi/DEG:+.3f}° em 1 s")

# 2. sentidos: inclinação positiva do ArduPilot (PWM > 1500) = nariz para cima
sim = BicopteroV4(atraso=0.005, tau=0.020)
pwm = no_ar(sim, pm, w)
pwm[4] = pwm[5] = 1550                          # +0,2 = 5° para trás
for _ in range(400):                            # 0,2 s
    sim.passo(pwm)
th = sim.euler()[1]
confere("PWM de inclinação > 1500 levanta o nariz", th > 0, f"arfagem {th/DEG:+.2f}° em 0,2 s")
# rolagem: motor esquerdo mais forte = asa esquerda sobe = rolagem positiva (asa direita para baixo)
sim = BicopteroV4()
pwm = no_ar(sim, pm, w)
pwm[0] = pm + 30
for _ in range(400):
    sim.passo(pwm)
confere("motor esquerdo mais forte rola para a direita", sim.euler()[0] > 0, f"rolagem {sim.euler()[0]/DEG:+.2f}°")
# guinada: esquerdo para a frente (PWM < 1500) e direito para trás (PWM > 1500) = nariz para a direita
sim = BicopteroV4(atraso=0.005)
pwm = no_ar(sim, pm, w)
pwm[4], pwm[5] = 1450, 1550
for _ in range(400):
    sim.passo(pwm)
confere("inclinação diferencial gira o nariz para a direita", sim.euler()[2] > 0, f"guinada {sim.euler()[2]/DEG:+.2f}°")

# 3. contraesterço: ao inclinar para levantar o nariz, ele primeiro desce um pouco (mesma ordem da gangorra, −0,05°)
sim = BicopteroV4(atraso=0.005, tau=0.020)
pwm = no_ar(sim, pm, w)
pwm[4] = pwm[5] = 1550
th_min = 0.0
for _ in range(200):                            # 0,1 s
    sim.passo(pwm)
    th_min = min(th_min, sim.euler()[1])
confere("contraesterço", -0.2 * DEG < th_min < -0.01 * DEG, f"recuo {th_min/DEG:+.3f}° (gangorra v4: −0,053° para 5°)")

print("FALHAS: " + (", ".join(falhas) if falhas else "nenhuma"))
sys.exit(1 if falhas else 0)
