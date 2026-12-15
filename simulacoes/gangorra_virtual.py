"""Gangorra virtual: eixo de arfagem do bicóptero com servo, contraesterço e PID tipo ArduPilot.

Reproduz a simulação de 14/12/2026. Uso:  python gangorra_virtual.py
Requer numpy (e matplotlib, só para a figura).

HIPÓTESES (até existir o CAD e a medição do servo): corpo de 0,5 kg, pivô no CG, empuxo total = peso;
inércia do corpo 1,2e-3 kg·m²; parte que gira 2,0e-5 kg·m² por lado; servo = atraso puro + 2ª ordem
(τ = 20 ms) com limites de velocidade (catálogo × fator de carga) e de aceleração.
"""
import numpy as np

DEG = np.pi / 180
AMP = 25 * DEG  # curso de inclinação usado: ±25°


def plant(H=0.05, Ib=1.2e-3, Im_single=2.0e-5, M=0.5, b=2e-4):
    return dict(G=M * 9.81, H=H, Ib=Ib, Im2=2 * Im_single, b=b)


def servo(name, t60_nl, load_frac, tau, delay):
    w_nl = (np.pi / 3) / t60_nl
    return dict(name=name, wmax=w_nl * load_frac, amax=w_nl / 0.015, tau=tau, delay=delay)


def biquad_coef(fc, fs):
    K = np.tan(np.pi * fc / fs); n = 1 / (1 + np.sqrt(2) * K + K * K)
    b0 = K * K * n
    return b0, 2 * b0, b0, 2 * (K * K - 1) * n, (1 - np.sqrt(2) * K + K * K) * n


def simulate(Kang, Kp, Ki, Kd, sv, pl, test, dt=5e-4, store_idx=None, open_loop_cmd=None):
    """Simula várias combinações de ganhos de uma vez (vetores)."""
    Kang, Kp, Ki, Kd = [np.atleast_1d(np.asarray(x, float)) for x in (Kang, Kp, Ki, Kd)]
    n = max(Kang.size, Kp.size, Ki.size, Kd.size)
    steps = int(round(test["T"] / dt))
    G, H, Ib, Im2, b = pl["G"], pl["H"], pl["Ib"], pl["Im2"], pl["b"]
    dsteps = int(round(sv["delay"] / dt)); L = dsteps + 1; buf = np.zeros((L, n)); bi = 0
    wn = 2.15 / sv["tau"]; amax, wmax = sv["amax"], sv["wmax"]
    gb0, gb1, gb2, ga1, ga2 = biquad_coef(20.0, 1 / dt)        # filtro do giroscópio 20 Hz
    x1 = x2 = y1 = y2 = np.zeros(n)
    dtc = 5 * dt; aD = dtc / (dtc + 1 / (2 * np.pi * 20.0))     # filtro do termo D 20 Hz
    th = np.zeros(n); q = np.zeros(n); al = np.zeros(n); ald = np.zeros(n)
    integ = np.zeros(n); ef = np.zeros(n); ef_prev = np.zeros(n); u_hold = np.zeros(n); srv_in = np.zeros(n)
    iae = np.zeros(n); maxabs = np.zeros(n); late = []
    rec = [] if store_idx is not None else None
    for k in range(steps):
        t = k * dt; ref = test["ref"](t); dist = test["dist"](t)
        qf = gb0 * q + gb1 * x1 + gb2 * x2 - ga1 * y1 - ga2 * y2; x2, x1 = x1, q; y2, y1 = y1, qf
        if k % 5 == 0:                                         # controladora a 400 Hz
            if open_loop_cmd is not None:
                u_hold = np.full(n, open_loop_cmd(t))
            else:
                e = Kang * (ref - th) - qf
                integ = np.clip(integ + Ki * e * dtc, -0.5, 0.5)
                ef = ef + aD * (e - ef); D = Kd * (ef - ef_prev) / dtc; ef_prev = ef.copy()
                u_hold = np.clip(Kp * e + integ + D, -1, 1) * AMP
        if k % 6 == 0:
            srv_in = u_hold                                    # servo recebe pulso a 333 Hz
        buf[bi] = srv_in; bi = (bi + 1) % L; cmd = buf[bi]       # atraso puro do servo
        a = np.clip(wn * wn * (cmd - al) - 2 * wn * ald, -amax, amax)
        ald_new = np.clip(ald + a * dt, -wmax, wmax); alpp = (ald_new - ald) / dt; ald = ald_new
        al = al + ald * dt
        hit = np.abs(al) > AMP; al = np.clip(al, -AMP, AMP); ald = np.where(hit, 0.0, ald)
        thdd = (G * H * np.sin(al) - Im2 * alpp - b * q + dist) / (Ib + Im2)   # reação do servo = -Im2*alpp
        q = q + thdd * dt; th = th + q * dt
        iae += np.abs(ref - th) * dt; maxabs = np.maximum(maxabs, np.abs(th))
        if t > test["T"] - 0.4:
            late.append(th.copy())
        if rec is not None and k % 4 == 0:
            rec.append((t, th[store_idx].copy(), al[store_idx].copy()))
    osc = np.std(np.array(late), axis=0)
    stable = (maxabs < 45 * DEG) & (osc < 0.5 * DEG) & np.isfinite(th)
    return dict(iae=iae / DEG, stable=stable, rec=rec)


step_test = dict(T=1.5, ref=lambda t: 10 * DEG if t >= 0.05 else 0.0, dist=lambda t: 0.0)
GUST = 0.02  # N·m, "ventilador"
gust_test = dict(T=3.0, ref=lambda t: 0.0, dist=lambda t: GUST if 0.2 <= t < 1.7 else 0.0)

KANG, KP, KD = np.meshgrid([3.0, 4.5, 6.0, 9.0, 12.0], np.logspace(-2.3, 0, 24), [0, .002, .005, .01, .02, .04], indexing="ij")
KANG, KP, KD = KANG.ravel(), KP.ravel(), KD.ravel()


def tune(sv, pl, margin=1.6):
    """Melhor PID da grade (Ki = Kp), estável também com ganhos de taxa ×1,6."""
    r1 = simulate(KANG, KP, KP, KD, sv, pl, step_test); r2 = simulate(KANG, KP, KP, KD, sv, pl, gust_test)
    m1 = simulate(KANG, margin * KP, margin * KP, margin * KD, sv, pl, step_test)
    m2 = simulate(KANG, margin * KP, margin * KP, margin * KD, sv, pl, gust_test)
    ok = r1["stable"] & r2["stable"] & m1["stable"] & m2["stable"]
    J = np.where(ok, r1["iae"] + r2["iae"], np.inf); i = int(np.argmin(J))
    return dict(J=J[i], iae_step=r1["iae"][i], iae_gust=r2["iae"][i], Kang=KANG[i], Kp=KP[i], Kd=KD[i])


if __name__ == "__main__":
    pl0 = plant()
    print("Contraesterço (comando de 5°, sem controle):")
    for H in (0.025, 0.05, 0.10):
        p = plant(H=H); z = np.sqrt(p["G"] * p["H"] / p["Im2"])
        r = simulate(0, 0, 0, 0, servo("DS215MG", 0.05, 0.75, 0.020, 0.0), p,
                     dict(T=0.08, ref=lambda t: 0.0, dist=lambda t: 0.0), dt=1e-4, store_idx=[0],
                     open_loop_cmd=lambda t: 5 * DEG if t >= 0.005 else 0.0)
        thh = np.array([x[1][0] for x in r["rec"]]) / DEG
        print(f"  H = {H*100:.1f} cm: zero {z:.0f} rad/s ({z/2/np.pi:.1f} Hz), recuo máximo {thh.min():.3f}°")

    print("\nMelhor PID por servo e atraso (τ = 20 ms). IAE em graus·s:")
    for name, t60, lf in [("DS215MG", 0.05, 0.75), ("X12-508", 0.07, 0.85)]:
        for d in (0.005, 0.010, 0.020, 0.030, 0.040):
            r = tune(servo(name, t60, lf, 0.020, d), pl0)
            print(f"  {name:8s} atraso {d*1000:3.0f} ms: IAE {r['J']:.2f}  (Kang {r['Kang']:.1f}, Kp=Ki {r['Kp']:.3f}, Kd {r['Kd']:.3f})")
    r = tune(servo("DS215MG", 0.05, 0.75, 0.033, 0.030), pl0)
    print(f"  servo da literatura (30 ms + τ 33 ms): IAE {r['J']:.2f}")
