"""Física do bicóptero v4 para o simulador do próprio ArduPilot (SITL, protocolo JSON).

O ArduPilot (firmware de verdade, ArduCopter 4.7.3) manda os PWM das saídas a cada passo; este programa responde com
o estado do drone (giroscópio, acelerômetro, posição, velocidade, atitude). É o mesmo modelo de corpo rígido de
assets/sim3d.js, agora com a translação nos 3 eixos e o chão:

- massa, centro de gravidade e inércias: cad/v4/saida/massas_v4.json (v4 corrigida);
- empuxo e torque da hélice: APC 8x3.8 SF (UIUC, proxy da Gemfan F8041), ar de Uberlândia 1,067 kg/m³ (como
  cad/v4/v4_para_sim.js), menos a perda da sombra alta (3,9 %, cad/analises/aero_propulsao_v4.json);
- motor T-Motor F90 1500KV (R = 62 mΩ, ficha) como motor CC; bateria 4S com resistência interna (ESTIMATIVA);
- servo: atraso puro + 2ª ordem + limites de velocidade e aceleração, pulso a 333 Hz (o mesmo da gangorra);
- reação do servo (contraesterço), giroscópio e torque de reação das hélices, deslocamento do CG pela parte que gira.

Saídas do ArduPilot usadas (as mesmas da controladora real, ver sitl/v4.parm): SERVO1 = motor esquerdo (73),
SERVO3 = motor direito (74), SERVO5 = inclinação esquerda (75), SERVO6 = inclinação direita (76).
Convenção física: inclinação positiva do ArduPilot (PWM acima de 1500) = pedido de nariz para cima = empuxo
inclinado para trás. Curso: ±250 µs = ±25° (ESTIMATIVA de 10 µs/°, a calibrar com o encoder).
"""
import json, math, os, random, socket, struct, sys, time
from collections import deque

G0 = 9.81
DEG = math.pi / 180
KGFCM = 0.0980665
RAIZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


def planta_v4(helice_pas=2):
    m = json.load(open(os.path.join(RAIZ, "cad", "v4", "saida", "massas_v4.json")))
    ap = json.load(open(os.path.join(RAIZ, "cad", "analises", "aero_propulsao_v4.json")))
    rho, D, CT, CP = 1.067, 8 * 0.0254, 0.1143, 0.0481
    kT = CT * rho * D ** 4 / (4 * math.pi ** 2)
    kQ = CP * rho * D ** 5 / (8 * math.pi ** 3)
    m_hel = m["parametros"]["helice_m"] / 1000 if helice_pas == 2 else 0.0116
    J = m_hel * D ** 2 / 12 + 0.4 * 0.0467 * 0.0167 ** 2          # ESTIMATIVA (igual a v4_para_sim.js)
    perda = ap["sombra_alto"]["perda_pct"]
    pq = m["parte_que_gira"]
    I = m["I_cg_kgm2"]
    return dict(
        M=m["massa_total_g"] / 1000, Ix=I["Ixx_rolagem"], Iy=I["Iyy_arfagem"], Iz=I["Izz_guinada"],
        by=m["y_motor_mm"] / 1000, he=m["H_eixo_mm"] / 1000,
        mr=pq["massa_g"] / 1000, dr=pq["cg_acima_do_eixo_mm"] / 1000,
        Im=pq["Im_eixo_kgm2"] if helice_pas == 2 else pq["Im_eixo_kgm2_helice_3_pas"],
        kT=kT * (1 - perda / 100), kQ=kQ, J=J, KV=1500 * 2 * math.pi / 60, Rm=0.062,
        Voc=15.2, Rbat=0.065,             # 4S a meia carga; resistência do pacote + fios (ESTIMATIVA)
        b=2e-4, CdA=(0.014, 0.030, 0.050), rho=rho, perda_pct=perda,
    )


class Servo:
    """Atraso puro + 2ª ordem (ζ = 1, wn = 2,15/τ) + limites, amostrado a 333 Hz (mesmo modelo de sim3d.js)."""

    def __init__(self, h, atraso, tau, t60=0.05, carga=0.75, amp=25 * DEG):
        wnl = (math.pi / 3) / t60
        self.wmax, self.amax, self.wn, self.amp = wnl * carga, wnl / 0.015, 2.15 / tau, amp
        self.buf = deque([0.0] * (int(round(atraso / h)) + 1))
        self.d = self.dd = self.acc = 0.0

    def passo(self, cmd, h):
        self.buf.append(cmd)
        c = self.buf.popleft()
        a = self.wn * self.wn * (c - self.d) - 2 * self.wn * self.dd
        a = max(-self.amax, min(self.amax, a))
        nd = max(-self.wmax, min(self.wmax, self.dd + a * h))
        self.acc = (nd - self.dd) / h
        self.dd = nd
        self.d += nd * h
        if abs(self.d) > self.amp:
            self.d, self.dd = math.copysign(self.amp, self.d), 0.0


class BicopteroV4:
    def __init__(self, h=0.0005, atraso=0.020, tau=0.020, helice_pas=2, seed=1):
        self.p = planta_v4(helice_pas)
        self.h = h
        self.atraso, self.tau = atraso, tau
        self.rng = random.Random(seed)
        self.reset()

    def reset(self):
        P = self.p
        self.t = 0.0
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.w = [0.0, 0.0, 0.0]
        self.pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.wm = [0.0, 0.0]                     # rotação dos motores (rad/s): esquerdo, direito
        self.wmd = [0.0, 0.0]
        self.sv = [Servo(self.h, self.atraso, self.tau), Servo(self.h, self.atraso, self.tau)]
        self.hold = [0.0, 0.0]
        self.t_servo = 0.0
        self.turb = [0.0, 0.0, 0.0]
        self.turb_sigma, self.turb_fc = 0.0, 2.0
        self.ext = [0.0, 0.0, 0.0]
        self.ext_ate = -1.0
        self.acc_b = [0.0, 0.0, -G0]
        self.I_bat = 0.0
        self.V = P["Voc"]
        self.tauS = 0.0
        self.no_chao = True

    # ---- ajudas
    def euler(self):
        w, x, y, z = self.q
        phi = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        th = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        psi = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return phi, th, psi

    def rot(self):  # corpo -> NED
        w, x, y, z = self.q
        return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]

    def passo(self, pwm):
        """Um passo de h segundos. pwm: lista com as 16 saídas (µs)."""
        P, h = self.p, self.h
        # --- servos: inclinação positiva do ArduPilot = nariz para cima = empuxo para trás (δ < 0)
        if self.t >= self.t_servo:
            for i, ch in enumerate((4, 5)):
                u = 0.0 if pwm[ch] < 900 else max(-1.0, min(1.0, (pwm[ch] - 1500) / 250.0))
                self.hold[i] = -u * 25 * DEG
            self.t_servo += 0.003
        for i in range(2):
            self.sv[i].passo(self.hold[i], h)
        dL, dR = self.sv[0].d, self.sv[1].d
        ddL, ddR = self.sv[0].acc, self.sv[1].acc
        # --- motores (motor CC + bateria com resistência interna)
        xs = [0.0 if pwm[ch] < 900 else max(0.0, min(1.0, (pwm[ch] - 1000) / 1000.0)) for ch in (0, 2)]
        KV, Rm = P["KV"], P["Rm"]
        V = P["Voc"] - P["Rbat"] * self.I_bat
        I_tot = 0.0
        for i in range(2):
            I = max(0.0, (V * xs[i] - self.wm[i] / KV) / Rm)
            I_tot += I * xs[i]                                     # corrente do lado da bateria (ESC ideal)
            wd = (I / KV - P["kQ"] * self.wm[i] ** 2) / P["J"]
            self.wmd[i] = wd
            self.wm[i] = max(0.0, self.wm[i] + wd * h)
        self.I_bat, self.V = I_tot, V
        wL, wR = self.wm
        wdL, wdR = self.wmd
        kT, kQ, J = P["kT"], P["kQ"], P["J"]
        TL, TR, QL, QR = kT * wL * wL, kT * wR * wR, kQ * wL * wL, kQ * wR * wR
        sLd, cLd, sRd, cRd = math.sin(dL), math.cos(dL), math.sin(dR), math.cos(dR)
        M, by, he, mr, dr, Im = P["M"], P["by"], P["he"], P["mr"], P["dr"], P["Im"]
        k = 2 * mr * dr / M
        cx, cz = 0.5 * k * (sLd + sRd), 0.5 * k * ((1 - cLd) + (1 - cRd))
        rxL, ryL, rzL, rxR, ryR, rzR = -cx, -by, -he - cz, -cx, by, -he - cz
        FxL, FzL, FxR, FzR = TL * sLd, -TL * cLd, TR * sRd, -TR * cRd
        Mx = ryL * FzL + ryR * FzR
        My = (rzL * FxL - rxL * FzL) + (rzR * FxR - rxR * FzR)
        Mz = -ryL * FxL - ryR * FxR
        My += Im * (ddL + ddR)
        sL, sR = 1, -1
        Mx -= sL * (QL + J * wdL) * sLd + sR * (QR + J * wdR) * sRd
        Mz -= sL * (QL + J * wdL) * (-cLd) + sR * (QR + J * wdR) * (-cRd)
        hx = J * (sL * wL * sLd + sR * wR * sRd)
        hz = -J * (sL * wL * cLd + sR * wR * cRd)
        dLd, dRd = self.sv[0].dd, self.sv[1].dd
        Mx -= J * (sL * wL * dLd * cLd + sR * wR * dRd * cRd)
        Mz -= J * (sL * wL * dLd * sLd + sR * wR * dRd * sRd)
        p, q, r = self.w
        R = self.rot()
        gb = [R[2][0] * G0, R[2][1] * G0, R[2][2] * G0]           # gravidade no corpo
        gyL = J * sL * wL * (r * sLd + p * cLd)
        self.tauS = abs(Im * ddL - gyL - mr * dr * (gb[2] * sLd + gb[0] * cLd))
        # --- perturbações
        if self.turb_sigma > 0:
            aT = h / (h + 1 / (2 * math.pi * self.turb_fc))
            sig = self.turb_sigma * math.sqrt((2 - aT) / aT)
            for a in range(3):
                self.turb[a] += aT * (sig * self.rng.gauss(0, 1) - self.turb[a])
        ext = self.ext if self.t < self.ext_ate else (0.0, 0.0, 0.0)
        Mx += ext[0] + self.turb[0] - P["b"] * p
        My += ext[1] + self.turb[1] - P["b"] * q
        Mz += ext[2] + self.turb[2] - P["b"] * r
        # --- forças no corpo (empuxo + arrasto)
        vb = [R[0][j] * self.vel[0] + R[1][j] * self.vel[1] + R[2][j] * self.vel[2] for j in range(3)]
        drag = [-0.5 * P["rho"] * P["CdA"][j] * abs(vb[j]) * vb[j] for j in range(3)]
        Fb = [FxL + FxR + drag[0], drag[1], FzL + FzR + drag[2]]
        an = [(R[i][0] * Fb[0] + R[i][1] * Fb[1] + R[i][2] * Fb[2]) / M for i in range(3)]
        an[2] += G0
        # --- chão (z para baixo; o chão é z = 0): no chão, parado e nivelado até o empuxo vencer o peso
        if self.pos[2] >= 0.0 and an[2] >= 0.0:
            self.no_chao = True
            self.pos[2], self.vel = 0.0, [0.0, 0.0, 0.0]
            _, _, psi = self.euler()
            self.q = [math.cos(psi / 2), 0.0, 0.0, math.sin(psi / 2)]
            self.w = [0.0, 0.0, 0.0]
            R = self.rot()
            self.acc_b = [-R[2][0] * G0, -R[2][1] * G0, -R[2][2] * G0]
            self.t += h
            return
        self.no_chao = False
        self.acc_b = [Fb[0] / M, Fb[1] / M, Fb[2] / M]
        for i in range(3):
            self.vel[i] += an[i] * h
            self.pos[i] += self.vel[i] * h
        # --- rotação: I ω̇ = M − ω × (I ω + h)
        Ix, Iy, Iz = P["Ix"], P["Iy"], P["Iz"]
        Lx, Ly, Lz = Ix * p + hx, Iy * q, Iz * r + hz
        p += (Mx - (q * Lz - r * Ly)) / Ix * h
        q += (My - (r * Lx - p * Lz)) / Iy * h
        r += (Mz - (p * Ly - q * Lx)) / Iz * h
        self.w = [p, q, r]
        w, x, y, z = self.q
        w, x, y, z = (w + 0.5 * (-x * p - y * q - z * r) * h, x + 0.5 * (w * p + y * r - z * q) * h,
                      y + 0.5 * (w * q - x * r + z * p) * h, z + 0.5 * (w * r + x * q - y * p) * h)
        n = math.sqrt(w * w + x * x + y * y + z * z)
        self.q = [w / n, x / n, y / n, z / n]
        self.t += h


def servidor(args):
    """Laço do protocolo JSON do ArduPilot (porta 9002) + porta de comandos (9010) + registro em CSV."""
    sim = BicopteroV4(atraso=args["atraso"], tau=args["tau"], helice_pas=args["pas"], seed=args["seed"])
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 9002))
    s.settimeout(30.0)
    c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    c.bind(("127.0.0.1", 9010))
    c.setblocking(False)
    log = open(args["log"], "w", buffering=1 << 20)
    log.write("t,chao,roll,pitch,yaw,p,q,r,x,y,z,vz,dL,dR,cmdL,cmdR,TL,TR,rpmL,rpmR,tauS_kgfcm,V,I,"
              "pwm1,pwm3,pwm5,pwm6,Mx_ext,My_ext,Mz_ext,marca\n")
    ultimo_quadro, n_quadro, marca = None, 0, ""
    tauS_max = 0.0
    print("fisica_v4: esperando o ArduPilot na porta 9002", flush=True)
    while True:
        try:
            dado, end = s.recvfrom(1024)
        except socket.timeout:
            print("fisica_v4: 30 s sem o ArduPilot, saindo", flush=True)
            break
        if len(dado) == 40:
            magic, fr, fc = struct.unpack_from("<HHI", dado)
            pwm = struct.unpack_from("<16H", dado, 8)
        elif len(dado) == 72:
            magic, fr, fc = struct.unpack_from("<HHI", dado)
            pwm = struct.unpack_from("<32H", dado, 8)
        else:
            continue
        if ultimo_quadro is not None and fc < ultimo_quadro:
            sim.reset()
        if ultimo_quadro is not None and fc == ultimo_quadro:
            pass
        else:
            dt = 1.0 / max(fr, 1)
            nsub = max(1, int(round(dt / 0.0005)))
            if abs(sim.h - dt / nsub) > 1e-9:
                sim.h = dt / nsub
                sim.sv = [Servo(sim.h, sim.atraso, sim.tau), Servo(sim.h, sim.atraso, sim.tau)]
            for _ in range(nsub):
                sim.passo(pwm)
                tauS_max = max(tauS_max, sim.tauS)
        ultimo_quadro = fc
        # comandos de teste (rajada, turbulência, marcas no registro)
        try:
            while True:
                msg = json.loads(c.recv(4096).decode())
                if "torque" in msg:
                    sim.ext = msg["torque"]
                    sim.ext_ate = sim.t + msg.get("dur", 1.5)
                if "turb" in msg:
                    sim.turb_sigma = msg["turb"]
                    sim.rng.seed(msg.get("seed", 1))
                if "marca" in msg:
                    marca = msg["marca"]
        except (BlockingIOError, ValueError):
            pass
        phi, th, psi = sim.euler()
        resp = {"timestamp": sim.t,
                "imu": {"gyro": sim.w, "accel_body": sim.acc_b},
                "position": sim.pos, "velocity": sim.vel, "quaternion": sim.q,
                "battery": {"voltage": sim.V, "current": sim.I_bat}}
        s.sendto(("\n" + json.dumps(resp) + "\n").encode(), end)
        n_quadro += 1
        if n_quadro % 4 == 0:
            ext = sim.ext if sim.t < sim.ext_ate else (0, 0, 0)
            log.write(f"{sim.t:.4f},{int(sim.no_chao)},{phi/DEG:.3f},{th/DEG:.3f},{psi/DEG:.3f},"
                      f"{sim.w[0]/DEG:.2f},{sim.w[1]/DEG:.2f},{sim.w[2]/DEG:.2f},"
                      f"{sim.pos[0]:.3f},{sim.pos[1]:.3f},{sim.pos[2]:.3f},{sim.vel[2]:.3f},"
                      f"{sim.sv[0].d/DEG:.2f},{sim.sv[1].d/DEG:.2f},{sim.hold[0]/DEG:.2f},{sim.hold[1]/DEG:.2f},"
                      f"{sim.p['kT']*sim.wm[0]**2:.3f},{sim.p['kT']*sim.wm[1]**2:.3f},"
                      f"{sim.wm[0]*60/2/math.pi:.0f},{sim.wm[1]*60/2/math.pi:.0f},{tauS_max/KGFCM:.3f},"
                      f"{sim.V:.2f},{sim.I_bat:.2f},{pwm[0]},{pwm[2]},{pwm[4]},{pwm[5]},"
                      f"{ext[0]},{ext[1]},{ext[2]},{marca}\n")
            tauS_max = 0.0
    log.close()


if __name__ == "__main__":
    a = dict(atraso=0.020, tau=0.020, pas=2, seed=1, log="fisica_v4.csv")
    for arg in sys.argv[1:]:
        k, v = arg.split("=")
        a[k] = type(a[k])(v)
    servidor(a)
