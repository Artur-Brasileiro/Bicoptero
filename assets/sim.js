/* Modelos do bicóptero — porte direto dos scripts Python em /simulacoes.
   Tudo em unidades SI, ângulos em radianos (exceto onde indicado).
   Hipóteses marcadas como "HIPÓTESE" ainda não foram medidas. */
"use strict";

const SIM = (() => {
  const DEG = Math.PI / 180;
  const G0 = 9.81;
  const KGFCM = 0.0980665;           // N·m por kgf·cm
  const RPM2W = 2 * Math.PI / 60;
  const AMP = 25 * DEG;              // curso de inclinação usado: ±25°

  /* ---------------- planta: gangorra (só arfagem), pivô no CG ---------------- */
  // HIPÓTESES até existir o CAD: massa 0,5 kg, inércia do corpo 1,2e-3 kg·m²,
  // parte que gira 2,0e-5 kg·m² por lado, amortecimento 2e-4 N·m·s/rad.
  function plant({ M = 0.5, H = 0.05, Ib = 1.2e-3, ImSingle = 2.0e-5, b = 2e-4 } = {}) {
    return { G: M * G0, H, Ib, Im2: 2 * ImSingle, b };
  }

  /* servo: atraso puro + 2ª ordem com amortecimento crítico + limites de velocidade e aceleração */
  function servo({ t60 = 0.05, loadFrac = 0.75, tau = 0.020, delay = 0.020, wmax = null } = {}) {
    const wnl = (Math.PI / 3) / t60;
    return { wmax: wmax ?? wnl * loadFrac, amax: wnl / 0.015, tau, delay };
  }

  function biquadCoef(fc, fs) {
    const K = Math.tan(Math.PI * fc / fs);
    const n = 1 / (1 + Math.SQRT2 * K + K * K);
    const b0 = K * K * n;
    return [b0, 2 * b0, b0, 2 * (K * K - 1) * n, (1 - Math.SQRT2 * K + K * K) * n];
  }

  const stepTest = { T: 1.5, ref: t => (t >= 0.05 ? 10 * DEG : 0), dist: () => 0 };
  function gustTest(gust = 0.02) {
    return { T: 3.0, ref: () => 0, dist: t => (t >= 0.2 && t < 1.7 ? gust : 0) };
  }

  /* Simula UMA trajetória. Controle tipo ArduPilot: P de ângulo → PID de taxa (I = Ki),
     giroscópio filtrado a 20 Hz, termo D filtrado a 20 Hz, laço a 400 Hz, servo a 333 Hz. */
  function simulate({ Kang, Kp, Ki, Kd, sv, pl, test, dt = 5e-4, record = 4, openLoop = null }) {
    const steps = Math.round(test.T / dt);
    const { G, H, Ib, Im2, b } = pl;
    const dsteps = Math.round(sv.delay / dt), L = dsteps + 1;
    const buf = new Float64Array(L); let bi = 0;
    const wn = 2.15 / sv.tau, amax = sv.amax, wmax = sv.wmax;
    const [gb0, gb1, gb2, ga1, ga2] = biquadCoef(20.0, 1 / dt);
    let x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    const dtc = 5 * dt, aD = dtc / (dtc + 1 / (2 * Math.PI * 20.0));
    let th = 0, q = 0, al = 0, ald = 0, integ = 0, ef = 0, efPrev = 0, uHold = 0, srvIn = 0;
    let iae = 0, maxabs = 0;
    const late = [];
    const out = { t: [], th: [], al: [] };
    for (let k = 0; k < steps; k++) {
      const t = k * dt, ref = test.ref(t), dist = test.dist(t);
      const qf = gb0 * q + gb1 * x1 + gb2 * x2 - ga1 * y1 - ga2 * y2;
      x2 = x1; x1 = q; y2 = y1; y1 = qf;
      if (k % 5 === 0) {                      // controladora a 400 Hz
        if (openLoop) { uHold = openLoop(t); }
        else {
          const e = Kang * (ref - th) - qf;
          integ = Math.min(0.5, Math.max(-0.5, integ + Ki * e * dtc));
          ef = ef + aD * (e - ef);
          const D = Kd * (ef - efPrev) / dtc; efPrev = ef;
          uHold = Math.min(1, Math.max(-1, Kp * e + integ + D)) * AMP;
        }
      }
      if (k % 6 === 0) srvIn = uHold;          // pulso do servo a 333 Hz
      buf[bi] = srvIn; bi = (bi + 1) % L; const cmd = buf[bi];   // atraso puro
      let a = wn * wn * (cmd - al) - 2 * wn * ald;
      a = Math.min(amax, Math.max(-amax, a));
      const aldNew = Math.min(wmax, Math.max(-wmax, ald + a * dt));
      const alpp = (aldNew - ald) / dt; ald = aldNew;
      al = al + ald * dt;
      if (Math.abs(al) > AMP) { al = Math.sign(al) * AMP; ald = 0; }
      // corpo: momento do empuxo inclinado − reação do servo (contraesterço) − amortecimento + rajada
      const thdd = (G * H * Math.sin(al) - Im2 * alpp - b * q + dist) / (Ib + Im2);
      q += thdd * dt; th += q * dt;
      const err = Math.abs(ref - th); iae += err * dt; maxabs = Math.max(maxabs, Math.abs(th));
      if (t > test.T - 0.4) late.push(th);
      if (record && k % record === 0) { out.t.push(t); out.th.push(th / DEG); out.al.push(al / DEG); }
    }
    const mean = late.reduce((s, v) => s + v, 0) / late.length;
    const sd = Math.sqrt(late.reduce((s, v) => s + (v - mean) ** 2, 0) / late.length);
    out.iae = iae / DEG;                       // graus·s
    out.stable = maxabs < 45 * DEG && sd < 0.5 * DEG && Number.isFinite(th);
    out.maxdev = maxabs / DEG;
    return out;
  }

  /* Busca em grade do "melhor PID" para um servo, exigindo estabilidade também com ganhos ×1,6. */
  function tune(sv, pl, gust = 0.02) {
    const KANG = [3, 4.5, 6, 9, 12];                     // mesma grade do Python
    const KP = []; for (let i = 0; i < 24; i++) KP.push(10 ** (-2.3 + 2.3 * i / 23));
    const KD = [0, 0.002, 0.005, 0.01, 0.02, 0.04];
    const gt = gustTest(gust);
    let best = null;
    for (const Kang of KANG) for (const Kp of KP) for (const Kd of KD) {
      const r1 = simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: stepTest, record: 0 });
      if (!r1.stable) continue;
      const r2 = simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: gt, record: 0 });
      if (!r2.stable) continue;
      const J = r1.iae + r2.iae;
      if (best && J >= best.J) continue;
      const m1 = simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: stepTest, record: 0 });
      if (!m1.stable) continue;
      const m2 = simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: gt, record: 0 });
      if (!m2.stable) continue;
      best = { Kang, Kp, Kd, J, iaeStep: r1.iae, iaeGust: r2.iae };
    }
    return best;
  }

  /* Mesma busca, na grade ampliada usada desde a v2.3 (cad/v4/conferir_v4.js): é a que a página usa,
     para o botão "Achar o melhor PID" dar os números da tabela da v4. */
  function tuneAmplo(sv, pl, gust = 0.02) {
    const KANG = [1.5, 2, 3, 4.5, 6, 9, 12, 15, 18], KP = [], KD = [0, 0.001, 0.002, 0.005, 0.01, 0.02];
    for (let i = 0; i < 61; i++) KP.push(10 ** (-3 + 3 * i / 60));
    const gt = gustTest(gust);
    let best = null;
    for (const Kang of KANG) for (const Kp of KP) for (const Kd of KD) {
      const r1 = simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: stepTest, record: 0 }); if (!r1.stable) continue;
      const r2 = simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: gt, record: 0 }); if (!r2.stable) continue;
      const J = r1.iae + r2.iae; if (best && J >= best.J) continue;
      const m1 = simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: stepTest, record: 0 }); if (!m1.stable) continue;
      const m2 = simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: gt, record: 0 }); if (!m2.stable) continue;
      best = { Kang, Kp, Kd, J, iaeStep: r1.iae, iaeGust: r2.iae, dev: r2.maxdev };
    }
    return best;
  }

  /* Planta da gangorra com os números do CAD v4 (cad/v4/conferir_v4.json): massa 773,3 g, braço do empuxo 50,6 mm,
     corpo sem a parte que gira Iyy − 2·Im = 2,10e-3 kg·m², parte que gira 2,85e-5 kg·m² por lado. */
  const V4 = { M: 0.7733, H: 0.0506, Ib: 0.0021003088098246097, ImSingle: 2.8495705180971844e-05 };

  /* ---------------- servo: dimensionamento v1 ---------------- */
  // HIPÓTESES: motor 30 g com CG 15 mm acima do eixo; hélice 30 mm acima do eixo;
  // suporte 8 g a 10 mm; sino 12 g (anel r = 13 mm); Ct = 0,10; empuxo máx. = 2× peso;
  // 1 mm de desalinhamento; atrito 0,005 N·m; servo chega à velocidade máx. em 15 ms.
  function servoLoad({ M = 0.5, propIn = 6, mProp = null, p = 2.0, stallKgfcm = 3.7, t60 = 0.05 }) {
    mProp = mProp ?? (propIn <= 6 ? 0.005 : 0.007);
    const D = propIn * 0.0254;
    const mMotor = 0.030, mBell = 0.012, rBell = 0.013, dMotor = 0.015, dProp = 0.030;
    const Im = mMotor * dMotor ** 2 + mMotor * (3 * 0.014 ** 2 + 0.020 ** 2) / 12
             + mProp * D ** 2 / 24 + mProp * dProp ** 2 + 0.008 * 0.010 ** 2;
    const Ispin = mProp * D ** 2 / 12 + mBell * rBell ** 2;
    const Tmax = M * G0;                                      // por motor: 2× o empuxo de pairado
    const nMax = Math.sqrt(Tmax / (0.10 * 1.2 * D ** 4));
    const OmMax = 2 * Math.PI * nMax;
    const other = 0.001 * Tmax + 0.005 + (mMotor * dMotor + mProp * dProp) * G0 * Math.sin(AMP);
    const wnl = (Math.PI / 3) / t60;
    const acc = Im * wnl / 0.015, gyro = Ispin * OmMax * p;
    const peak = acc + gyro + other, stall = stallKgfcm * KGFCM;
    return {
      Im, acc: acc / KGFCM, gyro: gyro / KGFCM, other: other / KGFCM, peak: peak / KGFCM,
      margin: stall / peak, speedLeft: Math.max(0, 1 - peak / stall), rpmMax: nMax * 60
    };
  }

  /* ---------------- propulsão: modelo de motor CC validado contra tabelas T-Motor ---------------- */
  // Coeficientes tirados das tabelas de bancada (ver /simulacoes/propulsao.py).
  const PROPS = {
    "5in": { name: "5\" (T5147-3)", kT: 1.691e-6, kQ: 2.520e-8, D: 5.1, m: 4.5e-3, struct: 90, note: "só 2 linhas publicadas; resistência do motor estimada" },
    "6in": { name: "6\" (T6143-3)", kT: 2.623e-6, kQ: 3.198e-8, D: 6.1, m: 5.5e-3, struct: 105 },
    "7in": { name: "7\" (HQ 7x4x3)", kT: 5.094e-6, kQ: 6.974e-8, D: 7.0, m: 7.5e-3, struct: 120 }
  };
  const MOTORS = {
    "F60 PRO V 1750KV": { KV: 1750, R: 0.055, I0: 1.00, m: 34.3, bell: [0.4 * 34.3e-3, 0.0125], note: "resistência estimada" },
    "XING2 2506 1500KV": { KV: 1500, R: 0.07488, I0: 1.2, m: 38.2, bell: [0.4 * 38.2e-3, 0.0145], note: "corrente em vazio estimada" },
    "F90 1500KV": { KV: 1500, R: 0.062, I0: 1.20, m: 46.7, bell: [0.4 * 46.7e-3, 0.015] },
    "F90 1300KV": { KV: 1300, R: 0.076, I0: 0.95, m: 46.6, bell: [0.4 * 46.6e-3, 0.015] }
  };
  const BATTS = {
    "3S 2200 shorty (145 g)": { S: 3, Ah: 2.2, m: 145 },
    "3S 2200 (183 g)": { S: 3, Ah: 2.2, m: 183 },
    "4S 1100 (146 g)": { S: 4, Ah: 1.1, m: 146 },
    "4S 1500 (183 g)": { S: 4, Ah: 1.5, m: 183 }
  };
  const ETA_ESC = 0.95, KEFF = 0.775, P_AVI = 5.0;
  const FIXED = 12 + 15 + 2 + 10 + 20 + 40;   // controladora, ESC, receptor, BEC, fios (estimativas) + 2 servos de 20 g

  function atThrust(mot, prop, TN) {
    const Kv = mot.KV * RPM2W, w = Math.sqrt(TN / prop.kT);
    const Im = mot.I0 + prop.kQ * w * w * Kv;
    const Vm = w / Kv + Im * mot.R;
    return { w, Im, Vm, Pb: Vm * Im / ETA_ESC };
  }
  function atVoltage(mot, prop, Vm) {
    const Kv = mot.KV * RPM2W, a = mot.R * prop.kQ * Kv * Kv, c = -Kv * (Vm - mot.R * mot.I0);
    const w = (-1 + Math.sqrt(1 - 4 * a * c)) / (2 * a);
    const Im = mot.I0 + prop.kQ * w * w * Kv;
    return { w, Im, T: prop.kT * w * w };
  }
  function propulsion(propKey, motorKey, battKey) {
    const prop = PROPS[propKey], mot = MOTORS[motorKey], bat = BATTS[battKey];
    const D = prop.D * 0.0254;
    const J = prop.m * D * D / 12 + mot.bell[0] * mot.bell[1] ** 2;
    const auw = FIXED + prop.struct + 2 * (mot.m + prop.m * 1000) + bat.m;
    const Th = auw / 1000 * G0 / 2;
    const h = atThrust(mot, prop, Th);
    const Vnom = 3.7 * bat.S, Vend = 3.5 * bat.S;
    const duty = h.Vm / (0.97 * Vnom);
    const Ptot = 2 * h.Pb + P_AVI;
    const tMin = 0.8 * bat.Ah * Vnom / Ptot * 60;
    const mx = atVoltage(mot, prop, KEFF * Vend);
    const TW = 2 * mx.T / (auw / 1000 * G0);
    const Kt = 1 / (mot.KV * RPM2W);
    const tauM = J / (Kt * Kt / mot.R + 2 * prop.kQ * h.w);
    const gyro = J * h.w * 2.0 / KGFCM;
    const span = 2 * (D / 2 + 0.015 + 0.030) + D;
    return {
      auw, maxPerMotor: mx.T / G0 * 1000, TW, hoverPct: 100 * duty, rpmHover: h.w / RPM2W,
      Pw: Ptot, gW: auw / Ptot, tMin, gyro, tauMs: 1000 * tauM, spanCm: 100 * span
    };
  }

  /* contraesterço: zero de fase não mínima */
  function nmpZero(pl) { return Math.sqrt(pl.G * pl.H / pl.Im2); }

  return { DEG, AMP, plant, servo, simulate, tune, tuneAmplo, V4, stepTest, gustTest, servoLoad, propulsion, PROPS, MOTORS, BATTS, nmpZero };
})();

if (typeof module !== "undefined") module.exports = SIM;
