/* Simulação de 3 eixos do bicóptero (corpo rígido, 6 graus de liberdade).
   Mesmo controle e mesmo modelo de servo da gangorra virtual (assets/sim.js), agora com
   rolagem pelos motores, arfagem e guinada pelos servos, dinâmica dos motores, efeito giroscópio,
   torque de reação das hélices e contraesterço.
   Eixos do corpo (padrão de aviação, FRD): X para a frente, Y para a direita, Z para baixo.
   Ângulos: rolagem positiva = asa direita para baixo; arfagem positiva = nariz para cima;
   guinada positiva = nariz para a direita. Inclinação do rotor positiva = empuxo para a frente.
   Unidades SI. Hipóteses marcadas como HIPÓTESE ou ESTIMATIVA. */
"use strict";

const SIM3 = (() => {
  const DEG = Math.PI / 180, G0 = 9.81, AMP = 25 * DEG;
  const KGFCM = 0.0980665;

  function biquadCoef(fc, fs) {
    const K = Math.tan(Math.PI * fc / fs);
    const n = 1 / (1 + Math.SQRT2 * K + K * K);
    const b0 = K * K * n;
    return [b0, 2 * b0, b0, 2 * (K * K - 1) * n, (1 - Math.SQRT2 * K + K * K) * n];
  }

  /* Planta a partir de cad/massas.json (CAD v2.1) e do modelo de propulsão.
     Tmax: empuxo máximo de um motor no fim da bateria (modelo de propulsão). */
  function planta(cad, { bateria = null, Tmax = 6.30, J = null, b = 2e-4, CdA = 0.0135, prop = null } = {}) {
    const c = bateria == null ? cad : cad.configuracoes_bateria.find(k => k.bateria_desce_mm === bateria);
    const I = bateria == null ? [cad.I_cg_kgm2.Ixx_rolagem, cad.I_cg_kgm2.Iyy_arfagem, cad.I_cg_kgm2.Izz_guinada]
                              : [c.Ixx, c.Iyy, c.Izz];
    const M = (bateria == null ? cad.massa_total_g : c.massa_g) / 1000;
    const pr = cad.parte_que_gira;
    // motor XING2 2506 1500KV + hélice T6143 (mesmos números de assets/sim.js); a v3 passa os seus em `prop`
    let kT = 2.623e-6, kQ = 3.198e-8, KV = 1500 * 2 * Math.PI / 60, R = 0.07488;
    // ESTIMATIVA: inércia de giro do rotor = hélice (6,5 g, barra de 6,1") + sino do motor (40% de 38,2 g a 14,5 mm)
    J = J ?? (0.0065 * (6.1 * 0.0254) ** 2 / 12 + 0.4 * 0.0382 * 0.0145 ** 2);
    if (prop) ({ kT, kQ, R } = prop), KV = prop.KV * 2 * Math.PI / 60, J = prop.J, Tmax = prop.Tmax;
    const wHover = Math.sqrt(M * G0 / 2 / kT);
    const tauM = J / ((1 / KV) ** 2 / R + 2 * kQ * wHover);        // constante de tempo do motor no pairado
    return {
      M, I, b, CdA, kT, kQ, J, Tmax, tauM, wHover,
      y: cad.y_motor_mm / 1000,                      // distância do centro até cada rotor
      he: (bateria == null ? cad.H_eixo_mm : c.H_eixo_mm) / 1000,   // CG → eixo de inclinação
      mr: pr.massa_g / 1000, dr: pr.cg_mm[2] / 1000, // parte que gira (um lado) e altura do CG dela sobre o eixo
      Im: pr.Im_eixo_kgm2,                           // inércia que o servo gira (um lado)
    };
  }

  /* servo: o mesmo da gangorra (atraso puro + 2ª ordem + limites de velocidade e aceleração) */
  function servo({ t60 = 0.05, loadFrac = 0.75, tau = 0.020, delay = 0.020 } = {}) {
    const wnl = (Math.PI / 3) / t60;
    return { wmax: wnl * loadFrac, amax: wnl / 0.015, tau, delay };
  }

  function rng(seed) {   // mulberry32 + Box-Muller: turbulência repetível
    let a = seed >>> 0;
    const u = () => { a |= 0; a = (a + 0x6D2B79F5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
    return () => Math.sqrt(-2 * Math.log(u() + 1e-12)) * Math.cos(2 * Math.PI * u());
  }

  /* Ganhos: { r: {Kang,Kp,Ki,Kd}, p: {...}, y: {...} } (rolagem, arfagem, guinada)
     teste: { T, ref: t => [φ, θ, ψ] (rad), dist: t => [Mx, My, Mz] (N·m) }
     modo: empuxoFixo (empuxo total = peso, como na gangorra), motorIdeal (motor responde na hora),
           semGiro (sem efeito giroscópio nem torque de reação). */
  function simulate({ ganhos, sv, pl, teste, dt = 5e-4, record = 0, modo = {}, turb = null }) {
    const steps = Math.round(teste.T / dt);
    const { M, I, b, kT, kQ, J, Tmax, tauM, y: by, he, mr, dr, Im, CdA } = pl;
    const [Ix, Iy, Iz] = I;
    const k = 2 * mr * dr / M;           // quanto a massa que gira desloca o CG por unidade de sen(δ)
    const dsteps = Math.round(sv.delay / dt), L = dsteps + 1;
    const bufL = new Float64Array(L), bufR = new Float64Array(L); let bi = 0;
    const wn = 2.15 / sv.tau, amax = sv.amax, wmax = sv.wmax;
    const [gb0, gb1, gb2, ga1, ga2] = biquadCoef(20.0, 1 / dt);
    const gf = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];   // filtro do giroscópio por eixo: x1 x2 y1 y2
    const dtc = 5 * dt, aD = dtc / (dtc + 1 / (2 * Math.PI * 20.0));
    const G = [ganhos.r, ganhos.p, ganhos.y];
    const integ = [0, 0, 0], ef = [0, 0, 0], efPrev = [0, 0, 0], u = [0, 0, 0];
    // estado
    let qw = 1, qx = 0, qy = 0, qz = 0, p = 0, q = 0, r = 0;
    let vx = 0, vy = 0, vz = 0, pz = 0;
    let dL = 0, dLd = 0, dR = 0, dRd = 0, cmdHoldL = 0, cmdHoldR = 0, srvL = 0, srvR = 0;
    const T0 = M * G0 / 2;
    let wL = Math.sqrt(T0 / kT), wR = wL, wcL = wL, wcR = wR, TcolHold = T0;
    let zInt = 0;
    const sL = 1, sR = -1;               // sentidos de giro opostos
    const iae = [0, 0, 0], maxdev = [0, 0, 0], late = [[], [], []];
    let tauServoMax = 0, satServo = 0, satMotor = 0, nCtl = 0;
    const out = { t: [], phi: [], th: [], psi: [], dL: [], dR: [], TL: [], TR: [], tauS: [] };
    const turbF = [0, 0, 0], gauss = turb ? rng(turb.seed ?? 1) : null;
    const aT = turb ? dt / (dt + 1 / (2 * Math.PI * (turb.fc ?? 2))) : 0;
    const sigT = turb ? (turb.sigma ?? 0.01) * Math.sqrt((2 - aT) / aT) : 0;   // RMS do torque depois do filtro ≈ sigma

    for (let n = 0; n < steps; n++) {
      const t = n * dt;
      // ângulos de Euler (ZYX) a partir do quatérnio
      const phi = Math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy));
      const th = Math.asin(Math.max(-1, Math.min(1, 2 * (qw * qy - qz * qx))));
      const psi = Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
      const ref = teste.ref(t), dist = teste.dist ? teste.dist(t) : [0, 0, 0];
      // giroscópio filtrado a 20 Hz
      const w3 = [p, q, r], wf = [0, 0, 0];
      for (let a = 0; a < 3; a++) {
        const s = gf[a];
        const yv = gb0 * w3[a] + gb1 * s[0] + gb2 * s[1] - ga1 * s[2] - ga2 * s[3];
        s[1] = s[0]; s[0] = w3[a]; s[3] = s[2]; s[2] = yv; wf[a] = yv;
      }
      if (n % 5 === 0) {                 // controladora a 400 Hz
        // erro de atitude no corpo, como o ArduPilot (por quatérnio): assim um eixo não "vaza" no outro
        // quando o drone está inclinado. Atitude desejada a partir dos ângulos pedidos (ZYX).
        const c1 = Math.cos(ref[2] / 2), s1 = Math.sin(ref[2] / 2), c2 = Math.cos(ref[1] / 2), s2 = Math.sin(ref[1] / 2);
        const c3 = Math.cos(ref[0] / 2), s3 = Math.sin(ref[0] / 2);
        const tw = c1 * c2 * c3 + s1 * s2 * s3, tx = c1 * c2 * s3 - s1 * s2 * c3;
        const ty = c1 * s2 * c3 + s1 * c2 * s3, tz = s1 * c2 * c3 - c1 * s2 * s3;
        // e = conj(q) ⊗ q_desejado
        let ew = qw * tw + qx * tx + qy * ty + qz * tz;
        let ex = qw * tx - qx * tw - qy * tz + qz * ty;
        let ey = qw * ty + qx * tz - qy * tw - qz * tx;
        let ez = qw * tz - qx * ty + qy * tx - qz * tw;
        if (ew < 0) { ew = -ew; ex = -ex; ey = -ey; ez = -ez; }
        const sv_ = Math.hypot(ex, ey, ez), angE = 2 * Math.atan2(sv_, ew), fe = sv_ > 1e-12 ? angE / sv_ : 2;
        const errB = [ex * fe, ey * fe, ez * fe];
        for (let a = 0; a < 3; a++) {
          const g = G[a];
          const e = g.Kang * errB[a] - wf[a];
          integ[a] = Math.min(0.5, Math.max(-0.5, integ[a] + g.Ki * e * dtc));
          ef[a] = ef[a] + aD * (e - ef[a]);
          const D = g.Kd * (ef[a] - efPrev[a]) / dtc; efPrev[a] = ef[a];
          const raw = g.Kp * e + integ[a] + D;
          u[a] = Math.min(1, Math.max(-1, raw));
        }
        // empuxo coletivo (por motor): peso compensado pela inclinação (como o "angle boost" do ArduPilot)
        if (modo.empuxoFixo) TcolHold = T0;
        else {
          // segura a altura (z para baixo: pz > 0 = abaixo do ponto inicial → mais empuxo);
          // compensa a inclinação do corpo como o "angle boost" do ArduPilot
          const tilt = Math.max(0.5, Math.cos(phi) * Math.cos(th));
          zInt = Math.max(-0.5, Math.min(0.5, zInt + pz * dtc));
          TcolHold = (T0 + 0.5 * M * (4.0 * pz + 4.0 * vz + 1.0 * zInt)) / tilt;
        }
        // misturador do bicóptero: rolagem = empuxo diferencial; arfagem = inclinação conjunta; guinada = diferencial
        let TL = TcolHold + 0.5 * u[0] * Tmax, TR = TcolHold - 0.5 * u[0] * Tmax;
        if (TL > Tmax || TR > Tmax || TL < 0 || TR < 0) satMotor++;
        TL = Math.min(Tmax, Math.max(0, TL)); TR = Math.min(Tmax, Math.max(0, TR));
        wcL = Math.sqrt(TL / kT); wcR = Math.sqrt(TR / kT);
        const cl = -u[1] + u[2], cr = -u[1] - u[2];
        if (Math.abs(cl) > 1 || Math.abs(cr) > 1) satServo++;
        cmdHoldL = Math.min(1, Math.max(-1, cl)) * AMP;
        cmdHoldR = Math.min(1, Math.max(-1, cr)) * AMP;
        nCtl++;
      }
      if (n % 6 === 0) { srvL = cmdHoldL; srvR = cmdHoldR; }        // pulso do servo a 333 Hz
      bufL[bi] = srvL; bufR[bi] = srvR; bi = (bi + 1) % L;
      const cL = bufL[bi], cR = bufR[bi];
      // servos (mesmo modelo da gangorra)
      let aL = wn * wn * (cL - dL) - 2 * wn * dLd; aL = Math.min(amax, Math.max(-amax, aL));
      let nLd = Math.min(wmax, Math.max(-wmax, dLd + aL * dt)); const ddL = (nLd - dLd) / dt; dLd = nLd; dL += dLd * dt;
      if (Math.abs(dL) > AMP) { dL = Math.sign(dL) * AMP; dLd = 0; }
      let aR = wn * wn * (cR - dR) - 2 * wn * dRd; aR = Math.min(amax, Math.max(-amax, aR));
      let nRd = Math.min(wmax, Math.max(-wmax, dRd + aR * dt)); const ddR = (nRd - dRd) / dt; dRd = nRd; dR += dRd * dt;
      if (Math.abs(dR) > AMP) { dR = Math.sign(dR) * AMP; dRd = 0; }
      // motores
      let wdL, wdR;
      if (modo.motorIdeal) { wdL = 0; wdR = 0; wL = wcL; wR = wcR; }
      else { wdL = (wcL - wL) / tauM; wdR = (wcR - wR) / tauM; wL += wdL * dt; wR += wdR * dt; }
      const TL = kT * wL * wL, TR = kT * wR * wR, QL = kQ * wL * wL, QR = kQ * wR * wR;
      // direção do empuxo de cada rotor no corpo: (sen δ, 0, −cos δ)
      const sLd = Math.sin(dL), cLd = Math.cos(dL), sRd = Math.sin(dR), cRd = Math.cos(dR);
      // o CG do drone anda quando a massa que gira inclina
      const cx = 0.5 * k * (sLd + sRd), cz = 0.5 * k * ((1 - cLd) + (1 - cRd));
      // momentos do empuxo em torno do CG: a linha do empuxo passa pelo eixo de inclinação
      // ponto do eixo de cada lado: (0, ∓y, −he); esquerdo em y = −by
      const rxL = -cx, ryL = -by, rzL = -he - cz, rxR = -cx, ryR = by, rzR = -he - cz;
      const FxL = TL * sLd, FzL = -TL * cLd, FxR = TR * sRd, FzR = -TR * cRd;
      let Mx = ryL * FzL + ryR * FzR;
      let My = (rzL * FxL - rxL * FzL) + (rzR * FxR - rxR * FzR);
      let Mz = -ryL * FxL - ryR * FxR;
      // contraesterço: reação do servo ao acelerar a parte que gira
      My += Im * (ddL + ddR);
      // hélices: torque de reação e efeito giroscópio
      let hx = 0, hz = 0;
      if (!modo.semGiro) {
        Mx -= sL * (QL + J * wdL) * sLd + sR * (QR + J * wdR) * sRd;
        Mz -= sL * (QL + J * wdL) * (-cLd) + sR * (QR + J * wdR) * (-cRd);
        hx = J * (sL * wL * sLd + sR * wR * sRd); hz = -J * (sL * wL * cLd + sR * wR * cRd);
        // variação da direção do momento angular ao inclinar: d/dt (sen δ, 0, −cos δ) = δ̇ (cos δ, 0, sen δ)
        Mx -= J * (sL * wL * dLd * cLd + sR * wR * dRd * cRd);
        Mz -= J * (sL * wL * dLd * sLd + sR * wR * dRd * sRd);
      }
      // carga no servo esquerdo (torque no sentido da inclinação): acelerar a parte que gira, menos o
      // torque giroscópico que o rotor recebe quando o corpo gira, menos o peso da parte que gira
      // (o CG dela fica dr acima do eixo e puxa o rotor para o lado em que ele já está inclinado)
      const gyL = J * sL * wL * (r * sLd + p * cLd);
      const gbx = 2 * (qx * qz - qw * qy) * G0, gbz = (1 - 2 * (qx * qx + qy * qy)) * G0;   // gravidade no corpo
      const pesoL = mr * dr * (gbz * sLd + gbx * cLd);
      const tauS = Math.abs(Im * ddL - gyL - pesoL);
      if (tauS > tauServoMax) tauServoMax = tauS;
      // perturbações e amortecimento
      if (turb) for (let a = 0; a < 3; a++) turbF[a] += aT * (sigT * gauss() - turbF[a]);
      Mx += dist[0] + turbF[0] - b * p; My += dist[1] + turbF[1] - b * q; Mz += dist[2] + turbF[2] - b * r;
      // Euler: I ω̇ = M − ω × (I ω + h)
      const Lx = Ix * p + hx, Ly = Iy * q, Lz = Iz * r + hz;
      const pd = (Mx - (q * Lz - r * Ly)) / Ix, qd = (My - (r * Lx - p * Lz)) / Iy, rd = (Mz - (p * Ly - q * Lx)) / Iz;
      p += pd * dt; q += qd * dt; r += rd * dt;
      // quatérnio
      const dqw = 0.5 * (-qx * p - qy * q - qz * r), dqx = 0.5 * (qw * p + qy * r - qz * q);
      const dqy = 0.5 * (qw * q - qx * r + qz * p), dqz = 0.5 * (qw * r + qx * q - qy * p);
      qw += dqw * dt; qx += dqx * dt; qy += dqy * dt; qz += dqz * dt;
      const nq = Math.hypot(qw, qx, qy, qz); qw /= nq; qx /= nq; qy /= nq; qz /= nq;
      // translação (só a vertical entra no controle; z para baixo)
      const Fbz = FzL + FzR, Fbx = FxL + FxR;
      const azw = 2 * (qx * qz - qw * qy) * Fbx / M + (1 - 2 * (qx * qx + qy * qy)) * Fbz / M + G0
                  - 0.5 * 1.2 * CdA * Math.abs(vz) * vz / M;
      vz += azw * dt; pz += vz * dt; vx = 0; vy = 0;
      // métricas
      const ang = [phi, th, psi];
      for (let a = 0; a < 3; a++) {
        let e = ref[a] - ang[a]; if (a === 2) e = Math.atan2(Math.sin(e), Math.cos(e));
        iae[a] += Math.abs(e) * dt;
        maxdev[a] = Math.max(maxdev[a], Math.abs(a === 2 ? e : ang[a]));
        if (t > teste.T - 0.4) late[a].push(ang[a]);
      }
      if (record && n % record === 0) {
        out.t.push(+t.toFixed(4)); out.phi.push(phi / DEG); out.th.push(th / DEG); out.psi.push(psi / DEG);
        out.dL.push(dL / DEG); out.dR.push(dR / DEG); out.TL.push(TL); out.TR.push(TR); out.tauS.push(tauS / KGFCM);
      }
    }
    const sd = late.map(v => { const m = v.reduce((s, x) => s + x, 0) / v.length; return Math.sqrt(v.reduce((s, x) => s + (x - m) ** 2, 0) / v.length); });
    out.iae = iae.map(v => v / DEG);
    out.maxdev = maxdev.map(v => v / DEG);
    out.stable = maxdev.every(v => v < 45 * DEG) && sd.every(v => v < 0.5 * DEG) && Number.isFinite(qw);
    out.tauServoMax_kgfcm = tauServoMax / KGFCM;
    out.satServo = satServo / Math.max(1, nCtl); out.satMotor = satMotor / Math.max(1, nCtl);
    return out;
  }

  const zero3 = () => [0, 0, 0];
  const degrau = (eixo, graus = 10, T = 1.5) => ({ T, ref: t => { const v = [0, 0, 0]; if (t >= 0.05) v[eixo] = graus * DEG; return v; }, dist: zero3 });
  const rajada = (eixo, Nm = 0.02, T = 3.0) => ({ T, ref: zero3, dist: t => { const v = [0, 0, 0]; if (t >= 0.2 && t < 1.7) v[eixo] = Nm; return v; } });

  /* Busca em grade do melhor PID de UM eixo (mesma regra da gangorra: estável no degrau e na rajada,
     e também com ganhos ×1,6). Os outros eixos usam os ganhos de "base". */
  function tuneEixo(eixo, base, sv, pl, { graus = 10, gust = 0.02, KANG = null, KD = null, nKp = 61, Kp0 = -3, Kp1 = 0, modo = {} } = {}) {
    KANG = KANG ?? [1.5, 2, 3, 4.5, 6, 9, 12, 15, 18];
    KD = KD ?? [0, 0.001, 0.002, 0.005, 0.01, 0.02];
    const KP = []; for (let i = 0; i < nKp; i++) KP.push(10 ** (Kp0 + (Kp1 - Kp0) * i / (nKp - 1)));
    const nome = ["r", "p", "y"][eixo];
    const tStep = degrau(eixo, graus), tGust = rajada(eixo, gust);
    let best = null;
    const run = (g, te) => simulate({ ganhos: { ...base, [nome]: g }, sv, pl, teste: te, modo });
    for (const Kang of KANG) for (const Kp of KP) for (const Kd of KD) {
      const g = { Kang, Kp, Ki: Kp, Kd };
      const r1 = run(g, tStep); if (!r1.stable) continue;
      const r2 = run(g, tGust); if (!r2.stable) continue;
      const Jc = r1.iae[eixo] + r2.iae[eixo]; if (best && Jc >= best.J) continue;
      const g16 = { Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd };
      if (!run(g16, tStep).stable || !run(g16, tGust).stable) continue;
      best = { ...g, J: Jc, iaeStep: r1.iae[eixo], iaeGust: r2.iae[eixo], desvioRajada: r2.maxdev[eixo] };
    }
    return best;
  }

  return { DEG, AMP, KGFCM, planta, servo, simulate, degrau, rajada, tuneEixo };
})();

if (typeof module !== "undefined") module.exports = SIM3;
