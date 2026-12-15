// Simulação de 3 eixos com os números do CAD v3 (motor F90 1500KV + hélice de 8"): mesma rotina da v2.3
// (simulacoes/sim3eixos.js). Uso: node simulacoes/sim3eixos_v3.js > cad/v3/sim3eixos_v3.json
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..");
const SIM = new Function(fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8") + "\nreturn SIM;")();
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const { cad, prop } = require(path.join(raiz, "cad/v3/v3_para_sim.js"));
const g1 = JSON.parse(fs.readFileSync(path.join(raiz, "cad/v3/conferir_v3.json"), "utf8"));
const DEG = SIM3.DEG;
const t0 = Date.now();
const log = (...a) => process.stderr.write(a.join(" ") + "\n");

const SERVOS = { "5 ms": [0.020, 0.005], "10 ms": [0.020, 0.010], "20 ms": [0.020, 0.020], "30 ms": [0.020, 0.030],
                 "40 ms": [0.020, 0.040], "literatura 30 ms + τ 33 ms": [0.033, 0.030] };
const pl = SIM3.planta(cad, { prop });
const out = { versao_cad: cad.versao, planta: { ...pl }, notas: [] };

// ---------------- 1) validação: só arfagem, empuxo fixo e motor ideal = gangorra de 1 eixo -------------
const g1caso = g1["v3"].melhor_IAE_grade_ampliada;
// v3: a guinada de partida da v2.3 (Kang 4, Kp 0,2) fica instável junto com a rolagem (motor de 8" mais lento,
// τ ≈ 58 ms contra 27 ms, e torque de reação maior); parte de uma guinada mais mansa, que depois é ajustada.
const baseRY = { r: { Kang: 6, Kp: 0.05, Ki: 0.05, Kd: 0.002 }, y: { Kang: 2, Kp: 0.05, Ki: 0.05, Kd: 0 } };
out.validacao = {};
for (const [nome, [tau, delay]] of Object.entries(SERVOS)) {
  const gp = g1caso[nome]; if (!gp) { out.validacao[nome] = null; continue; }
  const ganhos = { ...baseRY, p: { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd } };
  const sv = SIM3.servo({ tau, delay });
  const modo = { empuxoFixo: true, motorIdeal: true };
  const a = SIM3.simulate({ ganhos, sv, pl, teste: SIM3.degrau(1), modo });
  const b = SIM3.simulate({ ganhos, sv, pl, teste: SIM3.rajada(1), modo });
  out.validacao[nome] = { gangorra_1_eixo: gp.J, tres_eixos_so_arfagem: +(a.iae[1] + b.iae[1]).toFixed(2),
                          diferenca_pct: +(100 * ((a.iae[1] + b.iae[1]) / gp.J - 1)).toFixed(2) };
}
log("validação", JSON.stringify(out.validacao), ((Date.now() - t0) / 1000).toFixed(0) + " s");

// ---------------- 2) ajuste por eixo (mesma regra da gangorra), modelo completo ----------------
// rolagem: só depende dos motores → um ajuste (com o servo de 20 ms nos outros eixos)
const svBase = SIM3.servo({ tau: 0.020, delay: 0.020 });
const pBase = g1caso["20 ms"];
const base0 = { ...baseRY, p: { Kang: pBase.Kang, Kp: pBase.Kp, Ki: pBase.Kp, Kd: pBase.Kd } };
const rolagem = SIM3.tuneEixo(0, base0, svBase, pl);
log("rolagem", JSON.stringify(rolagem), ((Date.now() - t0) / 1000).toFixed(0) + " s");
out.ganhos = {};
for (const [nome, [tau, delay]] of Object.entries(SERVOS)) {
  const sv = SIM3.servo({ tau, delay });
  const gp = g1caso[nome];
  const pG = gp ? { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd } : null;
  if (!pG) { out.ganhos[nome] = null; continue; }
  const rG = { Kang: rolagem.Kang, Kp: rolagem.Kp, Ki: rolagem.Kp, Kd: rolagem.Kd };
  const guinada = SIM3.tuneEixo(2, { r: rG, p: pG }, sv, pl);
  // arfagem de novo no modelo completo (motores com dinâmica, giroscópio, altura), para comparar
  const arfagem = SIM3.tuneEixo(1, { r: rG, y: guinada ? { Kang: guinada.Kang, Kp: guinada.Kp, Ki: guinada.Kp, Kd: guinada.Kd } : baseRY.y }, sv, pl);
  out.ganhos[nome] = { r: rG, p: pG, y: guinada ? { Kang: guinada.Kang, Kp: guinada.Kp, Ki: guinada.Kp, Kd: guinada.Kd } : null,
                       ajuste: { rolagem, guinada, arfagem_modelo_completo: arfagem } };
  log(nome, "guinada", JSON.stringify(guinada), "arfagem completa", arfagem && arfagem.J.toFixed(2), ((Date.now() - t0) / 1000).toFixed(0) + " s");
}

// ---------------- 3) testes com os 3 eixos juntos ----------------
const TURB = { T: 20, ref: () => [0, 0, 0], dist: () => [0, 0, 0] };
out.testes = {};
for (const [nome, [tau, delay]] of Object.entries(SERVOS)) {
  const G = out.ganhos[nome]; if (!G || !G.y) { out.testes[nome] = null; continue; }
  const ganhos = { r: G.r, p: G.p, y: G.y };
  const sv = SIM3.servo({ tau, delay });
  const run = (teste, extra = {}) => SIM3.simulate({ ganhos, sv, pl, teste, ...extra });
  const res = {};
  const resumo = r => ({ iae_graus_s: r.iae.map(v => +v.toFixed(2)), desvio_max_graus: r.maxdev.map(v => +v.toFixed(2)),
                         estavel: r.stable, servo_torque_max_kgfcm: +r.tauServoMax_kgfcm.toFixed(2),
                         saturacao_servo_pct: +(100 * r.satServo).toFixed(1), saturacao_motor_pct: +(100 * r.satMotor).toFixed(1) });
  res.arfagem_degrau = resumo(run(SIM3.degrau(1)));
  res.arfagem_rajada = resumo(run(SIM3.rajada(1)));
  res.rolagem_degrau = resumo(run(SIM3.degrau(0)));
  res.rolagem_rajada = resumo(run(SIM3.rajada(0)));
  res.guinada_degrau = resumo(run(SIM3.degrau(2)));
  res.guinada_rajada = resumo(run(SIM3.rajada(2)));
  res.rolagem_30_graus = resumo(run(SIM3.degrau(0, 30, 3.0)));
  // turbulência: torques aleatórios nos 3 eixos (RMS 0,01 N·m, até ~2 Hz), 3 sementes
  const rms = [0, 0, 0], dmax = [0, 0, 0]; let est = true, tmax = 0;
  for (const seed of [1, 2, 3]) {
    const r = SIM3.simulate({ ganhos, sv, pl, teste: TURB, turb: { sigma: 0.01, fc: 2, seed }, record: 4 });
    // com turbulência o drone nunca para: "estável" aqui é não divergir (desvio < 45° nos 3 eixos)
    est = est && r.maxdev.every(v => v < 45); tmax = Math.max(tmax, r.tauServoMax_kgfcm);
    for (let a = 0; a < 3; a++) dmax[a] = Math.max(dmax[a], r.maxdev[a]);
    const ang = [r.phi, r.th, r.psi];
    for (let a = 0; a < 3; a++) rms[a] += Math.sqrt(ang[a].reduce((s, v) => s + v * v, 0) / ang[a].length) / 3;
  }
  res.turbulencia = { rms_graus: rms.map(v => +v.toFixed(2)), desvio_max_graus: dmax.map(v => +v.toFixed(1)), estavel: est,
                      servo_torque_max_kgfcm: +tmax.toFixed(2) };
  // só arfagem com o mesmo PID, mas no modelo completo (compara com a gangorra)
  res.arfagem_J_3eixos = +(res.arfagem_degrau.iae_graus_s[1] + res.arfagem_rajada.iae_graus_s[1]).toFixed(2);
  res.arfagem_J_gangorra = g1caso[nome].J;
  out.testes[nome] = res;
  log(nome, "testes ok", ((Date.now() - t0) / 1000).toFixed(0) + " s");
}

// ---------------- 4) carga fora do centro (limite de CG) com o braço certo ----------------
const kr = 2 * pl.mr * pl.dr;      // kg·m: massa que gira × altura do CG dela (os dois lados)
const braco = M => pl.he + kr / M;   // braço efetivo com massa total M (carga na altura do CG)
out.carga = {
  braco_sem_carga_mm: +(1000 * braco(pl.M)).toFixed(1),
  cg_max_mm_25graus: +(1000 * braco(pl.M) * Math.tan(25 * DEG)).toFixed(1),
  cg_max_mm_metade: +(1000 * braco(pl.M) * Math.tan(12.5 * DEG)).toFixed(1),
  exemplos: [0.110, 0.275].map(m => { const Mt = pl.M + m, dx = m * 0.060 / Mt;
    const ang = Math.atan(dx / braco(Mt)) / DEG;
    return { carga_g: m * 1000, a_mm: 60, cg_desloca_mm: +(1000 * dx).toFixed(1), angulo_servo_graus: +ang.toFixed(1), cabe_em_25: ang <= 25 }; }),
  hipotese: "carga na altura do CG, 60 mm à frente; equilíbrio com o empuxo na vertical",
};
out.tempo_s = Math.round((Date.now() - t0) / 1000);
console.log(JSON.stringify(out, null, 1));
