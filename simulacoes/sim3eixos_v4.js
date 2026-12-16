// Simulação de 3 eixos da v4 para a página (seção "Simulação de 3 eixos"), no mesmo formato de cad/sim3eixos.json.
// Não ajusta ganhos de novo: usa os que já foram achados para a v4
//   - arfagem: gangorra da v4 (cad/v4/conferir_v4.json, "v4", grade ampliada, I = P);
//   - rolagem e guinada: ajuste conjunto da v4 (cad/v4/ajuste_rg_v4.json, "v4");
// e roda os mesmos testes de simulacoes/sim3eixos.js (validação contra a gangorra, degraus, rajadas, rolagem de 30°,
// turbulência com 3 sementes de 20 s).
// Uso: node simulacoes/sim3eixos_v4.js > cad/v4/sim3eixos_v4.json
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..");
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const ler = f => JSON.parse(fs.readFileSync(path.join(raiz, f), "utf8"));
const plantas = ler("simulacoes/plantas_rg.json").v4;
const gang = ler("cad/v4/conferir_v4.json").v4.melhor_IAE_grade_ampliada;
const rg = ler("cad/v4/ajuste_rg_v4.json").v4.casos;
const DEG = SIM3.DEG;
const t0 = Date.now();
const log = (...a) => process.stderr.write(a.join(" ") + "\n");

const SERVOS = { "5 ms": [0.020, 0.005], "10 ms": [0.020, 0.010], "20 ms": [0.020, 0.020], "30 ms": [0.020, 0.030],
                 "40 ms": [0.020, 0.040], "literatura 30 ms + τ 33 ms": [0.033, 0.030] };
const cad = plantas.cad, prop = plantas.prop;
const pl = SIM3.planta(cad, { prop });
const out = { versao_cad: cad.versao, cad, prop, planta: { ...pl },
              notas: ["Ganhos da arfagem: gangorra da v4 (cad/v4/conferir_v4.json). Ganhos de rolagem e guinada: ajuste conjunto da v4 (cad/v4/ajuste_rg_v4.json). Nenhum ganho foi reajustado aqui."] };

// 1) validação: só arfagem, empuxo fixo e motor ideal = gangorra de 1 eixo
out.validacao = {};
const baseRY = { r: { Kang: 6, Kp: 0.05, Ki: 0.05, Kd: 0.002 }, y: { Kang: 4, Kp: 0.2, Ki: 0.2, Kd: 0 } };
for (const [nome, [tau, delay]] of Object.entries(SERVOS)) {
  const gp = gang[nome];
  const ganhos = { ...baseRY, p: { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd } };
  const sv = SIM3.servo({ tau, delay });
  const modo = { empuxoFixo: true, motorIdeal: true };
  const a = SIM3.simulate({ ganhos, sv, pl, teste: SIM3.degrau(1), modo });
  const b = SIM3.simulate({ ganhos, sv, pl, teste: SIM3.rajada(1), modo });
  out.validacao[nome] = { gangorra_1_eixo: gp.J, tres_eixos_so_arfagem: +(a.iae[1] + b.iae[1]).toFixed(2),
                          diferenca_pct: +(100 * ((a.iae[1] + b.iae[1]) / gp.J - 1)).toFixed(2) };
}
log("validação", JSON.stringify(out.validacao));

// 2) ganhos
out.ganhos = {};
for (const nome of Object.keys(SERVOS)) {
  const gp = gang[nome], c = rg[nome];
  out.ganhos[nome] = { r: c.ganhos.r, p: { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd }, y: c.ganhos.y,
                       ajuste: { rolagem: { J: c.J_rolagem }, guinada: { J: c.J_guinada }, estavel_com_margem: c.estavel_com_margem } };
}

// 3) testes com os 3 eixos juntos (mesmo código de simulacoes/sim3eixos.js)
const TURB = { T: 20, ref: () => [0, 0, 0], dist: () => [0, 0, 0] };
out.testes = {};
for (const [nome, [tau, delay]] of Object.entries(SERVOS)) {
  const G = out.ganhos[nome];
  const ganhos = { r: G.r, p: G.p, y: G.y };
  const sv = SIM3.servo({ tau, delay });
  const run = teste => SIM3.simulate({ ganhos, sv, pl, teste });
  const resumo = r => ({ iae_graus_s: r.iae.map(v => +v.toFixed(2)), desvio_max_graus: r.maxdev.map(v => +v.toFixed(2)),
                         estavel: r.stable, servo_torque_max_kgfcm: +r.tauServoMax_kgfcm.toFixed(2),
                         saturacao_servo_pct: +(100 * r.satServo).toFixed(1), saturacao_motor_pct: +(100 * r.satMotor).toFixed(1) });
  const res = {};
  res.arfagem_degrau = resumo(run(SIM3.degrau(1)));
  res.arfagem_rajada = resumo(run(SIM3.rajada(1)));
  res.rolagem_degrau = resumo(run(SIM3.degrau(0)));
  res.rolagem_rajada = resumo(run(SIM3.rajada(0)));
  res.guinada_degrau = resumo(run(SIM3.degrau(2)));
  res.guinada_rajada = resumo(run(SIM3.rajada(2)));
  res.rolagem_30_graus = resumo(run(SIM3.degrau(0, 30, 3.0)));
  const rms = [0, 0, 0], dmax = [0, 0, 0]; let est = true, tmax = 0;
  for (const seed of [1, 2, 3]) {
    const r = SIM3.simulate({ ganhos, sv, pl, teste: TURB, turb: { sigma: 0.01, fc: 2, seed }, record: 4 });
    est = est && r.maxdev.every(v => v < 45); tmax = Math.max(tmax, r.tauServoMax_kgfcm);
    for (let a = 0; a < 3; a++) dmax[a] = Math.max(dmax[a], r.maxdev[a]);
    const ang = [r.phi, r.th, r.psi];
    for (let a = 0; a < 3; a++) rms[a] += Math.sqrt(ang[a].reduce((s, v) => s + v * v, 0) / ang[a].length) / 3;
  }
  res.turbulencia = { rms_graus: rms.map(v => +v.toFixed(2)), desvio_max_graus: dmax.map(v => +v.toFixed(1)), estavel: est,
                      servo_torque_max_kgfcm: +tmax.toFixed(2) };
  res.arfagem_J_3eixos = +(res.arfagem_degrau.iae_graus_s[1] + res.arfagem_rajada.iae_graus_s[1]).toFixed(2);
  res.arfagem_J_gangorra = gang[nome].J;
  out.testes[nome] = res;
  log(nome, "ok", ((Date.now() - t0) / 1000).toFixed(0) + " s");
}

// 4) carga fora do centro (limite de CG), mesma conta de simulacoes/sim3eixos.js
const kr = 2 * pl.mr * pl.dr;
const braco = M => pl.he + kr / M;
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
