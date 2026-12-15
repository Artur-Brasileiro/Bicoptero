// Confere no modelo NÃO linear (assets/sim3d.js) os ganhos achados pelo ajuste conjunto linear
// (simulacoes/ajuste_rg.py): degrau de 10° e rajada de 0,02 N·m em rolagem e guinada, com os ganhos e com os
// ganhos de taxa ×1,6 (mesma regra de margem), mais os testes de 3 eixos (turbulência, rolagem de 30°).
// Aqui entram o que o linear não tem: limites de velocidade e de curso do servo, saturação dos motores,
// segurança de altura e os termos de 2ª ordem.
// Uso: node simulacoes/conferir_rg.js AJUSTE.json PLANTAS.json GANGORRA.json > saída.json
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..");
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const [arqAjuste, arqPlantas, arqGangorra] = process.argv.slice(2);
const ajuste = JSON.parse(fs.readFileSync(arqAjuste, "utf8"));
const plantas = JSON.parse(fs.readFileSync(arqPlantas, "utf8"));
const gang = JSON.parse(fs.readFileSync(arqGangorra, "utf8"));
const SERVOS = { "5 ms": [0.020, 0.005], "10 ms": [0.020, 0.010], "20 ms": [0.020, 0.020], "30 ms": [0.020, 0.030],
                 "40 ms": [0.020, 0.040], "literatura 30 ms + τ 33 ms": [0.033, 0.030] };
const x16 = g => ({ Kang: g.Kang, Kp: 1.6 * g.Kp, Ki: 1.6 * g.Ki, Kd: 1.6 * g.Kd });
const out = {};
for (const [op, A] of Object.entries(ajuste)) {
  const o = plantas[op];
  const pl = SIM3.planta(o.cad, { prop: o.prop });
  out[op] = {};
  for (const [nome, [tau, delay]] of Object.entries(SERVOS)) {
    const c = A.casos[nome];
    if (!c || !c.estavel_com_margem) { out[op][nome] = null; continue; }
    const gp = gang[nome];
    const ganhos = { r: c.ganhos.r, y: c.ganhos.y, p: { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd } };
    const sv = SIM3.servo({ tau, delay });
    const run = (g, te, extra = {}) => SIM3.simulate({ ganhos: g, sv, pl, teste: te, ...extra });
    const r = {};
    let estavel = true;
    for (const [eixo, k] of [[0, "r"], [2, "y"]]) {
      for (const [tn, te] of [["degrau", SIM3.degrau(eixo)], ["rajada", SIM3.rajada(eixo)]]) {
        const a = run(ganhos, te), b = run({ ...ganhos, [k]: x16(ganhos[k]) }, te);
        const nm = (eixo === 0 ? "rolagem_" : "guinada_") + tn;
        r[nm] = { iae: +a.iae[eixo].toFixed(2), desvio_max: +a.maxdev[eixo].toFixed(2), estavel: a.stable, estavel_x16: b.stable,
                  outro_eixo_max: +a.maxdev[2 - eixo].toFixed(2), servo_kgfcm: +a.tauServoMax_kgfcm.toFixed(2),
                  sat_servo_pct: +(100 * a.satServo).toFixed(1) };
        estavel = estavel && a.stable && b.stable;
      }
    }
    // os dois ×1,6 juntos
    for (const [eixo, tn, te] of [[0, "rolagem_degrau", SIM3.degrau(0)], [2, "guinada_degrau", SIM3.degrau(2)]]) {
      const b = run({ ...ganhos, r: x16(ganhos.r), y: x16(ganhos.y) }, te);
      r[tn].estavel_x16_ambos = b.stable; estavel = estavel && b.stable;
    }
    const r30 = run(ganhos, SIM3.degrau(0, 30, 3.0));
    r.rolagem_30 = { estavel: r30.stable, guinada_max: +r30.maxdev[2].toFixed(2), arfagem_max: +r30.maxdev[1].toFixed(2),
                     servo_kgfcm: +r30.tauServoMax_kgfcm.toFixed(2), sat_motor_pct: +(100 * r30.satMotor).toFixed(1) };
    const TURB = { T: 20, ref: () => [0, 0, 0], dist: () => [0, 0, 0] };
    const rms = [0, 0, 0]; let tmax = 0, div = false;
    for (const seed of [1, 2, 3]) {
      const t = SIM3.simulate({ ganhos, sv, pl, teste: TURB, turb: { sigma: 0.01, fc: 2, seed }, record: 4 });
      div = div || !t.maxdev.every(v => v < 45); tmax = Math.max(tmax, t.tauServoMax_kgfcm);
      [t.phi, t.th, t.psi].forEach((v, a) => rms[a] += Math.sqrt(v.reduce((s, x) => s + x * x, 0) / v.length) / 3);
    }
    r.turbulencia = { rms_graus: rms.map(v => +v.toFixed(2)), diverge: div, servo_kgfcm: +tmax.toFixed(2) };
    r.J_rolagem = +(r.rolagem_degrau.iae + r.rolagem_rajada.iae).toFixed(2);
    r.J_guinada = +(r.guinada_degrau.iae + r.guinada_rajada.iae).toFixed(2);
    r.J_linear = { rolagem: +c.J_rolagem.toFixed(2), guinada: +c.J_guinada.toFixed(2) };
    r.estavel_com_margem = estavel && r30.stable && !div;
    out[op][nome] = r;
    process.stderr.write(`${op} ${nome}: ${r.estavel_com_margem ? "ok" : "FALHA"} J rol ${r.J_rolagem} (lin ${r.J_linear.rolagem}) ` +
                         `gui ${r.J_guinada} (lin ${r.J_linear.guinada}) servo ${r.rolagem_30.servo_kgfcm} kgf·cm\n`);
  }
}
console.log(JSON.stringify(out, null, 1));
