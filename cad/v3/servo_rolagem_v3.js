// Carga no servo na rolagem de 30° (o pior teste da v2.3) com a v3 e com os rotores mais afastados.
// Uso: node cad/v3/servo_rolagem_v3.js
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..", "..");
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const { cad, prop } = require("./v3_para_sim.js");
const g1 = JSON.parse(fs.readFileSync(path.join(__dirname, "conferir_v3.json"), "utf8"))["v3"].melhor_IAE_grade_ampliada;
const y8 = cad.y_motor_mm / 1000, m_ponta = 0.100;
const out = {};
for (const y of [y8, 0.127, 0.141]) {
  const dI = 2 * m_ponta * (y * y - y8 * y8);
  const c2 = { ...cad, y_motor_mm: y * 1000, I_cg_kgm2: { ...cad.I_cg_kgm2, Ixx_rolagem: cad.I_cg_kgm2.Ixx_rolagem + dI, Izz_guinada: cad.I_cg_kgm2.Izz_guinada + dI } };
  const pl = SIM3.planta(c2, { prop });
  const k = `rotores a ${Math.round(y * 1000)} mm`; out[k] = {};
  for (const [s, [tau, delay]] of Object.entries({ "20 ms": [0.02, 0.02], "30 ms": [0.02, 0.03] })) {
    const sv = SIM3.servo({ tau, delay });
    const gp = g1[s]; const p = { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd };
    const r = SIM3.tuneEixo(0, { p, y: { Kang: 2, Kp: 0.05, Ki: 0.05, Kd: 0 } }, sv, pl);
    const rg = { Kang: r.Kang, Kp: r.Kp, Ki: r.Kp, Kd: r.Kd };
    const yy = SIM3.tuneEixo(2, { r: rg, p }, sv, pl);
    if (!yy) { out[k][s] = { guinada: null }; continue; }
    const ganhos = { r: rg, p, y: { Kang: yy.Kang, Kp: yy.Kp, Ki: yy.Kp, Kd: yy.Kd } };
    const a = SIM3.simulate({ ganhos, sv, pl, teste: SIM3.degrau(0, 30, 3.0) });
    out[k][s] = { estavel: a.stable, servo_torque_max_kgfcm: +a.tauServoMax_kgfcm.toFixed(2), desvio_max_graus: a.maxdev.map(v => +v.toFixed(1)),
                  guinada_J: +yy.J.toFixed(2) };
    process.stderr.write(k + " " + s + " " + JSON.stringify(out[k][s]) + "\n");
  }
}
console.log(JSON.stringify(out, null, 1));
