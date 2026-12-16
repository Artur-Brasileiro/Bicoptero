// Gangorra virtual e contraesterço com os números do CAD v4, com a v3.2 ao lado para comparar.
// Mesmos testes e mesma regra da v3.2 (cad/v32/conferir_v32.js). Uso: node cad/v4/conferir_v4.js > cad/v4/conferir_v4.json
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..", "..");
const SIM = new Function(fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8") + "\nreturn SIM;")();
const { cad } = require("./v4_para_sim.js");
const v32 = require("../v32/v32_para_sim.js").cad;
const Im4 = cad.parte_que_gira.Im_eixo_kgm2, Im32 = v32.parte_que_gira.Im_eixo_kgm2;
const casos = {
  "v4": { M: cad.massa_total_g / 1000, H: cad.braco_empuxo_mm / 1000, Ib: cad.I_cg_kgm2.Iyy_arfagem - 2 * Im4, ImSingle: Im4 },
  "v3.2": { M: v32.massa_total_g / 1000, H: v32.braco_empuxo_mm / 1000, Ib: v32.I_cg_kgm2.Iyy_arfagem - 2 * Im32, ImSingle: Im32 },
};
function tuneAmplo(sv, pl, gust) {   // mesma grade ampliada da v2.3
  const KANG = [1.5, 2, 3, 4.5, 6, 9, 12, 15, 18], KP = [], KD = [0, 0.001, 0.002, 0.005, 0.01, 0.02];
  for (let i = 0; i < 61; i++) KP.push(10 ** (-3 + 3 * i / 60));
  const gt = SIM.gustTest(gust); let best = null;
  for (const Kang of KANG) for (const Kp of KP) for (const Kd of KD) {
    const r1 = SIM.simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: SIM.stepTest, record: 0 }); if (!r1.stable) continue;
    const r2 = SIM.simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: gt, record: 0 }); if (!r2.stable) continue;
    const J = r1.iae + r2.iae; if (best && J >= best.J) continue;
    const m1 = SIM.simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: SIM.stepTest, record: 0 }); if (!m1.stable) continue;
    const m2 = SIM.simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: gt, record: 0 }); if (!m2.stable) continue;
    best = { Kang, Kp, Kd, J, dev: r2.maxdev };
  }
  return best;
}
const out = {};
const servos = { "5 ms": [0.020, 0.005], "10 ms": [0.020, 0.010], "20 ms": [0.020, 0.020], "30 ms": [0.020, 0.030],
                 "40 ms": [0.020, 0.040], "literatura 30 ms + τ 33 ms": [0.033, 0.030] };
for (const [nome, p] of Object.entries(casos)) {
  const pl = SIM.plant(p);
  const sv = SIM.servo({ tau: 0.020, delay: 0 });
  const r = SIM.simulate({ Kang: 0, Kp: 0, Ki: 0, Kd: 0, sv, pl, dt: 1e-4, record: 1,
    test: { T: 0.08, ref: () => 0, dist: () => 0 }, openLoop: t => (t >= 0.005 ? 5 * SIM.DEG : 0) });
  const iae = {};
  for (const [k, [tau, delay]] of Object.entries(servos)) iae[k] = tuneAmplo(SIM.servo({ tau, delay }), pl, 0.02);
  out[nome] = { M_kg: p.M, H_m: p.H, Ib_kgm2: p.Ib, Im_kgm2: p.ImSingle, recuo_graus: Math.min(...r.th), zero_rad_s: SIM.nmpZero(pl),
    melhor_IAE_grade_ampliada: Object.fromEntries(Object.entries(iae).map(([k, b]) => [k, b ? { J: +b.J.toFixed(2),
      desvio_rajada_graus: +b.dev.toFixed(1), Kang: b.Kang, Kp: +b.Kp.toFixed(4), Kd: b.Kd } : null])) };
  process.stderr.write(nome + " ok\n");
}
console.log(JSON.stringify(out, null, 1));
