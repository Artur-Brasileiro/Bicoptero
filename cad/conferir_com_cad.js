// Refaz a gangorra virtual, o contraesterço e a propulsão com os números do CAD (cad/massas.json).
// Uso: node cad/conferir_com_cad.js   (a partir da pasta do repositório)
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..");
let src = fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8");
src = src.replace("return { DEG, AMP,", "return { atThrust, atVoltage, DEG, AMP,");
const SIM = new Function(src + "\nreturn SIM;")();
const cad = JSON.parse(fs.readFileSync(path.join(raiz, "cad/massas.json"), "utf8"));
// Braço do empuxo para a arfagem: distância do CG até o eixo de inclinação, mais o efeito da massa que
// gira indo para a frente (cad.braco_empuxo_mm). Até 15/12 este script usava cad.H_mm (CG até a hélice),
// o que dava ao servo ~1,75× a alavanca real: a linha do empuxo passa pelo eixo de inclinação.
const M = cad.massa_total_g / 1000, H = cad.braco_empuxo_mm / 1000, Im = cad.parte_que_gira.Im_eixo_kgm2;
const Ib = cad.I_cg_kgm2.Iyy_arfagem - 2 * Im;
const casos = { "v1 (hipóteses)": { M: 0.5, H: 0.05, Ib: 1.2e-3, ImSingle: 2.0e-5 } };
for (const c of cad.configuracoes_bateria)   // a mesma estrutura com a bateria 0, 15 e 30 mm mais baixa
  casos["CAD, bateria " + c.bateria_desce_mm + " mm abaixo"] = { M: c.massa_g / 1000, H: c.braco_empuxo_mm / 1000, Ib: c.Iyy - 2 * Im, ImSingle: Im };
const out = { cad: { M, H, Ib, Im } };
// mesma regra da gangorra v1 (estável no degrau e na rajada, e também com ganhos ×1,6), grade maior
function tuneAmplo(sv, pl, gust) {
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
for (const [nome, p] of Object.entries(casos)) {
  const pl = SIM.plant(p);
  const sv = SIM.servo({ tau: 0.020, delay: 0 });
  const r = SIM.simulate({ Kang: 0, Kp: 0, Ki: 0, Kd: 0, sv, pl, dt: 1e-4, record: 1,
    test: { T: 0.08, ref: () => 0, dist: () => 0 }, openLoop: t => (t >= 0.005 ? 5 * SIM.DEG : 0) });
  const tms = r.t.map(t => (t - 0.005) * 1000);
  let tBack = null; for (let i = 0; i < r.th.length; i++) if (tms[i] > 1 && r.th[i] > 0) { tBack = tms[i]; break; }
  const iae = {}, iaeAmpla = {};
  const servos = { "5 ms": [0.020, 0.005], "10 ms": [0.020, 0.010], "20 ms": [0.020, 0.020], "30 ms": [0.020, 0.030],
                   "40 ms": [0.020, 0.040], "literatura 30 ms + τ 33 ms": [0.033, 0.030] };
  for (const [k, [tau, delay]] of Object.entries(servos)) {
    iae[k] = SIM.tune(SIM.servo({ tau, delay }), pl, 0.02);          // mesma grade da gangorra v1
    iaeAmpla[k] = tuneAmplo(SIM.servo({ tau, delay }), pl, 0.02);    // grade ampliada e mais fina
  }
  out[nome] = { Ib_kgm2: p.Ib, H_m: p.H, M_kg: p.M, recuo_graus: Math.min(...r.th), volta_ms: tBack, zero_rad_s: SIM.nmpZero(pl), Im_sobre_Ib: 2 * p.ImSingle / p.Ib,
                melhor_IAE: Object.fromEntries(Object.entries(iae).map(([k, b]) => [k, b ? +b.J.toFixed(2) : null])),
                melhor_IAE_grade_ampliada: Object.fromEntries(Object.entries(iaeAmpla).map(([k, b]) => [k, b ? { J: +b.J.toFixed(2), desvio_rajada_graus: +b.dev.toFixed(1), Kang: b.Kang, Kp: +b.Kp.toFixed(4), Kd: b.Kd } : null])) };
}
// propulsão com a massa do CAD (mesmo modelo da seção de propulsão)
const mot = SIM.MOTORS["XING2 2506 1500KV"], prop = SIM.PROPS["6in"];
const Th = M * 9.81 / 2, h = SIM.atThrust(mot, prop, Th), S = 4, Ah = 1.5;
const Vnom = 3.7 * S, Vend = 3.5 * S, Ptot = 2 * h.Pb + 5.0;
const mx = SIM.atVoltage(mot, prop, 0.775 * Vend);
out.propulsao_cad = { massa_g: cad.massa_total_g, pairado_pct: 100 * h.Vm / (0.97 * Vnom), potencia_W: Ptot,
  tempo_min: 0.8 * Ah * Vnom / Ptot * 60, empuxo_peso_fim_bateria: 2 * mx.T / (M * 9.81),
  corrente_pairado_bateria_A: Ptot / Vnom, corrente_pairado_motor_A: h.Im };
console.log(JSON.stringify(out, null, 1));
