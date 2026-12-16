// Referência para os testes do MPC: roda a gangorra de assets/sim.js (a mesma de cad/v4/conferir_v4.js) com os ganhos
// do PID de cad/v4/conferir_v4.json e imprime, por caso de servo, o IAE do degrau e da rajada e se fica estável
// (também com ganhos ×1,6). Saída: JSON. Uso: node mpc/testes/referencia_js.js
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..", "..");
const SIM = new Function(fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8") + "\nreturn SIM;")();
const ref = JSON.parse(fs.readFileSync(path.join(raiz, "cad/v4/conferir_v4.json"), "utf8")).v4;
const pl = SIM.plant({ M: ref.M_kg, H: ref.H_m, Ib: ref.Ib_kgm2, ImSingle: ref.Im_kgm2 });
const servos = { "5 ms": [0.020, 0.005], "10 ms": [0.020, 0.010], "20 ms": [0.020, 0.020], "30 ms": [0.020, 0.030],
                 "40 ms": [0.020, 0.040], "literatura 30 ms + τ 33 ms": [0.033, 0.030] };
const out = {};
for (const [nome, [tau, delay]] of Object.entries(servos)) {
  const g = ref.melhor_IAE_grade_ampliada[nome];
  const sv = SIM.servo({ tau, delay });
  const run = (k, test) => SIM.simulate({ Kang: g.Kang, Kp: k * g.Kp, Ki: k * g.Kp, Kd: k * g.Kd, sv, pl, test, record: 0 });
  const s = run(1, SIM.stepTest), r = run(1, SIM.gustTest(0.02)), s16 = run(1.6, SIM.stepTest), r16 = run(1.6, SIM.gustTest(0.02));
  out[nome] = { tau, delay, ganhos: g, iae_degrau: s.iae, iae_rajada: r.iae, desvio_rajada: r.maxdev,
                estavel: s.stable && r.stable, estavel_16: s16.stable && r16.stable };
}
console.log(JSON.stringify({ planta: { M: ref.M_kg, H: ref.H_m, Ib: ref.Ib_kgm2, Im: ref.Im_kgm2 }, casos: out }, null, 1));
