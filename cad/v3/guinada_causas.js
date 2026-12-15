// Por que a guinada da v3 ficou difícil? Troca uma coisa por vez no modelo de 3 eixos e reajusta o PID da guinada
// (mesma regra: estável no degrau e na rajada, também com ganhos x1,6). Uso: node cad/v3/guinada_causas.js
const path = require("path");
const raiz = path.join(__dirname, "..", "..");
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const { cad, prop } = require("./v3_para_sim.js");
const fs = require("fs");
const g1 = JSON.parse(fs.readFileSync(path.join(__dirname, "conferir_v3.json"), "utf8"))["v3"].melhor_IAE_grade_ampliada;
const v23 = JSON.parse(fs.readFileSync(path.join(raiz, "cad/massas.json"), "utf8"));
const J6 = SIM3.planta(v23).J;
const variantes = {
  "v3 como está": {},
  "hélice leve (7,8 g, a outra ficha)": { J: 0.0078 * (8 * 0.0254) ** 2 / 12 + 0.4 * 0.0467 * 0.0167 ** 2 },
  "inércia de giro da v2.3 (6\")": { J: J6 },
  "sem giroscópio nem torque de reação": { modo: { semGiro: true } },
  "rotores mais longe (y = 141 mm, como a v2.3)": { y: 0.141 },
};
const out = {};
for (const [nome, v] of Object.entries(variantes)) {
  const pl = SIM3.planta(cad, { prop: v.J ? { ...prop, J: v.J } : prop });
  if (v.y) pl.y = v.y;
  out[nome] = { tauMotor_ms: +(pl.tauM * 1000).toFixed(1) };
  for (const [s, [tau, delay]] of Object.entries({ "20 ms": [0.02, 0.02], "30 ms": [0.02, 0.03], "40 ms": [0.02, 0.04] })) {
    const sv = SIM3.servo({ tau, delay });
    const gp = g1[s]; const p = { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd };
    const r = SIM3.tuneEixo(0, { p, y: { Kang: 2, Kp: 0.05, Ki: 0.05, Kd: 0 } }, sv, pl, { modo: v.modo || {} });
    if (!r) { out[nome][s] = { rolagem: null }; continue; }
    const rg = { Kang: r.Kang, Kp: r.Kp, Ki: r.Kp, Kd: r.Kd };
    const y = SIM3.tuneEixo(2, { r: rg, p }, sv, pl, { modo: v.modo || {} });
    out[nome][s] = { rolagem_J: +r.J.toFixed(2), guinada_J: y ? +y.J.toFixed(2) : null, guinada_desvio_rajada: y ? +y.desvioRajada.toFixed(1) : null };
    process.stderr.write(nome + " " + s + " " + JSON.stringify(out[nome][s]) + "\n");
  }
}
console.log(JSON.stringify(out, null, 1));
