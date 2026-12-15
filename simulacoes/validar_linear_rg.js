// Conferência do modelo linear (simulacoes/linear_rg.py) contra o modelo não linear (assets/sim3d.js):
// degraus de 1° e rajadas de 0,002 N·m (pequenos, para ficar na região linear), planta da v3 (8"),
// ganhos de uma rodada anterior (servo de 20 ms). Uso: node simulacoes/validar_linear_rg.js > /tmp/val.json
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..");
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const plantas = JSON.parse(fs.readFileSync(path.join(__dirname, "plantas_rg.json"), "utf8"));
const o = plantas["8in"];
const pl = SIM3.planta(o.cad, { prop: o.prop });
const ganhos = { r: { Kang: 18, Kp: 0.0355, Ki: 0.0355, Kd: 0.001 }, p: { Kang: 15, Kp: 0.1122, Ki: 0.1122, Kd: 0.002 },
                 y: { Kang: 1.5, Kp: 0.0631, Ki: 0.0631, Kd: 0.001 } };
const sv = SIM3.servo({ tau: 0.020, delay: 0.020 });
const DEG = SIM3.DEG;
const testes = {
  rolagem_degrau: SIM3.degrau(0, 1, 1.5), guinada_degrau: SIM3.degrau(2, 1, 1.5),
  rolagem_rajada: SIM3.rajada(0, 0.002, 3.0), guinada_rajada: SIM3.rajada(2, 0.002, 3.0),
};
const out = { ganhos };
for (const [k, te] of Object.entries(testes)) {
  const r = SIM3.simulate({ ganhos, sv, pl, teste: te, record: 1 });
  out[k] = { phi: r.phi, psi: r.psi };
}
console.log(JSON.stringify(out));
