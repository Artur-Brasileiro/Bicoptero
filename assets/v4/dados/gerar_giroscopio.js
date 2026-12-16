// Dados da animação "efeito giroscópio" da página: degrau de 30° de rolagem na v4 (modelo de 3 eixos assets/sim3d.js),
// com e sem o efeito giroscópio das hélices. Ganhos do servo de 20 ms (arfagem: cad/v4/conferir_v4.json; rolagem e
// guinada: cad/v4/ajuste_rg_v4.json). Uso: node assets/v4/dados/gerar_giroscopio.js > assets/v4/dados/giroscopio.json
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..", "..", "..");
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const P = JSON.parse(fs.readFileSync(path.join(raiz, "simulacoes/plantas_rg.json"), "utf8")).v4;
const gp = JSON.parse(fs.readFileSync(path.join(raiz, "cad/v4/conferir_v4.json"), "utf8")).v4.melhor_IAE_grade_ampliada["20 ms"];
const rg = JSON.parse(fs.readFileSync(path.join(raiz, "cad/v4/ajuste_rg_v4.json"), "utf8")).v4.casos["20 ms"].ganhos;
const pl = SIM3.planta(P.cad, { prop: P.prop });
const sv = SIM3.servo({ tau: 0.020, delay: 0.020 });
const ganhos = { r: rg.r, y: rg.y, p: { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd } };
const teste = SIM3.degrau(0, 30, 2.5);
const out = { descricao: "Degrau de 30° de rolagem, v4, servo de 20 ms (modelo de 3 eixos assets/sim3d.js); passo de 10 ms",
              J_rotor_kgm2: pl.J, rpm_pairado: pl.wHover * 60 / (2 * Math.PI) };
for (const [nome, modo] of [["com_giro", {}], ["sem_giro", { semGiro: true }]]) {
  const r = SIM3.simulate({ ganhos, sv, pl, teste, modo, record: 20 });
  const f = (a, d = 3) => a.map(v => +v.toFixed(d));
  out[nome] = { t: f(r.t, 3), rolagem: f(r.phi), arfagem: f(r.th), guinada: f(r.psi), dL: f(r.dL), dR: f(r.dR),
                TL: f(r.TL), TR: f(r.TR), guinada_max: +r.maxdev[2].toFixed(2), arfagem_max: +r.maxdev[1].toFixed(2) };
}
console.log(JSON.stringify(out));
