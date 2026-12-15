// Propulsão da v3 com a massa do CAD (cad/v3/saida/massas_v3.json): F90 1500KV + hélice de 8" (APC 8x3.8 SF da
// UIUC como proxy da Gemfan F8041), ar de Uberlândia (1,067 kg/m³), Li-ion 72 Wh com 80 % usável, aviônicos 6 W,
// fim útil 3,2 V/célula sob carga. Mesmo modelo validado de assets/sim.js (motor CC, ESC 95 %, KEFF 0,775).
// Uso: node cad/v3/propulsao_v3_cad.js > cad/analises/propulsao_v3_cad.json
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..", "..");
let src = fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8");
src = src.replace("return { DEG, AMP,", "return { atThrust, atVoltage, DEG, AMP,");
const SIM = new Function(src + "\nreturn SIM;")();
const v3 = JSON.parse(fs.readFileSync(path.join(__dirname, "saida", "massas_v3.json"), "utf8"));
const G = 9.81, rho = 1.067, D = 8 * 0.0254, CT = 0.1143, CP = 0.0481;
const prop = { kT: CT * rho * D ** 4 / (4 * Math.PI ** 2), kQ: CP * rho * D ** 5 / (8 * Math.PI ** 3) };
const mot = SIM.MOTORS["F90 1500KV"];
const gps = v3.pecas.find(p => p.nome.startsWith("GPS")).massa_g;
const out = {};
for (const [nome, M_g] of [["com GPS", v3.massa_total_g], ["sem GPS (mestrado)", v3.massa_total_g - gps]]) {
  const M = M_g / 1000;
  const h = SIM.atThrust(mot, prop, M * G / 2);
  const P = 2 * h.Pb + 6.0;
  const mx = SIM.atVoltage(mot, prop, 0.775 * 12.8);
  const cheio = SIM.atVoltage(mot, prop, 0.775 * 16.8);
  out[nome] = {
    massa_g: +M_g.toFixed(1), pairado_min: +(0.8 * 72 / P * 60).toFixed(1), potencia_W: +P.toFixed(1),
    acelerador_pct: Math.round(100 * h.Vm / (0.95 * 14.4)),   // tensão no motor ÷ tensão nominal depois do ESC (ESTIMATIVA)
    empuxo_peso_fim: +(2 * mx.T / (M * G)).toFixed(2),
    rpm_pairado: Math.round(h.w * 60 / (2 * Math.PI)), rpm_max: Math.round(cheio.w * 60 / (2 * Math.PI)),
    f1_pairado_Hz: +(h.w / (2 * Math.PI)).toFixed(1), f1_max_Hz: +(cheio.w / (2 * Math.PI)).toFixed(1),
    corrente_motor_max_A: +cheio.Im.toFixed(1),
  };
}
out.versao_cad = v3.versao;
console.log(JSON.stringify(out, null, 1));
