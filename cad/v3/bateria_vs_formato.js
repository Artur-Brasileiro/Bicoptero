// Uso: node cad/v3/bateria_vs_formato.js > cad/analises/bateria_vs_formato.json
// Separa o ganho de tempo de voo em duas partes: bateria (LiPo -> Li-ion) e drone (v2.3 -> v3.1 em V).
// Mesmo modelo validado (assets/sim.js), ar de Uberlândia, 80 % da energia usável, aviônicos 6 W.
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..", "..");
let src = fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8");
src = src.replace("return { DEG, AMP,", "return { atThrust, atVoltage, DEG, AMP,");
const SIM = new Function(src + "\nreturn SIM;")();
const G = 9.81, rho = 1.067, D = 8 * 0.0254, CT = 0.1143, CP = 0.0481;
const prop = { kT: CT * rho * D ** 4 / (4 * Math.PI ** 2), kQ: CP * rho * D ** 5 / (8 * Math.PI ** 3) };
const mot = SIM.MOTORS["F90 1500KV"];
const v3 = JSON.parse(fs.readFileSync(path.join(raiz, "cad/v3/saida/massas_v3.json"), "utf8"));
const lipo = { nome: "LiPo CNHL 4S 1500 (a da v2.3)", g: 183, Wh: 4 * 3.7 * 1.5 };
const liion = { nome: "Li-ion 4S1P P50B (a da v3)", g: 300, Wh: 72 };
const caso = (bat) => {
  const Mg = v3.massa_total_g - liion.g + bat.g, M = Mg / 1000;
  const h = SIM.atThrust(mot, prop, M * G / 2);
  const P = 2 * h.Pb + 6.0;
  return { bateria: bat.nome, massa_g: +Mg.toFixed(0), energia_Wh: +bat.Wh.toFixed(1),
           Wh_por_kg: Math.round(bat.Wh / bat.g * 1000), potencia_W: +P.toFixed(1),
           pairado_min: +(0.8 * bat.Wh / P * 60).toFixed(1), W_por_kg_do_drone: +(P / M).toFixed(0) };
};
console.log(JSON.stringify({ v31_com_LiPo_da_v23: caso(lipo), v31_com_Li_ion: caso(liion) }, null, 1));
