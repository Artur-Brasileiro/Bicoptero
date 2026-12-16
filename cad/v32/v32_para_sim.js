// (v3.2) Adapta cad/v32/saida/massas_v32.json ao formato que as simulações da v2 leem, e dá os números de propulsão
// da v3 (motor T-Motor F90 1500KV + hélice de 8"). Usado por cad/v3/conferir_v3.js e simulacoes/sim3eixos_v3.js.
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..", "..");
const v3 = JSON.parse(fs.readFileSync(path.join(__dirname, "saida", "massas_v32.json"), "utf8"));
const ap = JSON.parse(fs.readFileSync(path.join(raiz, "cad", "analises", "aero_propulsao_v32.json"), "utf8"));

// Hélice: APC 8x3.8 SF (UIUC, proxy da Gemfan F8041), CT = 0,1143 e CP = 0,0481; ar de Uberlândia 1,067 kg/m³.
const rho = 1.067, D = 8 * 0.0254, CT = 0.1143, CP = 0.0481;
const kT = CT * rho * D ** 4 / (4 * Math.PI ** 2), kQ = CP * rho * D ** 5 / (8 * Math.PI ** 3);
// inércia de giro: hélice 11,6 g como barra de 203 mm + sino do motor (40 % de 46,7 g a 16,7 mm) — ESTIMATIVA
const J = 0.0116 * D ** 2 / 12 + 0.4 * 0.0467 * 0.0167 ** 2;
const M = v3.massa_total_g / 1000;
const Tmax = ap.pairado_com_perda_alta.empuxo_peso_fim * M * 9.81 / 2;   // por motor, no fim da bateria, com a perda da sombra
const prop = { kT, kQ, KV: 1500, R: 0.062, J, Tmax };

const cad = {
  versao: v3.versao,
  massa_total_g: v3.massa_total_g,
  I_cg_kgm2: v3.I_cg_kgm2,
  y_motor_mm: v3.y_motor_mm,
  H_eixo_mm: v3.H_eixo_mm,
  braco_empuxo_mm: v3.braco_empuxo_mm,
  // as simulações esperam a altura do CG da parte que gira medida a partir do eixo de inclinação
  parte_que_gira: { massa_g: v3.parte_que_gira.massa_g, cg_mm: [0, v3.y_motor_mm, v3.parte_que_gira.cg_acima_do_eixo_mm],
                    Im_eixo_kgm2: v3.parte_que_gira.Im_eixo_kgm2 },
};
module.exports = { cad, prop };
