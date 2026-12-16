// (v4) Adapta cad/v4/saida/massas_v4.json ao formato que as simulações leem (igual a cad/v32/v32_para_sim.js) e dá os
// números de propulsão (T-Motor F90 1500KV + hélice de 8"). Usado por cad/v4/conferir_v4.js e simulacoes/plantas_rg.js.
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..", "..");
const v4 = JSON.parse(fs.readFileSync(path.join(__dirname, "saida", "massas_v4.json"), "utf8"));
const ap = JSON.parse(fs.readFileSync(path.join(raiz, "cad", "analises", "aero_propulsao_v4.json"), "utf8"));

// Hélice: APC 8x3.8 SF (UIUC, proxy da Gemfan F8041), CT = 0,1143 e CP = 0,0481; ar de Uberlândia 1,067 kg/m³.
const rho = 1.067, D = 8 * 0.0254, CT = 0.1143, CP = 0.0481;
const kT = CT * rho * D ** 4 / (4 * Math.PI ** 2), kQ = CP * rho * D ** 5 / (8 * Math.PI ** 3);
// inércia de giro: hélice de 2 pás 7,79 g (GetFPV, RaceDayQuads) como barra de 203 mm + sino do motor (40 % de 46,7 g
// a 16,7 mm) — ESTIMATIVA. Na v3.2 a conta usava 11,6 g (massa da hélice de 3 pás).
const mHelice = v4.parametros.helice_m / 1000;
const J = mHelice * D ** 2 / 12 + 0.4 * 0.0467 * 0.0167 ** 2;
const M = v4.massa_total_g / 1000;
const Tmax = ap.pairado_com_perda_alta.empuxo_peso_fim * M * 9.81 / 2;   // por motor, no fim da bateria, com a perda da sombra
const prop = { kT, kQ, KV: 1500, R: 0.062, J, Tmax };

const cad = {
  versao: v4.versao,
  massa_total_g: v4.massa_total_g,
  I_cg_kgm2: v4.I_cg_kgm2,
  y_motor_mm: v4.y_motor_mm,
  H_eixo_mm: v4.H_eixo_mm,
  braco_empuxo_mm: v4.braco_empuxo_mm,
  parte_que_gira: { massa_g: v4.parte_que_gira.massa_g, cg_mm: [0, v4.y_motor_mm, v4.parte_que_gira.cg_acima_do_eixo_mm],
                    Im_eixo_kgm2: v4.parte_que_gira.Im_eixo_kgm2 },
};
module.exports = { cad, prop, mHelice };
