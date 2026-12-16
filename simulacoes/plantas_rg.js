// Plantas das opções de hélice da v3 para a análise linear de rolagem + guinada (simulacoes/linear_rg.py).
// Mesmo modelo de propulsão de cad/v3/tempo_por_opcao.js e mesma planta de assets/sim3d.js (SIM3.planta).
// Uso: node simulacoes/plantas_rg.js > simulacoes/plantas_rg.json
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..");
let src = fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8");
src = src.replace("return { DEG, AMP,", "return { atThrust, atVoltage, DEG, AMP,");
const SIM = new Function(src + "\nreturn SIM;")();
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
const { cad } = require(path.join(raiz, "cad/v3/v3_para_sim.js"));

const G = 9.81, rhoU = 1.067, rhoNM = 1.225, IN = 0.0254, COS30 = Math.cos(Math.PI / 6);
const Y0 = cad.y_motor_mm, M0 = cad.massa_total_g, MP0 = 11.6;
const G_POR_MM_BRACO = 0.285;   // ESTIMATIVA (ver cad/v3/tempo_por_opcao.js)
const M_PONTA = 0.100;          // kg por lado que muda de lugar com o afastamento (ESTIMATIVA, como em opcoes_helice_v3.js)
const CT = 0.1143, CP = 0.0481;
const bipa = D => ({ kT: CT * rhoU * D ** 4 / (4 * Math.PI ** 2), kQ: CP * rhoU * D ** 5 / (8 * Math.PI ** 3) });
const tabela = (kT, kQ) => ({ kT: kT * rhoU / rhoNM, kQ: kQ * rhoU / rhoNM });

const OPCOES = {
  "8in": { nome: '8" bipá F8041 (11,6 g), rotores como estão', D: 8 * IN, ...bipa(8 * IN), mp: 11.6, y: Y0 },
  "8in_leve": { nome: '8" bipá F8041 se pesar 7,8 g (a outra ficha)', D: 8 * IN, ...bipa(8 * IN), mp: 7.8, y: Y0 },
  "8in_largo": { nome: '8" bipá F8041, rotores 30 mm mais longe', D: 8 * IN, ...bipa(8 * IN), mp: 11.6, y: Y0 + 30 },
  "7in3": { nome: '7" tripá HQ 7x4x3 (7,5 g), rotores no mínimo', D: 7 * IN, ...tabela(5.094e-6, 6.974e-8), mp: 7.5, y: (7 * 25.4 + 20) / 2 },
  "7in3_largo": { nome: '7" tripá HQ 7x4x3, rotores onde estão hoje', D: 7 * IN, ...tabela(5.094e-6, 6.974e-8), mp: 7.5, y: Y0 },
};

const mot = SIM.MOTORS["F90 1500KV"];
const out = {};
for (const [k, o] of Object.entries(OPCOES)) {
  const dBraco = 2 * (o.y - Y0) / COS30 * G_POR_MM_BRACO;
  const M = (M0 + 2 * (o.mp - MP0) + dBraco) / 1000;
  const prop = { kT: o.kT, kQ: o.kQ };
  const mx = SIM.atVoltage(mot, prop, 0.775 * 4 * 3.2);
  // inércia de giro: hélice como barra + 40 % do motor no sino, raio 16,7 mm (F90 Ø33,4), como cad/v3/v3_para_sim.js — ESTIMATIVA
  const J = (o.mp / 1000) * o.D ** 2 / 12 + 0.4 * (mot.m / 1000) * 0.0167 ** 2;
  const dI = 2 * M_PONTA * ((o.y / 1000) ** 2 - (Y0 / 1000) ** 2) + 2 * (o.mp - MP0) / 1000 * (o.y / 1000) ** 2;
  const c2 = { ...cad, massa_total_g: M * 1000, y_motor_mm: o.y,
               I_cg_kgm2: { ...cad.I_cg_kgm2, Ixx_rolagem: cad.I_cg_kgm2.Ixx_rolagem + dI, Izz_guinada: cad.I_cg_kgm2.Izz_guinada + dI } };
  const pl = SIM3.planta(c2, { prop: { kT: o.kT, kQ: o.kQ, KV: mot.KV, R: mot.R, J, Tmax: mx.T } });
  out[k] = { nome: o.nome, cad: c2, prop: { kT: o.kT, kQ: o.kQ, KV: mot.KV, R: mot.R, J, Tmax: mx.T },
             planta: { M: pl.M, Ix: pl.I[0], Iz: pl.I[2], b: pl.b, kT: pl.kT, kQ: pl.kQ, J: pl.J, Tmax: pl.Tmax,
                       tauM: pl.tauM, w0: pl.wHover, y: pl.y },
             empuxo_peso_fim: +(2 * mx.T / (M * G)).toFixed(2), largura_mm: Math.round(2 * o.y + o.D * 1000) };
}
// v3.2 (CAD v3.2: braços fixos, gaveta, quilha), direto do arquivo de massas, sem ajuste de largura
const v32 = path.join(raiz, "cad/v32/saida/massas_v32.json");
if (fs.existsSync(v32) && fs.existsSync(path.join(raiz, "cad/analises/aero_propulsao_v32.json"))) {
  const { cad: c32, prop: p32 } = require(path.join(raiz, "cad/v32/v32_para_sim.js"));
  const o = { D: 8 * IN, ...bipa(8 * IN), mp: 11.6 };
  const mx = SIM.atVoltage(mot, { kT: o.kT, kQ: o.kQ }, 0.775 * 4 * 3.2);
  const J = (o.mp / 1000) * o.D ** 2 / 12 + 0.4 * (mot.m / 1000) * 0.0167 ** 2;
  const M = c32.massa_total_g / 1000;
  const pl = SIM3.planta(c32, { prop: { kT: o.kT, kQ: o.kQ, KV: mot.KV, R: mot.R, J, Tmax: mx.T } });
  out["v32"] = { nome: 'v3.2: 8" bipá F8041, braços fixos, 40 mm entre as hélices', cad: c32,
                 prop: { kT: o.kT, kQ: o.kQ, KV: mot.KV, R: mot.R, J, Tmax: mx.T },
                 planta: { M: pl.M, Ix: pl.I[0], Iz: pl.I[2], b: pl.b, kT: pl.kT, kQ: pl.kQ, J: pl.J, Tmax: pl.Tmax,
                           tauM: pl.tauM, w0: pl.wHover, y: pl.y },
                 empuxo_peso_fim: +(2 * mx.T / (M * G)).toFixed(2), largura_mm: Math.round(2 * c32.y_motor_mm + o.D * 1000) };
}
// v4 (CAD v4: asa-longarina monobloco), direto do arquivo de massas; hélice de 2 pás com a massa da ficha (7,79 g)
const v4 = path.join(raiz, "cad/v4/saida/massas_v4.json");
if (fs.existsSync(v4) && fs.existsSync(path.join(raiz, "cad/analises/aero_propulsao_v4.json"))) {
  const { cad: c4, mHelice } = require(path.join(raiz, "cad/v4/v4_para_sim.js"));
  const o = { D: 8 * IN, ...bipa(8 * IN), mp: mHelice * 1000 };
  const mx = SIM.atVoltage(mot, { kT: o.kT, kQ: o.kQ }, 0.775 * 4 * 3.2);
  const J = (o.mp / 1000) * o.D ** 2 / 12 + 0.4 * (mot.m / 1000) * 0.0167 ** 2;
  const M = c4.massa_total_g / 1000;
  const pl = SIM3.planta(c4, { prop: { kT: o.kT, kQ: o.kQ, KV: mot.KV, R: mot.R, J, Tmax: mx.T } });
  out["v4"] = { nome: 'v4: 8" bipá F8041 (7,79 g), asa-longarina monobloco, 46 mm entre as hélices', cad: c4,
                prop: { kT: o.kT, kQ: o.kQ, KV: mot.KV, R: mot.R, J, Tmax: mx.T },
                planta: { M: pl.M, Ix: pl.I[0], Iz: pl.I[2], b: pl.b, kT: pl.kT, kQ: pl.kQ, J: pl.J, Tmax: pl.Tmax,
                          tauM: pl.tauM, w0: pl.wHover, y: pl.y },
                empuxo_peso_fim: +(2 * mx.T / (M * G)).toFixed(2), largura_mm: Math.round(2 * c4.y_motor_mm + o.D * 1000) };
}
console.log(JSON.stringify(out, null, 1));
