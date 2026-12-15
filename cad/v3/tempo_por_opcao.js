// Tempo de voo, largura e giroscópio de cada prioridade (pergunta do Artur, 15/12 ~18h):
// "compacto" (8" como está), "tempo de voo máximo" (8" com os rotores 30 mm mais afastados de cada lado)
// e "pesquisa garantida" (hélice menor, se for preciso). Mesmo modelo de propulsão das outras contas da v3
// (motor CC validado, assets/sim.js; ar de Uberlândia; Li-ion 72 Wh, 80 % usável; aviônicos 6 W; fim 3,2 V/célula).
// Antes da ponta fechada: o redesenho da ponta muda a massa de todas as opções por igual.
// Uso: node cad/v3/tempo_por_opcao.js > cad/v3/tempo_por_opcao.json
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..", "..");
let src = fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8");
src = src.replace("return { DEG, AMP,", "return { atThrust, atVoltage, DEG, AMP,");
const SIM = new Function(src + "\nreturn SIM;")();
const v3 = JSON.parse(fs.readFileSync(path.join(__dirname, "saida", "massas_v3.json"), "utf8"));

const G = 9.81, rhoU = 1.067, rhoNM = 1.225, IN = 0.0254;
const E_USO = 0.8 * 72, P_AVI = 6.0, V_FIM = 4 * 3.2;
const M0 = v3.massa_total_g, Y0 = v3.y_motor_mm, MP0 = 11.6, MOT0 = 46.7;
// braço: tubo 20x18 (0,09 g/mm, anúncio) + luva de PETG r12 (~0,175 g/mm, do CAD) + 3 fios 20 AWG (~0,02 g/mm) — ESTIMATIVA
const G_POR_MM_BRACO = 0.285, COS30 = Math.cos(Math.PI / 6);
// família bipá da 8" (APC 8x3.8 SF, UIUC): mesmos CT e CP aplicados a 7" = mesma forma de pá, só menor (ESTIMATIVA)
const CT = 0.1143, CP = 0.0481;
const bipa = D => ({ kT: CT * rhoU * D ** 4 / (4 * Math.PI ** 2), kQ: CP * rhoU * D ** 5 / (8 * Math.PI ** 3) });
const tabela = (kT, kQ) => ({ kT: kT * rhoU / rhoNM, kQ: kQ * rhoU / rhoNM });   // tabelas T-Motor, nível do mar

const opcoes = {
  "compacto: 8\" bipá (F8041) como está": { D: 8 * IN, ...bipa(8 * IN), mp: MP0, mot: "F90 1500KV", y: Y0 },
  "tempo de voo máximo: 8\" com rotores 30 mm mais longe": { D: 8 * IN, ...bipa(8 * IN), mp: MP0, mot: "F90 1500KV", y: Y0 + 30 },
  "pesquisa garantida (a): 7\" bipá, mesma forma de pá": { D: 7 * IN, ...bipa(7 * IN), mp: MP0 * (7 / 8) ** 2, mot: "F90 1500KV" },
  "pesquisa garantida (b): 7\" tripá HQ 7x4x3 (tabela T-Motor)": { D: 7 * IN, ...tabela(5.094e-6, 6.974e-8), mp: 7.5, mot: "F90 1500KV" },
  "referência: 6\" tripá T6143 (a hélice da v2.3)": { D: 6.1 * IN, ...tabela(2.623e-6, 3.198e-8), mp: 6.5, mot: "F90 1500KV" },
};

// v2.3 (6", XING2 2506, 581,7 g) no mesmo ar: momento angular de cada rotor no pairado, para comparar
const mX = SIM.MOTORS["XING2 2506 1500KV"];
const w23 = Math.sqrt(0.5817 * G / 2 / (2.623e-6 * rhoU / rhoNM));
const h23 = (0.0055 * (6.1 * IN) ** 2 / 12 + mX.bell[0] * mX.bell[1] ** 2) * w23;

const out = { hipoteses: "Modelo de motor CC validado (assets/sim.js); ar 1,067 kg/m³; Li-ion 72 Wh, 80 % usável; " +
  "aviônicos 6 W; fim 3,2 V/célula; braço 0,285 g/mm (ESTIMATIVA); massa da hélice de 7\" bipá por escala de área " +
  "(ESTIMATIVA, peça ainda não escolhida); inércia de giro = hélice como barra + 40 % do motor no sino (ESTIMATIVA). " +
  "Antes da ponta fechada.", opcoes: {} };
let h8 = null;
for (const [nome, o] of Object.entries(opcoes)) {
  const mot = SIM.MOTORS[o.mot];
  const y = o.y !== undefined ? o.y : (o.D * 1000 + 20) / 2;          // hélices a 20 mm uma da outra
  const dBraco = 2 * (y - Y0) / COS30 * G_POR_MM_BRACO;
  const M = (M0 + 2 * (o.mp - MP0) + 2 * (mot.m - MOT0) + dBraco) / 1000;
  const prop = { kT: o.kT, kQ: o.kQ };
  const hv = SIM.atThrust(mot, prop, M * G / 2);
  const P = 2 * hv.Pb + P_AVI;
  const mx = SIM.atVoltage(mot, prop, 0.775 * V_FIM);
  const cheio = SIM.atVoltage(mot, prop, 0.775 * 16.8);
  const J = (o.mp / 1000) * o.D ** 2 / 12 + mot.bell[0] * mot.bell[1] ** 2;
  const h = J * hv.w;
  if (h8 === null) h8 = h;
  out.opcoes[nome] = {
    massa_g: +(M * 1000).toFixed(1),
    largura_com_helices_mm: Math.round(2 * y + o.D * 1000),
    rotores_a_mm: +y.toFixed(1),
    pairado_min: +(E_USO / P * 60).toFixed(1),
    potencia_W: +P.toFixed(1),
    empuxo_peso_fim: +(2 * mx.T / (M * G)).toFixed(2),
    corrente_motor_max_A: +cheio.Im.toFixed(1),
    rpm_pairado: Math.round(hv.w * 60 / (2 * Math.PI)),
    giroscopio_vs_8_atual: +(h / h8).toFixed(2),
    giroscopio_vs_v23: +(h / h23).toFixed(2),
    alavanca_vs_8_atual: +(y / Y0).toFixed(2),
  };
}
console.log(JSON.stringify(out, null, 1));
