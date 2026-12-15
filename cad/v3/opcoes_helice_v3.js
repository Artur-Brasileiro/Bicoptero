// v3: tamanho da hélice e afastamento dos rotores contra tempo de voo e controle da guinada/rolagem.
// Achado de 15/12: com a hélice de 8" o giroscópio dos rotores acopla guinada e rolagem e, no modelo de 3 eixos,
// o PID da guinada não fica estável com servo de 30 ms ou mais. Aqui: 6", 7" e 8", com os rotores no mínimo
// (hélices a 20 mm uma da outra) ou mais afastados. Massas e inércias da v3 ajustadas por peça (ESTIMATIVA).
// Uso: node cad/v3/opcoes_helice_v3.js > cad/v3/opcoes_helice_v3.json
const path = require("path"), fs = require("fs");
const raiz = path.join(__dirname, "..", "..");
const SIM3 = require(path.join(raiz, "assets/sim3d.js"));
let src = fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8");
src = src.replace("return { DEG, AMP,", "return { atThrust, atVoltage, DEG, AMP,");
const SIM = new Function(src + "\nreturn SIM;")();
const { cad } = require("./v3_para_sim.js");
const g1 = JSON.parse(fs.readFileSync(path.join(__dirname, "conferir_v3.json"), "utf8"))["v3"].melhor_IAE_grade_ampliada;
const G = 9.81, rhoU = 1.067, rhoNM = 1.225;
// hélices: 6" e 7" com os coeficientes do modelo validado (tabelas T-Motor, nível do mar) corrigidos para o ar de
// Uberlândia; 8" com os dados da UIUC (APC 8x3.8 SF). Motores: os do modelo validado.
const H8 = { D: 8 * 0.0254, CT: 0.1143, CP: 0.0481 };
const opc = {
  '6" T6143 (3 pás, 6,5 g) + XING2 2506 1500KV': { D: 6.1 * 0.0254, kT: 2.623e-6 * rhoU / rhoNM, kQ: 3.198e-8 * rhoU / rhoNM, mp: 6.5, mot: "XING2 2506 1500KV" },
  '7" HQ 7x4x3 (3 pás, 7,5 g) + F90 1300KV': { D: 7.0 * 0.0254, kT: 5.094e-6 * rhoU / rhoNM, kQ: 6.974e-8 * rhoU / rhoNM, mp: 7.5, mot: "F90 1300KV" },
  '8" F8041 (2 pás, 11,6 g) + F90 1500KV': { D: H8.D, kT: H8.CT * rhoU * H8.D ** 4 / (4 * Math.PI ** 2), kQ: H8.CP * rhoU * H8.D ** 5 / (8 * Math.PI ** 3), mp: 11.6, mot: "F90 1500KV" },
};
const m_ponta = 0.100;   // kg por lado que muda de lugar com o afastamento (rotor + servo + cápsula), ESTIMATIVA
const y8 = cad.y_motor_mm / 1000;
const KANG = [0.5, 0.75, 1, 1.5, 2, 3, 4.5, 6, 9, 12, 18];
const out = {};
for (const [nome, o] of Object.entries(opc)) {
  const mot = SIM.MOTORS[o.mot];
  const M = (cad.massa_total_g - 2 * (46.7 + 11.6) + 2 * (mot.m + o.mp)) / 1000;
  const prop = { kT: o.kT, kQ: o.kQ };
  // propulsão (modelo validado): pairado e empuxo no fim da Li-ion (3,2 V/célula sob carga)
  const h = SIM.atThrust(mot, prop, M * G / 2), P = 2 * h.Pb + 6.0;
  const mx = SIM.atVoltage(mot, prop, 0.775 * 12.8);
  const tempo = 0.8 * 72 / P * 60, TW = 2 * mx.T / (M * G);
  const J = (o.mp / 1000) * o.D ** 2 / 12 * (o.mp < 10 ? 1.5 : 1) + 0.4 * (mot.m / 1000) * mot.bell[1] ** 2;   // 3 pás ~1,5 x barra
  const yMin = (o.D * 1000 + 20) / 2 / 1000;
  for (const y of [yMin, yMin + 0.015, yMin + 0.030]) {
    const dI = 2 * m_ponta * (y * y - y8 * y8);
    const c2 = { ...cad, massa_total_g: M * 1000, y_motor_mm: y * 1000,
                 I_cg_kgm2: { ...cad.I_cg_kgm2, Ixx_rolagem: cad.I_cg_kgm2.Ixx_rolagem + dI, Izz_guinada: cad.I_cg_kgm2.Izz_guinada + dI } };
    const pl = SIM3.planta(c2, { prop: { kT: o.kT, kQ: o.kQ, KV: mot.KV, R: mot.R, J, Tmax: TW * M * G / 2 } });
    const k = `${nome} | rotores a ${Math.round(y * 1000)} mm`;
    out[k] = { massa_g: Math.round(M * 1000), pairado_min: +tempo.toFixed(1), empuxo_peso_fim: +TW.toFixed(2),
               largura_com_helices_mm: Math.round(2 * y * 1000 + o.D * 1000), tauMotor_ms: +(pl.tauM * 1000).toFixed(1) };
    for (const [s, [tau, delay]] of Object.entries({ "20 ms": [0.02, 0.02], "30 ms": [0.02, 0.03], "40 ms": [0.02, 0.04] })) {
      const sv = SIM3.servo({ tau, delay });
      const gp = g1[s]; const p = { Kang: gp.Kang, Kp: gp.Kp, Ki: gp.Kp, Kd: gp.Kd };
      const r = SIM3.tuneEixo(0, { p, y: { Kang: 1, Kp: 0.03, Ki: 0.03, Kd: 0 } }, sv, pl, { KANG });
      if (!r) { out[k][s] = { rolagem: null, guinada: null }; continue; }
      const rg = { Kang: r.Kang, Kp: r.Kp, Ki: r.Kp, Kd: r.Kd };
      const yy = SIM3.tuneEixo(2, { r: rg, p }, sv, pl, { KANG });
      out[k][s] = { rolagem_J: +r.J.toFixed(2), guinada_J: yy ? +yy.J.toFixed(2) : null,
                    guinada_desvio_rajada: yy ? +yy.desvioRajada.toFixed(1) : null };
    }
    process.stderr.write(k + " " + JSON.stringify(out[k]) + "\n");
  }
}
console.log(JSON.stringify(out, null, 1));
