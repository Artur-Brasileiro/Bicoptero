// E se o drone do mestrado já tivesse asa, fuselagem e cauda, e o mestrado usasse só o pairado?
// Estudo de ordem de grandeza (15/12/2026). As massas e posições das peças de avião são HIPÓTESES
// minhas, sem fonte: servem só para ver o tamanho do efeito no ensaio do mestrado.
// Uso: node cad/analises/aviao_no_mestrado.js > cad/analises/aviao_no_mestrado.json
const fs = require("fs"), path = require("path");
const raiz = path.join(__dirname, "..", "..");
const SIM = new Function(fs.readFileSync(path.join(raiz, "assets/sim.js"), "utf8") + "\nreturn SIM;")();
const cad = JSON.parse(fs.readFileSync(path.join(raiz, "cad/massas.json"), "utf8"));
const conf = JSON.parse(fs.readFileSync(path.join(raiz, "cad/conferir_com_cad.json"), "utf8"));

const M0 = cad.massa_total_g / 1000, zcg0 = cad.cg_mm[2] / 1000;
const I0 = cad.I_cg_kgm2, Im = cad.parte_que_gira.Im_eixo_kgm2;
const mr = cad.parte_que_gira.massa_g / 1000, zr = cad.parte_que_gira.cg_mm[2] / 1000;
const g = 9.81, TWfim = conf.propulsao_cad.empuxo_peso_fim_bateria;
const TmaxFim = TWfim * M0 * g;                     // empuxo máximo no fim da bateria (N), modelo da página
const mBat = 0.174;

// peças de avião como massas: {m, x, z, Ix (em torno do próprio CG, rolagem), Iy (arfagem)}
function cenario(nome, pecas, notas) {
  // a bateria anda para a frente até o CG voltar para baixo do eixo (pairado exige CG em x = 0)
  const momX = pecas.reduce((s, p) => s + p.m * p.x, 0);
  const dxBat = -momX / mBat;
  const extra = [...pecas, { m: 0, x: 0, z: 0, Ix: 0, Iy: 0 }];
  const M = M0 + pecas.reduce((s, p) => s + p.m, 0);
  const zcg = (M0 * zcg0 + pecas.reduce((s, p) => s + p.m * p.z, 0)) / M;
  // inércias em torno do novo CG (o drone atual é tratado como um corpo com CG em (0, 0, zcg0))
  let Ixx = I0.Ixx_rolagem + M0 * (zcg0 - zcg) ** 2;
  let Iyy = I0.Iyy_arfagem + M0 * (zcg0 - zcg) ** 2 + mBat * dxBat ** 2;
  for (const p of extra) {
    Ixx += p.Ix + p.m * (p.z - zcg) ** 2;
    Iyy += p.Iy + p.m * (p.x ** 2 + (p.z - zcg) ** 2);
  }
  const braco = -zcg + 2 * mr * zr / M;
  return { nome, notas, massa_g: +(M * 1000).toFixed(0), bateria_para_frente_mm: +(dxBat * 1000).toFixed(0),
           braco_empuxo_mm: +(braco * 1000).toFixed(1), Ixx: +Ixx.toExponential(3), Iyy: +Iyy.toExponential(3),
           empuxo_peso_fim_bateria: +(TmaxFim / (M * g)).toFixed(2) };
}
const asa = (m, b, c) => ({ m, x: 0, z: 0, Ix: m * b * b / 12, Iy: m * c * c / 12 });   // asa na altura do eixo
const casos = [
  cenario("drone do mestrado (CAD v2.2)", [], "como está"),
  cenario("+ asa pequena", [asa(0.060, 0.44, 0.12)], "asa de 44 cm × 12 cm, 60 g, na altura do eixo"),
  cenario("+ asa grande", [asa(0.120, 0.97, 0.12)], "asa de 97 cm × 12 cm, 120 g, na altura do eixo"),
  cenario("+ asa grande + fuselagem e cauda", [asa(0.120, 0.97, 0.12),
    { m: 0.050, x: -0.30, z: 0, Ix: 0, Iy: 0 },                                     // cauda 30 cm atrás
    { m: 0.060, x: -0.10, z: -0.03, Ix: 0, Iy: 0.060 * 0.40 ** 2 / 12 }],            // fuselagem de 40 cm
    "asa grande + cauda de 50 g a 30 cm atrás + fuselagem de 60 g"),
];

// gangorra: mesma regra de ajuste do conferir_com_cad.js (grade ampliada)
function tuneAmplo(sv, pl, gust) {
  const KANG = [1.5, 2, 3, 4.5, 6, 9, 12, 15, 18], KP = [], KD = [0, 0.001, 0.002, 0.005, 0.01, 0.02];
  for (let i = 0; i < 61; i++) KP.push(10 ** (-3 + 3 * i / 60));
  const gt = SIM.gustTest(gust); let best = null;
  for (const Kang of KANG) for (const Kp of KP) for (const Kd of KD) {
    const r1 = SIM.simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: SIM.stepTest, record: 0 }); if (!r1.stable) continue;
    const r2 = SIM.simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: gt, record: 0 }); if (!r2.stable) continue;
    const J = r1.iae + r2.iae; if (best && J >= best.J) continue;
    const m1 = SIM.simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: SIM.stepTest, record: 0 }); if (!m1.stable) continue;
    const m2 = SIM.simulate({ Kang, Kp: 1.6 * Kp, Ki: 1.6 * Kp, Kd: 1.6 * Kd, sv, pl, test: gt, record: 0 }); if (!m2.stable) continue;
    best = { J: +J.toFixed(2), passo: +r1.iae.toFixed(2), rajada: +r2.iae.toFixed(2), desvio_rajada_graus: +r2.maxdev.toFixed(1) };
  }
  return best;
}
const SERVOS = { "5 ms": [0.020, 0.005], "20 ms": [0.020, 0.020], "40 ms": [0.020, 0.040], "literatura": [0.033, 0.030] };
for (const c of casos) {
  const pl = SIM.plant({ M: c.massa_g / 1000, H: c.braco_empuxo_mm / 1000, Ib: c.Iyy - 2 * Im, ImSingle: Im });
  c.gangorra = {};
  for (const [n, [tau, delay]] of Object.entries(SERVOS)) c.gangorra[n] = tuneAmplo(SIM.servo({ tau, delay }), pl, 0.02);
}
console.log(JSON.stringify({ data: "2026-12-15", hipoteses: "massas e posições das peças de avião são estimativas sem fonte; " +
  "sem perda de empuxo pela asa embaixo da hélice; rajada = o mesmo torque de 0,02 N·m (a asa real pegaria muito mais vento)",
  empuxo_max_fim_bateria_N: +TmaxFim.toFixed(2), casos }, null, 1));
