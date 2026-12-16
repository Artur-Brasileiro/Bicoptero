/* Seção "Simulação de 3 eixos": roda assets/sim3d.js no navegador com a planta e os ganhos da v4,
   lidos de cad/v4/sim3eixos_v4.json (gerado por simulacoes/sim3eixos_v4.js). A versão antiga (v2.3)
   continua em cad/sim3eixos.json + cad/massas.json, só como histórico. */
"use strict";
(() => {
  const $ = id => document.getElementById(id);
  if (!$("t3-chart-ang") || typeof SIM3 === "undefined") return;
  const fmt = (v, d = 1) => Number(v).toLocaleString("pt-BR", { minimumFractionDigits: d, maximumFractionDigits: d });
  // paleta categórica validada (3 primeiros slots) + traço diferente em cada série (identidade sem depender só da cor)
  const COR = { rol: "#257de0", arf: "#f47230", gui: "#00b894", esq: "#3a3f47", dir: "#8c8c8c" };
  const xy = (xs, ys) => xs.map((x, i) => ({ x, y: ys[i] }));
  const ds = (label, data, color, dash = []) => ({ label, data, borderColor: color, backgroundColor: color, borderWidth: 2,
                                                   borderDash: dash, pointRadius: 0, pointHoverRadius: 4, tension: 0 });
  const base = (ytitle, ymin, ymax) => ({
    type: "line", data: { datasets: [] },
    options: {
      maintainAspectRatio: false, parsing: false, interaction: { mode: "index", intersect: false },
      scales: { x: { type: "linear", min: 0, title: { display: true, text: "tempo (s)" } },
                y: { title: { display: true, text: ytitle }, suggestedMin: ymin, suggestedMax: ymax } },
      plugins: { legend: { position: "bottom" }, band: {},
                 tooltip: { callbacks: { title: it => "t = " + fmt(it[0].parsed.x, 2) + " s",
                                         label: c => c.dataset.label + ": " + fmt(c.parsed.y, 1) + "°" } } }
    }
  });
  const chA = new Chart($("t3-chart-ang"), base("ângulo do corpo (°)", -5, 12));
  const chB = new Chart($("t3-chart-rot"), base("inclinação do rotor (°)", -25, 25));
  const D = SIM3.DEG;
  const TESTES = {
    arf_degrau: { nome: "Degrau de 10° na arfagem", t: () => SIM3.degrau(1) },
    arf_rajada: { nome: "Rajada na arfagem (0,02 N·m)", t: () => SIM3.rajada(1), rajada: true },
    rol_degrau: { nome: "Degrau de 10° na rolagem", t: () => SIM3.degrau(0) },
    rol_rajada: { nome: "Rajada na rolagem (0,02 N·m)", t: () => SIM3.rajada(0), rajada: true },
    gui_degrau: { nome: "Degrau de 10° na guinada", t: () => SIM3.degrau(2) },
    gui_rajada: { nome: "Rajada na guinada (0,02 N·m)", t: () => SIM3.rajada(2), rajada: true },
    rol_30: { nome: "Rolagem forte: degrau de 30°", t: () => SIM3.degrau(0, 30, 3.0) },
    turb: { nome: "Turbulência nos 3 eixos (5 s)", t: () => ({ T: 5, ref: () => [0, 0, 0], dist: () => [0, 0, 0] }), turb: true },
  };
  let cad = null, res = null;
  fetch("cad/v4/sim3eixos_v4.json").then(r => r.json()).then(r => {
    cad = r.cad; res = r;
    $("t3-servo").innerHTML = Object.keys(r.ganhos).filter(k => r.ganhos[k] && r.ganhos[k].y)
      .map(k => `<option value="${k}"${k === "20 ms" ? " selected" : ""}>${k === "literatura 30 ms + τ 33 ms" ? "servo da literatura (30 ms + τ 33 ms)" : "atraso de " + k}</option>`).join("");
    $("t3-teste").innerHTML = Object.entries(TESTES).map(([k, v]) => `<option value="${k}">${v.nome}</option>`).join("");
    ["t3-servo", "t3-teste"].forEach(id => $(id).addEventListener("change", rodar));
    rodar(); tabela();
  }).catch(err => { $("t3-results").innerHTML = "<span>Não consegui ler os números (" + err.message + "). Abra a página por um servidor (GitHub Pages).</span>"; });

  function rodar() {
    const sk = $("t3-servo").value, tk = $("t3-teste").value, T = TESTES[tk];
    const sv = res.ganhos[sk], fx = sk.startsWith("literatura") ? [0.033, 0.030] : [0.020, parseFloat(sk) / 1000];
    const out = SIM3.simulate({ ganhos: { r: sv.r, p: sv.p, y: sv.y }, sv: SIM3.servo({ tau: fx[0], delay: fx[1] }),
                                pl: SIM3.planta(cad, { prop: res.prop }), teste: T.t(), record: 10, turb: T.turb ? { sigma: 0.01, fc: 2, seed: 1 } : null });
    const T1 = out.t[out.t.length - 1];
    chA.data.datasets = [ds("rolagem", xy(out.t, out.phi), COR.rol), ds("arfagem", xy(out.t, out.th), COR.arf, [6, 3]),
                         ds("guinada", xy(out.t, out.psi), COR.gui, [2, 2])];
    chB.data.datasets = [ds("rotor esquerdo", xy(out.t, out.dL), COR.esq), ds("rotor direito", xy(out.t, out.dR), COR.dir, [6, 3])];
    for (const ch of [chA, chB]) {
      ch.options.scales.x.max = T1;
      ch.options.plugins.band = T.rajada ? { from: 0.2, to: 1.7, label: "rajada" } : {};
      ch.update();
    }
    const eixo = ["rolagem", "arfagem", "guinada"];
    $("t3-results").innerHTML =
      `<span>Erro acumulado (IAE): ${eixo.map((e, i) => `${e} <b>${fmt(out.iae[i], 2)}</b>`).join(" · ")} graus·s</span>` +
      `<span>Maior desvio: ${eixo.map((e, i) => `${e} <b>${fmt(out.maxdev[i], 1)}°</b>`).join(" · ")}</span>` +
      `<span>Maior torque no servo: <b>${fmt(out.tauServoMax_kgfcm, 2)} kgf·cm</b> (o DS215MG trava em 3,7 a 7,4 V)</span>` +
      `<span>${T.turb ? "Não diverge" : "Estável"}: <b>${(T.turb ? out.maxdev.every(v => v < 45) : out.stable) ? "sim" : "não"}</b></span>`;
  }

  function tabela() {
    const rows = Object.entries(res.testes).filter(([, t]) => t);
    const nome = k => k.startsWith("literatura") ? "literatura (30 ms + τ 33 ms)" : k;
    $("t3-tab").innerHTML = "<tr><th>Servo</th><th>Arfagem: 3 eixos (gangorra)</th><th>Guinada</th><th>Rolagem</th><th>Turbulência, desvio médio (rolagem · arfagem · guinada)</th><th>Maior torque no servo</th></tr>" +
      rows.map(([k, t]) => {
        const g = res.ganhos[k].ajuste;
        const tq = Math.max(t.arfagem_degrau.servo_torque_max_kgfcm, t.rolagem_30_graus.servo_torque_max_kgfcm, t.guinada_degrau.servo_torque_max_kgfcm, t.turbulencia.servo_torque_max_kgfcm);
        return `<tr${k === "20 ms" ? ' class="destaque"' : ""}><td>${nome(k)}</td><td>${fmt(t.arfagem_J_3eixos, 1)} <span class="meta">(${fmt(t.arfagem_J_gangorra, 1)})</span></td>` +
               `<td>${fmt(g.guinada.J, 1)}</td><td>${fmt(g.rolagem.J, 1)}</td>` +
               `<td>${t.turbulencia.rms_graus.map(v => fmt(v, 1) + "°").join(" · ")}</td><td>${fmt(tq, 2)} kgf·cm</td></tr>`;
      }).join("");
  }
})();
