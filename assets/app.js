"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const fmt = (v, d = 1) => v.toLocaleString("pt-BR", { minimumFractionDigits: d, maximumFractionDigits: d });
  const BLUE = "#0b3d91", ORANGE = "#b35806", GREY = "#8c8c8c", GREEN = "#2d6a3e";

  Chart.defaults.font.family = getComputedStyle(document.body).fontFamily;
  Chart.defaults.font.size = 12;
  Chart.defaults.color = "#3a3f47";
  Chart.defaults.animation = false;
  Chart.defaults.locale = "pt-BR";

  // faixa sombreada (ex.: período da rajada)
  const bandPlugin = {
    id: "band",
    beforeDatasetsDraw(chart, args, opts) {
      if (!opts || opts.from == null) return;
      const { ctx, chartArea: a, scales: { x } } = chart;
      const x0 = x.getPixelForValue(opts.from), x1 = x.getPixelForValue(opts.to);
      ctx.save(); ctx.fillStyle = opts.color || "rgba(0,0,0,0.06)";
      ctx.fillRect(Math.max(x0, a.left), a.top, Math.min(x1, a.right) - Math.max(x0, a.left), a.bottom - a.top);
      if (opts.label) { ctx.fillStyle = "#6b6b6b"; ctx.font = "11px " + Chart.defaults.font.family; ctx.fillText(opts.label, Math.max(x0, a.left) + 6, a.top + 14); }
      ctx.restore();
    }
  };
  Chart.register(bandPlugin);

  const xy = (xs, ys) => xs.map((x, i) => ({ x, y: ys[i] }));
  const lineDS = (label, data, color, opts = {}) => Object.assign({ label, data, borderColor: color, backgroundColor: color, borderWidth: 2, pointRadius: 0, tension: 0 }, opts);

  /* ======================= Gangorra virtual ======================= */
  // ganhos de partida = melhor PID da v4 para o servo de 20 ms (cad/v4/conferir_v4.json)
  const BASE = { Kang: 12, Kp: 0.1413, Kd: 0.002 };
  let gains = { ...BASE }, tunedInfo = null;
  const gIds = ["g-delay", "g-tau", "g-wmax", "g-gain", "g-gust", "g-H"];
  const gChart = new Chart($("g-chart"), {
    type: "line",
    data: { datasets: [] },
    options: {
      maintainAspectRatio: false, parsing: false,
      scales: {
        x: { type: "linear", min: 0, max: 3, title: { display: true, text: "tempo (s)" } },
        y: { title: { display: true, text: "arfagem do corpo (°)" }, suggestedMin: -10, suggestedMax: 10 },
        y2: { position: "right", title: { display: true, text: "inclinação do rotor (°)" }, min: -30, max: 30, ticks: { stepSize: 10 }, grid: { drawOnChartArea: false } }
      },
      plugins: { band: { from: 0.2, to: 1.7, label: "rajada" }, legend: { position: "bottom" } }
    }
  });
  function gRead() {
    const v = Object.fromEntries(gIds.map(id => [id, parseFloat($(id).value)]));
    const mult = 3 ** v["g-gain"];
    $("g-delay-o").textContent = v["g-delay"] + " ms";
    $("g-tau-o").textContent = v["g-tau"] + " ms";
    $("g-wmax-o").textContent = v["g-wmax"] + " °/s";
    $("g-gain-o").textContent = "×" + fmt(mult, 2);
    $("g-gust-o").textContent = fmt(v["g-gust"], 3) + " N·m";
    $("g-H-o").textContent = fmt(10 * v["g-H"], 1) + " mm";
    const sv = SIM.servo({ tau: v["g-tau"] / 1000, delay: v["g-delay"] / 1000, wmax: v["g-wmax"] * SIM.DEG });
    const pl = SIM.plant({ ...SIM.V4, H: v["g-H"] / 100 });   // drone v4; o controle de H só muda o braço
    return { v, mult, sv, pl };
  }
  function gRun() {
    const { v, mult, sv, pl } = gRead();
    const Kang = gains.Kang * Math.min(1, mult), Kp = gains.Kp * mult, Kd = gains.Kd * mult;
    const r = SIM.simulate({ Kang, Kp, Ki: Kp, Kd, sv, pl, test: SIM.gustTest(v["g-gust"]), record: 4 });
    gChart.data.datasets = [
      lineDS("arfagem do corpo", xy(r.t, r.th), BLUE, { borderWidth: 2.2 }),
      lineDS("inclinação do rotor (servo)", xy(r.t, r.al), ORANGE, { borderDash: [5, 3], borderWidth: 1.3, yAxisID: "y2" })
    ];
    gChart.update();
    const z = SIM.nmpZero(pl);
    $("g-results").innerHTML =
      `<span>Erro acumulado nesta rajada (IAE): <b>${fmt(r.iae, 2)} graus·s</b></span>` +
      `<span>Maior desvio: <b>${fmt(r.maxdev, 1)}°</b></span>` +
      `<span>Estável: <b>${r.stable ? "sim" : "não (oscila ou diverge)"}</b></span>` +
      `<span>Ganhos: <b>Kang ${fmt(Kang, 1)} · Kp = Ki ${fmt(Kp, 3)} · Kd ${fmt(Kd, 3)}</b></span>` +
      `<span>Zero do contraesterço: <b>${fmt(z / (2 * Math.PI), 1)} Hz</b></span>` +
      (tunedInfo ? `<span>${tunedInfo}</span>` : "");
  }
  gIds.forEach(id => $(id).addEventListener("input", gRun));
  $("g-tune").addEventListener("click", () => {
    const btn = $("g-tune"); btn.disabled = true; btn.textContent = "Procurando...";
    setTimeout(() => {
      const { v, sv, pl } = gRead();
      const best = SIM.tuneAmplo(sv, pl, v["g-gust"] || 0.02);
      if (best) {
        gains = { Kang: best.Kang, Kp: best.Kp, Kd: best.Kd };
        $("g-gain").value = 0;
        tunedInfo = `Melhor PID achado para este servo: erro do degrau + rajada = <b>${fmt(best.J, 2)} graus·s</b>`;
      } else {
        tunedInfo = "Nenhum PID da grade ficou estável com margem para este servo.";
      }
      btn.disabled = false; btn.textContent = "Achar o melhor PID para este servo";
      gRun();
    }, 30);
  });
  $("g-reset").addEventListener("click", () => {
    const def = { "g-delay": 20, "g-tau": 20, "g-wmax": 900, "g-gain": 0, "g-gust": 0.02, "g-H": 5.06 };
    Object.entries(def).forEach(([k, val]) => ($(k).value = val));
    gains = { ...BASE }; tunedInfo = null; gRun();
  });
  gRun();

  // resultado da busca completa: melhor erro do PID × atraso do servo (v4: cad/v4/conferir_v4.json; v1: hipóteses de 14/12)
  new Chart($("g-delay-chart"), {
    type: "line",
    data: {
      datasets: [
        lineDS("drone v4 (τ = 20 ms)", [[5, 3.79], [10, 4.86], [20, 7.34], [30, 9.83], [40, 13.45]].map(([x, y]) => ({ x, y })), BLUE, { pointRadius: 3.5, borderWidth: 2.2 }),
        { label: "v4 com o servo da literatura (30 ms + τ 33 ms)", data: [{ x: 30, y: 10.17 }], type: "scatter", pointStyle: "star", pointRadius: 9, borderColor: "#4d4d4d", backgroundColor: "#4d4d4d" },
        lineDS("hipóteses da v1, 14/12 (histórico)", [[5, 6.90], [10, 8.75], [20, 11.32], [30, 14.78], [40, 32.28]].map(([x, y]) => ({ x, y })), "#9aa0a8", { pointRadius: 2.5, borderDash: [6, 3], borderWidth: 1.3 })
      ]
    },
    options: {
      maintainAspectRatio: false, parsing: false,
      scales: { x: { type: "linear", min: 0, max: 45, title: { display: true, text: "atraso puro do servo (ms)" } },
                y: { min: 0, max: 35, title: { display: true, text: "melhor IAE (graus·s) — menor = melhor" } } },
      plugins: { legend: { position: "bottom" }, title: { display: true, text: "Na v4, o melhor PID erra 3,5× mais com 40 ms de atraso do que com 5 ms" } }
    }
  });

  /* ======================= Contraesterço ======================= */
  const cIds = ["c-H", "c-Im", "c-M", "c-Ib"];
  const cChart = new Chart($("c-chart"), {
    type: "line", data: { datasets: [] },
    options: {
      maintainAspectRatio: false, parsing: false,
      scales: {
        x: { type: "linear", min: 0, max: 40, title: { display: true, text: "tempo após o comando (ms)" } },
        y: { title: { display: true, text: "arfagem do corpo (°)" } },
        y2: { position: "right", min: 0, max: 6, title: { display: true, text: "inclinação do rotor (°)" }, grid: { drawOnChartArea: false } }
      },
      plugins: { legend: { position: "bottom" } }
    }
  });
  function cRun() {
    const v = Object.fromEntries(cIds.map(id => [id, parseFloat($(id).value)]));
    $("c-H-o").textContent = fmt(10 * v["c-H"], 1) + " mm";
    $("c-Im-o").textContent = v["c-Im"] + " g·cm²";
    $("c-M-o").textContent = fmt(v["c-M"], 2) + " kg";
    $("c-Ib-o").textContent = fmt(v["c-Ib"] / 10, 1) + "×10⁻³ kg·m²";
    const pl = SIM.plant({ M: v["c-M"], H: v["c-H"] / 100, ImSingle: v["c-Im"] * 1e-7, Ib: v["c-Ib"] * 1e-4 });
    const sv = SIM.servo({ tau: 0.020, delay: 0 });
    const r = SIM.simulate({ Kang: 0, Kp: 0, Ki: 0, Kd: 0, sv, pl, dt: 1e-4, record: 2,
      test: { T: 0.08, ref: () => 0, dist: () => 0 }, openLoop: t => (t >= 0.005 ? 5 * SIM.DEG : 0) });
    const tms = r.t.map(t => (t - 0.005) * 1000);
    cChart.data.datasets = [
      lineDS("arfagem do corpo", xy(tms, r.th), BLUE, { borderWidth: 2.2 }),
      lineDS("inclinação do rotor", xy(tms, r.al), ORANGE, { borderDash: [5, 3], borderWidth: 1.3, yAxisID: "y2" }),
      lineDS("zero", [{ x: 0, y: 0 }, { x: 40, y: 0 }], "#9aa0a8", { borderWidth: 1 })
    ];
    const minTh = Math.min(...r.th);
    cChart.options.scales.y.min = Math.min(-0.05, 1.6 * minTh);
    cChart.options.scales.y.max = Math.max(0.2, -2.5 * minTh);
    cChart.update();
    let tBack = null;
    for (let i = 0; i < r.th.length; i++) if (tms[i] > 1 && r.th[i] > 0) { tBack = tms[i]; break; }
    const z = SIM.nmpZero(pl);
    $("c-results").innerHTML =
      `<span>Recuo para o lado errado: <b>${fmt(minTh, 3)}°</b></span>` +
      `<span>Volta ao lado certo em: <b>${tBack == null ? "mais de 70" : fmt(tBack, 0)} ms</b></span>` +
      `<span>Zero de fase não mínima: <b>${fmt(z, 0)} rad/s (${fmt(z / (2 * Math.PI), 1)} Hz)</b></span>`;
  }
  cIds.forEach(id => $(id).addEventListener("input", cRun));
  cRun();

  /* ======================= Carga no servo ======================= */
  const SERVOS = { ds74: { name: "DS215MG a 7,4 V", stall: 3.7, t60: 0.05 }, ds84: { name: "DS215MG a 8,4 V", stall: 4.0, t60: 0.05 },
                   x12: { name: "X12-508 a 8,4 V", stall: 6.2, t60: 0.07 }, es: { name: "ES9257 a 4,8 V", stall: 2.5, t60: 0.08 } };
  const sChart = new Chart($("s-chart"), {
    type: "bar", data: { labels: [], datasets: [] },
    options: { maintainAspectRatio: false, indexAxis: "y",
      scales: { x: { min: 0, title: { display: true, text: "kgf·cm" } } },
      plugins: { legend: { display: false } } }
  });
  function sRun() {
    const M = parseFloat($("s-M").value), propIn = parseInt($("s-prop").value), p = parseFloat($("s-p").value), sv = SERVOS[$("s-servo").value];
    $("s-M-o").textContent = fmt(M, 2) + " kg"; $("s-prop-o").textContent = propIn + "\""; $("s-p-o").textContent = fmt(p, 1) + " rad/s"; $("s-servo-o").textContent = "";
    const r = SIM.servoLoad({ M, propIn, p, stallKgfcm: sv.stall, t60: sv.t60 });
    sChart.data.labels = ["acelerar a parte que gira", "efeito giroscópio", "resto (desalinhamento, atrito, peso)", "TOTAL pedido", "força máxima do servo"];
    sChart.data.datasets = [{ data: [r.acc, r.gyro, r.other, r.peak, sv.stall], backgroundColor: [BLUE, ORANGE, GREY, "#1d1f23", GREEN] }];
    sChart.update();
    $("s-results").innerHTML =
      `<span>Folga de força: <b>${fmt(r.margin, 1)}×</b></span>` +
      `<span>Velocidade que sobra sob essa carga: <b>${fmt(100 * r.speedLeft, 0)}%</b></span>` +
      `<span>Rotação máxima estimada: <b>${fmt(r.rpmMax, 0)} rpm</b></span>`;
  }
  ["s-M", "s-prop", "s-p", "s-servo"].forEach(id => $(id).addEventListener("input", sRun));
  sRun();

  /* ======================= Propulsão ======================= */
  const fill = (sel, obj, def) => { Object.keys(obj).forEach(k => { const o = document.createElement("option"); o.value = k; o.textContent = obj[k].name || k; if (k === def) o.selected = true; sel.appendChild(o); }); };
  fill($("p-prop"), SIM.PROPS, "6in"); fill($("p-motor"), SIM.MOTORS, "XING2 2506 1500KV"); fill($("p-batt"), SIM.BATTS, "4S 1500 (183 g)");
  function pRun() {
    const pk = $("p-prop").value, mk = $("p-motor").value, bk = $("p-batt").value;
    const r = SIM.propulsion(pk, mk, bk);
    const warn = r.TW < 2 ? ` <span class="tag no">abaixo de 2: pouca sobra</span>` : "";
    const notes = [SIM.PROPS[pk].note, SIM.MOTORS[mk].note].filter(Boolean);
    $("p-results").innerHTML =
      `<span>Peso total: <b>${fmt(r.auw, 0)} g</b></span>` +
      `<span>Empuxo/peso (fim da bateria): <b>${fmt(r.TW, 2)}</b>${warn}</span>` +
      `<span>Acelerador de pairado: <b>${fmt(r.hoverPct, 0)}%</b></span>` +
      `<span>Potência no pairado: <b>${fmt(r.Pw, 0)} W</b> (${fmt(r.gW, 1)} g/W)</span>` +
      `<span>Tempo de pairado: <b>${fmt(r.tMin, 1)} min</b></span>` +
      `<span>Carga giroscópica no servo: <b>${fmt(r.gyro, 2)} kgf·cm</b></span>` +
      `<span>Reação do motor: <b>${fmt(r.tauMs, 0)} ms</b></span>` +
      `<span>Largura total: <b>${fmt(r.spanCm, 0)} cm</b></span>` +
      (notes.length ? `<span class="meta">Atenção: ${notes.join("; ")}.</span>` : "");
  }
  ["p-prop", "p-motor", "p-batt"].forEach(id => $(id).addEventListener("input", pRun));
  pRun();

  const combos = [["5in", "F60 PRO V 1750KV", "5\" + F60 1750KV"], ["6in", "XING2 2506 1500KV", "6\" + XING2 2506 1500KV"],
                  ["6in", "F90 1500KV", "6\" + F90 1500KV"], ["7in", "F90 1300KV", "7\" + F90 1300KV"]];
  const rows = combos.map(([pk, mk, label]) => ({ label, r: SIM.propulsion(pk, mk, "4S 1500 (183 g)"), pick: mk === "XING2 2506 1500KV" }));
  new Chart($("p-chart"), {
    type: "bar",
    data: { labels: rows.map(x => x.label), datasets: [
      { label: "tempo de pairado (min)", data: rows.map(x => x.r.tMin), backgroundColor: rows.map(x => x.pick ? BLUE : "#9db3d9"), yAxisID: "y" },
      { label: "empuxo/peso", data: rows.map(x => x.r.TW), type: "line", borderColor: ORANGE, backgroundColor: ORANGE, pointRadius: 5, yAxisID: "y2" },
      { label: "reação do motor (ms ÷ 10)", data: rows.map(x => x.r.tauMs / 10), type: "line", borderColor: GREY, backgroundColor: GREY, borderDash: [5, 3], pointRadius: 4, yAxisID: "y2" }
    ] },
    options: { maintainAspectRatio: false,
      scales: { y: { min: 0, max: 18, title: { display: true, text: "minutos" } }, y2: { position: "right", min: 0, max: 4.5, grid: { drawOnChartArea: false }, title: { display: true, text: "empuxo/peso · ms÷10" } } },
      plugins: { legend: { position: "bottom" } } }
  });
  const th = "<tr><th>Opção (4S 1500 mAh)</th><th>Peso</th><th>Empuxo/peso</th><th>Pairado</th><th>Tempo</th><th>Giroscópio no servo</th><th>Reação do motor</th><th>Largura</th></tr>";
  $("p-table").innerHTML = th + rows.map(({ label, r, pick }) =>
    `<tr class="${pick ? "hl" : ""}"><td>${label}${pick ? " (recomendado)" : ""}</td><td>${fmt(r.auw, 0)} g</td><td>${fmt(r.TW, 2)}</td><td>${fmt(r.hoverPct, 0)}%</td><td>${fmt(r.tMin, 1)} min</td><td>${fmt(r.gyro, 2)} kgf·cm</td><td>${fmt(r.tauMs, 0)} ms</td><td>${fmt(r.spanCm, 0)} cm</td></tr>`).join("");

  /* ======================= lista de peças ======================= */
  if (typeof PECAS !== "undefined") {
    const brl = v => v.toLocaleString("pt-BR", { style: "currency", currency: "BRL", maximumFractionDigits: 0 });
    const ref = o => {
      if (!o || o.preco == null) return "";
      const fr = v => brl(v).replace(/\s/g, " ");
      if (o.estimativa) return fr(o.preco) + " (estimativa)";
      let t = fr(o.preco);
      if (o.imposto) t += " + " + fr(o.imposto) + " de imposto";
      if (o.frete) t += " + " + fr(o.frete) + " de frete";
      if (o.imposto || o.frete) t += " = <b>" + fr(PECAS.tot(o)) + "</b>";
      return t;
    };
    const opt = (o, tag) => !o ? "" : `<p class="opt"><span class="tag ${tag === "A" ? "ok" : "prop"}">${tag}</span>` +
      (o.url ? `<a href="${o.url}" rel="noopener">${o.nome}</a>` : `<b>${o.nome}</b>`) +
      (o.preco != null ? ` · ${ref(o)}` : "") + (o.loja ? ` · <span class="meta">${o.loja}</span>` : "") +
      (o.obs ? ` · <span class="meta">${o.obs}</span>` : "") + `</p>`;
    $("pc-lista").innerHTML = PECAS.grupos.map(g => `<h3>${g.nome}${g.total ? "" : " — fora do total"}</h3>` +
      g.itens.map(it => `<div class="card peca"><div class="peca-top"><h4>${it.item} <span class="meta">× ${it.qtd}</span></h4>` +
        `<span class="peca-est">${it.est == null ? "—" : brl(it.est)}</span></div>` +
        `<p>${it.porque}</p>${opt(it.a, "A")}${opt(it.b, "B")}</div>`).join("") +
      `<p class="peca-sub">Subtotal: <b>${brl(PECAS.porGrupo[g.id])}</b></p>`).join("");
    $("pc-resumo").innerHTML =
      `<div class="stat"><b>${brl(PECAS.porGrupo.drone)}</b><span>o drone (motores, hélices, ESC, controladora, servos, receptor, baterias)</span></div>` +
      `<div class="stat"><b>${brl(PECAS.total)}</b><span>total estimado: drone + rádio, carregador e segurança + mecânica</span></div>` +
      `<div class="stat"><b>${brl(PECAS.total + PECAS.reservas)}</b><span>com motor e servo de reserva</span></div>`;
  }

  /* ======================= navegação ativa ======================= */
  const links = [...document.querySelectorAll("nav.side a")];
  const map = new Map(links.map(a => [a.getAttribute("href").slice(1), a]));
  const obs = new IntersectionObserver(entries => {
    entries.forEach(e => { if (e.isIntersecting) { links.forEach(a => a.classList.remove("active")); const a = map.get(e.target.id); if (a) a.classList.add("active"); } });
  }, { rootMargin: "-10% 0px -80% 0px" });
  document.querySelectorAll("section[id], h3[id]").forEach(el => map.has(el.id) && obs.observe(el));
})();
