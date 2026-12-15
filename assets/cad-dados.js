/* Tabelas da seção CAD, lidas de cad/massas.json e cad/conferir_com_cad.json (gerados pelos scripts da pasta cad/). */
(function () {
  "use strict";
  const $ = id => document.getElementById(id);
  if (!$("cad-stats")) return;
  const f = (v, d = 1) => Number(v).toLocaleString("pt-BR", { minimumFractionDigits: d, maximumFractionDigits: d });
  const e = (v, d = 2) => { const s = Number(v).toExponential(d).split("e"); return f(s[0], d) + "×10<sup>" + Number(s[1]) + "</sup>"; };
  const GR = { impressa: "Peças impressas (PETG)", bateria: "Bateria", propulsao: "Motores, hélices e porcas", eletronica: "Controladora, ESC, receptor, capacitor",
               mecanismo: "Rolamentos, tubos de carbono, discos metálicos", servo: "Servos", miudezas: "Miudezas (fios, XT60, parafusos)" };
  Promise.all([fetch("cad/massas.json").then(r => r.json()), fetch("cad/conferir_com_cad.json").then(r => r.json())]).then(([m, c]) => {
    const p = c.propulsao_cad;
    $("cad-stats").innerHTML = [
      [f(m.massa_total_g, 0) + " g", "peso total (" + f(m.massa_estimada_g, 0) + " g disso são estimativas)"],
      [f(m.braco_empuxo_mm, 1) + " mm", "braço do empuxo na arfagem: do CG até o eixo de inclinação (" + f(m.H_eixo_mm, 0) + " mm) + o motor que inclina junto"],
      [f(m.envergadura_mm / 10, 1) + " cm", "envergadura, de ponta a ponta das hélices"],
      [f(m.altura_mm / 10, 1) + " cm", "altura, do pé ao topo do eixo do motor"],
      [f(p.empuxo_peso_fim_bateria, 1), "empuxo / peso no fim da bateria (meta: 2 ou mais)"],
      ["~" + f(p.tempo_min, 0) + " min", "de pairado (estimativa; eram ~13 min com 480 g)"],
    ].map(([b, s]) => `<div class="stat"><b>${b}</b><span>${s}</span></div>`).join("");

    const tot = m.massa_total_g;
    $("cad-grupos").innerHTML = "<tr><th>Grupo</th><th>Massa</th><th>%</th></tr>" +
      Object.entries(m.massa_por_grupo_g).sort((a, b) => b[1] - a[1])
        .map(([k, v]) => `<tr><td>${GR[k] || k}</td><td>${f(v, 1)} g</td><td>${f(100 * v / tot, 0)}%</td></tr>`).join("") +
      `<tr><th>Total</th><th>${f(tot, 1)} g</th><th>100%</th></tr>`;

    const I = m.I_cg_kgm2, r = m.parte_que_gira;
    $("cad-inercias").innerHTML = "<tr><th>Grandeza</th><th>Valor</th><th>Para que serve</th></tr>" + [
      ["Centro de gravidade (X, Y, Z)", m.cg_mm.map(v => f(v, 1)).join(" · ") + " mm", "X e Y ≈ 0: o CG está embaixo do eixo, no meio. Z: abaixo do eixo de inclinação."],
      ["Inércia de rolagem I<sub>xx</sub>", e(I.Ixx_rolagem) + " kg·m²", "quanto o drone resiste a girar de lado (motores longe do centro: a maior; −19% contra a v1)"],
      ["Inércia de arfagem I<sub>yy</sub>", e(I.Iyy_arfagem) + " kg·m²", "a que importa na gangorra e no contraesterço"],
      ["Inércia de guinada I<sub>zz</sub>", e(I.Izz_guinada) + " kg·m²", "girar em torno do eixo vertical"],
      ["Parte que gira (um lado)", f(r.massa_g, 1) + " g", "disco, cubo, eixo, suporte, motor, hélice e porca (o braço 20 × 18 não gira)"],
      ["Inércia da parte que gira, no eixo do servo", e(r.Im_eixo_kgm2) + " kg·m²", "o que o servo precisa girar; " + f(100 * r.Im_motor_helice_sozinhos_kgm2 / r.Im_eixo_kgm2, 0) + "% disso é motor + hélice"],
      ["Bateria deslocada para a frente", f(m.bateria_dx_mm, 1) + " mm", "põe o CG exatamente embaixo do eixo (X = 0)"],
      ["Altura dos pinos da gangorra", f(m.pino_gangorra_z_mm, 1) + " mm", "abaixo do eixo de inclinação, no CG"],
    ].map(l => `<tr><td>${l[0]}</td><td>${l[1]}</td><td class="meta">${l[2]}</td></tr>`).join("");

    $("cad-config").innerHTML = "<tr><th>Nível da bateria (pilar)</th><th>Peso</th><th>Braço do empuxo</th><th>I<sub>yy</sub> (arfagem)</th><th>Contraesterço (comando de 5°)</th></tr>" +
      m.configuracoes_bateria.map(k => {
        const s = c["CAD, bateria " + k.bateria_desce_mm + " mm abaixo"];
        return `<tr${k.bateria_desce_mm === m.bateria_desce_mm ? ' class="destaque"' : ""}><td>${f(k.bateria_desce_mm, 0)} mm${k.bateria_desce_mm === m.bateria_desce_mm ? " (padrão)" : ""}${k.pilar_comprimento_mm ? " (" + f(k.pilar_comprimento_mm, 0) + " mm)" : ""}</td><td>${f(k.massa_g, 0)} g</td><td>${f(k.braco_empuxo_mm, 1)} mm</td><td>${e(k.Iyy)} kg·m²</td><td>${f(s.recuo_graus, 2)}°</td></tr>`;
      }).join("") +
      `<tr><td class="meta">hipótese da gangorra v1</td><td class="meta">500 g</td><td class="meta">50 mm</td><td class="meta">${e(1.24e-3)} kg·m²</td><td class="meta">${f(c["v1 (hipóteses)"].recuo_graus, 2)}°</td></tr>`;

    const casos = ["v1 (hipóteses)", ...m.configuracoes_bateria.map(k => "CAD, bateria " + k.bateria_desce_mm + " mm abaixo")];
    const nomes = { "v1 (hipóteses)": "hipótese v1" };
    const servos = Object.keys(c["v1 (hipóteses)"].melhor_IAE_grade_ampliada);
    $("cad-sim").innerHTML = "<tr><th>Atraso do servo</th>" + casos.map(k => `<th>${nomes[k] || k.replace("CAD, bateria ", "bateria −").replace(" abaixo", "")}</th>`).join("") + "</tr>" +
      servos.map(s => "<tr><td>" + s.replace("literatura 30 ms + τ 33 ms", "servo da literatura (30 ms + τ 33 ms)") + "</td>" + casos.map(k => {
        const v = c[k].melhor_IAE_grade_ampliada[s];
        return v ? `<td>${f(v.J, 1)} <span class="meta">(${f(v.desvio_rajada_graus, 0)}°)</span></td>` : `<td><b>sem PID estável</b></td>`;
      }).join("") + "</tr>").join("");

    const vf = m.verificacoes, fx = vf.faixas, fr = vf.fio_resumo;
    const sg = (v, d = 0) => (v > 0 ? "+" : v < 0 ? "−" : "") + f(Math.abs(v), d) + "°";
    const faixa = "de " + sg(Math.min(...vf.angulos)) + " a " + sg(Math.max(...vf.angulos));
    $("cad-verif").innerHTML = "<tr><th>Checagem</th><th>Resultado</th></tr>" + [
      ["Menor distância entre motor/hélice e qualquer peça fixa, com o rotor " + faixa + " (curso inteiro do servo, com o cubo do mestrado e com o do tiltrotor)",
        f(Math.min(...vf.folga_mm), 1) + " mm em todos os ângulos (é o motor girando perto da ponta do braço; o braço é redondo, então a distância não muda com a inclinação)"],
      ["Suporte do motor × ponta do braço (folga entre o que gira e o que fica parado)", f(Math.min(...vf.folga_suporte_mm), 1) + " mm, em todos os ângulos"],
      ["Cubo e disco do servo × viga, " + faixa, f(vf.cubo_viga_mm, 1) + " mm (cubo do tiltrotor: " + f(vf.cubo_tiltrotor_viga_mm, 1) + " mm)"],
      ["Fio do motor no mestrado (rotor de −25° a +25°)", "passa sem encostar em nada (folga de " + f(fr.mestrado_uso_folga_min_mm, 1) + " mm ou mais) e entra quase reto na janela do cubo (até " + fr.mestrado_uso_entrada_max_graus + "°)"],
      ["Fio do motor com o cubo do tiltrotor (rotor de −25° a +90°)", "passa sem encostar (folga de " + f(fr.tiltrotor_uso_folga_min_mm, 1) + " mm ou mais) e entra na janela com até " + fr.tiltrotor_uso_entrada_max_graus + "°"],
      ["Fio do motor no fim do curso do servo (só se algo der errado)", "passa raspando (" + f(fr.fim_de_curso_folga_min_mm, 1) + " mm na conta com fio reto), sem prender. Deixe ~" + f(Math.ceil(fr.sobra_de_fio_mm / 5) * 5, 0) + " mm de fio sobrando embaixo do cubo"],
      ["Curso do rotor com o cubo do tiltrotor (futuro)", sg(fx.tiltrotor_graus[0], 1) + " a " + sg(fx.tiltrotor_graus[1], 1) + ": cobre −25° a +90° com " + f(fx.tiltrotor_sobra_graus.frente, 1) + "° de sobra de cada lado (~" + f(fx.tiltrotor_sobra_graus.pior_caso, 0) + "° no pior encaixe do estriado)"],
      ["Eixo × furo do braço", f(vf.eixo_braco_mm, 1) + " mm de cada lado (o eixo só encosta nos rolamentos)"],
      ["Ponta da hélice × lateral do drone (lado da gangorra)", f(vf.helice_lateral_y_mm, 1) + " mm"],
      ["Todas as peças impressas cabem na mesa da Ender-3 V3 SE (220 × 220 × 220 mm)", m.impressas.every(i => i.cabe_na_mesa) ? "sim" : "não"],
    ].map(l => `<tr><td>${l[0]}</td><td>${l[1]}</td></tr>`).join("");

    const NOTA = {
      viga_do_eixo: "PETG, 4 paredes, 40% giroide. Convés (fundo) na mesa, sem suporte. Os soquetes têm furo em gota: imprima antes um anel de teste de 20,1 mm e ajuste a folga com o tubo na mão. Não aperte demais a braçadeira: nas laterais do soquete as camadas trabalham descoladas umas das outras.",
      corpo: "PETG, 3 paredes (a casca de 1,2 mm é só parede). Fundo na mesa, aberto em cima, sem suporte. Depois de impresso: 8 insertos M2 nos pinos da controladora e do ESC (com ferro de solda).",
      tampa_dos_servos: "PETG, 4 paredes, 40%. Plana na mesa, blocos das pontas para cima.",
      patim_da_bateria: "PETG, 3 paredes, 30%. Deitado na mesa, sem suporte. Cole uma espuma de 2 mm (EVA ou antiderrapante) em cima da bandeja. Se quiser amortecer os pousos, tiras de TPU ou borracha embaixo da moldura.",
      tampao_do_pilar: "PETG, 100%, em pé. 8 por jogo de pilares (2 em cada). Inserto M3 com ferro de solda, depois cole no tubo com epóxi.",
      suporte_da_gangorra: "Só para a gangorra (teste), não voa. PETG, 4 paredes, 40%. Deitado, face de fora na mesa. Aparafusa nos furos M3 embaixo da ponte.",
      cubo_do_servo: "PETG, 100% (ou 6 paredes). Flange na mesa. Imprima só com o braço de alumínio do servo na mão: o bolsão tem a forma dele (estimativa) e precisa encaixar sem folga.",
      cubo_do_servo_tiltrotor: "Só para o tiltrotor (futuro): não precisa imprimir agora. Igual ao do mestrado, com o bolsão do braço e a janela dos fios girados 32,5°. Flange na mesa.",
      suporte_do_motor: "PETG obrigatório (o motor esquenta), 6 paredes, 60% giroide. Prato do motor na mesa. Parafusos do motor: M3 × 8 com arruela de 1 mm (no máximo 4 mm dentro do motor).",
    };
    $("cad-imp").innerHTML = "<tr><th>Peça</th><th>Qtd.</th><th>Massa (todas)</th><th>Tamanho (mm)</th><th>Como imprimir</th></tr>" +
      m.impressas.map(i => {
        const id = i.arquivo.replace("stl/", "").replace(".stl", "");
        const extra = i.so_tiltrotor ? " (futuro)" : i.so_teste ? " (teste)" : "";
        return `<tr${i.so_tiltrotor || i.so_teste ? ' class="meta"' : ""}><td><a href="https://github.com/Artur-Brasileiro/Bicoptero/raw/main/cad/${i.arquivo}">${id.replace(/_/g, " ")}</a>${extra}</td><td>${i.quantidade}</td><td>${f(i.massa_g, 1)} g</td><td>${i.caixa_mm.map(v => f(v, 0)).join(" × ")}</td><td class="meta">${NOTA[id] || ""}</td></tr>`;
      }).join("");
  }).catch(err => { $("cad-stats").innerHTML = '<p class="meta">Não consegui ler os números do CAD (' + err.message + "). Abra a página por um servidor (GitHub Pages), não direto do arquivo.</p>"; });
})();
