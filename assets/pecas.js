/* Lista de peças v1 (14/12/2026). Preços de referência conferidos na fonte indicada em cada link.
   "estimado" = preço de referência + impostos de importação (Remessa Conforme) no câmbio abaixo.
   Itens em R$ vieram de loja ou anúncio já com impostos. Frete não incluído. */
"use strict";
const PECAS = (() => {
  const CAMBIO = 5.74;        // R$/US$, fechamento de 11/12/2026
  const ICMS = 0.17;          // "por dentro" (o anúncio do AliExpress que o Artur mostrou cobrava 17%)
  const LIMITE = 50, II = 0.60, DESCONTO = 30;  // até US$ 50: II zero; acima: 60% com desconto de US$ 30

  function estimar(preco, moeda, qtd) {
    if (preco == null) return null;
    if (moeda === "BRL") return preco * qtd;
    const V = preco * qtd;                                   // um pedido com a quantidade toda
    const ii = V > LIMITE ? Math.max(0, II * V - DESCONTO) : 0;
    return (V + ii) / (1 - ICMS) * CAMBIO;
  }

  const grupos = [
    { id: "drone", nome: "O drone", total: true, itens: [
      { item: "Motor", qtd: 2,
        a: { nome: "iFlight XING2 2506 1500KV", preco: 25.99, moeda: "USD", loja: "iFlight (loja oficial)", url: "https://shop.iflight.com/XING2-2506-FPV-Long-Range-Motor-Black-Pro1748", obs: "38,2 g" },
        b: { nome: "T-Motor F90 1500KV", preco: 35.99, moeda: "USD", loja: "Pyrodrone", url: "https://pyrodrone.com/products/t-motor-f90-2806-5-1500kv-long-range-motor", obs: "46,7 g; o modelo de propulsão foi validado com as tabelas dele" },
        porque: "Saiu do dimensionamento: hélice de 6\" em 4S pede ~1500KV. O XING2 é o mais leve das opções simuladas (474 g no total, ~13 min) e tem a resistência publicada, que entra no modelo." },
      { item: "Hélice (jogo 2 horárias + 2 anti-horárias)", qtd: 4,
        a: { nome: "T-Motor T6143 (6,1\" × 4,3\", 3 pás)", preco: 4.00, moeda: "USD", loja: "T-Motor (loja oficial)", url: "https://shop.tmotor.com/products/fpv-freestyle-drone-propellers-t6143" },
        b: { nome: "Outra 6\" de 3 pás (Gemfan, HQProp)", obs: "só se faltar a T6143; o modelo teria que ser refeito com os dados dela" },
        porque: "É exatamente a hélice cujos dados de bancada geraram os números do modelo. Os dois rotores giram em sentidos opostos para um anular o torque do outro. 4 jogos porque hélice quebra nos testes." },
      { item: "ESC (controlador dos motores)", qtd: 1,
        a: { nome: "Holybro Tekko32 F4 4in1 Mini 50A (AM32)", preco: 69.99, moeda: "USD", loja: "Holybro (loja oficial)", url: "https://holybro.com/products/tekko32-f4-4in1-mini-50a-escam32", obs: "15,6 g; 2 dos 4 canais ficam livres" },
        b: { nome: "Flywoo GOKU G55M 55A (AM32)", preco: 64.99, moeda: "USD", loja: "GetFPV", url: "https://www.getfpv.com/electronics/electronic-speed-controllers-esc/flywoo-goku-g55m-55a-3-6s-am32-4-in-1-esc-30x30.html" },
        porque: "Firmware AM32: DShot bidirecional (a rotação real volta para o filtro de vibração e para o log da pesquisa) e telemetria. 50 A por canal sobra para o pico de ~33 A do motor. Uma placa só, no corpo; os fios dos motores passam pelo eixo de inclinação com folga." },
      { item: "Controladora de voo", qtd: 1,
        a: { nome: "Holybro Kakute H743-Wing", preco: 105.00, moeda: "USD", loja: "Holybro (loja oficial)", url: "https://holybro.com/products/kakute-h743-wing", obs: "28 g; vem com capacitor 220 µF" },
        b: { nome: "Matek H743-WING V3", preco: 130.99, moeda: "USD", loja: "RaceDayQuads", url: "https://www.racedayquads.com/products/matek-h743-wing-v3-flight-controller", obs: "30 g; dois sensores de movimento" },
        porque: "Processador H743 (folga para compilar o ArduPilot com o controlador personalizado). Já tem regulador próprio para os servos (6 A), sensor de corrente e cartão microSD para os logs. Motores nas saídas 1–2 (DShot bidirecional) e servos nas 5–6, outro grupo de timer, a 333 Hz." },
      { item: "Servo de inclinação", qtd: 2,
        a: { nome: "KST DS215MG V8.0", preco: 242.92, moeda: "BRL", loja: "AliExpress (anúncio que você mostrou, com imposto)", obs: "R$ 201,59 + R$ 41,33 de imposto, 1 unidade por pedido" },
        b: { nome: "KST X12-508", preco: 40.00, moeda: "USD", loja: "eBay", url: "https://www.ebay.com/itm/122739565576", obs: "mesma carcaça e encaixe" },
        porque: "É o coração da pesquisa: digital, coreless, engrenagem metálica, 333 Hz. Folga de força de 2,7× a 5,2× no dimensionamento. Ainda é proposta: confirma depois das simulações." },
      { item: "Receptor do rádio", qtd: 1,
        a: { nome: "RadioMaster RP2 V2 (ExpressLRS)", preco: 18.99, moeda: "USD", loja: "RadioMaster (loja oficial)", url: "https://radiomasterrc.com/products/rp2-expresslrs-2-4ghz-nano-receiver", obs: "0,55 g" },
        b: { nome: "RadioMaster RP1 V2", obs: "mesmo receptor com antena externa" },
        porque: "ExpressLRS fala com o ArduPilot por uma porta serial (CRSF), com atraso baixo. Antena cerâmica basta para voo em sala." },
      { item: "Bateria 4S 1500 mAh", qtd: 3,
        a: { nome: "CNHL Black 4S 1500 mAh 100C", preco: 17.49, moeda: "USD", loja: "RaceDayQuads", url: "https://www.racedayquads.com/products/cnhl-black-series-14-8v-4s-1500mah-100c-lipo-battery-xt60", obs: "183 g (a do modelo)" },
        b: { nome: "Ovonic 4S 1550 mAh 120C", preco: 287.28, moeda: "BRL", loja: "Magazine Luiza (no Pix)", url: "https://www.magazineluiza.com.br/marcas/ovonic", obs: "venda no Brasil" },
        porque: "É a bateria usada no dimensionamento (peso e tempo de voo). Três para revezar: uma voa, uma carrega, uma esfria. Bateria de lítio nem sempre pode vir por correio internacional; se não vier, a opção B é vendida aqui." }
    ]},
    { id: "radio", nome: "Rádio, carga e segurança", total: true, itens: [
      { item: "Rádio (controle)", qtd: 1,
        a: { nome: "RadioMaster Pocket ELRS", preco: 64.99, moeda: "USD", loja: "Rotor Riot", url: "https://rotorriot.com/products/pocket-radio-controller-elrs", obs: "no Brasil, referência de ~R$ 700 a 785 (Buskando)" },
        b: { nome: "RadioMaster Boxer ELRS", obs: "mais chaves e maior" },
        porque: "Precisa de chaves livres: armar, modo de voo e a chave que troca PID ↔ MPC no ar. ExpressLRS e EdgeTX, o padrão atual." },
      { item: "Pilha 18650 para o rádio", qtd: 2,
        a: { nome: "18650 Li-ion 2600 mAh 3C", preco: 46.90, moeda: "BRL", loja: "Mercado Livre", url: "https://lista.mercadolivre.com.br/bateria-samsung-18650-2600mah" },
        porque: "O Pocket vem sem pilhas. Evite anúncios de \"6800 mAh\": esse tamanho não existe em 18650, é capacidade falsa." },
      { item: "Carregador", qtd: 1,
        a: { nome: "ToolkitRC M7AC", preco: 65.00, moeda: "USD", loja: "FlyFive33", url: "https://flyfive33.com/products/toolkitrc-m7ac-charger", obs: "outras lojas: US$ 75–91" },
        porque: "Liga direto na tomada, balanceia as células e mede a resistência interna (saúde da bateria). Também gera sinal PWM: serve para mexer o servo na bancada sem montar nada." },
      { item: "Bolsa antichamas para LiPo", qtd: 1,
        a: { nome: "Bolsa de segurança BETAFPV", preco: 11.95, moeda: "USD", loja: "rcdrone.top", url: "https://rcdrone.top/pt/products/betafpv-handbag" },
        b: { nome: "Bolsa Lipo Safe Ovonic 260×130×180 mm", preco: 201.63, moeda: "BRL", loja: "Magazine Luiza (no Pix)", url: "https://www.magazineluiza.com.br/busca/bolsa+safe/" },
        porque: "Carregar e guardar bateria de lítio dentro dela. Não é opcional." }
    ]},
    { id: "mec", nome: "Mecânica, fiação e consumíveis (fecha no CAD)", total: true, itens: [
      { item: "Reserva de orçamento", qtd: 1,
        a: { nome: "Rolamentos, eixo, braços de servo, fios, conectores, parafusos, microSD", preco: 350, moeda: "BRL", estimativa: true, loja: "estimativa sem fonte, vira lista detalhada depois do CAD" },
        porque: "As medidas exatas saem do CAD. Referências já achadas: rolamento 6800ZZ (10×19×5 mm) por ~2,37 € (RS), tubo de carbono 10×8×500 mm por ~US$ 9,39 (eBay), braços de servo KST 25T por US$ 2,50 o par (HeliDirect). Filamento PETG para a estrutura: provavelmente você já tem." }
    ]},
    { id: "res", nome: "Reservas (recomendado)", total: false, itens: [
      { item: "Motor reserva", qtd: 1, a: { nome: "iFlight XING2 2506 1500KV", preco: 25.99, moeda: "USD", loja: "iFlight", url: "https://shop.iflight.com/XING2-2506-FPV-Long-Range-Motor-Black-Pro1748" },
        porque: "Motor de fora da produção pode demorar semanas para chegar; um par diferente desequilibra o drone." },
      { item: "Servo reserva", qtd: 1, a: { nome: "KST DS215MG V8.0", preco: 242.92, moeda: "BRL", loja: "AliExpress (anúncio que você mostrou)" },
        porque: "Engrenagem quebra em queda. Sem reserva, a pesquisa para até chegar outro." }
    ]}
  ];

  for (const g of grupos) for (const it of g.itens) it.est = estimar(it.a.preco, it.a.moeda, it.qtd);
  const soma = f => grupos.filter(f).reduce((s, g) => s + g.itens.reduce((t, it) => t + (it.est || 0), 0), 0);
  return { CAMBIO, ICMS, grupos, estimar, total: soma(g => g.total), reservas: soma(g => !g.total),
           porGrupo: Object.fromEntries(grupos.map(g => [g.id, g.itens.reduce((t, it) => t + (it.est || 0), 0)])) };
})();
if (typeof module !== "undefined") module.exports = PECAS;
