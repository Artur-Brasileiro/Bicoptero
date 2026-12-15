/* Lista de peças v2 (14/12/2026, ~23h). Preços vistos no Mercado Livre e no AliExpress (em reais, para entrega
   em Ituiutaba-MG). No AliExpress, "imposto" é o valor que o próprio site mostra como "impostos estimados".
   A v1 usava preço de loja americana + imposto calculado e ficou abaixo do real (bateria: R$ 124 contra R$ 300). */
"use strict";
const PECAS = (() => {
  const tot = o => (o && o.preco != null) ? o.preco + (o.imposto || 0) + (o.frete || 0) : null;
  const AE = "AliExpress", ML = "Mercado Livre";

  const grupos = [
    { id: "drone", nome: "O drone", total: true, itens: [
      { item: "Motor", qtd: 2,
        a: { nome: "iFlight XING2 2506 1500KV", preco: 129.99, imposto: 26.66, loja: AE + " (SkyForge FPV Store)", url: "https://pt.aliexpress.com/item/1005013474356169.html", obs: "38,2 g; escolher a variante 1500KV; outros anúncios vão de R$ 126 a R$ 228 + imposto" },
        b: { nome: "T-Motor F90 1500KV", preco: 210.99, loja: AE, url: "https://pt.aliexpress.com/w/wholesale-t-motor-f90-1500kv.html", obs: "+ imposto; 46,7 g; o modelo de propulsão foi validado com as tabelas dele" },
        porque: "Saiu do dimensionamento: hélice de 6\" em 4S pede ~1500KV. O XING2 é o mais leve das opções simuladas (~480 g no total, ~13 min) e tem a resistência publicada, que entra no modelo." },
      { item: "Hélice (pacote com 2 pares)", qtd: 3,
        a: { nome: "T-Motor T6143 (6,1\" × 4,3\", 3 pás)", preco: 73.09, imposto: 14.99, loja: AE, url: "https://pt.aliexpress.com/item/1005008790464875.html", obs: "cada pacote: 2 horárias + 2 anti-horárias" },
        b: { nome: "Outra 6\" de 3 pás (Gemfan, HQProp)", obs: "só se faltar a T6143; o modelo teria que ser refeito com os dados dela" },
        porque: "É exatamente a hélice cujos dados de bancada geraram os números do modelo. Os dois rotores giram em sentidos opostos para um anular o torque do outro. 3 pacotes (12 hélices): na gangorra e no suporte quase não quebram; o gasto vem no voo livre." },
      { item: "ESC (controlador dos motores)", qtd: 1,
        a: { nome: "Holybro Tekko32 F4 4in1 Mini 50A (AM32)", preco: 385.99, imposto: 132.60, loja: AE + " (Loja Drone SkyVolt)", url: "https://pt.aliexpress.com/item/1005013070328773.html", obs: "2 dos 4 canais ficam livres" },
        porque: "Firmware AM32: DShot bidirecional (a rotação real volta para o filtro de vibração e para o log da pesquisa) e telemetria. 50 A por canal sobra para o pico de ~33 A do motor. Uma placa só, no corpo; os fios dos motores passam pelo eixo de inclinação com folga." },
      { item: "Controladora de voo", qtd: 1,
        a: { nome: "Holybro Kakute H743-Wing", preco: 728.78, imposto: 450.57, frete: 43.17, loja: AE + " (SmartChip Store)", url: "https://pt.aliexpress.com/item/1005012608586490.html", obs: "28 g; vem com capacitor 220 µF; confira se a loja é confiável" },
        b: { nome: "Holybro Kakute H743-Wing", preco: 1493, loja: ML, url: "https://www.mercadolivre.com.br/controlador-de-voo-holybro-kakute-h743-para-aviao-rc/up/MLBU6318758658", obs: "venda no Brasil" },
        porque: "Processador H743 (folga para compilar o ArduPilot com o controlador personalizado). Já tem regulador próprio para os servos (6 A), sensor de corrente e cartão microSD para os logs. Motores nas saídas 1–2 (DShot bidirecional) e servos nas 5–6, outro grupo de timer, a 333 Hz. A Matek H743-WING V3 é equivalente e aparece por R$ 490 a 740 + imposto no AliExpress, mas é exatamente a placa com cópias falsas vendidas lá." },
      { item: "Servo de inclinação", qtd: 2,
        a: { nome: "KST DS215MG V8.0", preco: 201.59, imposto: 41.33, loja: AE + " (anúncio que você mostrou)", obs: "1 unidade por pedido" },
        b: { nome: "KST X12-508", obs: "mesma carcaça e encaixe; preço a conferir" },
        porque: "É o coração da pesquisa: digital, coreless, engrenagem metálica, 333 Hz. Folga de força de 2,7× a 5,2× no dimensionamento. Ainda é proposta: confirma depois das simulações." },
      { item: "Receptor do rádio", qtd: 1,
        a: { nome: "RadioMaster RP2 V2 (ExpressLRS)", preco: 128.59, imposto: 26.35, loja: AE + " (RM Radio RC Store)", url: "https://pt.aliexpress.com/item/1005008094569835.html", obs: "0,55 g" },
        porque: "ExpressLRS fala com o ArduPilot por uma porta serial (CRSF), com atraso baixo. Antena cerâmica basta para voo em sala." },
      { item: "Bateria 4S 1500 mAh", qtd: 2,
        a: { nome: "CNHL Black Series V2 4S 1500 mAh 130C", preco: 299.99, loja: ML + " (RAZOR_PRODUCTS)", url: "https://www.mercadolivre.com.br/bateria-cnhl-black-series-v2-lipo-1500mah-148v-4s-130c-xt60/up/MLBU5918973513", obs: "o anúncio que você achou; frete grátis; conferir o peso (o modelo usou 183 g)" },
        b: { nome: "CNHL 4S 1300 mAh 100C", preco: 249, loja: ML, url: "https://www.mercadolivre.com.br/bateria-lipo-1300-cnhl-1300mah-148v-4s-100c-xt60-drone-race/p/MLB2084240837", obs: "R$ 51 mais barata por unidade; ~13% menos carga, então menos tempo de voo" },
        porque: "Mesma classe da bateria do dimensionamento. Duas bastam: uma é usada enquanto a outra carrega (~1 h a 1C). Uma terceira só se os testes começarem a esperar pela carga. Bateria de lítio quase não vem por correio internacional: no AliExpress, 2 unidades de 1300 mAh saem R$ 409 + R$ 154 de imposto + R$ 219 de frete, mais caro que aqui." }
    ]},
    { id: "radio", nome: "Rádio, carga e segurança", total: true, itens: [
      { item: "Rádio (controle)", qtd: 1,
        a: { nome: "RadioMaster Pocket ELRS", preco: 410.60, imposto: 155.38, loja: AE, url: "https://pt.aliexpress.com/item/1005013397541409.html", obs: "escolher a versão ELRS" },
        b: { nome: "RadioMaster Pocket ELRS", preco: 614.39, loja: ML, url: "https://www.mercadolivre.com.br/controle-remoto-radiomaster-pocket-hall-gimbal-edgetx/p/MLB2041120132", obs: "venda no Brasil" },
        porque: "Precisa de chaves livres: armar, modo de voo e a chave que troca PID ↔ MPC no ar. ExpressLRS e EdgeTX, o padrão atual." },
      { item: "Pilhas 18650 para o rádio (kit com 2)", qtd: 1,
        a: { nome: "Molicel 18650 2800 mAh", preco: 49.41, loja: ML, url: "https://www.mercadolivre.com.br/2-bateria-18650-molicel-2800mah-inr18650-10a-celula-18650/up/MLBU777141807" },
        porque: "O Pocket vem sem pilhas. Molicel é marca conhecida; evite anúncios de \"6800 mAh\": esse tamanho não existe em 18650, é capacidade falsa." },
      { item: "Carregador", qtd: 1,
        a: { nome: "ToolkitRC M7AC", preco: 564.17, loja: ML, url: "https://www.mercadolivre.com.br/carregador-inteligente-toolkitrc-m7ac-100w-ac-300w-dc-ue/up/MLBU5868307652", obs: "plugue europeu de 2 pinos, que encaixa na tomada brasileira" },
        b: { nome: "ToolkitRC M7AC", preco: 411.99, imposto: 156.69, loja: AE, url: "https://pt.aliexpress.com/item/1005009325477156.html" },
        porque: "Liga direto na tomada, balanceia as células e mede a resistência interna (saúde da bateria). Também gera sinal PWM: serve para mexer o servo na bancada sem montar nada." },
      { item: "Bolsa antichamas para LiPo", qtd: 1,
        a: { nome: "Lipo Guard", preco: 73.89, loja: ML, url: "https://www.mercadolivre.com.br/bolsa-saco-pbaterias-lipo-antichamas-lipo-guard/p/MLB2104717433" },
        b: { nome: "Lipo Safe Bag 215 mm, com zíper", preco: 97.89, loja: ML, url: "https://www.mercadolivre.com.br/lipo-safe-bag-com-ziper-bolsa-antichamas-para-bateria-215mm/p/MLB2118343911" },
        porque: "Carregar e guardar bateria de lítio dentro dela. Não é opcional." }
    ]},
    { id: "mec", nome: "Mecânica, fiação e consumíveis (fecha no CAD)", total: true, itens: [
      { item: "Rolamentos 6800ZZ (10×19×5 mm, kit com 5)", qtd: 1,
        a: { nome: "Kit 5 rolamentos 6800ZZ", preco: 22.70, loja: ML, url: "https://www.mercadolivre.com.br/kit-5-rolamentos-6800-zz-medidas-10x19x5mm-cinza/p/MLB56414559" },
        porque: "Dois por braço, a 15 mm um do outro (CAD v1): o corpo segura a carga e o servo só gira. O furo de 10 mm define o tubo de 10 mm. Sobra 1 de reserva." },
      { item: "Tubo de fibra de carbono 10×8×500 mm (eixo e braço)", qtd: 1,
        a: { nome: "Tubo de fibra de carbono 3K 10×8×500 mm", preco: 54, loja: ML, url: "https://www.mercadolivre.com.br/tubo-fibra-de-carbono-10x8x500mm-drones-multicopteros-etc/up/MLBU4146602284", obs: "frete grátis; 21 g por 50 cm (anúncio)" },
        porque: "É o eixo de inclinação e o braço ao mesmo tempo, e leva os fios do motor por dentro. Precisa ter 10 mm por fora para entrar no rolamento 6800ZZ (a v2 da lista dizia 12×10 mm, que não entra). Os dois braços usam ~29 cm; sobra tubo." },
      { item: "Reserva de orçamento", qtd: 1,
        a: { nome: "Fios, XT60, braços de servo metálicos, parafusos, trava-rosca, microSD", preco: 250, estimativa: true, loja: "estimativa sem fonte, vira lista detalhada depois do CAD" },
        porque: "Itens pequenos que dependem das medidas do CAD. Filamento PETG para a estrutura: provavelmente você já tem." }
    ]},
    { id: "res", nome: "Reservas (recomendado)", total: false, itens: [
      { item: "Motor reserva", qtd: 1, a: { nome: "iFlight XING2 2506 1500KV", preco: 129.99, imposto: 26.66, loja: AE, url: "https://pt.aliexpress.com/item/1005013474356169.html" },
        porque: "Motor de fora pode demorar semanas para chegar; um par diferente desequilibra o drone." },
      { item: "Servo reserva", qtd: 1, a: { nome: "KST DS215MG V8.0", preco: 201.59, imposto: 41.33, loja: AE + " (anúncio que você mostrou)" },
        porque: "Engrenagem quebra em queda. Sem reserva, a pesquisa para até chegar outro." }
    ]}
  ];

  for (const g of grupos) for (const it of g.itens) { it.unit = tot(it.a); it.est = it.unit == null ? null : it.unit * it.qtd; }
  const soma = f => grupos.filter(f).reduce((s, g) => s + g.itens.reduce((t, it) => t + (it.est || 0), 0), 0);
  return { grupos, tot, total: soma(g => g.total), reservas: soma(g => !g.total),
           porGrupo: Object.fromEntries(grupos.map(g => [g.id, g.itens.reduce((t, it) => t + (it.est || 0), 0)])) };
})();
if (typeof module !== "undefined") module.exports = PECAS;
