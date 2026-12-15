# Bicóptero v3 em V — documento de projeto

15/12/2026 · Estado: **aguardando aprovação do Artur** · Os números marcados como estimativa vêm de `cad/analises/v3_abordagens.json` e ainda não usam peças escolhidas.

## 1. Intenção e porquê

O drone tem dois trabalhos:

1. **Plataforma da pesquisa do mestrado:** comparar o PID em cascata do ArduPilot com um MPC que conhece o servo (atraso, limite de velocidade, folga).
2. **Finalidade própria, escolhida pelo Artur em 15/12:** voar muito tempo para filmar, mapear e inspecionar, no estilo do V-Coptr Falcon. Nas palavras dele, "ELE DEVE TER ALGUMA FINALIDADE". Ele também quer algo compacto, sem nada pendurado embaixo, que dobre como um drone comercial.

O bicóptero só ganha em eficiência porque cabem hélices maiores no mesmo tamanho (Gemini, HKU, RA-L 2020). Com hélices e massa iguais, o quadricóptero gasta menos (Energies 2025). O formato em V explora esse ganho:

- os rotores ficam acima do corpo, então as hélices passam por cima dele;
- o eixo de inclinação fica bem acima do centro de gravidade, e o braço do empuxo vem sem pendurar a bateria.

## 2. Metas

- **Pairado de ~30 min ou mais no ar de Uberlândia** (~870 m, 1,067 kg/m³). Estimativa atual: ~32 min; de 32 a 37 min conforme o rendimento da hélice.
- **Dobra para transporte:** braços para trás e hélices dobráveis. Alvo (escolha do chat): caber numa caixa de ~25 × 15 × 10 cm, a classe do Falcon dobrado.
- **Empuxo/peso ≥ 2 no fim da bateria**, com a tensão mais baixa da Li-ion sob carga.
- **Servo com folga de ~2,5× ou mais** no torque de pico. Estimativa com 8": 1,32 kgf·cm contra 3,7 kgf·cm do DS215MG a 7,4 V, ou seja, 2,8×.
- **Pesquisa intacta:**
  - a arfagem continua comandada pelos dois servos juntos;
  - a gangorra (pino no CG) e o suporte de 3 eixos continuam possíveis;
  - o atraso injetado no firmware continua sendo o fator principal.
- **Agilidade no nível da v2.3** (estimativas, em rad/s² por 1° de inclinação ou por 10% de empuxo):

  | Eixo | v3 | v2.3 |
  |---|---|---|
  | Arfagem | 2,6 | 2,3 |
  | Rolagem | 19,1 | 18,7 |
  | Guinada | 3,8 | 4,6 |

  A guinada é o eixo menos crítico.
- **Regras do projeto:**
  - tudo simulado antes de comprar;
  - toda peça e toda forma com um porquê;
  - PETG impresso na Ender-3 V3 SE;
  - frequências da estrutura fora da faixa de rotação dos motores.

## 3. Não-metas

- **Câmera e gimbal no mestrado.** Fica reservado espaço no bico, com ponto de fixação; a compra vem depois.
- **Modo avião e tiltrotor.** O preparo para tiltrotor da v2.1 sai: na pergunta "o que você quer fazer com ele depois do mestrado?", o Artur escolheu voo longo em vez de tiltrotor. Com hélices passando por cima do corpo, inclinar 90° faria o disco bater no bico.
- **Abaixo de 250 g.**
- **Voo ao ar livre durante os ensaios do mestrado.** Os ensaios continuam em ambiente fechado. O uso ao ar livre, com cadastro na ANAC e regras do DECEA, vem depois.

## 4. Antimetas (fracasso mesmo que voe)

- Folga no pivô da inclinação ou na dobradiça que apareça na medição do servo: isso contamina a pesquisa.
- Estrutura (braço, dobradiça, cápsula do servo) vibrando dentro da faixa de rotação dos motores.
- Hélice encostando no corpo ou no outro rotor em algum ponto de ±25° de inclinação.
- Bateria difícil de trocar: os ensaios são em série.
- Drone sem ponto de fixação no CG para a gangorra.

## 5. Restrições

- As peças só são compradas no mestrado, com a bolsa. Preços em reais, com links reais, e estimativas marcadas.
- Controladora Kakute H743-Wing, ESC Tekko32 F4 4in1 Mini 50A, 2 servos KST DS215MG e rádio Pocket + RP2 continuam. A troca de motor, hélice e bateria é esperada.
- ArduPilot Copter, bicóptero (FRAME_CLASS 10): a inclinação conjunta faz a arfagem e a diferencial faz a guinada, então o eixo de inclinação deve ficar na horizontal (eixo y).
- O plano de pesquisa sai até ~07/01 e precisa dos números firmes da v3 (massa, CG, inércias, braço do empuxo) antes disso.

## 6. Abordagens consideradas

| Abordagem | Como é | Resultado |
|---|---|---|
| **A — servo na ponta** | Cápsula na ponta do braço com o servo; o servo gira só o motor num pivô horizontal; braço fixo que leva só fios. | **Escolhida pelo Artur.** Mais leve (~28 g), ~1,7 min a mais de voo, servo ligado direto ao rotor (o que se mede no servo é o que o rotor faz), inclinação = só arfagem, dobradiça só com fios. Custo: servo mais exposto em queda; rolagem e guinada ~15% mais lentas que em B. |
| B — servo na raiz + eixo por dentro | Evolução da v2.3. | Descartada. Mais pesada; eixo de inclinação inclinado 30° (87% vira arfagem, o resto vaza para o lado); o eixo é uma mola entre o servo e o rotor; o servo teria de dobrar com o braço. |
| C — servo no corpo + varão ou engrenagens até a ponta | — | Descartada logo: folga e elasticidade no caminho do servo, justo o que a pesquisa mede. |

Tamanho da hélice:

- **8" escolhido pelo Artur**, pela folga do servo: 2,8× contra 2,2× (9") e 1,8× (10").
- Custo: ~2 min a menos que com 9". Ganho: 5 cm mais estreito (43 cm de largura com as hélices).

## 7. O que já está decidido (e por quem)

- **Artur:**
  - finalidade de voo longo;
  - formato em V;
  - servo na ponta (A);
  - hélice de 8".
- **Chat (o Artur pode discordar):**
  - **Bateria Li-ion 4S1P de células 21700**, classe Molicel P50B: 4 × 70 g, 72 Wh, 60 A contínuos por célula. Fica dentro do corpo, embaixo e no centro, e sai sem ferramenta. Porquê: no mesmo peso, uma LiPo daria ~21 min em vez de ~32.
  - **Braços em V subindo ~30°**, dobrando para trás, com trava positiva (sem depender de atrito).
  - **Hélice bipá dobrável.** Se o balanceamento ou a vibração atrapalharem, os ensaios do mestrado usam hélice rígida de mesmo tamanho.
  - **Corpo único fechado:** bateria embaixo, eletrônica em cima e bico livre para câmera futura. Espaço e massa reservados para GPS (~12 g), para voar ao ar livre depois.
  - **Pivô:** o centro de massa da parte que gira fica perto do eixo, que roda em rolamento; batente mecânico além de ±25°.

## 8. Fica para o construtor (o chat), com a regra "simular antes de comprar"

- Motor e hélice exatos, a partir de tabelas de bancada de fabricante. O motor sai da classe ~2806–2807 só como ponto de partida; ele vale quando passar no modelo validado de propulsão.
- Pacote Li-ion: pronto ou montado (solda a ponto, não ferro de solda); disponibilidade e preço no Brasil.
- Forma da dobradiça e da trava, ângulo exato do V (25–35°, por folga e autoridade) e proteção do servo em queda.
- Apoio no chão: patins curtos sob o corpo ou sob os braços, sem pousar na bateria.
- Verificações antes de qualquer compra:
  - CAD v3 com massa, CG e inércias;
  - interferências e folga das hélices de −25° a +25°;
  - frequências do braço, da dobradiça e da cápsula;
  - propulsão no modelo validado (com o ar de Uberlândia);
  - gangorra e 3 eixos refeitos;
  - resistência das peças impressas;
  - lista de peças com preços.
- Página de estudo, GitHub, `claude/construcao-bicoptero.md` e mural atualizados a cada etapa.

## 9. Revisão de 15/12 (~18h15): ponta fechada e "pesquisa garantida"

**Por quê.** Depois do CAD v3, o Artur achou a junção motor–servo uma "gambiarra" e mostrou o V-Coptr, com o servo todo dentro do plástico. As contas confirmaram o problema: a cápsula aberta em "C" deixava o rotor balançar a 155–182 Hz, dentro da faixa de rotação. O giroscópio da hélice de 8" também acoplava guinada e rolagem.

**Decisões do Artur.**
- Ponta fechada: o servo fica dentro da caixa, o berço gira em rolamentos e o servo só dá o torque. Aprovado ("Beleza, pode seguir").
- Prioridade "pesquisa garantida": fica a hélice que der folga de controle na guinada com o PID padrão, mesmo custando ~1,5–2,5 min de voo. A análise de controle vem antes do redesenho.

**Abordagens da ponta (o chat escolheu; o Artur pode discordar).**
- (a) Os dois rolamentos num ressalto fixo, com o berço em balanço (o esboço mostrado ao Artur). A distância entre os rolamentos fica pequena (~7 mm) para o momento do motor, e o eixo de acoplamento impresso dentro do ressalto vibraria perto da faixa do motor (~110 Hz, estimado).
- (b) **Escolhida:** um rolamento de cada lado do berço. Do lado do servo, um 6803ZZ (17 × 26 × 5) num ressalto oco fixo em volta do eixo do servo; o braço do servo, cortado no raio de 6,2 mm, fica dentro do ressalto e gira um dente do berço. Do lado de fora, um 683ZZ com parafuso M3 e espaçador. Assim os rolamentos seguram a carga, o servo só segura o giro, e o berço fica apoiado nas duas pontas.
- (c) Manter o servo como apoio e só fechar a carcaça: descartada, porque o eixo do servo levaria a carga radial, contra o que foi prometido.

**Carcaça (fixa, impressa com o braço).** Caixa do servo fechada (o servo entra pela ponta de dentro, e uma tampa fecha), calha em meia-cana embaixo do berço, parede de fora, e uma viga-caixão oca embaixo de tudo. Os fios do motor e do servo passam por dentro da viga até o tubo de carbono, que entra na viga. Almas ligam a viga ao tubo embaixo da caixa do servo.

**Critério de aceite.**
- O verificador passa: folgas, hélice, dobrado, bateria e mesa.
- Nenhum modo do braço na faixa de rotação (131–273 Hz).
- PID de rolagem e guinada estável com folga (ganhos ×1,6) até o atraso de servo escolhido, no modelo linear conferido contra o não linear.
- Simulações refeitas e tempo de voo recalculado.
