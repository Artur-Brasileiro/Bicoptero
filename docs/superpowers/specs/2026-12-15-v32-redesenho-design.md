# Bicóptero v3.2 — redesenho: braços fixos, gaveta da bateria, fuselagem e cápsula

15/12/2026 (~20h20) · Estado: **aguardando aprovação do Artur** · Substitui a forma da v3.1. O resto do documento da v3 (`2026-12-15-v3-em-v-design.md`: finalidade, motor, hélice, servo, eletrônica) continua valendo.

## 1. Intenção e porquê

Às 20h07 o Artur parou a análise completa da v3.1. Quatro pontos mudariam tudo o que estava sendo calculado:

1. **Bateria:** qual é o modelo exato, com medidas? Ela também tem que ser fácil de tirar e pôr.
2. **Dobradiça impressa:** vai durar?
3. **Corpo:** parece "caixa de sapato"; deveria ter curvas para o ar passar.
4. **Suporte do motor:** parece "um cocho". Pensar em tudo: vibração, área embaixo das hélices etc.

O que as contas da v3.1 já mostravam:
- **13,3% do disco de cada hélice tem peça embaixo:** o corpo cobre 6,2%, e o braço com a caixa do servo, 7,8%. No pior caso (perda igual à área), o pairado cai de 27,6 para 22,7 min.
- **A dobradiça é o ponto mais mole do braço:** o modo de sobe-desce vai de 64 a 92 Hz conforme o aperto que se supõe nela.
- **Baterias Li-ion prontas:** todas as achadas são 4 células 21700 em bloco 2 × 2, com ~42–45 × 42–45 × 72–80 mm.

## 2. Decisões do Artur (20h16: "Pode ser, perfeito!")

- **Braços fixos, sem dobradiça.** Dobrar foi escolha do chat na v3 e sai. Para transportar, o drone fica com ~29 × 20 × 14 cm com as hélices dobradas.
- **Bateria em gaveta pela traseira:** entra deslizando por trás, encosta num batente e trava. Não precisa de ferramenta nem de virar o drone.
- **Corpo em forma de fuselagem e ponta em cápsula fina**, no lugar do "cocho" (propostas do chat, aceitas).

## 3. Metas (o que conta como pronto)

- **Sombra nas hélices:**
  - área com peça embaixo menor que a da v3.1 (13,3%);
  - **perda de empuxo estimada ≤ 5%**, ponderando a área de cada peça pelo coeficiente de arrasto dela no vento que desce. Valores de referência, a citar: placa plana ~1,2; cilindro ~1; perfil carenado ~0,2.
- **Pairado:** ≥ 27 min no ar de Uberlândia sem perda e ≥ 25 min com a perda estimada.
- **Massa:** ≤ 783 g (v3.1), com alvo de ≤ 760 g.
- **Inércia que o servo gira (Im):** ≤ 3,8 × 10⁻⁵ kg·m², no máximo +10% sobre a v3.1 (3,46 × 10⁻⁵). Junto com o atraso, ela é o que a pesquisa estuda.
- **Braço do empuxo** (CG até o eixo de inclinação): ≥ 45 mm (v3.1: 50,9).
- **Vibração:** nenhum modo da estrutura (braço, cápsula, corpo, bateria na gaveta) entre ~115 e ~610 Hz. Essa faixa é a rotação (131–273 Hz) mais a passagem das pás (262–545 Hz), com ~12% de folga. Um modo abaixo de 115 Hz precisa ficar abaixo em todas as hipóteses de material.
- **Bateria:**
  - troca sem ferramenta em menos de 15 s;
  - posição repetível, garantida por um batente;
  - serve em todas as baterias prontas da seção 6;
  - a trava segura ~15 N (300 g a 5 g de aceleração), inclusive de cabeça para baixo.
- **Verificador passa:** folga das hélices de −25° a +25°, nada se cruza, tudo cabe na mesa da impressora, CG na linha dos rotores.
- **Pesquisa intacta:**
  - o servo só dá o torque e os rolamentos seguram a carga;
  - o eixo de inclinação fica na horizontal;
  - há ponto de gangorra no CG, com a altura do pino ajustável no suporte de teste;
  - o PID de rolagem e guinada fica estável com folga (ganhos ×1,6) até 40 ms de atraso, no ajuste conjunto conferido no não linear.
- **Empuxo/peso ≥ 2** no fim da bateria.

## 4. Não-metas

- **Dobrar.**
- **Câmera agora.** O bico não pode fechar a porta para ela no futuro.
- **Escolher a bateria definitiva agora:** a gaveta serve a todas, e a escolha sai pelo preço no Brasil.
- **Trocar motor, hélice, servo, controladora ou ESC.**

## 5. Antimetas (fracasso mesmo que voe)

- Alguma junta impressa que gire ou dobre segurando carga.
- Gaveta com folga (bateria batendo vira vibração) ou que só fecha forçando.
- Conector da bateria que solta com a vibração.
- Cápsula que aumente muito a inércia do rotor e mude a planta da pesquisa.
- Corpo bonito que não comporta as peças ou que pede muito suporte na impressão.

## 6. Restrições

- **Peças que ficam:**

  | Peça | Medida | Massa |
  |---|---|---|
  | Servo KST DS215MG | 23 × 12 × 27,5 mm; orelhas de 32 mm; eixo a 5,8 mm da ponta | 20 g |
  | Motor T-Motor F90 1500KV | Ø33,4 mm | 46,7 g |
  | Hélice Gemfan F8041 dobrável | 203 mm | — |
  | Controladora Kakute H743-Wing | 45 × 30 × 14,6 mm | — |
  | ESC Tekko32 | 46,6 × 38 × 6 mm | — |

- **Baterias prontas 4S1P 21700 achadas** (medidas do vendedor):

  | Bateria | Medidas | Massa | Corrente |
  |---|---|---|---|
  | KiwiQuads P50B | 43 × 43 × 76 mm | 307 g | — |
  | Auline S70 4500 mAh | 75 × 42 × 42 mm | 291 g | 70 A |
  | Auline A45 4000 mAh | 75 × 45 × 45 mm | ~274 g | 45 A |
  | GNB 40T 4000 mAh | 43 × 43 × 78 mm | 300 g | — |
  | Upgrade Energy P42A | 72 × 42 × 42 mm | 282 g | 45 A |

  As CNHL de 5000 e 6350 mAh ainda não têm medidas conferidas.
- **Impressão:** PETG, ou PETG-CF onde a análise pedir, na Ender-3 V3 SE (220 × 220 × 250 mm).
- **Firmware:** eixo de inclinação horizontal (y), ArduPilot FRAME_CLASS 10.

## 7. Abordagens consideradas

**Braços.**

| Opção | Situação | Porquê |
|---|---|---|
| Fixos | **Escolhida pelo Artur** | A mais firme e a mais leve; sem conectores; geometria igual em todo voo. |
| Removíveis com 2 parafusos | Descartada | Conectores no motor e no servo, e risco de montar torto. |
| Dobradiça de alumínio comercial | Descartada | ~50 g cada uma (a menor achada é para tubo de 16 mm). |

**Bateria.**

| Opção | Situação | Porquê |
|---|---|---|
| Gaveta pela traseira | **Escolhida pelo Artur** | Sem ferramenta e sem virar o drone. |
| Tampa embaixo com trava de encaixe | Descartada | Ainda precisa virar o drone. |
| Tampa embaixo com parafusos de mão | Era a da v3.1 | Lenta. |

**Ponta** (escolha do chat; o Artur pode discordar).

| Opção | Situação | Porquê |
|---|---|---|
| (a) Servo no lado fixo; a parte que gira fica em balanço num eixo oco | Descartada | O servo teria de girar a cápsula por um eixo de acoplamento passando por dentro do eixo oco: uma mola com folga entre o servo e o rotor. |
| (b) Moldura fixa em volta da parte que gira | Descartada | É a v3.1, o "cocho": 7,8% do disco junto com o braço. |
| (c) Servo dentro da parte que gira, pendurado embaixo do eixo | **Escolhida** | Ver abaixo. |

Como funciona (c):
- um eixo fixo curto sai do braço de carbono;
- a cápsula gira em 2 rolamentos nesse eixo;
- o braço do servo fica preso na ponta do eixo fixo, então quando o servo gira, é o corpo dele que roda e leva a cápsula junto.

Por que (c):
- nada fica parado em volta da parte que gira;
- vista de cima, a cápsula fica estreita, ~18 mm (a largura do servo mais as paredes);
- o motor fica baixo, porque só 5,8 mm do servo sobem acima do eixo;
- o servo pendurado embaixo puxa o centro de massa da parte que gira para perto do eixo.

Custo de (c):
- o servo passa a girar junto: +~1,8 × 10⁻⁶ kg·m², ~5% de Im (estimativa);
- os fios do servo torcem ±25°, como os do motor.

**Corpo.** Fuselagem: bico arredondado, topo em arco (o vento da hélice escorre, em vez de bater numa tampa reta) e cauda afinando. A tampa da gaveta faz a ponta da cauda. A eletrônica fica no bico e a bateria no meio para trás, onde ela acerta o CG na linha dos rotores.

## 8. Decidido pelo chat (o Artur pode discordar)

- **Gaveta impressa, uma por bateria:**
  - a bateria vai presa na gaveta com fita;
  - a gaveta corre em trilhos dentro do túnel;
  - o XT60 da própria bateria fica preso num suporte na frente da gaveta e encaixa sozinho num XT60 fixo no fundo do túnel ao fechar (conector cego);
  - a trava é uma lingueta que clica e solta com um dedo.

  Plano B, se a força de encaixe do XT60 for alta demais: ligar o XT60 na cauda antes de fechar, com um bolso para o fio.
- **Braço:**
  - tubo de carbono preso no corpo por um soquete-braçadeira com parafusos de metal;
  - carenagem impressa em perfil oval (mais alto que largo), para o vento da hélice escorrer;
  - fios por dentro.
- **Eixo fixo da ponta:**
  - tubo de ~12 mm, de alumínio ou carbono;
  - preso numa peça que faz a curva de 30° do braço para a horizontal;
  - dois rolamentos 6701ZZ (12 × 18 × 4 mm), os mesmos da v2 (kit de 4 a R$ 52,90 no Mercado Livre em 15/12), afastados o máximo que a cápsula permitir.
- **Eixo da ponta oco:** os fios do motor e do servo passam por dentro dele até o tubo do braço.
- **CG:** a posição do batente da gaveta é o ajuste que põe o CG na linha dos rotores (substitui o deslize de ±2 mm da v3.1).
- **Apoio no chão:** patins sob o corpo, fora do caminho da gaveta.
- **GPS:** espaço mantido no topo.

## 9. Fica para o construtor (tudo verificado antes de comprar)

- **CAD v3.2 paramétrico**, reaproveitando `cad/v3/bicoptero_v3.py`.
- **Escolhas pelos elementos finitos:** diâmetro do tubo do braço, e material da peça da curva (PETG, PETG-CF ou alumínio). Com o braço fixo, o sobe-desce sobe dos 64–92 Hz da v3.1 e pode chegar perto da rotação do pairado (~136 Hz). Esse é o ponto a vigiar.
- **Gaveta:** medidas reais das baterias (folga) e força de encaixe do XT60.
- **Cápsula em balanço:** a cápsula fica para fora dos rolamentos. A rigidez do eixo fixo e do conjunto vai para os elementos finitos, com o modo em que o rotor inclina como se fosse o servo fora de 115–610 Hz.
- **Refazer:**
  - verificador, massas e CG;
  - elementos finitos: braço com a cápsula, e corpo com a bateria na gaveta;
  - aerodinâmica com Cd por peça;
  - propulsão;
  - gangorra, ajuste conjunto e conferência no não linear;
  - carga no servo;
  - resistência das peças impressas;
  - corrente e aquecimento da bateria.
- **Entregar:** figuras do drone completo, de peso, de equilíbrio e de aerodinâmica; página, GitHub, `claude/construcao-bicoptero.md` e mural.
- **Preços no Brasil:** baterias, rolamentos e tubos.
