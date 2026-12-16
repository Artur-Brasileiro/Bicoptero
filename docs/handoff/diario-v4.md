# Diário da v4 — noite de 15 para 16/12/2026

Quem escreveu: o chat (Claude), trabalhando sozinho enquanto o Artur dormia. Ramo `cad-v4`, saído de `cad-v32`.
Nada foi comprado, nada foi publicado fora da conta do Artur, nenhuma mensagem foi enviada em nome dele, **nenhum
merge no `main`**.

> **Atualização da manhã de 16/12 (o Artur perguntou se a v4.5 tinha ficado pela metade): leia a seção 10 primeiro.**
> Em resumo: (1) a asa entregue de madrugada tinha um **defeito**: faltava uma faixa de 6,5 mm da casca do lado
> direito; está corrigida e os números deste diário já são os da v4 corrigida; (2) a **v4.5 foi terminada, medida e
> não adotada**: baixar o fundo da asa não tira o modo de frente-trás da faixa de 1×.

Como ler: cada versão tem o que mudou, por quê, os números e o que as contas reprovaram. Onde está escrito
"estimativa", o número não veio de uma conta deste repositório nem de uma ficha de fabricante.

Documentos irmãos: projeto em `docs/superpowers/specs/2026-12-16-v4-asa-monobloco-design.md`; como rodar em
`docs/superpowers/plans/2026-12-16-cad-v4.md`; tabela final em `docs/handoff/tabela-v32-v4.md`; peças em
`docs/handoff/lista-de-pecas-v4.md`.

---

## 1. Como eu li o pedido (escolhas de leitura)

| Ponto do pedido | Leitura que adotei | Porquê |
|---|---|---|
| "o melhor drone que você conseguir" | redesenhar a carcaça inteira, sem trocar motor, hélice, servo, bateria e eletrônica | as contas não mostraram ganho forte em trocar componente; e trocar motor ou hélice mexe na inércia que a pesquisa estuda |
| Im, braço do empuxo e folga do servo "precisam ser justificados" | tratei os três como **fixos**: a hélice ficou na mesma altura (24,5 mm acima do eixo de inclinação) | o ponto duro é a orelha de cima do servo: mais baixo que isso a hélice não passa a 10 mm |
| "braço que pareça uma peça só" | o braço **é** uma peça só: a asa vai de motor a motor | resolve a aparência e tira duas juntas do caminho do torque do servo |
| "se a beleza custar desempenho, o desempenho ganha" | usei isso três vezes: asa reta descartada só pela aparência (não custava nada); corda de 17,4 mm mantida estreita contra a rigidez (sombra); copo sem aba (impressão) | — |
| regra de vibração "sua sugestão" | adotei a sugestão e completei (seção 4) | a sugestão sozinha não dizia o que fazer com o modo que depende do servo, nem como julgar as faixas de 2× e 3× |
| "pode trocar componentes" | não troquei nenhum; a hélice de 3 pás ficou como plano B | não existe ficha de empuxo e potência da F8041 de 3 pás: não dá para prometer tempo de voo com ela |

---

## 2. Ponto de partida: a v3.2, medida neste ramo

Rodei todas as contas da v3.2 antes de mexer (commit `24de10f`), para ter com o que comparar.

| Item | v3.2 |
|---|---|
| Massa | 778,7 g |
| Centro de gravidade (z) | −3,2 mm |
| Braço do empuxo | 50,9 mm |
| Im (hélice de 11,6 g) | 3,669 × 10⁻⁵ kg·m² |
| Ixx / Iyy / Izz | 3,951 / 2,124 / 3,948 × 10⁻³ kg·m² |
| Peças impressas | 191,7 g |
| Sombra nas hélices | 5,41 % da área; 3,97 % de perda de empuxo (Cd alto) |
| Pairado | 27,8 min sem perda; 26,3 min com a perda alta |
| Empuxo/peso no fim da bateria | 2,5 sem perda; 2,4 com a perda alta |
| Rotação de pairado | 8132 rpm (135,5 Hz) |
| Verificador `checar_v32.py` | passa |
| Resistência | passa (pior caso: rasgo do braço do servo, 15,9 MPa com o servo travado) |
| Modos do braço preso no corpo (soquete de PETG, material mole a rígido) | sobe-desce 50,8 a 61,2 Hz; frente-trás 71,4 a 85,8 Hz (`cad/v32/saida/modos_v32.json`, refeito neste ramo) |
| Modo mais baixo do corpo | 23,7 Hz (bateria sobre a espuma) |

**O problema em aberto da v3.2** era a vibração: a regra antiga pedia "nenhum modo entre 115 e 610 Hz" e o braço
tinha modos em toda a faixa. Além disso, o modelo antigo prendia o braço num soquete rígido e colava os rolamentos:
não via o servo nem o corpo.

---

## 3. As versões desta noite

### v4.0 — asa reta ("tábua") · descartada

- **Ideia:** uma viga reta de motor a motor, em cima do corpo.
- **Por que saiu:** de frente parecia um "T" de tábua sobre um charuto. Não custava desempenho melhorar, então
  melhorei. Não guardei números dela.

### v4.1 — gaivota em duas metades (frente e trás)

- **Ideia:** a asa desce no meio (gaivota) e abre em duas cascas, da frente e de trás, para pôr o servo.
- **Elementos finitos (só a asa, presa no teto do corpo), com os rolamentos como molas pela primeira vez:**
  frente-trás 89,6 Hz; sobe-desce 164,0 Hz; inclinação 188,0 Hz (material rígido, servo duro).
- **Achado:** 36 % da energia do sobe-desce estava no copo do motor: o encaixe curto do cubo no eixo era a dobradiça.
- **Verificador:** reprovou em muita coisa (orelha do servo furando o teto, XT60 fixo preso debaixo do teto do túnel,
  hélice a 8,6 mm da asa, peças se atravessando).

### v4.2 — primeira versão inteira · commit `f773325`

- **O que mudou:** asa = metade de trás + tampa comprida na frente; casca da fuselagem de 1,2 mm; capota = metade de
  cima do nariz; chassi da eletrônica que sai para cima; gaveta = bandeja + cauda; copo sem aba; cubo de 11 mm;
  rolamentos a 18 mm; hélice de volta a 24,5 mm.
- **Números:** 764,9 g; CG z −3,1; braço 50,8 mm; Im 2,840 × 10⁻⁵ (2 pás) e 3,725 × 10⁻⁵ (3 pás); Ixx 3,545, Iyy 2,156,
  Izz 3,573 × 10⁻³; sombra 3,9 % de perda (4,64 % de área); impressas 186,3 g.
- **Primeira conta da aeronave inteira solta no ar** (meia aeronave com simetria e antissimetria):
  frente-trás entre **115 e 153 Hz = dentro da faixa de 1×**; sobe-desce simétrico 164 a 194 Hz; sobe-desce
  antissimétrico 219 a 254 Hz.
- **Dois defeitos do meu próprio modelo, corrigidos depois:** (1) as molas dos rolamentos ligavam nó a nó e criavam
  "modos" falsos de 5 a 13 Hz (prendiam o giro do corpo rígido); (2) as quinas da orelha do servo furavam a casca
  arredondada.
- **Por que não parei aqui:** a tampa comprida parafusada deixava a asa aberta para a torção. Conta de livro:
  caixão fechado de 17 × 42 mm ≈ 500 N·m/rad; duas meias-canas ≈ 40 N·m/rad se a emenda escorregar. Isso é da
  ordem da rigidez do próprio servo, ou seja, folga a mais justamente no eixo que a pesquisa estuda.

### v4.3 — asa em caixão fechado

- **O que mudou:** a asa virou um tubo fechado, com uma janela pequena para o servo na frente (tampa de 3 parafusos);
  fitas de carbono por fora (uma em cima, duas baixas); bolhas das orelhas; nariz afinando até o cubo; copo com quilha
  e aletas (imprime em pé); cauda em 4 seções; cores de produto (grafite e laranja); molas de rolamento novas.
- **Números:** 768,9 g; Im 2,850 × 10⁻⁵ (2 pás) e 3,734 × 10⁻⁵ (3 pás); Ixx 3,573, Iyy 2,153, Izz 3,606 × 10⁻³.
- **Verificador:** uma falha só — hélice a 9,998 mm da bolha da orelha (regra: 10).
- **Elementos finitos (aeronave solta):** os modos falsos sumiram. Frente-trás simétrico 169,9 Hz (rígido) e 147,8 Hz
  (mole, com fita de 40 GPa); **frente-trás antissimétrico 147,8 Hz (rígido) e 135,3 Hz (mole): dentro da faixa**;
  sobe-desce 190 / 165 Hz (simétrico) e 264 / 230 Hz (antissimétrico).
- **Diagnóstico novo (energia de deformação por zona):** no frente-trás antissimétrico, **74 % da energia da asa
  está no meio (|y| < 34 mm)**, no pilar de 17 mm que liga a asa ao corpo, e 19 % no teto do corpo. As fitas quase
  não trabalham ali (< 2 %). No simétrico, o nariz dos rolamentos e o fim da baía do servo guardam metade.
- **Defeito sério que o verificador não via:** as cabeças dos 4 parafusos M3 da asa ficam por dentro do teto do
  túnel, **no caminho da gaveta**. Em (19; ±6,5) a cabeça batia na gaveta já montada; em (−4,3; ±9,5), a parede da
  frente da gaveta batia ao passar. Os parafusos não eram sólidos no modelo.

### v4.4 — carenagem da raiz e parafusos fora do caminho

- **O que mudou e por quê:**
  1. **Carenagem da raiz:** a "espinha" que levava os fios virou um prolongamento largo do pé da asa (40 mm de largura
     por 22 mm para a frente), fechado, que termina na espinha da capota. É a caixa de torção do pilar.
  2. **Parafusos da asa** em (−4,3; ±12,5) e (19; ±12,5) mm: alavanca maior para a guinada. A gaveta ganhou **dois
     canais** por onde as cabeças passam, e as cabeças viraram sólidos (o verificador agora as enxerga).
  3. **Fitas baixas de 5 × 1 mm** (eram 3 × 1): mais mesa por +0,9 g.
  4. Paredes do pilar de 1,2 para 1,8 mm e parede de trás do painel de fora de 1,2 para 1,6 mm.
  5. Bolha da orelha com 0,42 mm de casca e folga da orelha de 0,15 mm: a hélice passou a 10,1 mm.
  6. Hipótese "mole" do material: fita de **100 GPa** (mínimo aceito, medido antes de colar), não mais 40 GPa.
- **Números:** 772,0 g; Im 2,850 × 10⁻⁵; braço 50,7 mm; sombra 3,9 % (não mudou: a carenagem fica sobre o corpo).
- **Verificador:** uma falha — 576 mm² pendurados na impressão da asa (o teto de dentro da carenagem estava a 51° da
  vertical; passou para 45°).
- **Elementos finitos:**

  | Modo | rígido, servo mole | rígido, servo médio | mole, servo médio | mole, servo mole |
  |---|---|---|---|---|
  | Inclinação sobre o servo (simétrico / antissimétrico) | 47,0 / 47,2 Hz | 98,0 / 96,4 Hz | 93,2 / 91,2 Hz | 46,3 / 46,6 Hz |
  | Frente-trás simétrico | 178,4 Hz | 186,1 Hz | 164,6 Hz | 155,5 Hz |
  | Frente-trás antissimétrico | 160,1 Hz | 167,1 Hz | 146,2 Hz | 137,5 Hz |
  | Sobe-desce simétrico | 192,7 Hz | 193,9 Hz | 171,4 Hz | 170,4 Hz |
  | Sobe-desce antissimétrico | 265,4 Hz | 266,4 Hz | 234,0 Hz | 233,4 Hz |

  A carenagem subiu o antissimétrico 8 % (147,8 → 160,1 Hz), menos do que eu esperava: a energia continuou no pilar e
  no teto do corpo. Com o material mole, o frente-trás antissimétrico **continua dentro da faixa de 1×** (115 a 156 Hz).

### v4.5 — fundo da asa mais baixo · terminada na manhã de 16/12, **medida e não adotada**

- **Ideia (madrugada):** o diagnóstico da v4.4 mostrou energia de deformação concentrada no pilar (13 mm entre o teto
  do corpo e o fundo da asa). Baixar o fundo da asa de 13 para 5 mm acima do teto (caixão de 53 mm de altura em vez
  de 45) quase elimina o pilar.
- **O que aconteceu de madrugada:** o núcleo de geometria (OpenCascade) falhou nas uniões e cortes da asa (primeiro
  estourou a memória, 15,7 GB; depois devolveu a asa em pedaços). Limitei o tempo e voltei para a v4.4.
- **O que aconteceu de manhã:** achei a causa da falha (seção 10): era a rotina de limpeza, não a geometria. Com a
  limpeza segura a asa da v4.5 monta em 17 s, válida e numa peça só. A linha da raiz passou a ser fixa em relação ao
  corpo (cota `raiz_zref`), para o fundo poder subir e descer sem empurrar a raiz para fora.
- **Verificador:** passa, sem falha (`cad/v4/versoes/checagem_v4.5.json`). 774,7 g (+1,4 g sobre a v4 corrigida);
  área de frente 146,8 cm² (+6,8 cm²); pairado 26,5 a 28,0 min; sombra igual (3,9 %).
- **Elementos finitos (aeronave solta), v4 corrigida → v4.5** (`cad/v4/versoes/vibracao_v4.5.json`):

  | Modo | rígido, servo médio | rígido, servo mole | mole, servo médio | mole, servo mole |
  |---|---|---|---|---|
  | Frente-trás antissimétrico | 165,5 → 166,2 Hz | 158,3 → 159,0 Hz | 144,8 → 145,4 Hz | 135,9 → 136,5 Hz |
  | Frente-trás simétrico | 188,0 → 182,2 Hz | 180,2 → 174,1 Hz | 166,3 → 161,1 Hz | 157,2 → 151,6 Hz |
  | Sobe-desce simétrico | 195,5 → 201,3 Hz | 194,2 → 200,0 Hz | 172,8 → 178,5 Hz | 171,9 → 177,5 Hz |
  | Sobe-desce antissimétrico | 268,4 → 271,6 Hz | 267,5 → 270,6 Hz | 235,9 → 239,0 Hz | 235,3 → 238,4 Hz |

- **Resultado:** o modo que a v4.5 queria subir (frente-trás antissimétrico) subiu **0,6 a 0,7 Hz** (0,4 %); o
  frente-trás simétrico **caiu 5 a 6 Hz**; o sobe-desce subiu 3 a 6 Hz (caixão mais alto). A regra de vibração
  reprova nos três casos de material mole, como na v4. O quarto caso que a v4 corrigida reprova (material rígido,
  servo mole, 158,3 Hz contra a borda de 158,5) a v4.5 passa por 0,4 Hz (159,0 contra 158,6): continua na borda.
- **Por que a ideia estava errada:** a energia não estava "na altura do pilar". No frente-trás antissimétrico da v4.5
  (material mole, servo mole, 136,5 Hz), a deformação continua a 5–14 mm do teto do corpo (40 % da energia da asa),
  mesmo com o pilar reduzido a 5 mm: ela mora na zona onde a carga passa da asa para o corpo, qualquer que seja a
  peça que esteja ali. No total a flexibilidade está **espalhada**: asa sobre o corpo (|y| < 24 mm) 34 %, resto da
  asa 22 %, corpo 18 % (dois terços disso no teto e nos ombros), tampa, capota, gaveta e o resto 26 %. Quem se mexe é
  o corpo (bateria, chassi, casca: 59 % da energia de movimento) contra a asa com os rotores (36 %). Não existe uma
  "mola" só para trocar: para subir 17 % de frequência seria preciso endurecer tudo isso junto.
- **Decisão:** não adotada. Custa 1,4 g e 6,8 cm² de área de frente, piora um modo e não resolve o que devia. Ficam
  no repositório a geometria (rodar qualquer script com `V4_ZB=-41`) e os resultados (`cad/v4/versoes/*v4.5*`).

### v4 final (a entregue) — v4.4 com acertos de impressão · asa corrigida na manhã de 16/12

> Os números abaixo são os da **v4 corrigida** (asa inteira dos dois lados; seção 10). Na entrega da madrugada a
> massa era 771,5 g, as peças impressas 192,0 g, o pairado 26,7 a 28,1 min e o empuxo/peso 2,43.

- **O que mudou desde a v4.4:** tirei o calço da parede da frente do pilar (ficava pendurado na impressão: 576 mm²);
  o teto de dentro da carenagem passou a 45°; o alívio debaixo dos rolamentos virou um canal de 11 mm só para os fios
  (o nariz oco de parede fina guardava 35 % da energia de deformação da asa no frente-trás simétrico).
- **Números:** 773,3 g; CG z −3,0 mm; braço do empuxo 50,6 mm; Im 2,850 × 10⁻⁵ (2 pás) e 3,734 × 10⁻⁵ (3 pás);
  Ixx 3,59, Iyy 2,16, Izz 3,62 × 10⁻³ kg·m²; peças impressas 193,8 g; sombra 4,64 % da área, 2,52 a 3,90 % de perda.
- **Verificador:** passa, sem falha (`cad/v4/saida/checagem_v4.json`), incluída a regra nova de integridade (cada peça
  válida, numa peça só, e a asa igual ao próprio espelho). Nenhuma peça pede suporte.
- **Aerodinâmica e propulsão:** 26,6 a 28,1 min de pairado; empuxo/peso no fim da bateria 2,42.
- **Resistência:** os 19 casos passam; o mais justo é o bolso do braço do servo no acoplamento com o servo travado
  (15,9 MPa contra 16,7 de limite/3), igual ao da v3.2.
- **Controle:** gangorra e rolagem + guinada estáveis com folga em todos os atrasos de servo (5 a 40 ms e o da
  literatura), na v3.2 e na v4. O torque máximo no servo na rolagem de 30° caiu de 2,15 para 1,84 kgf·cm
  (de madrugada, com 771,5 g, a mesma busca tinha dado 1,70: o ajuste conjunto é uma busca numérica ruidosa).
- **Vibração:** seção 4.4.

Tabela completa v3.2 × v4: `docs/handoff/tabela-v32-v4.md`.

![Versões lado a lado](imagens-v4/versoes_lado_a_lado.png)

---

## 4. A regra de vibração (decidida esta noite)

### 4.1 A ideia, com uma analogia

Um balanço de parque tem um ritmo próprio. Se você empurra nesse ritmo, cada empurrãozinho soma e ele vai longe;
fora do ritmo, quase não mexe. Cada peça do drone é um balanço (tem seus **modos**, cada um com uma frequência), e
quem empurra são os rotores:

| Quem empurra | Ritmo | De onde vem |
|---|---|---|
| **1×** (uma vez por volta) | 137,8 Hz no pairado (8267 rpm) | hélice e sino do motor nunca ficam perfeitamente balanceados |
| **N×** (N = número de pás) | 2 pás: 276 Hz; 3 pás: 3 × a rotação | cada pá perde um pouco de empuxo quando passa por cima da asa; e, com 2 pás, a hélice dá um tranco duas vezes por volta quando o rotor inclina |

A regra existe para que nenhum "balanço" importante tenha o ritmo de quem empurra.

### 4.2 A regra

| # | Regra | Porquê | Como se confere |
|---|---|---|---|
| V1 | Nenhum modo da estrutura abaixo de **60 Hz** | 3 × o filtro de 20 Hz do giroscópio do ArduCopter: o controle não "vê" a estrutura balançar (o valor de fábrica do filtro é de memória: conferir no Mission Planner) | elementos finitos da aeronave solta no ar |
| V2 | Nenhum modo da estrutura **em que o rotor participa** dentro de **±15 % da rotação de pairado** (117 a 158 Hz) | ±15 % de rotação = +32 % / −28 % de empuxo: cobre manobra, vento e bateria caindo. É a sua sugestão | idem, nas hipóteses de material e de servo abaixo |
| V3 | Na faixa de **N×** (2 pás: 234 a 317 Hz), a meta é a mesma, mas quem reprova é a **resposta forçada**: com a passagem das pás, o rotor não pode balançar mais que 0,05 mm nem a controladora passar de 3 m/s² | acima de ~200 Hz há modos demais para tirar todos; o que importa é quanto mexe | resposta forçada com força vertical de 2 × a perda de sombra × o empuxo de pairado (teto estimado) e 2 % de amortecimento |
| V4 | Com a hélice **balanceada** (ISO G6,3): controladora ≤ 3 m/s² em toda a faixa do pairado e ≤ 15 m/s² em qualquer rotação; com a hélice **sem balancear** (G40): ≤ 30 m/s² no pairado | o ArduPilot diz: abaixo de 30 m/s² costuma ser aceitável, acima de 60 quase sempre dá problema; 15 é o normal bom | resposta forçada, 2 % de amortecimento (10 % nos modos dos coxins) |
| V5 | O **modo de inclinação sobre o servo** (o rotor "balançando" na mola do servo) fica fora da regra V2 e é **medido antes do primeiro voo** | a frequência dele é √(k/Im)/2π e k (rigidez do servo) ninguém publica: com 3, 20 e 200 N·m/rad dá de 47 a 136 Hz. Nenhuma carcaça resolve isso | bancada: bater de leve no rotor com o servo ligado e ler o pico no registro do giroscópio |
| V6 | Modos da **controladora nos coxins** entre 25 Hz e 75 % da rotação de pairado | abaixo de 25 Hz atrapalha o controle; acima, deixa de filtrar o 1× | elementos finitos com coxim de 0,2 MPa (estimativa) |
| V7 | **O drone pronto decide:** teste de batida (asa, copo, corpo) e FFT do registro num voo preso; filtro harmônico do ArduPilot seguindo a rotação pelo ESC | elementos finitos com tudo "colado" erram para cima; a medida é a verdade | `INS_LOG_BAT_MASK`, `INS_HNTCH_*` |

**Hipóteses das contas** (uma estrutura passa se passar em todas):

| Hipótese | Valor | De onde vem |
|---|---|---|
| Material rígido | PETG 2,1 GPa; fita 135 GPa | faixa de cima das fichas de PETG; carbono pultrudado de boa fibra |
| Material mole | PETG 1,5 GPa; fita 100 GPa | peça quente ao sol ou camadas fracas; fita no mínimo aceito (medida antes de colar) |
| Servo mole / médio / duro | 3 / 20 / 200 N·m/rad | **estimativas**: o torque de 3,7 kgf·cm do DS215MG a 7°, 1° e 0,1° de erro. A regra V2 usa mole e médio; o duro é só informação (regra V5) |

### 4.3 O que a regra diz de cada peça

Valores da versão final, nas hipóteses que valem para a regra (servo mole e médio, material rígido e mole), de
`cad/v4/saida_fe/vibracao_v4.json`:

| Peça ou conjunto | Modos (Hz) | Faixa que importa | Veredito |
|---|---|---|---|
| Asa + copo + rotor, frente-trás | 135,9 a 188,0 | 1× (117,1 a 158,5) | **reprova no material mole** (135,9; 144,8; 157,2) **e, por 0,2 Hz, no rígido com servo mole** (antissimétrico a 158,3, borda em 158,5) |
| Asa + copo + rotor, sobe-desce | 171,9 a 268,4 | entre 1× e 2×; o antissimétrico mole cai na borda de baixo do 2× (235,3 e 235,9) | passa: a passagem das pás balança o rotor 0,014 mm no máximo (limite 0,05) |
| Inclinação sobre o servo (servo mole / médio) | 46,3 a 47,2 / 90,9 a 98,0 | abaixo do 1× | fora da regra V2 (V5); a 5580 a 5880 rpm o 1× passa por ela e a controladora chega a 11,5 a 13,9 m/s² (< 15) |
| Inclinação com **servo duro** (200 N·m/rad, informação) | 129,6 a 135,8 | **dentro do 1×** | com servo duro, a mola passa a ser a torção da asa e esse modo cai no 1×: 9,0 m/s² na controladora com hélice balanceada, 57 com hélice sem balancear. Por isso medir o servo é o item 2 do que depende de você |
| Controladora nos coxins | 28,3 a 87,3 | 25 a 103 (V6) | passa (rigidez do coxim é estimativa) |
| Chassi da eletrônica | 262,8 a 306,9 (os primeiros) | 2× (234 a 317) | aviso: dentro do 2×, mas a passagem das pás leva só 0,6 a 0,8 m/s² à controladora |
| Bateria e gaveta | 496,1 em diante | acima de tudo | passa (na v3.2 a bateria sobre a espuma tinha modo de 23,7 Hz) |
| Pás (flexão) | f0 estimado de 100 a 180 Hz (não calculado: medir) | cruzam o 2× entre 3554 e 6397 rpm, abaixo do pairado | só na subida do acelerador; medir batendo na pá |
| Tranco de 2× da hélice de 2 pás | momento oscilante de 0,24 / 0,71 / 2,37 kgf·cm a 1 / 3 / 10 rad/s de inclinação | carga no servo a 2× | o rotor balança 0,016 a 0,16°; a hélice de 3 pás não tem esse tranco |


### 4.4 Resultado na versão final

| Caso (o que vale para a regra) | V2 (faixa de 1×: 117,1 a 158,5 Hz) | Controladora no pairado, hélice balanceada (m/s²) | Passa? |
|---|---|---|---|
| rígido, servo médio | nada no 1× | 0,92 (sim.) / 1,02 (antis.) | sim |
| rígido, servo mole | antis. 158,3 Hz: **0,2 Hz dentro** da borda | 1,31 / 1,16 | **não, por 0,2 Hz** (V2) |
| mole, servo médio | antis. 144,8 Hz | 0,99 / 1,07 | **não** (V2) |
| mole, servo mole | sim. 157,2 e antis. 135,9 Hz | 3,08 / 1,03 | **não** (V2 e, por 0,08, V4) |

Em palavras:

- **O frente-trás da asa não tem folga da faixa de 1×, nem com o PETG rígido.** Com servo médio ele fica 7 Hz acima
  da faixa (165,5 Hz); com servo mole, na borda (158,3 contra 158,5). De madrugada esse mesmo caso passava por 0,2 Hz
  (158,4 contra 158,2): a casca que faltava na asa pesa 1,8 g, a rotação de pairado subiu de 8257 para 8267 rpm e a
  faixa andou 0,3 Hz. "Passa com PETG rígido" era verdade por um fio.
- **Com o PETG mole, o frente-trás cai dentro da faixa** (135,9 a 157,2 Hz).
- **Mesmo assim a vibração calculada na controladora é baixa** em todos os casos da regra: 1 a 3 m/s² com hélice
  balanceada, contra os 30 m/s² que o ArduPilot ainda trata como aceitáveis. Os coxins filtram e o desbalanceamento é pequeno: a regra
  reprova pela posição da frequência, não pelo tamanho da vibração.
- **O maior risco não é a carcaça, é o servo:** se ele for "duro" (≥ 200 N·m/rad), o modo de inclinação acoplado cai em
  130 a 136 Hz, dentro do 1×, e a vibração na controladora sobe para 9 m/s² com hélice balanceada (57 sem balancear).
- Hélice de 3 pás (rodada com a rotação da de 2 pás como referência, porque a de 3 pás não tem dados de empuxo):
  mesmo veredito no 1×; tira o tranco de 2× e leva a faixa das pás para 351 a 475 Hz; com material mole e servo
  médio, a passagem do 1× pelo modo de inclinação chega a 15,5 m/s² (limite 15).
- **A v4.5 (fundo da asa mais baixo) não resolve** (seção 3): foi terminada e medida na manhã de 16/12.

O que eu faria, em ordem: (1) imprimir a asa com o PETG mais rígido que você tiver, paredes de 5 filetes e
secando o filamento; (2) teste de batida na asa montada, para saber onde o frente-trás cai de verdade; (3) medir o
servo antes do primeiro pairado; (4) balancear as hélices; (5) primeiro pairado preso, lendo a vibração na
controladora, e filtro harmônico do ArduPilot seguindo a rotação pelo ESC. Se a vibração medida no pairado preso
passar de 15 m/s², o conserto é redesenhar a raiz da asa e o teto do corpo juntos (ainda não projetado): nenhuma
mudança pequena resolve, porque a flexibilidade está espalhada (seção 3, v4.5).

![Mapa de modos](imagens-v4/mapa_de_modos_v4.png)

Mapa de modos: cada ponto é um modo (frequência na horizontal) em que o rotor participa; uma linha por hipótese de
material e de servo da v4 e uma da v3.2 (braço preso no corpo, modelo antigo). Cheio = simétrico, vazado =
antissimétrico. O frente-trás cai na faixa de 1× com PETG mole (135,9; 144,8; 157,2 Hz) e fica na borda com o rígido
e servo mole (158,3 Hz).

![v4 contra v4.5](imagens-v4/modos_v4_contra_v45.png)

v4 corrigida contra v4.5 (fundo da asa 8 mm mais baixo): o frente-trás antissimétrico (vazado) não sai do lugar, o
simétrico (cheio) desce e o sobe-desce sobe.

---

## 5. Decisões desta noite, com o porquê

| # | Decisão | Porquê | O que custou |
|---|---|---|---|
| D1 | Asa única de motor a motor em vez de cápsula + tubo + copo | era a sua crítica nº 1; tira duas juntas do caminho do torque do servo; o 1º modo com o rotor subiu de 51–86 Hz (v3.2, braço preso) para 136–194 Hz (v4, aeronave solta) | o braço deixa de ser trocável sozinho: quebrou a asa, imprime a asa inteira (59 g) |
| D2 | Asa em caixão **fechado**, com janela pequena para o servo | torção ~10× mais rígida que duas meias-canas (conta de livro: ~500 contra ~40 N·m/rad) | passar os fios por dentro de um tubo fechado dá mais trabalho na montagem |
| D3 | Corda da asa de 17,4 mm (o mínimo que cabe o servo) | sombra nas hélices: 3,9 % de perda contra 3,97 % na v3.2, com a asa inteira debaixo dos discos | a asa é fina no sentido frente-trás: é daí que vem o modo de frente-trás |
| D4 | Fitas de carbono coladas por fora, à vista | PETG é ~60 vezes mais mole que o carbono pultrudado (2,1 contra 135 GPa): sem a fita, a mesa da viga é só plástico; por fora dá para colar depois de imprimir e inspecionar a cola | 3,5 g e um teste de flexão antes de colar |
| D5 | Fita de cima em 2 lâminas de 0,6 mm | nos raios de 40 e 50 mm da gaivota, uma barra de 1 mm estica 1,0 a 1,25 % na face de fora (perto do limite do carbono); a de 0,6 mm, 0,6 a 0,75 % | colar duas vezes |
| D6 | Hélice na mesma altura da v3.2 (24,5 mm acima do eixo) | Im e braço do empuxo iguais aos que o Plano já usa | a orelha do servo virou o ponto duro do topo da asa (bolhas de 0,42 mm) |
| D7 | Hélice de 2 pás como padrão; 3 pás como plano B | só a de 2 pás tem dados para calcular tempo de voo; a de 3 pás não tem o tranco de 2× ao inclinar e abre a janela das harmônicas | decisão final só depois da bancada |
| D8 | Capota = metade de cima do nariz; chassi da eletrônica que sai para cima | acesso à controladora e ao ESC com 3 parafusos, sem virar o drone | o XT60 fixo teve de ficar na zona aberta |
| D9 | Gaveta = bandeja + cauda aparafusada | cada peça imprime sem suporte; a cauda é carenagem e puxador | 2 parafusos M2,5 |
| D10 | Copo do motor sem aba, com quilha e aletas a 45° | a aba fazia o assento do motor imprimir como ponte de 34 mm; em pé o assento sai liso (passar o ferro) | — |
| D11 | Cubo do copo com 11 mm no eixo e rolamentos a 18 mm | o encaixe curto era a dobradiça do sobe-desce (36 % da energia) | +1 g por lado |
| D12 | Carenagem da raiz e parafusos da asa em y = ±12,5 mm | pilar de 17 mm era a mola do frente-trás; as cabeças dos parafusos batiam na gaveta | +3 g; dois canais na gaveta |
| D13 | Material "mole" das contas = PETG 1,5 GPa + fita 100 GPa, com a fita **medida antes de colar** | fita de 40 GPa (fibra de vidro ou resina demais) não entra: o teste de flexão de 5 minutos separa as duas | um teste a mais na bancada |
| D14 | Controladora sobre coxins de borracha (modos de 28 a 87 Hz no modelo) | a Kakute H743-Wing não tem isolamento próprio do acelerômetro; os coxins filtram tudo o que vem acima de ~100 Hz | a rigidez real do coxim tem de ser conferida (regra V6) |
| D15 | Nenhum componente comprado mudou | nenhuma troca mostrou ganho forte nas contas; os motores têm folga (seção 6) | — |
| D16 (manhã de 16/12) | Limpeza de geometria só em cópia, aceita só se o sólido sair válido e com o mesmo volume; regra de integridade no verificador | a limpeza do OpenCascade no próprio sólido tirou 1433 mm³ de casca da asa entregue e partia a v4.5 em pedaços (seção 10) | +10 s por rodada do CAD |
| D17 (manhã de 16/12) | v4.5 (fundo da asa 8 mm mais baixo) **não adotada** | medida: +0,4 % no modo que devia subir, −3 % no frente-trás simétrico, +1,4 g e +6,8 cm² de frente (seção 3) | fica o registro em `cad/v4/versoes/` |

---

## 6. O que melhorou para quem usa o drone

| Tarefa | v3.2 | v4 |
|---|---|---|
| **Trocar a bateria** | soltar a trava e puxar a gaveta por trás | igual: puxar a cauda (ela é o puxador), a gaveta sai guiada por 77 mm e o XT60 desencaixa sozinho; a bateria nova entra e encaixa no fim do curso. Sem ferramenta |
| **Trocar ou ajustar o servo** | abrir a cápsula na ponta do braço | 3 parafusos M2,5 na tampa da frente da asa; o servo recua 3,3 mm (sai da estria) e sai pela frente. Não mexe no motor nem nos rolamentos |
| **Acessar a controladora e o ESC** | tampa do corpo | 3 parafusos M2,5 na capota; o chassi da eletrônica sobe inteiro, com as placas e o XT60 presos nele (dá para montar e testar a eletrônica na bancada, fora do drone) |
| **Trocar a hélice** | igual | igual (porca do motor) |
| **Imprimir** | 191,7 g; algumas peças com suporte | 193,8 g; **10 peças diferentes, todas sem suporte** e dentro da mesa de 220 × 220 mm (o verificador confere peça por peça) |
| **Montar em casa** | tubo de carbono cortado e colado no braço | 3 fitas de carbono coladas em rasgos que já vêm impressos; nenhum corte de tubo de carbono |
| **Consertar depois de uma queda** | trocar o braço daquele lado | a asa é uma peça só (59 g): quebrou um lado, imprime a asa inteira. É o preço do braço inteiriço |

### Folga dos motores (pedido das 00h27)

Regra do projeto: empuxo/peso ≥ 2,0 **no fim da bateria e já descontada a sombra**.

| Bateria | Acelerador no pairado | Empuxo máx. por motor | Corrente máx. por motor | Corrente da bateria no máximo | Empuxo/peso | Empuxo/peso só na vertical, rotor a 25° | Massa máx. com empuxo/peso 2 |
|---|---|---|---|---|---|---|---|
| cheia, 16,8 V | 47 % | 15,44 N | 34,2 A | 55,8 A (passa dos 50 A: o ArduPilot corta em 50 A → 14,37 N, empuxo/peso 3,64) | 3,91 | 3,54 | 1512 g |
| meio, 14,4 V | 55 % | 11,79 N | 26,4 A | 43,1 A | 2,99 | 2,71 | 1155 g |
| fim, 12,8 V | 62 % | 9,56 N | 21,6 A | 35,3 A | 2,42 | 2,20 | 937 g |

No pairado: 3,95 N e 9,6 A por motor (20 % do pico de 47,4 A da ficha da T-Motor), 8267 rpm. No pior caso o motor
usa 72 % da corrente de pico e 41 % da potência máxima da ficha. Com a sombra alta já descontada.

Em palavras: os motores têm folga grande: mesmo com a bateria no fim, o drone de 773,3 g tem 2,42 vezes o empuxo do peso; dá para chegar a 937 g sem cair abaixo de 2. Quem limita o máximo é a bateria (50 A), não o motor: com a bateria cheia, os dois motores no máximo pediriam 55,8 A, e o ArduPilot corta em 50 A (MOT_BAT_CURR_MAX), o que ainda deixa 3,64 vezes o peso.

---

## 7. Ideias descartadas (e por quê)

| Ideia | Por que saiu |
|---|---|
| Asa reta (v4.0) | só aparência: "T" de tábua |
| Longarina de tubo de carbono dentro da asa | o tubo ocupava o lugar do servo e dos fios; as fitas por fora dão a mesma mesa com 3,5 g |
| Pedestal ou corcova moldada na fuselagem para a asa | a fuselagem imprime em pé: a corcova ficava pendurada; e travava a saída da capota |
| Dividir a asa na horizontal (cima e baixo) | a emenda ficava no caminho das fitas e a metade de cima imprimia de cabeça para baixo |
| Asa em duas cascas com tampa comprida (v4.2) | aberta para a torção se a emenda escorregar: folga a mais no eixo da pesquisa |
| Janela do servo no fundo da asa | conflito com a fita baixa e ponte longa na impressão |
| Alargar a asa para ganhar rigidez | sombra: cada mm de corda a mais fica debaixo da parte da pá que mais empurra |
| Fita baixa no meio do fundo | não ajuda o frente-trás; trocada por duas fitas, na frente e atrás |
| Fita de 6 × 1 mm em cima | não achei no Brasil; e 1 mm não dobra no raio da gaivota |
| Copo com aba em volta do motor | assento do motor em ponte de 34 mm |
| Corcova na asa sobre a orelha do servo | tirava a folga de 10 mm da hélice |
| Baixar a hélice para 23,0 mm | a orelha do servo não deixa (10,3 mm acima do eixo) |
| Gaveta numa peça só, impressa em pé | pontes e a lingueta precisando de suporte |
| Parafusos da capota em orelhas na borda | batiam no ESC quando o chassi sobe; trocados por um parafuso no mastro do chassi |
| Capacitor deitado ao longo do nariz | a capota o arrancaria ao sair |
| GPS numa prateleira da antepara | ficava em cima dos fios do XT60; foi para o teto da capota |
| Rolamentos "colados" nos elementos finitos | escondiam o servo: o modo de inclinação nem aparecia |
| Molas de rolamento nó a nó | criavam modos falsos de 5 a 13 Hz |
| Fundo da asa a 5 mm do teto (v4.5) | terminada e medida na manhã de 16/12: o frente-trás antissimétrico sobe 0,4 %, o simétrico cai 3 %, custa 1,4 g e 6,8 cm² de frente (seção 3) |
| Engrossar tudo para tirar o frente-trás da faixa no material mole | pela minha estimativa, ~13 g para ~8 % de frequência: estouraria os 783 g sem resolver |
| Trocar para a hélice de 3 pás já | sem dados de empuxo e potência: não invento tempo de voo |

---

## 8. Defeitos que as contas acharam esta noite (e que foram corrigidos)

| Onde | Defeito | Como apareceu | Correção |
|---|---|---|---|
| Meu modelo de elementos finitos | molas de rolamento nó a nó prendiam o giro do corpo rígido: "modos" falsos de 5 a 13 Hz | modos sem sentido físico na v4.2 | molas pelo deslocamento **médio** de cada anel, com pesos que deixam o corpo rígido livre |
| CAD v4.2 | quina da orelha do servo furava a casca arredondada da asa | inspeção das cotas | bolhas de 0,42 mm sobre as orelhas |
| CAD v4.2 e v4.3 | **cabeças dos parafusos da asa no caminho da gaveta da bateria** | conta de distância que fiz ao mexer nos parafusos; o verificador não via porque parafuso não era sólido | parafusos em y = ±12,5 mm, dois canais na gaveta e cabeças como sólidos no verificador |
| CAD v4.3 | hélice a 9,998 mm da bolha (regra: 10) | verificador | casca da bolha de 0,45 para 0,42 mm e folga da orelha de 0,2 para 0,15 mm → 10,1 mm |
| CAD v4.4 | calço na parede da frente do pilar ficava pendurado na impressão (576 mm²) | verificador (regra de impressão) | calço só na parede de trás |
| Ferramenta de geometria | o OpenCascade às vezes falha ao "limpar" uma união válida | erro "Courbes non jointives" | de madrugada: união e corte "tolerantes" (se a limpeza desse erro, refazia sem limpar). **Não bastava**: ver as duas linhas de baixo |
| **Asa entregue de madrugada** (achado na manhã de 16/12) | **faltava a casca da asa numa faixa de 6,5 mm do lado direito**, entre as duas cavernas da raiz (y de −28,2 a −21,7 mm): 1433 mm³, 1,8 g. A asa só ficava ligada ali pelos calços de dentro | ao terminar a v4.5: comparei a asa refeita com a entregue e a diferença apareceu só de um lado | limpeza segura (linha de baixo); STL, STEP, massas, imagens e contas refeitos; regra de integridade no verificador |
| Minha rotina de limpeza (`limpar`, `U`, `C`) | o `clean()` do CadQuery roda a limpeza do OpenCascade **no próprio sólido**, cujas faces são compartilhadas com os sólidos que o geraram. Quando falha (e às vezes sem avisar) deixa essas faces estragadas; refazer "sem limpar" depois disso já parte de um sólido estragado | diagnóstico etapa por etapa (`cad/v4/diag/`): a mesma limpeza numa **cópia** dá certo, e o sólido original fica inválido depois da limpeza direta | a limpeza agora trabalha numa cópia funda e só vale se o resultado for válido e tiver o mesmo volume; a asa tem de sair válida ou o CAD para |
| Asa do modelo de elementos finitos "parafusos" (hipótese pessimista, **não usada** em nenhum resultado) | faltava 1 dos 4 calços em volta dos parafusos (52 mm³, só de um lado) | o teste de simetria novo (`cad/v4/diag/teste_asa.py`) | unindo os calços um de cada vez, o OpenCascade dava o 4º como "todo dentro" da casca; agora os 4 entram numa união só |
| Verificador | nenhuma regra conferia se a peça estava inteira e simétrica | o defeito da asa passou por todas as regras | regra **integridade**: cada peça impressa válida e numa peça só; a asa igual ao próprio espelho (0,0 mm³ de diferença hoje) |
| v3.2 (herdado) | T5 do controle (rolagem + guinada) nunca tinha sido rodada para a v3.2 | arquivos de resultado não existiam | rodei para a v3.2 e para a v4, lado a lado |

---

## 9. O que depende de você, e os riscos que ficam

### Medir antes de voar (em ordem)

1. **Fita de carbono:** teste de flexão de 5 minutos (está na lista de peças). Abaixo de 100 GPa, não colar.
2. **Servo:** rigidez e folga. Com o drone preso e o servo ligado, bater de leve no rotor e achar o pico de
   inclinação no registro do giroscópio. Se cair entre 117 e 158 Hz, não voar assim: ver 4.4.
3. **Teste de batida** na asa (frente-trás e sobe-desce) com o drone montado e pendurado por elásticos: é o que
   confirma ou derruba os elementos finitos.
4. **Hélices balanceadas** (balanceador de hélice): a conta mostra a diferença entre G6,3 e G40.
5. **Primeiro pairado preso**, com registro de vibração; depois ligar o filtro harmônico pelo ESC.
6. **Bancada de empuxo** se quiser comparar a hélice de 3 pás: é a única forma de saber o tempo de voo com ela.

### Conferir com a peça na mão (o CAD refaz tudo em minutos)

- Servo: posição real das orelhas e altura do corpo (a bolha tem só 0,15 mm de folga em cima da orelha).
- XT60 de painel: as medidas da moldura do chassi (16 × 8,6 mm) são de desenho, não de peça medida.
- Bateria: 76 × 43 × 43 mm é a medida assumida; packs variam alguns milímetros.
- Insertos M2,5 e M3: diâmetro do furo conforme o inserto comprado.
- Coxins da controladora: a rigidez (usei 0,2 MPa, estimativa) decide os modos da regra V6.
- Capacitor do ESC: posição contra os terminais do ESC real.
- Porta USB da controladora: hoje só se alcança tirando a capota.

### Riscos que ficam

| Risco | Tamanho | O que fazer |
|---|---|---|
| Frente-trás da asa na faixa de 1× (dentro com PETG mole; na borda com o rígido) | é o risco principal de vibração: ver 4.4. A vibração calculada na controladora é baixa (1 a 3 m/s²) | teste de batida; pairado preso medindo a vibração; filtro harmônico. A v4.5 **não** resolve (medida). Se a vibração medida passar de 15 m/s²: redesenhar a raiz da asa e o teto do corpo (não projetado) |
| Modo de inclinação do servo dentro da faixa de 1× | depende do servo real | medir (item 2); a hélice de 3 pás baixa esse modo ~13 % (Im maior) |
| Tampa do servo e junção asa-corpo estão "coladas" nas contas e parafusadas na vida real | as frequências reais devem sair um pouco abaixo das calculadas | apertar bem; teste de batida |
| Regiões maciças da asa imprimem com 30 % de preenchimento; as contas as tratam como maciças | pequeno (a asa é quase toda parede fina) | imprimir a asa com 5 filetes de parede |
| Fios dos motores e dos servos por dentro da asa fechada | montagem mais trabalhosa | passar os fios antes de colar as fitas; conectores só do lado do corpo |
| Queda: a asa é uma peça só | conserto = imprimir 59 g | ter uma asa de reserva impressa |
| Suporte de 3 eixos no CG | o CG fica dentro do túnel da bateria | os pinos da gangorra (Ø 4 mm) já estão na raiz da asa, na altura do CG; o suporte de 3 eixos precisa de um garfo por fora |
| As contas de elementos finitos usam só a metade esquerda do drone | um defeito só do lado direito (como o da asa) não aparece nelas | a regra de integridade do verificador agora compara os dois lados |

---

## 10. Manhã de 16/12: a v4.5 terminada e o defeito da asa

O Artur acordou, leu a entrega e perguntou: "A versão 4.5 ficou pela metade? Quer terminar ela?". Terminei. Saíram
duas coisas: a v4.5 não funciona (medido) e a asa entregue de madrugada tinha um defeito (corrigido).

### 10.1 Por que o CAD falhava na v4.5

Reproduzi a falha num processo com teto de memória e medi a asa etapa por etapa (`cad/v4/diag/asa_zb.py`): com o
fundo em −41 a asa ficava inválida na união com os ressaltos dos parafusos da tampa do servo, e daí em diante cada
corte piorava (37 sólidos, volume negativo, 4 minutos em vez de 20 segundos).

| Hipótese | Teste | Resultado |
|---|---|---|
| 1. A linha da raiz, pensada para morrer no ombro do corpo, ficava 4,3 mm para fora quando o fundo descia e virava uma lâmina ao longo da parede | mesma asa com a linha da raiz no lugar certo | **não era**: falha idêntica. (O acoplamento entre as duas cotas era um defeito de projeto de verdade e ficou corrigido: a linha da raiz agora é fixa em relação ao corpo) |
| 2. As tampas dos cilindros dos ressaltos ficam no mesmo plano da face lateral da asa (faces coplanares) | cilindros 0,05 mm mais curtos | **não era**: com ou sem isso, cada união sozinha sai válida |
| 3. A **limpeza** depois da união estraga o sólido | a mesma limpeza numa cópia funda do sólido, e depois direto nele | **era isso**: na cópia dá certo (960 → 615 faces, mesmo volume); direto no sólido dá erro e o sólido, que era válido, **fica inválido** |

Analogia: a limpeza é como lixar as emendas de uma peça colada. O código lixava a peça de verdade em vez de uma
cópia; quando a lixa escapava, arrancava um pedaço, e o código seguia colando coisas em cima da peça estragada.

O mesmo teste na cota da v4 (−33) mostrou que lá a limpeza direta também estragava o sólido, só que **sem dar erro**.

### 10.2 O defeito da asa entregue de madrugada

Refiz a asa da v4 com a limpeza segura e comparei com a entregue (commit `a90e0de`):

| | Asa entregue de madrugada | Asa corrigida |
|---|---|---|
| Volume | 45 186 mm³ | 46 619 mm³ |
| Diferença entre o lado esquerdo e o direito | 1433 mm³ só de um lado | 0,0 mm³ |
| Onde | faltava a casca em toda a volta da seção, de y = −28,2 a −21,7 mm (lado direito, junto ao corpo, entre as duas cavernas da raiz) | — |
| No arquivo `asa.stl` | meia asa esquerda 23 208 mm³, direita 21 770 mm³ | 23 208 mm³ cada metade |

![Corte da asa](imagens-v4/defeito_da_asa_v4.png)

Corte da parede de trás da asa (0,1 mm de espessura, 8,1 mm atrás da linha dos rotores): em cima a asa entregue, com
a faixa sem parede do lado direito; embaixo a corrigida.

![O defeito em 3D](imagens-v4/defeito_da_asa_3d.png)

**O que o defeito estragou:** o `asa.stl` (não imprimir o do zip da madrugada), o STEP, o modelo 3D, as imagens, a
massa (771,5 g → 773,3 g), o CG lateral (0,1 → 0,0 mm) e a área de frente (138,3 → 140,0 cm²).

**O que ele não estragou:**

- as outras 9 peças: volumes iguais aos da madrugada (a capota e a fuselagem mudam 10 e 3 mm³ só pela triangulação);
- as contas de vibração: usam a metade esquerda do drone, que estava inteira. Refeitas com a asa corrigida, as
  frequências mudaram no máximo 0,5 Hz;
- resistência (19 casos passam, o mais justo continua em 15,9 MPa contra 16,7) e gangorra (iguais).

**O que mudou no veredito:** com 1,8 g a mais a rotação de pairado subiu de 8257 para 8267 rpm e a faixa de 1× andou
0,3 Hz (117,1 a 158,5 Hz). O frente-trás antissimétrico com material rígido e servo mole, que passava por 0,2 Hz,
agora reprova por 0,2 Hz (158,3 Hz). Nada mudou de verdade no drone: esse modo sempre esteve na borda.

**Por que passou:** nenhuma regra do verificador conferia se uma peça estava inteira e simétrica. Na imagem de
frente da madrugada a fresta aparece como um risco vertical junto à carenagem, e eu não a reconheci como defeito. O
CG lateral de 0,1 mm (devia ser 0,0) era outra pista que eu não segui.

### 10.3 O que mudou no código

- `cad/v4/bicoptero_v4.py`: `limpar`, `U` e `C` limpam uma **cópia funda** e só aceitam o resultado se ele for válido
  e tiver o mesmo volume; a asa tem de sair válida ou o CAD para com erro; linha da raiz fixa em relação ao corpo
  (`raiz_zref`); `V4_ZB=-41` na linha de comando roda qualquer script com o fundo da asa em outra altura;
  `V4_DIAG_ASA=1` imprime tempo, validade e volume de cada etapa da asa.
- `cad/v4/checar_v4.py`: regra **integridade** (cada peça impressa válida e numa peça só; a asa igual ao espelho).
- `cad/v4/diag/`: os scripts do diagnóstico (`asa_zb.py`, `asa_etapas*.py`, `gera_asa.py`, `simetria.py`,
  `tabela_modos.py`) e o teste `teste_asa.py` (asa válida em −33 e −41, no desenho e nos modelos de elementos
  finitos; em −33 o volume tem de ser o da asa corrigida; os dois lados iguais). Os 6 casos passam.
- **O que isso não garante:** o OpenCascade pode errar outra união ou corte em silêncio. A defesa é conferir o
  resultado (validade, uma peça só, simetria, volume), não confiar na operação.

### 10.4 A v4.5, medida

Números na seção 3. Em uma figura:

![v4 contra v4.5](imagens-v4/modos_v4_contra_v45.png)

![De frente](imagens-v4/v4_contra_v45_de_frente.png)

A ideia de madrugada ("a mola é a altura do pilar") estava errada. Com o pilar reduzido de 13 para 5 mm o modo que
devia subir ficou onde estava. A energia de deformação mostra por quê: a flexibilidade está espalhada pela asa, pelo
teto do corpo e pelas peças presas nele, e o que balança é o corpo inteiro contra a asa com os rotores.

### 10.5 O que eu faria agora

1. Valer a **v4 corrigida** (este ramo). Imprimir a asa pelo `asa.stl` novo.
2. Tratar a regra V2 (posição da frequência) como aviso, não como trava: a conta de resposta forçada (V4) dá 1 a 3
   m/s² na controladora nos casos da regra. O teste de batida e o primeiro pairado preso dizem o número de verdade.
3. Só redesenhar a raiz da asa e o teto do corpo se a vibração **medida** passar de 15 m/s². Não é uma mudança
   pequena e não está projetada.

### 10.6 Como repetir

```
python cad/v4/diag/teste_asa.py                                    # asa válida em -33 e -41 (1 min)
V4_DIAG_ASA=1 python cad/v4/diag/asa_zb.py -41                     # a asa da v4.5 etapa por etapa
V4_ZB=-41 python cad/v4/checar_v4.py /tmp/v45                      # verificador da v4.5 (9 min)
V4_ZB=-41 V4_DIAG=1 python cad/v4/modos_v4.py aeronave /tmp/fe45 5.5   # modos da v4.5 (12 min)
python cad/v4/diag/tabela_modos.py "v4=cad/v4/saida_fe/vibracao_v4.json" "v4.5=cad/v4/versoes/vibracao_v4.5.json"
```

### 10.7 Onde ficou cada coisa (16/12, ~11h30)

- **Código, resultados, STL e imagens:** este ramo (`cad-v4`). O `main` não foi mexido.
- **Página de estudo:** a seção "v4" foi escrita na página do claude.ai e conferida lá (texto, números e as 9 imagens;
  os visualizadores 3D não puderam ser conferidos porque o ambiente de checagem não tem WebGL). O `index.html` deste
  ramo e as imagens em `cad/v4/*.png` são a cópia dessa página; até o commit seguinte ao `ba232b9` a cópia do
  repositório ainda era a de 15/12 (v3.2), sem a seção da v4.
- **Documento de construção e mural do Projeto:** atualizados com os números da v4 corrigida e com o resultado da v4.5.
- **Zip dos STL:** o que vale é o `STL_bicoptero_v4_corrigido.zip` (enviado no chat; os mesmos arquivos estão em
  `cad/v4/saida/stl/`). O zip enviado às 07h30 tem a asa com defeito.
