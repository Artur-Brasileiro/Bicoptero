# Diário da v4 — noite de 15 para 16/12/2026

Quem escreveu: o chat (Claude), trabalhando sozinho enquanto o Artur dormia. Ramo `cad-v4`, saído de `cad-v32`.
Nada foi comprado, nada foi publicado fora da conta do Artur, nenhuma mensagem foi enviada em nome dele, **nenhum
merge no `main`**.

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

### v4.5 — fundo da asa mais baixo · tentativa, **não adotada**

- **Ideia:** o diagnóstico da v4.4 mostrou que a mola do frente-trás antissimétrico é a **altura** do pilar (13 mm
  entre o teto do corpo e o fundo da asa), não a espessura dele. Baixar o fundo da asa de 13 para 5 mm acima do teto
  (caixão de 53 mm de altura em vez de 45) quase elimina o pilar. Custo estimado: +3 g e +15 cm² de área de frente.
- **O que aconteceu:** com o fundo a 5 mm o núcleo de geometria (OpenCascade) passou a falhar nas uniões e cortes da
  asa (primeiro estourou a memória, 15,7 GB; depois devolveu a asa partida em pedaços). Limitei o tempo desta
  tentativa e voltei para a v4.4.
- **Fica como o próximo passo de projeto**, com o porquê medido (seção 4.4). Não tem número de frequência: a conta
  não chegou a rodar numa geometria válida.

### v4 final (a entregue) — v4.4 com acertos de impressão

- **O que mudou desde a v4.4:** tirei o calço da parede da frente do pilar (ficava pendurado na impressão: 576 mm²);
  o teto de dentro da carenagem passou a 45°; o alívio debaixo dos rolamentos virou um canal de 11 mm só para os fios
  (o nariz oco de parede fina guardava 35 % da energia de deformação da asa no frente-trás simétrico).
- **Números:** 771,5 g; CG z −3,0 mm; braço do empuxo 50,7 mm; Im 2,850 × 10⁻⁵ (2 pás) e 3,734 × 10⁻⁵ (3 pás);
  Ixx 3,59, Iyy 2,16, Izz 3,62 × 10⁻³ kg·m²; peças impressas 192,0 g; sombra 4,64 % da área, 2,52 a 3,90 % de perda.
- **Verificador:** passa, sem falha (`cad/v4/saida/checagem_v4.json`). Nenhuma peça pede suporte.
- **Aerodinâmica e propulsão:** 26,7 a 28,1 min de pairado; empuxo/peso no fim da bateria 2,43.
- **Resistência:** os 19 casos passam; o mais justo é o bolso do braço do servo no acoplamento com o servo travado
  (15,9 MPa contra 16,7 de limite/3), igual ao da v3.2.
- **Controle:** gangorra e rolagem + guinada estáveis com folga em todos os atrasos de servo (5 a 40 ms e o da
  literatura), na v3.2 e na v4. O torque máximo no servo na rolagem de 30° caiu de 2,15 para 1,70 kgf·cm.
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
| **1×** (uma vez por volta) | 137,6 Hz no pairado (8257 rpm) | hélice e sino do motor nunca ficam perfeitamente balanceados |
| **N×** (N = número de pás) | 2 pás: 275 Hz; 3 pás: 3 × a rotação | cada pá perde um pouco de empuxo quando passa por cima da asa; e, com 2 pás, a hélice dá um tranco duas vezes por volta quando o rotor inclina |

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
| Asa + copo + rotor, frente-trás | 136,0 a 188,0 | 1× (117 a 158) | **reprova no material mole** (136,0; 144,9; 157,3); passa no rígido, mas o antissimétrico com servo mole fica na borda (158,4) |
| Asa + copo + rotor, sobe-desce | 172,2 a 268,9 | entre 1× e 2×; o antissimétrico mole cai na borda de baixo do 2× (235,8 e 236,4) | passa: a passagem das pás balança o rotor 0,014 mm no máximo (limite 0,05) |
| Inclinação sobre o servo (servo mole / médio) | 46,3 a 47,2 / 90,9 a 98,1 | abaixo do 1× | fora da regra V2 (V5); a 5600 a 5900 rpm o 1× passa por ela e a controladora chega a 11,6 a 13,9 m/s² (< 15) |
| Inclinação com **servo duro** (200 N·m/rad, informação) | 129,7 a 135,9 | **dentro do 1×** | com servo duro, a mola passa a ser a torção da asa e esse modo cai no 1×: 9,0 m/s² na controladora com hélice balanceada, 57 com hélice sem balancear. Por isso medir o servo é o item 2 do que depende de você |
| Controladora nos coxins | 28,3 a 87,3 | 25 a 103 (V6) | passa (rigidez do coxim é estimativa) |
| Chassi da eletrônica | 263,2 a 307,3 (os primeiros) | 2× (234 a 317) | aviso: dentro do 2×, mas a passagem das pás leva só 0,6 a 0,8 m/s² à controladora |
| Bateria e gaveta | 496,5 em diante | acima de tudo | passa (na v3.2 a bateria sobre a espuma tinha modo de 23,7 Hz) |
| Pás (flexão) | f0 estimado de 100 a 180 Hz (não calculado: medir) | cruzam o 2× entre 3554 e 6397 rpm, abaixo do pairado | só na subida do acelerador; medir batendo na pá |
| Tranco de 2× da hélice de 2 pás | momento oscilante de 0,24 / 0,71 / 2,37 kgf·cm a 1 / 3 / 10 rad/s de inclinação | carga no servo a 2× | o rotor balança 0,016 a 0,16°; a hélice de 3 pás não tem esse tranco |


### 4.4 Resultado na versão final

| Caso (o que vale para a regra) | V2 (faixa de 1×) | Controladora no pairado, hélice balanceada (m/s²) | Passa? |
|---|---|---|---|
| rígido, servo médio | nada no 1× | 0,92 (sim.) / 1,02 (antis.) | sim |
| rígido, servo mole | nada no 1× (antis. a 158,4, na borda) | 1,31 / 1,16 | sim |
| mole, servo médio | antis. 144,9 Hz | 0,99 / 1,08 | **não** (V2) |
| mole, servo mole | sim. 157,3 e antis. 136,0 Hz | 3,07 / 1,03 | **não** (V2 e, por 0,07, V4) |

Em palavras:

- **Com o PETG bem impresso (rígido), a v4 passa na regra inteira**, com hélice de 2 ou de 3 pás. A vibração calculada
  na controladora no pairado fica em ~1 m/s², 15 a 30 vezes abaixo do que o ArduPilot tolera.
- **Com o PETG mole, o modo de frente-trás da asa cai na faixa de 1×.** Mesmo assim a vibração calculada na controladora
  fica baixa (1 a 3 m/s²), porque os coxins filtram e o desbalanceamento é pequeno: a regra reprova pela posição da
  frequência, não pelo tamanho da vibração.
- **O maior risco não é a carcaça, é o servo:** se ele for "duro" (≥ 200 N·m/rad), o modo de inclinação acoplado cai em
  130 a 136 Hz, dentro do 1×, e a vibração na controladora sobe para 9 m/s² com hélice balanceada (57 sem balancear).
- Hélice de 3 pás (rodada com a rotação da de 2 pás como referência, porque a de 3 pás não tem dados de empuxo):
  mesmo veredito; tira o tranco de 2× e leva a faixa das pás para 351 a 475 Hz.

O que eu faria, em ordem: (1) imprimir a asa com o PETG mais rígido que você tiver, paredes de 5 filetes e
secando o filamento; (2) teste de batida na asa montada: se o frente-trás der acima de 160 Hz, voar; se der dentro da
faixa, fazer a v4.5 (fundo da asa mais baixo) antes do voo solto; (3) medir o servo antes do primeiro pairado;
(4) balancear as hélices; (5) filtro harmônico do ArduPilot seguindo a rotação pelo ESC.

![Mapa de modos](imagens-v4/mapa_de_modos_v4.png)

Mapa de modos: cada ponto é um modo (frequência na horizontal) em que o rotor participa; uma linha por hipótese de
material e de servo da v4 e uma da v3.2 (braço preso no corpo, modelo antigo). Cheio = simétrico, vazado =
antissimétrico. Só o frente-trás com PETG mole cai na faixa de 1× (136,0; 144,9; 157,3 Hz).

---

## 5. Decisões desta noite, com o porquê

| # | Decisão | Porquê | O que custou |
|---|---|---|---|
| D1 | Asa única de motor a motor em vez de cápsula + tubo + copo | era a sua crítica nº 1; tira duas juntas do caminho do torque do servo; o 1º modo com o rotor subiu de 51–86 Hz (v3.2, braço preso) para 136–194 Hz (v4, aeronave solta) | o braço deixa de ser trocável sozinho: quebrou a asa, imprime a asa inteira (58 g) |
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

---

## 6. O que melhorou para quem usa o drone

| Tarefa | v3.2 | v4 |
|---|---|---|
| **Trocar a bateria** | soltar a trava e puxar a gaveta por trás | igual: puxar a cauda (ela é o puxador), a gaveta sai guiada por 77 mm e o XT60 desencaixa sozinho; a bateria nova entra e encaixa no fim do curso. Sem ferramenta |
| **Trocar ou ajustar o servo** | abrir a cápsula na ponta do braço | 3 parafusos M2,5 na tampa da frente da asa; o servo recua 3,3 mm (sai da estria) e sai pela frente. Não mexe no motor nem nos rolamentos |
| **Acessar a controladora e o ESC** | tampa do corpo | 3 parafusos M2,5 na capota; o chassi da eletrônica sobe inteiro, com as placas e o XT60 presos nele (dá para montar e testar a eletrônica na bancada, fora do drone) |
| **Trocar a hélice** | igual | igual (porca do motor) |
| **Imprimir** | 191,7 g; algumas peças com suporte | 192,0 g; **10 peças diferentes, todas sem suporte** e dentro da mesa de 220 × 220 mm (o verificador confere peça por peça) |
| **Montar em casa** | tubo de carbono cortado e colado no braço | 3 fitas de carbono coladas em rasgos que já vêm impressos; nenhum corte de tubo de carbono |
| **Consertar depois de uma queda** | trocar o braço daquele lado | a asa é uma peça só (58 g): quebrou um lado, imprime a asa inteira. É o preço do braço inteiriço |

### Folga dos motores (pedido das 00h27)

Regra do projeto: empuxo/peso ≥ 2,0 **no fim da bateria e já descontada a sombra**.

| Bateria | Acelerador no pairado | Empuxo máx. por motor | Corrente máx. por motor | Corrente da bateria no máximo | Empuxo/peso | Empuxo/peso só na vertical, rotor a 25° | Massa máx. com empuxo/peso 2 |
|---|---|---|---|---|---|---|---|
| cheia, 16,8 V | 47 % | 15,44 N | 34,2 A | 55,8 A (passa dos 50 A: o ArduPilot corta em 50 A → 14,37 N, empuxo/peso 3,65) | 3,92 | 3,55 | 1512 g |
| meio, 14,4 V | 55 % | 11,79 N | 26,4 A | 43,1 A | 2,99 | 2,71 | 1155 g |
| fim, 12,8 V | 62 % | 9,56 N | 21,6 A | 35,3 A | 2,43 | 2,20 | 937 g |

No pairado: 3,94 N e 9,6 A por motor (20 % do pico de 47,4 A da ficha da T-Motor), 8257 rpm. No pior caso o motor
usa 72 % da corrente de pico e 41 % da potência máxima da ficha. Com a sombra alta já descontada.

Em palavras: os motores têm folga grande: mesmo com a bateria no fim, o drone de 771,5 g tem 2,43 vezes o empuxo do peso; dá para chegar a 937 g sem cair abaixo de 2. Quem limita o máximo é a bateria (50 A), não o motor: com a bateria cheia, os dois motores no máximo pediriam 55,8 A, e o ArduPilot corta em 50 A (MOT_BAT_CURR_MAX), o que ainda deixa 3,65 vezes o peso.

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
| Fundo da asa a 5 mm do teto (v4.5) | boa ideia, geometria instável esta noite: ver acima |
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
| Ferramenta de geometria | o OpenCascade às vezes falha ao "limpar" uma união válida | erro "Courbes non jointives" | união e corte tolerantes em `bicoptero_v4.py`, com conferência de que cada peça é um sólido só |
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
| Frente-trás antissimétrico dentro da faixa de 1× se o PETG ficar mole | é o risco principal de vibração: ver 4.4 | teste de batida; se confirmar, baixar o fundo da asa (v4.5) antes de voar solto |
| Modo de inclinação do servo dentro da faixa de 1× | depende do servo real | medir (item 2); a hélice de 3 pás baixa esse modo ~13 % (Im maior) |
| Tampa do servo e junção asa-corpo estão "coladas" nas contas e parafusadas na vida real | as frequências reais devem sair um pouco abaixo das calculadas | apertar bem; teste de batida |
| Regiões maciças da asa imprimem com 30 % de preenchimento; as contas as tratam como maciças | pequeno (a asa é quase toda parede fina) | imprimir a asa com 5 filetes de parede |
| Fios dos motores e dos servos por dentro da asa fechada | montagem mais trabalhosa | passar os fios antes de colar as fitas; conectores só do lado do corpo |
| Queda: a asa é uma peça só | conserto = imprimir 58 g | ter uma asa de reserva impressa |
| Suporte de 3 eixos no CG | o CG fica dentro do túnel da bateria | os pinos da gangorra (Ø 4 mm) já estão na raiz da asa, na altura do CG; o suporte de 3 eixos precisa de um garfo por fora |
| A v4.5 (fundo da asa mais baixo) não fechou no CAD esta noite | ganho esperado alto, não calculado | próximo passo de projeto |
