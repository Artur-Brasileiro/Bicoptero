# MPC de arfagem em simulação — PID × MPC (16/12/2026)

Pedido do Artur (16/12, 13h57): "Acho que podemos ir para o MPC por favor!". Desenho aprovado às 14h04 ("Pode
seguir"): MPC **só na arfagem** (o eixo da pesquisa e da gangorra), primeiro no nosso simulador, depois dentro do
firmware no SITL. Projeto: `docs/superpowers/specs/2026-12-16-mpc-arfagem-design.md`; plano:
`docs/superpowers/plans/2026-12-16-mpc-arfagem.md`.

## Resumo em quatro linhas

1. Ajustados pelo **mesmo procedimento e as mesmas regras de robustez**, o MPC que conhece o servo erra **16 a 28 %
   menos** que o PID do ArduPilot (J = IAE do degrau + da rajada) em todos os servos de 5 a 40 ms e no da literatura,
   desvia **11 a 19 % menos** na rajada e balança **14 a 19 % menos** na turbulência.
2. No degrau de 10° o PID passa do alvo **31 a 52 %** e encosta no batente do servo; o MPC passa **2 a 6 %** e nunca
   encosta (é a hipótese H3).
3. O primeiro ajuste, só com a folga de ganho, deu um MPC "campeão" no papel (J metade do PID) que **fazia o servo
   tremer com ruído de sensor e caía com 10 ms de erro no atraso**. Por isso as regras R2 e R3, aplicadas aos dois.
4. O MPC **voou dentro do ArduCopter 4.7.3 no SITL** (controlador personalizado, CC_TYPE = 3), com troca PID → MPC
   no ar sem salto, estável nos 6 servos. **No voo 3D do firmware a vantagem se confirmou com os servos de 5, 10 e
   20 ms e o da literatura, mas com 30 e 40 ms o PID foi melhor** (o MPC foi ajustado na gangorra de 1 eixo; supor
   atraso a mais no modelo ajudou pouco). Estimativa de tempo na H743: 2–12 µs por passo sem restrição ativa, até
   ~0,5 ms no pior caso (≤ 20 % do laço de 2,5 ms). ESTIMATIVA: só a placa mede de verdade (o firmware já informa).

## O que é o MPC (com analogia)

O PID é um motorista que olha só para o erro de agora. O MPC é um motorista que, a cada 2,5 ms, **imagina os
próximos ~0,1 a 0,5 s** sabendo que o volante (o servo) demora a responder, tem velocidade máxima e não passa de
±25°; escolhe a melhor sequência de comandos, usa só o primeiro e repete tudo no passo seguinte.

- **Modelo interno** (`mpc/projeto_mpc.py`): corpo de arfagem (inércia, empuxo inclinado) + servo (atraso, resposta
  de 2ª ordem) + contraesterço (o servo empurra o corpo para o lado errado no começo) + uma perturbação que muda
  devagar (faz o papel do integrador do PID) + o filtro de 20 Hz do giroscópio.
- **O atraso entra como uma fila** dos comandos que já foram mandados e o servo ainda não cumpriu: o MPC sabe o que
  vai acontecer nos próximos 20–40 ms porque foi ele mesmo que mandou. Parte fracionária do atraso tratada exatamente.
- **Observador de Kalman**: estima ângulo, taxa, posição e velocidade do servo e a perturbação a partir do ângulo e do
  giroscópio.
- **Restrições**: comando ±25° e velocidade prevista do servo. O problema (QP) tem 10–15 variáveis e é resolvido por
  ADMM com 40 iterações fixas, numa variável em que fica bem condicionado; quando nenhuma restrição fica ativa (quase
  sempre), a solução exata sai direto, em poucos µs.
- **Núcleo em C** (`mpc/nucleo/mpc_nucleo.c`): o **mesmo arquivo** roda na simulação e no firmware.

## Como a comparação foi feita (`mpc/comparar.py` → `mpc/resultados/comparacao_v4.json`)

- **Planta**: a gangorra da v4 em C (`mpc/nucleo/gangorra.c`), conferida contra a gangorra em JavaScript que gerou o
  PID antigo (mesmos números a 0,1 % nos 6 servos).
- **Testes**: degrau de 10°, rajada de 0,02 N·m por 1,5 s, turbulência de 20 s (3 sorteios), ruído de sensor
  (ESTIMATIVA: 0,11° no ângulo, 2,9°/s no giroscópio, nível de vibração).
- **Ajuste igual para os dois**: grade e depois busca local a partir do melhor ponto da grade; o I do PID ficou livre
  na busca local (antes era I = P), porque o "integrador" do MPC também era livre.
- **Regras iguais para os dois** (a melhor é a de menor J entre as que passam em tudo):
  R1 estável com o servo inclinando 1,6× o pedido; R2 estável com ruído de sensor e sem tremer o servo (esforço
  ≤ 300 °/s); R3 estável se o servo real tiver 10 ms de atraso a mais ou a menos (o servo ainda não foi medido).

### Histórico das rodadas (todas registradas)

| Rodada | Regras | J PID / MPC, servo de 20 ms | O que mostrou |
|---|---|---|---|
| 1 (`comparacao_v4_so_margem_ganho.json`) | só R1, PID antigo | 7,33 / 3,71 | MPC tremia o servo com ruído (3.000–7.000 °/s) e instabilizava; aguentava só 2–4 ms de erro de atraso |
| 2–4 | R1–R3, grade ampliada | 7,34 / 3,40 | pesos do MPC na borda da grade → grade ampliada |
| 5 | R1–R3, grade + busca local para os dois | 6,44 / 3,28 | a busca local melhorou os dois |
| **6 (final)** | **R1–R3, busca local, I do PID livre** | **4,43 / 3,28** | **I livre melhorou muito o PID: vantagem honesta do MPC ≈ 25 %** |

### Resultado final (gangorra v4; PID / MPC)

| Servo | J (graus·s) | Desvio na rajada | Turbulência (RMS) | Sobressinal no degrau | Esforço com ruído (°/s) | Atraso a mais tolerado | Margem de ganho |
|---|---|---|---|---|---|---|---|
| 5 ms | 2,22 / **1,67** (−25 %) | 2,0° / **1,7°** | 0,93° / **0,76°** | 38 % / **2 %** | 258 / 300 | 12 / 12 ms | 1,63 / 1,61 |
| 10 ms | 2,73 / **1,97** (−28 %) | 2,6° / **2,1°** | 1,14° / **0,97°** | 38 % / **6 %** | 203 / 294 | 11 / 13 ms | 1,61 / 1,61 |
| 20 ms | 4,43 / **3,28** (−26 %) | 4,0° / **3,2°** | 1,76° / **1,43°** | 44 % / **2 %** | 171 / 220 | 11 / 18 ms | 1,64 / 1,60 |
| 30 ms | 5,46 / **4,61** (−16 %) | 5,3° / **4,6°** | 2,44° / **2,06°** | 31 % / **6 %** | 138 / 214 | 16 / 19 ms | 1,62 / 1,60 |
| 40 ms | 8,57 / **6,93** (−19 %) | 7,4° / **6,6°** | 3,13° / **2,63°** | 43 % / **5 %** | 202 / 299 | 10 / 21 ms | 1,62 / 1,60 |
| literatura (30 ms, τ 33 ms) | 7,67 / **5,90** (−23 %) | 6,6° / **5,7°** | 2,82° / **2,43°** | 52 % / **4 %** | 226 / 182 | 12 / 20 ms | 1,63 / 1,61 |

- **Servo no batente** (degrau ou rajada): PID 0,2–0,7 % do tempo; MPC 0 %.
- **Projetados para 20 ms e voando com outro servo**: o MPC fica estável e quase igual de 5 a 30 ms (J 3,3–3,4); o
  PID também (J 4,0–5,9). Com o servo de 40 ms e o da literatura, **os dois ficam instáveis** → medir o servo antes de
  voar e usar o conjunto de ganhos/matrizes do atraso medido.
- **Inércia ±20 %**: o MPC continua estável nos 4 casos; o PID de 40 ms fica instável com a inércia 20 % maior.
- **Custo do MPC**: mexe mais o servo quando há ruído (até o limite de 300 °/s que a regra permite).

Figura: `mpc/resultados/mpc_x_pid_gangorra_v4.png` (a: J × atraso; b: desvio na rajada; c: projetados para 20 ms;
d: a rajada com o servo de 20 ms).

## Dentro do firmware (SITL)

- `firmware/AC_CustomControl_MPC/`: backend novo do controlador personalizado (CC_TYPE = 3), núcleo e matrizes
  (`AC_CustomControl_MPC_dados.h`, gerado por `mpc/gerar_firmware.py`, um conjunto por servo suposto).
  `firmware/aplicar.sh /caminho/do/ardupilot` copia tudo e faz as 6 mudanças pequenas no AC_CustomControl.
- Parâmetros: `CC_TYPE 3`, `CC_AXIS_MASK 2` (só arfagem), `CC3_CASO` (0–5 = servo de 5, 10, 20, 30, 40 ms,
  literatura), `CC3_SINAL 1`, e um canal do rádio com a função 109 (no SITL, `RC7_OPTION 109`) para ligar/desligar.
- O MPC recebe o ângulo do EKF e o giroscópio (`get_gyro_latest`, filtro de 20 Hz), segue o alvo de atitude do
  ArduPilot e devolve a arfagem ±1 (= ±25° de servo) ao misturador do bicóptero. Na troca, começa com o servo onde o
  PID o deixou (sem salto). Grava a mensagem `MPC` no log (ângulo, alvo, comando, perturbação estimada) e manda pelo
  rádio o tempo de cálculo a cada 5 s (no SITL dá 0 porque o relógio é simulado; na placa é o tempo real).
- Teste `sitl/testes/test_mpc_sitl.py` (servo de 20 ms): passou — controlador ligado, troca sem salto (0,20° no 1 s
  seguinte), sentido certo (rajada subiu 4,10° e voltou a +0,07°), voo inteiro estável.

### Os 6 servos voados no SITL (`sitl/voar_mpc_todos.py` → `sitl/saida/mpc_resumo.json`)

Mesmo roteiro de voo de `sitl/voar_v4.py` (rajadas, degraus, 20 s de turbulência nos 3 eixos); PID de arfagem
reajustado pelas regras R1–R3 (`qual=comparacao`), rolagem e guinada iguais nos dois; MPC ligado no ar antes dos testes.
Todos os 12 voos estáveis; servo nunca no batente. PID / MPC:

| Servo | Rajada de arfagem: maior desvio | Rajada: IAE (graus·s) | Turbulência: RMS da arfagem | Degrau de manche: maior ângulo |
|---|---|---|---|---|
| 5 ms | 2,53° / **2,31°** | 1,42 / **1,13** | 1,43° / **1,37°** | 12,1° / **11,8°** |
| 10 ms | 3,16° / **2,81°** | 1,72 / **1,54** | **1,66°** / 1,70° | 12,1° / **11,8°** |
| 20 ms | 4,71° / **4,05°** | 3,03 / **2,20** | 2,33° / **2,10°** | 13,6° / **11,8°** |
| 30 ms | **6,11°** / 6,60° | **4,34** / 7,54 | **3,22°** / 4,90° | 14,4° / **13,0°** |
| 40 ms | **8,88°** / 10,38° | **8,69** / 9,63 | **4,69°** / 5,77° | 15,3° / **13,2°** |
| literatura | 8,04° / **7,80°** | 7,31 / **6,03** | **4,19°** / 4,25° | 15,4° / **12,4°** |

- O MPC passa menos do ângulo pedido no degrau em todos os servos (como na gangorra).
- **Com servo de 30 e 40 ms o PID foi melhor no voo 3D**, ao contrário da gangorra. Diagnóstico feito
  (`sitl/saida/mpc_diagnostico_atraso.json`): o mesmo MPC supondo 2,5 e 5 ms de atraso a mais no caminho do sinal
  (CC3_CASO 6–9) melhorou pouco (40 ms: rajada 10,4° → 9,4°, turbulência 5,8° → 5,3°; 30 ms: turbulência 4,9° → 4,5°)
  → **não é só atraso a mais**. O que o voo 3D tem e a gangorra não: rolagem e guinada ligadas pelo giroscópio da
  hélice, turbulência nos 3 eixos, o EKF no lugar do ângulo verdadeiro, motores com dinâmica e controle de altura.
  Com servo lento o MPC depende mais do modelo, e o modelo de 1 eixo fica curto.
- **Próximo passo (para o mestrado, não feito aqui)**: ajustar o MPC no ambiente completo (SITL ou modelo de 3 eixos)
  e/ou pôr no modelo o que falta; depois de medir o servo, gerar as matrizes do atraso medido.

## Tempo de cálculo (ESTIMATIVA, `mpc/custo.py` → `mpc/resultados/custo_calculo.json`)

| Servo | Fila | Blocos | Contas por passo sem / com restrição ativa | H743 (2–6 ciclos por conta) |
|---|---|---|---|---|
| 5 ms | 3 | 10 | 491 / 20.091 | 2–6 µs / 84–251 µs |
| 20 ms | 9 | 12 | 731 / 28.091 | 3–9 µs / 117–351 µs |
| 40 ms | 17 | 13 | 968 / 32.168 | 4–12 µs / 134–402 µs |
| literatura | 13 | 15 | 996 / 40.596 | 4–12 µs / 169–507 µs |

Pior caso ≈ 20 % do laço de 400 Hz. Folga grande para a H1, mas só a medida na placa vale (o backend já mede).

## Testes (todos passam)
- `mpc/testes/test_gangorra.py`: gangorra em C = JavaScript (6 servos, IAE a 0,1 %, mesmos vereditos com ×1,6).
- `mpc/testes/test_qp.py`: ADMM = SLSQP em 200 QPs aleatórios (≤ 1e-6).
- `mpc/testes/test_mpc.py`: modelo prevê a gangorra (6 %), C = numpy sem restrição (2e-8 rad), pairado parado, sem
  erro permanente com torque constante, ±25° respeitado numa rajada maior que o curso e volta, degrau estável.
- `mpc/testes/test_ruido_esforco.py`: ruído com semente e esforço do servo.
- `sitl/testes/test_mpc_sitl.py`: o MPC no firmware (acima).

## Limites
- Gangorra de 1 eixo (a arfagem da simulação de 3 eixos bate com ela a < 1 %); servo modelado, não medido; ruído de
  sensor estimado; folga do servo fora do modelo do MPC; MPC só na arfagem.
- O tempo de cálculo é estimativa; o SITL não mede tempo (relógio simulado).
- As matrizes dependem do servo suposto: depois de medir o servo, gerar de novo com `mpc/gerar_firmware.py`.

## Para o plano de pesquisa
- H2 e H3 ganharam números de simulação; H1 ganhou um MPC já compilado no firmware e uma estimativa de tempo.
- O SITL mostrou o limite do ajuste feito em 1 eixo: com servo lento (30–40 ms) o PID ganhou no voo 3D. Isso é bom
  para o plano: mostra por que a identificação do servo e o ajuste no ambiente completo são etapas do método, e que a
  hipótese H2 pode depender do servo (resultado honesto, não promessa).
- Frase útil: "Em simulação, com os dois controladores ajustados pelo mesmo procedimento e as mesmas exigências de
  robustez (margem de ganho, ruído de sensor e erro de ±10 ms no atraso do servo), o MPC com o modelo do servo reduziu
  o erro integrado em 16–28 % e o desvio máximo na rajada em 11–19 %, sem saturar o servo; o PID ultrapassou o alvo
  em 31–52 % no degrau. Compilado no ArduCopter como controlador personalizado, o MPC voou no SITL e manteve a vantagem
  com servos de até 20 ms; com servos de 30–40 ms, ajustado só no modelo de 1 eixo, perdeu para o PID no voo 3D."
- Achado metodológico útil para a banca: **um MPC ajustado só para o menor erro parece muito melhor, mas treme o servo
  e não tolera erro no atraso**; a comparação justa exige as mesmas regras de robustez para os dois — e liberar o I do
  PID, que melhorou o PID em ~30 %.
- A identificação do servo (1ª etapa experimental) define qual conjunto de matrizes usar (CC3_CASO) e se o MPC
  continua com vantagem.
