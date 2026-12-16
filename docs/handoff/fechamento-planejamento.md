# Fechamento do planejamento do drone (16/12/2026, 17h)

O Artur encerrou o planejamento do drone e passou para o plano de pesquisa do mestrado. Este arquivo resume o estado
final e aponta onde está cada coisa. **Nada foi comprado**: as peças serão compradas no mestrado, com a bolsa.

## O drone: v4 (aprovada em 16/12, 12h29)

Bicóptero com rotores lado a lado que inclinam ±25° por servo. Asa inteiriça de motor a motor (caixão fechado em
gaivota, fitas de carbono por fora, servos e rolamentos dentro), fuselagem com capota, chassi da eletrônica que sai
por cima e gaveta da bateria por trás. Diário completo em `diario-v4.md`.

| Grandeza | Valor |
|---|---|
| Massa (CAD) | 773,3 g (564 g ainda estimados, marcados em `cad/v4/saida/massas_v4.json`) |
| Braço do empuxo | 50,6 mm (49 mm do CG ao eixo de inclinação) |
| Inércias | Iyy 2,16 · Ixx 3,59 · Izz 3,62 × 10⁻³ kg·m²; parte que gira 2,85 × 10⁻⁵ kg·m² por lado (hélice de 2 pás) |
| Pairado | 26,6–28,1 min no ar de Uberlândia (estimativa); empuxo/peso 2,42 no fim da bateria |
| Impressão | 10 peças, 194 g de PETG, nenhuma com suporte; STL com 0,02 mm de tolerância |
| Peças compradas | T-Motor F90 1500KV, Gemfan F8041 (2 pás), KST DS215MG, Kakute H743-Wing, Tekko32 F4 50 A, RadioMaster RP2, Li-ion 4S1P 21700 (não achada pronta no Brasil) |

Lista com preços e links: `lista-de-pecas-v4.md`.

## O que foi simulado (tudo antes de comprar)

- **Firmware real no simulador (SITL):** ArduCopter 4.7.3 + física da v4 (`sitl-v4.md`). Estável com servo de 5 a
  40 ms e com o da literatura. O firmware real fica 13–25 % pior que o nosso modelo, com a mesma tendência. Ganhos de
  fábrica do ArduCopter não servem; começar com `sitl/params_v4_partida.parm` e ATC_RAT_YAW_FLTE 0.
- **MPC × PID na arfagem** (`mpc-arfagem.md`): mesmas regras de robustez para os dois. Gangorra: MPC erra 16–28 %
  menos, desvia 11–19 % menos na rajada e 14–19 % menos na turbulência; no degrau o PID passa 31–52 % do alvo e o
  MPC 2–6 %. No SITL, o MPC compilado no ArduCopter (CC_TYPE 3) ganhou com servos até 20 ms e o da literatura e
  perdeu com 30–40 ms (ajustado só em 1 eixo). Tempo de cálculo estimado na H743: 2–12 µs por passo; pior caso
  ≤ 0,5 ms (≤ 20 % do laço).
- **Turbulência (0,01 N·m RMS nos 3 eixos):** a arfagem é o eixo fraco do bicóptero lado a lado (servo com atraso,
  alavanca de 50,6 mm contra 125 mm dos motores, menor inércia). Balanço RMS da arfagem com PID: 1,5° (5 ms), 2,4°
  (20 ms), 4,8° (40 ms), 4,3° (literatura); rolagem 0,6–0,8° em todos. Pairado sem perturbação: < 0,25°. A olho nu,
  com servo de 20 ms: o nariz "acena" ±6° umas 2 vezes por segundo; com 40 ms, ±12–15°. Motores e servo longe do
  limite.
- **Bateria na gaveta** (`bateria-aquecimento-v4.md`): sobe 12–21 °C num pairado (nova); folgada em ambiente fechado.
- **Vibração:** o modo de frente-trás da asa fica na borda da faixa do pairado (117–158 Hz); com servo "médio", a
  meia asa tem um modo em 150,6 Hz, dentro dela (estimativa). A rigidez real do servo decide.

## O que não se sabe e só se mede com as peças

1. **Atraso do servo DS215MG** (o fabricante não publica; piso pela conta 3–5 ms; palpite 5–20 ms). É a primeira
   tarefa: bancada com ESP32 + encoder de 4000 pulsos; o programa de análise já está pronto e testado
   (`servo-analise.md`) e escolhe os ganhos de partida pelo atraso medido.
2. Rigidez e folga do servo (decidem a vibração).
3. Módulo das fitas de carbono (teste de flexão antes de colar).
4. Teste de batida na asa montada; primeiro pairado preso lendo a vibração na controladora; filtro harmônico.
5. Escolha da bateria 4S1P 21700.
6. Ficam para quando as peças chegarem (decisão do Artur): esquema de ligação, roteiro de montagem, programa do
   ESP32 da bancada.

## Onde está cada coisa

- **Repositório:** `Artur-Brasileiro/Bicoptero`, ramo `main` (igual a `cad-v4`).
- **Página de estudo:** https://artur-brasileiro.github.io/Bicoptero/ (também uma cópia privada no claude.ai), com
  a seção "A v4 em 3D" (9 cenas: voos do SITL PID × MPC, a v4 por dentro, três movimentos, contraesterço,
  giroscópio, previsão do MPC, sombra da hélice, manutenção, modos da asa) e a lista de peças v4. Ver
  `visualizacoes-3d.md`.
- **CAD:** `cad/v4/bicoptero_v4.py` (gera STEP, STL, glb com normais e `massas_v4.json`); STL em `cad/v4/saida/stl/`.
- **Firmware do MPC:** `firmware/AC_CustomControl_MPC/` + `firmware/aplicar.sh`; núcleo em C em `mpc/nucleo/`.
- **Registros do ArduPilot** (servo de 20 ms, PID e MPC): `sitl/registros_ardupilot/*.BIN` (abrem no UAV Log Viewer).
- **Diários e relatórios:** `diario-v4.md`, `sitl-v4.md`, `mpc-arfagem.md`, `bateria-aquecimento-v4.md`,
  `servo-analise.md`, `lista-de-pecas-v4.md`, `tabela-v32-v4.md`, `visualizacoes-3d.md`.
