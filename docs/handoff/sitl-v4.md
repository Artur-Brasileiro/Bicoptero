# A v4 voando no firmware real do ArduPilot (SITL) — 16/12/2026

**Resumo:** o ArduCopter 4.7.3 (a mesma versão que vai na Kakute H743-Wing), compilado para o simulador SITL, voou a
física da v4 em todos os atrasos de servo de 5 a 40 ms e com o servo da literatura: decola, paira, segura rajadas,
degraus e turbulência. O firmware real fica 13 a 25 % pior que o nosso modelo na rajada de arfagem, com a mesma
tendência (o atraso do servo é o que mais pesa). Três achados mudam a montagem: não voar com os ganhos de fábrica,
desligar o filtro de erro da guinada (padrão 2,5 Hz) e começar com os ganhos do caso de 40 ms.

## Como foi feito

- **Firmware:** ArduPilot `Copter-4.7.3` (commit d9c5097), `./waf configure --board sitl && ./waf copter`.
- **Física:** `sitl/fisica_v4.py`, no protocolo JSON do SITL (porta 9002). É o modelo de `assets/sim3d.js` (corpo
  rígido, servo com atraso + 2ª ordem + limites a 333 Hz, contraesterço, giroscópio e torque de reação das hélices,
  deslocamento do CG pela parte que gira), agora com translação nos 3 eixos, chão, motor CC com bateria
  (F90 1500KV, 62 mΩ; bateria 15,2 V e 65 mΩ, ESTIMATIVA) e a perda da sombra alta (3,9 %).
  Massas e inércias da v4 corrigida (`cad/v4/saida/massas_v4.json`).
- **Conferência da física sozinha** (`sitl/testes/test_fisica.py`, passa): pairado a 8267 rpm (o modelo de
  propulsão diz 8267); sentidos do misturador (inclinação > 1500 µs levanta o nariz; motor esquerdo mais forte rola
  para a direita; inclinação diferencial gira o nariz para a direita); contraesterço de −0,052° para 5° (a gangorra
  dá −0,053°).
- **Parâmetros:** `sitl/v4_base.parm` (FRAME_CLASS 10, motores nas saídas 1 e 3, servos nas 5 e 6, ±250 µs = ±25°,
  filtros como no nosso modelo) + os ganhos do nosso ajuste para cada atraso (`sitl/voar_v4.py`).
- **Voo** (`sitl/voar_v4.py`, pymavlink): arma em GUIDED, decola a 5 m, passa para ALT_HOLD e faz, com 6 s de
  pairado entre cada um: rajada de 0,02 N·m por 1,5 s em arfagem, rolagem e guinada (a mesma das nossas
  simulações); degrau de manche de arfagem e de rolagem (o ArduPilot pede 11,6°) e 30 °/s de guinada; 20 s de
  turbulência (0,01 N·m RMS até 2 Hz); pousa em LAND.
- **Medição** (`sitl/analisar_v4.py`): estado verdadeiro do modelo (não o filtro do ArduPilot). Estável = nenhum
  ângulo acima de 45°, nada de chão no meio do voo e menos de 0,5° de balanço no fim de cada janela de sossego.
- **Conferência dos voos** (`sitl/testes/test_sitl.py`, passa): os 6 casos estáveis; rajada de arfagem entre 0,8× e
  1,4× a do modelo; servo com folga de 2× ou mais e longe do batente.

## Resultados — ganhos do nosso ajuste, filtro de erro da guinada desligado, hélice de 2 pás

| Servo | Resultado | Rajada (maior desvio): arfagem / rolagem / guinada | Arfagem no nosso modelo | Turbulência RMS: arfagem / rolagem / taxa de guinada | Maior torque no servo |
|---|---|---|---|---|---|
| 5 ms | estável | 2,95° / 1,55° / 3,85° | 2,4° | 1,39° / 0,72° / 10,2 °/s | 0,36 kgf·cm |
| 10 ms | estável | 3,72° / 1,10° / 4,88° | 3,1° | 1,65° / 0,53° / 13,3 °/s | 0,36 kgf·cm |
| 20 ms | estável | 5,65° / 1,15° / 5,99° | 5,0° | 2,47° / 0,59° / 15,0 °/s | 0,34 kgf·cm |
| 30 ms | estável, pouco amortecido no degrau de arfagem (o balanço some em ~3 s) | 7,95° / 1,56° / 5,97° | 6,9° | 3,94° / 0,67° / 18,3 °/s | 0,31 kgf·cm |
| 40 ms | estável | 10,44° / 1,89° / 6,11° | 8,7° | 4,16° / 0,78° / 20,2 °/s | 0,31 kgf·cm |
| literatura (30 ms + τ 33 ms) | estável | 8,49° / 1,52° / 5,53° | 6,8° | 3,66° / 0,71° / 20,0 °/s | 0,31 kgf·cm |

Pairado (20 ms): 5 m, PWM 1409 nos dois motores, 8266 rpm, 6,9 A na bateria (o motor do SITL não tem as perdas do
ESC: o consumo real é maior), servos a 0,0°, arfagem parada (desvio padrão 0,04°). Nenhum servo bateu no batente e
nenhum motor chegou ao máximo.

Figura: `sitl/sitl_contra_modelo_v4.png` (rajada: firmware real × nosso modelo, por atraso do servo).

**Leitura:** na arfagem (o eixo da pesquisa) o firmware real segue o nosso modelo com 13 a 25 % a mais de desvio, e
o desvio cresce 3,5× de 5 para 40 ms de atraso: a conclusão da gangorra virtual vale no firmware de verdade. Na
rolagem o firmware real foi melhor que o nosso modelo; na guinada, pior (as rotinas do ArduPilot não são iguais às
nossas).

## Variações

| Caso | Resultado |
|---|---|
| Ganhos de fábrica do ArduCopter (de quadricóptero), servo de 20 ms | **passou de 45° na turbulência**; servo a 6,5 kgf·cm (trava em 3,7); 2,7 % do tempo no batente |
| Ganhos de fábrica, servo de 40 ms | **balança sem parar** já no pairado (11° de desvio padrão); servo 79 % do tempo no batente |
| Filtro de erro da guinada no padrão (ATC_RAT_YAW_FLTE 2,5 Hz), 20 ms | rajada de guinada 10,1° (o dobro); taxa de guinada na turbulência 33 °/s (o dobro); rolagem ainda balançando 5 s depois do degrau |
| Idem, 40 ms | rajada de guinada 34,9°; 74 °/s na turbulência; rolagem balançando 1,7° depois do degrau |
| Hélice de 3 pás (Im +31 %), 20 ms | estável; rolagem 1,49° e guinada 6,56° na rajada; servo 0,54 kgf·cm |
| Ganhos do caso de 40 ms com servo de 5 ms | estável; rajada 9,28° / 1,77° / 5,12° |
| Ganhos do caso de 40 ms com servo de 20 ms | estável; rajada 9,72° / 1,82° / 5,58° |
| Ganhos do caso de 40 ms com o servo da literatura | estável; rajada 10,6° / 1,85° / 5,82° |

## O que isso muda

1. **Não voar com os ganhos de fábrica.** O ganho de taxa da rolagem de fábrica (0,135) é 5 a 8× o do nosso ajuste
   (0,017 a 0,026): num bicóptero a rolagem vem de só dois motores, longe do centro.
2. **ATC_RAT_YAW_FLTE = 0** para começar. A guinada vem dos servos e o filtro de 2,5 Hz atrasa demais; como a
   hélice de 8" liga rolagem e guinada pelo giroscópio, a rolagem também sofre.
3. **Parâmetros de partida:** `sitl/params_v4_partida.parm` (ganhos do caso de 40 ms, que voaram estáveis com
   qualquer servo da faixa). Depois de medir o servo, trocar pelos ganhos do caso medido.
4. O bicóptero do ArduCopter tem fama de ter os servos trocados no código: no SITL, com motores em 1/3 e servos em
   5/6 (funções 73 a 76), os sentidos de rolagem, arfagem e guinada saíram certos. No drone real os servos ficam
   espelhados, então um deles deve precisar de `SERVOn_REVERSED`; conferir no teste de servos sem hélices.

## Limites

- Sem ruído de sensor, sem vibração e sem vento no corpo (só torques de perturbação); o servo é o nosso modelo, não
  medido; o motor não tem perdas de ESC; a bateria fica em tensão fixa a vazio.
- Os degraus de manche passam pelo modelador de entrada do ArduPilot: não dá para comparar com os degraus secos do
  nosso modelo. A comparação justa é a rajada.
- O MPC não entrou: isto é o PID de fábrica do ArduPilot com os ganhos do nosso ajuste.

## Como repetir

```bash
git clone --depth 1 --branch Copter-4.7.3 https://github.com/ArduPilot/ardupilot.git && cd ardupilot
git submodule update --init --recursive --depth 1
pip install empy==3.3.4 pexpect future pymavlink
./waf configure --board sitl && ./waf copter            # ~6 min com 2 núcleos
cd ../Bicoptero
python3 sitl/testes/test_fisica.py
ARDUPILOT=../ardupilot python3 sitl/voar_v4.py "20 ms"   # ~25 s por voo (velocidade 8×)
python3 sitl/analisar_v4.py sitl/saida/*/
python3 sitl/testes/test_sitl.py
```
