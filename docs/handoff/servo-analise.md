# Programa de análise do servo (bancada) — testado com medições inventadas (16/12/2026)

**Para que serve:** quando o servo chegar, a primeira tarefa é medir como ele responde (o fabricante não publica
atraso nem rigidez). Este programa lê a medição da bancada e devolve, em segundos: a calibração para o ArduPilot,
o atraso, a constante de tempo, a velocidade máxima, a zona morta, a folga e a resposta em frequência, e diz qual
conjunto de ganhos do nosso ajuste usar. Ele foi testado antes de existir bancada: com medições inventadas de servos
com parâmetros conhecidos, ele acha os parâmetros de volta.

Analogia: é como calibrar uma balança com pesos conhecidos antes de pesar o que importa.

## Arquivos

- `servo/analise_servo.py` — a análise. Uso: `python3 servo/analise_servo.py medicao.csv resultado.json`.
- `servo/medicao_falsa.py` — gera a medição falsa e define o **roteiro de ensaios** que o ESP32 vai rodar.
- `servo/testes/test_analise_servo.py` — o teste (3 servos inventados: rápido, médio, lento). Passa.
- `servo/exemplo/resultado_falso_medio.json` — exemplo de saída.

## A bancada e o arquivo que ela grava

ESP32 gera o pulso do servo a 333 Hz (resolução de 0,5 µs ou melhor) e lê o encoder no eixo de saída a 2 kHz;
grava um CSV com as colunas `t_s, teste, cmd_us, ang_deg` (o instante, o nome do ensaio, o pulso pedido naquele
instante e o ângulo medido). Servo na tensão do voo, preso firme, braço falso com a inércia da parte que gira.

## O roteiro de ensaios (~90 s)

| Ensaio | O que o ESP32 faz | O que sai |
|---|---|---|
| `degrau_pequeno` | escada de degraus de 2 a 5° sempre no mesmo sentido, para cima e depois para baixo, 0,35 s cada | atraso e τ (o mesmo sentido evita que a folga atrapalhe) |
| `degrau_grande` | degraus de 20, 30 e 40° de um lado ao outro, 3 vezes | velocidade máxima |
| `seno_f` | senoides de 5° de 0,5 a 20 Hz | ganho e fase (confere o modelo) |
| `triangulo` | triângulo lento de ±3° (0,05 Hz) | folga |
| `escada` | escada de 0,5 µs para cima | zona morta |
| `posiciona` | leva o servo ao ponto de partida (não entra na conta) | — |

## Como a análise tira cada número

- **Escala e centro:** reta pelos pontos parados no fim de todos os degraus → `SERVOn_TRIM`, `MIN` e `MAX` para
  ±25° (e `REVERSED` se a escala sair negativa).
- **Atraso puro e τ:** em cada degrau pequeno no mesmo sentido do anterior, ajuste de "atraso + 2ª ordem (ζ = 1,
  wn = 2,15/τ)", o mesmo modelo das simulações. O degrau cai em qualquer ponto do quadro de 3 ms, então desconta-se
  a espera média de 1,5 ms (as simulações já seguram o pulso a 333 Hz).
- **Velocidade máxima:** maior inclinação (janela de 8 ms) nos degraus grandes em que o servo bateu no limite (a
  desaceleração começa antes do meio do curso, então a média do meio subestimava em até 25 %: defeito achado pelo
  teste e corrigido).
- **Zona morta:** na escada de 0,5 µs, de quantos em quantos µs a saída anda.
- **Folga:** largura do laço do triângulo menos o que a zona morta explica.
- **Resposta em frequência:** ganho e fase de cada senoide contra o modelo ajustado, só onde a saída anda mais de 5×
  (folga + zona morta): abaixo disso o servo não é linear e a comparação não vale. Se o servo tiver muita folga,
  repetir as senoides com 10° para cobrir frequências mais altas.

## Teste com servos inventados

| Servo inventado | Atraso | τ | Velocidade (s/60°) | Folga | Zona morta |
|---|---|---|---|---|---|
| rápido (verdade) | 6 ms | 15 ms | 0,050 | 0,10° | 1 µs |
| achado | 5,3 ms | 15,0 ms | 0,050 | 0,15° | 1,00 µs |
| médio (verdade) | 18 ms | 25 ms | 0,065 | 0,30° | 2 µs |
| achado | 17,3 ms | 25,1 ms | 0,065 | 0,33° | 2,00 µs |
| lento (verdade) | 40 ms | 33 ms | 0,090 | 0,50° | 3 µs |
| achado | 39,3 ms | 33,0 ms | 0,089 | 0,56° | 3,00 µs |

Escala dentro de 2 % e centro dentro de 0,1 µs nos três. Fase contra o modelo: até 6,1° de diferença na faixa linear.
O atraso sai ~0,7 ms abaixo em todos (o registro de 2 kHz marca o degrau até 0,5 ms depois): na bancada real o ESP32
grava o instante exato da troca do pulso.

Exemplo de saída (servo "médio"):

```
escala 0.0992 °/µs, centro 1520.1 µs -> SERVO_TRIM 1520, MIN 1268, MAX 1772
atraso puro 17.3 ms (total com a espera do quadro: 18.8 ms), τ 25.1 ms, velocidade 926 °/s (0.065 s/60°)
zona morta 2.0 µs, folga 0.33°
resposta em frequência: maior diferença de fase para o modelo 3.9° até 10 Hz
use os ganhos do caso '20 ms' (cad/v4/conferir_v4.json e cad/v4/ajuste_rg_v4.json)
```

## O que falta para a bancada

- O programa do ESP32 que roda o roteiro e grava o CSV (o roteiro já está definido em `servo/medicao_falsa.py`).
- **Encoder do Artur: 4000 pulsos por volta** (informado em 16/12; modelo ainda não anotado). Falta conferir na
  etiqueta se são 4000 contagens por volta (0,09° por contagem) ou 4000 pulsos por canal, que lidos em quadratura
  (os dois canais A e B, contando as quatro bordas) dão 16 000 contagens (0,0225°). **O teste roda com os dois casos e
  passa nos três servos inventados** (atraso a ≤ 0,7 ms, τ a ≤ 0,3 %, velocidade exata, folga a ≤ 0,05°, zona morta
  exata). Mesmo o caso pior (0,09°) já basta; o de 16 000 só deixa a folga e a zona morta mais nítidas.
- Montagem do encoder: no eixo de saída do servo, alinhado, com acoplamento rígido à torção (de fole, por exemplo),
  senão a bancada mede a mola do acoplamento junto com o servo. O ESP32 lê os dois canais com o contador de pulsos
  do próprio chip (PCNT), sem perder contagem.
- A rigidez do servo (o que decide o modo de inclinação da vibração) pede um ensaio a mais, com torque: braço com peso
  conhecido e o servo segurando posição. Fica para o roteiro da bancada.
