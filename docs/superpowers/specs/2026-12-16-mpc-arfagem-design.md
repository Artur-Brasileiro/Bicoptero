# MPC de arfagem em simulação — projeto curto (16/12/2026)

Aprovado pelo Artur às 14h04 ("Pode seguir"), sobre o desenho proposto às ~14h.

## Intenção
Ter, antes da seleção, a comparação em simulação entre o PID em cascata do ArduPilot e um MPC que conhece o servo
(atraso, resposta, limite de velocidade e curso ±25°), como pedem o método ("Simulação: PID tipo ArduPilot × MPC com
modelo do servo") e as hipóteses H2 e H3 do plano. Dar o primeiro passo de H1 (o MPC dentro do firmware, com estimativa
do tempo de cálculo na H743).

## Metas
1. MPC só na **arfagem** (eixo da pesquisa e da gangorra; escolha do Artur). Rolagem e guinada continuam no PID.
2. Comparação justa na gangorra v4 (o mesmo modelo que gerou os números do PID: `assets/sim.js`), com o PID já
   ajustado para cada servo (`cad/v4/conferir_v4.json`) e a mesma regra de robustez (estável também com 1,6× o ganho
   da malha), nos mesmos testes (degrau de 10°, rajada de 0,02 N·m por 1,5 s) e numa turbulência.
3. Teste de honestidade: MPC projetado para um servo e voado com outro (atraso 5–40 ms, servo da literatura) e com a
   inércia errada em ±20 %.
4. O mesmo MPC dentro do ArduPilot 4.7.3 (controlador personalizado, AC_CustomControl), voando a v4 no SITL com o
   roteiro de hoje e troca PID ↔ MPC em voo.
5. Estimativa do tempo de cálculo na H743 (o SITL roda num PC: não mede H1).

## Fora (não-metas)
MPC em rolagem/guinada; folga do servo no modelo do MPC; medição real de tempo na placa; mudar peça ou CAD.

## O que não pode acontecer (anti-metas)
Comparação injusta (PID mal ajustado, testes diferentes); MPC que só funciona porque conhece o servo exatamente;
números do firmware tirados de outro modelo.

## Abordagens consideradas
- **A. MPC em Python puro + reescrita em C++ depois.** Fácil de mexer, mas a versão do firmware seria outro código, e
  o Python puro fica lento para a busca de pesos.
- **B. Núcleo do MPC em C (o mesmo arquivo vai para o firmware), projeto das matrizes em Python, simulação da gangorra
  em C chamada do Python.** Um único código do MPC, rápido, testável. **Escolhida** (escolha do chat: o Artur deixou o
  "como" com o chat).
- **C. MPC explícito (tabela pré-calculada).** Rápido na placa, mas a tabela cresce com o atraso (muitos estados) e
  fica grande demais para 40 ms.

## Como (escolhas do chat)
- Modelo interno: corpo de arfagem + servo (atraso como fila de comandos já enviados, 2ª ordem ζ = 1, wn = 2,15/τ) +
  contraesterço (reação Im·α̈) + torque de perturbação constante estimado (ação "integral" do MPC).
- Observador de Kalman com o giroscópio filtrado a 20 Hz no modelo; passo de 2,5 ms (400 Hz).
- Custo: erro de ângulo, taxa e variação do comando; horizonte de ~0,25 s com blocos de comando.
- Restrições: comando ±25° e velocidade do servo; QP pequeno resolvido por ADMM de número fixo de iterações
  (só multiplicações de matriz por vetor, fácil de portar e de estimar o tempo).
- Pesos escolhidos por busca, como o PID: menor IAE (degrau + rajada) que continue estável com 1,6× o ganho da malha.

## Fica para o construtor (o próprio chat)
Números exatos de horizonte, blocos, pesos e iterações; detalhes do encaixe no AC_CustomControl.
