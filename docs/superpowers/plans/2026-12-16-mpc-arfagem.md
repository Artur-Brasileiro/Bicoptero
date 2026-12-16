# MPC de arfagem — plano de implementação

> Executado em linha pelo chat (superpowers:executing-plans). Passos com caixas de marcação.

**Meta:** MPC de arfagem que conhece o servo, comparado com o PID do ArduPilot na gangorra v4 e depois voando no SITL.
**Arquitetura:** núcleo do MPC em C portável (`mpc/nucleo/`), usado pela simulação da gangorra (C, chamada do Python
por ctypes) e pelo backend do ArduPilot; matrizes projetadas em Python (`mpc/projeto_mpc.py`).
**Tecnologia:** C99 (float no MPC, double na planta), Python 3 + numpy/scipy, ArduPilot Copter-4.7.3 SITL.
**Projeto:** `docs/superpowers/specs/2026-12-16-mpc-arfagem-design.md`.

## Restrições gerais
- Planta, testes e regra de robustez idênticos a `assets/sim.js` (gangorra) e `cad/v4/conferir_v4.js`.
- Ganhos do PID por caso: `cad/v4/conferir_v4.json` (I = P).
- Curso do servo ±25°; controle a 400 Hz; servo a 333 Hz; giroscópio filtrado a 20 Hz.
- Nada de número inventado: toda tabela sai de execução registrada.

## Pontos de revisão (não cobertos pelos testes de cada tarefa)
1. Atraso do modelo diferente do atraso verdadeiro → o MPC deve ficar estável numa faixa útil (testado na tarefa 4).
2. Rajada que satura o servo → o MPC respeita ±25° e não "enrola" (tarefa 3, teste de saturação).
3. Sinais trocados entre o MPC e o misturador do ArduPilot → teste de sentido no SITL antes do voo (tarefa 5).
4. ADMM sem convergir em poucas iterações → comparação com resolvedor de referência (tarefa 2).
5. Troca PID → MPC em voo com salto → transferência sem salto (fila e perturbação inicializadas; tarefa 5).

---

### Tarefa 1: gangorra e PID em C, iguais ao JavaScript
**Arquivos:** `mpc/nucleo/gangorra.c`, `mpc/simular.py`, `mpc/testes/test_gangorra.py`
- [ ] Teste: para cada caso de `conferir_v4.json`, IAE do degrau e da rajada da simulação em C igual ao de
      `SIM.simulate` (node) a 0,1 %; com ganhos ×1,6 o veredito de estabilidade é o mesmo.
- [ ] Ver falhar (módulo inexistente).
- [ ] Implementar `simular(controlador, servo, planta, teste) -> métricas, trajetória` (controlador = PID ou MPC).
- [ ] Ver passar; commit.

### Tarefa 2: resolvedor QP (ADMM) em C
**Arquivos:** `mpc/nucleo/mpc_nucleo.{h,c}`, `mpc/testes/test_qp.py`
- [ ] Teste: em 200 QPs aleatórios pequenos com caixa + linhas gerais, a solução do ADMM fica a ≤ 1e-3 da referência
      (SLSQP) e respeita as restrições a ≤ 1e-4.
- [ ] Ver falhar; implementar `qp_admm(...)` com inversa pré-calculada e partida a quente; ver passar; commit.

### Tarefa 3: projeto do MPC (Python) + passo do MPC (C)
**Arquivos:** `mpc/projeto_mpc.py`, `mpc/nucleo/mpc_nucleo.c`, `mpc/testes/test_mpc.py`
- [ ] Testes: (a) sem restrições ativas, o comando do C é igual à lei linear calculada em numpy (≤ 1e-4 rad);
      (b) no pairado sem perturbação o comando fica em zero; (c) com torque constante, o ângulo volta a zero
      (sem erro permanente); (d) numa rajada grande o comando nunca passa de ±25°; (e) degrau de 10° estável.
- [ ] Ver falhar; implementar modelo, fila do atraso, condensação com blocos, Kalman, exportação das matrizes e
      `mpc_passo(...)`; ver passar; commit.

### Tarefa 4: ajuste e comparação (ferramenta de cálculo registrada)
**Arquivos:** `mpc/comparar.py` → `mpc/resultados/comparacao_v4.json`, figura
- [ ] Busca de pesos por caso com a regra do PID (estável também com 1,6× o ganho da malha).
- [ ] Tabela PID × MPC: IAE degrau + rajada, desvio na rajada, turbulência (RMS), servo no limite.
- [ ] Robustez: MPC de 20 ms com servo de 5–40 ms e literatura; inércia ±20 %; polos da malha linear.
- [ ] Figura conferida; commit.

### Tarefa 5: MPC dentro do ArduPilot (SITL)
**Arquivos:** `firmware/AC_CustomControl_MPC/*`, `firmware/aplicar.sh`, `sitl/voar_v4.py` (opção MPC),
`sitl/testes/test_mpc_sitl.py`
- [ ] Teste: sentido do comando de arfagem do backend confere com o misturador (nariz para cima com comando positivo).
- [ ] Backend tipo 3 com matrizes geradas; compilar; voar o roteiro com troca PID → MPC em pairado; comparar.
- [ ] Commit.

### Tarefa 6: tempo de cálculo e registro
- [ ] Contar operações do `mpc_passo` e medir no PC; estimar ciclos na H743 (marcado como estimativa).
- [ ] `docs/handoff/mpc-arfagem.md`, construcao-bicoptero.md, mural, página; commit e push.
