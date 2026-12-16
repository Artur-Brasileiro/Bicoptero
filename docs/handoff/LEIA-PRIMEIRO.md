# Passagem de bastão — bicóptero v3.2 (15/12/2026, 23h)

> **16/12/2026, 17h: PLANEJAMENTO DO DRONE FECHADO. A versão final é a v4 e o `main` está atualizado.** Comece por
> `docs/handoff/fechamento-planejamento.md` (estado final, números, o que só se mede com as peças e onde está cada
> coisa). O texto abaixo é histórico.

> **Atualização de 16/12/2026, manhã: existe a v4, no ramo `cad-v4`** (saiu de `cad-v32`; o `main` continua sem
> mudança). Asa-longarina inteiriça de motor a motor, fuselagem com capota e chassi da eletrônica que sai por cima,
> gaveta da bateria por trás. Comece por `docs/handoff/diario-v4.md` (versões, números, decisões, regra de vibração,
> o que depende do Artur), depois `docs/handoff/tabela-v32-v4.md` e `docs/handoff/lista-de-pecas-v4.md`. Projeto em
> `docs/superpowers/specs/2026-12-16-v4-asa-monobloco-design.md`; como rodar tudo em
> `docs/superpowers/plans/2026-12-16-cad-v4.md`. O texto abaixo descreve a v3.2 e continua valendo para ela.
>
> **Mais tarde, na mesma manhã:** a asa entregue de madrugada tinha um defeito (faltava uma faixa da casca do lado
> direito) e foi corrigida; a v4.5 (fundo da asa mais baixo) foi terminada, medida e não adotada. Está tudo na
> seção 10 do diário. **Não usar o `asa.stl` do commit `a90e0de`.**

Estado do projeto no momento em que o Artur pediu para outro chat (Claude Fable 5.2) continuar. Ramo `cad-v32` do
repositório `Artur-Brasileiro/Bicoptero`. O `main` não foi tocado.

## Para que serve o drone

Plataforma do mestrado (PPGEELT/UFU, seleção 2027/1): comparar o PID em cascata do ArduPilot com um MPC que conhece a
dinâmica do servo. Bicóptero em V (estilo V-Coptr), rotores que inclinam ±25° por servo, voo longo. Tudo o que muda a
dinâmica do servo e do rotor (Im, braço do empuxo, folga do servo) muda a pesquisa.

## Peças escolhidas (fonte e porquê nos documentos de projeto)

- Hélice Gemfan F8041 (8"), motor T-Motor F90 1500KV, servo KST DS215MG (23 × 12 × 27,5 mm, 20 g, 4,0 kgf·cm @ 8,4 V,
  0,05 s/60°), bateria Li-ion 4S1P 21700 em gaveta.
- Rolamentos MR128ZZ (8 × 12 × 3,5), eixo de alumínio 8 × 6, tubo de carbono do braço 20 × 18.

## Decisões do Artur (não reverter sem motivo de desempenho forte e registrado)

1. Braços fixos, sem dobradiça (dobradiça impressa não dura).
2. Bateria numa gaveta que sai pela traseira, fácil de trocar.
3. Corpo em forma de fuselagem (o antigo parecia "caixa de sapato").
4. Suporte do motor em "copinho" em balanço (o berço preso dos dois lados parecia gambiarra).
5. Manter o servo KST DS215MG: ele só troca o servo se melhorar o desempenho (um servo de asa como o MKS HV6110 é
   ~2× mais lento: pior para a pesquisa).
6. Performance acima da beleza; orçamento não é problema; nada de gambiarra.

Em 15/12 23h ele acrescentou: o que mais incomoda na estética é o **corpo** e o **braço que parece dividido ao meio**;
quer curvas de aeromodelo profissional.

## Números da última versão verificada (checar_v32.py → exit 0, sem falhas)

| Item | Valor | Regra |
|---|---|---|
| Massa | 777,5 g | ≤ 783 g (alvo 760) |
| Im (parte que gira) | 3,67e-5 kg·m² | ≤ 3,8e-5 |
| Braço do empuxo | 51,0 mm | ≥ 45 mm |
| Perda pela sombra (Cd alto) | 4,08 % | ≤ 5 % |
| Folga da hélice: ponta / miolo / entre hélices | 10,3 / 10,3 / 46,0 mm | ≥ 10 / ≥ 4 / ≥ 10 |
| Curso da parte que gira (folga mínima em ±25°) | 0,4 mm | > 0,3 |
| Tubo do braço exposto | 27,9 mm | — |

Pairado estimado ≥ 27 min sem perda (v3.2, ver `cad/analises/aero_propulsao_v32.json`, que ainda é de antes do copo —
refazer). Rotação no pairado ≈ 8100–8400 rpm (135–140 Hz); máxima ≈ 273 Hz; passagem das 2 pás 270–545 Hz.

## O que estava sendo feito quando parei (NÃO verificado)

`cad/v32/bicoptero_v32.py` tem uma ponta mais rígida ainda sem a análise de vibração:

- "queixo maciço": bloco da largura da cápsula, do eixo do tubo até o piso (antes a luva encostava numa quilha oca e num
  piso de 1,2 mm: um "pescoço" mole);
- piso da cápsula 1,2 → 2,0 mm (`capsula_piso`);
- prato do copo 3,0 → 3,5 mm (`copo_prato`) e uma nervura central embaixo dele, |x| ≤ 3,2 mm, 4 mm de altura
  (`copo_nervura`), entre as cabeças dos parafusos do motor; o furo central do eixo do motor virou um bolso de 2,5 mm
  (**conferir no F90 real** quanto a ponta do eixo/anel elástico sai por baixo);
- parede da gaveta 1,6 → 1,2 mm (`gaveta_t`).

O verificador passou com uma versão anterior dessa mudança (nervuras laterais, 777,5 g). A nervura central só foi
conferida quanto a peças se cruzando. A FE com as nervuras laterais falhou na malha (erro PLC do gmsh: a nervura deixava
uma película de 0,1 mm no fundo dos rasgos dos parafusos) — por isso mudou para a nervura central.

## Vibração: o problema aberto principal

FE do braço (`cad/v32/modos_v32.py`, versão do copo antes do enrijecimento; hélice concentrada, materiais rígidos):

| Modo | Freq. | Onde deforma |
|---|---|---|
| motor sobe-desce | 39,9 Hz | cápsula 85 %, copo 5,9 %, tubo 5,3 % |
| frente-trás | 55,3 Hz | cápsula 90 % |
| gira em torno do braço | 219,5 Hz | cápsula 71 %, tampa 12 % |
| motor tomba | 276 Hz | copo 87 % |
| — | 480 Hz | copo 45 %, cápsula 40 % |

Com as pás como barras flexíveis aparecem modos em 111–139 Hz (rotor girando em torno do braço, **em cima** da rotação do
pairado) e 426–436 Hz (pás). Estimativa: a 40 Hz o motor desce ~3 mm com o empuxo máximo.

A regra do plano "nenhum modo entre 115 e 610 Hz" parece inviável para um braço impresso com motor de 47 g na ponta.
Proposta que eu ia levar ao Artur (ele ainda não decidiu): estrutura rígida + nenhum modo dentro de ±15 % de 1× e 2× a
rotação do pairado (≈ 115–160 Hz e 230–320 Hz) + notch harmônico do ArduPilot seguindo a rotação + medir os modos reais
no drone pronto (teste de batida + FFT do log).

## Pendências do plano (docs/superpowers/plans/2026-12-15-cad-v32.md)

- T3: vibração (braço e corpo) e resistência (`resistencia_v32.py` ainda não rodou na versão do copo).
- T4: `aero_propulsao_v32.py` → `cad/analises/aero_propulsao_v32.json` (refazer com a massa nova) e `test_t4`.
- T5: controle — gangorra (`node cad/v32/conferir_v32.js`), `simulacoes/ajuste_rg.py v32`, `simulacoes/conferir_rg.js`
  e `test_t5` (arquivos preparados, sem rodar).
- T6: bateria (corrente ~10 A no pairado; aquecimento adiabático ~31 K na P50B: atenção ao limite de 60 °C), preços que
  faltam (as baterias não apareceram no Mercado Livre; falta AliExpress), figuras finais, página de estudo (artifact
  486cb08f-d296-4082-854b-0bfe6c745160), documentos do Project.

## Ferramentas e cuidados

- Cálculo no plugin Claude Science (kernel bash, `lifetime: fresh`, `export OMP_NUM_THREADS=1`): o python dele tem
  CadQuery, gmsh e scikit-fem; o python do sistema não tem CadQuery.
- Figuras 3D: Playwright pelo python do sistema (`PLAYWRIGHT_BROWSERS_PATH=/opt/pw-browsers /usr/local/bin/python3`) com
  `python3 -m http.server 8765` na raiz do repositório; scripts `render_completo_v32.py`, `render/fotografar_completo_v32.py`,
  `render_braco_v32.py`.
- gmsh falha (erro PLC) com superfícies quase coincidentes: deixe folgas ≥ 0,3 mm entre peças diferentes na malha, ou
  cole de verdade. Nada de películas de 0,1 mm.
- `aero.sombra` é um z-buffer por pixel com Cd por forma (placa 1,0/1,28; cilindro 0,8/1,2; arco 0,5/0,8; carenado 0,1/0,3).
- `checar_v32.py` é o verificador geral: tem de dar exit 0 depois de qualquer mudança de geometria.

## Arquivos

- Documento de projeto: `docs/superpowers/specs/2026-12-15-v32-redesenho-design.md`; plano:
  `docs/superpowers/plans/2026-12-15-cad-v32.md`; versão anterior: `...-v3-em-v-design.md` e `...-cad-v3.md`.
- Livro-razão com todas as decisões técnicas e o porquê: `docs/handoff/livro-razao-cad-v32.md`.
- Preços já levantados: `docs/handoff/precos-ml-2026-12-15.md`.
- Resultados: `cad/v32/saida/*.json`; peças para imprimir: `cad/v32/saida/stl/`.
