# Bicóptero com rotores inclináveis

Caderno vivo de um projeto de **bicóptero** (duas hélices lado a lado, com servos que inclinam os rotores) usado como plataforma experimental para comparar o **PID em cascata do ArduPilot** com um **controle preditivo (MPC)** que conhece os limites do servo.

**Site de estudo:** https://artur-brasileiro.github.io/Bicoptero/

O site explica os conceitos com analogias, registra cada decisão com o seu porquê e traz simulações interativas que rodam no navegador.

**Estado (16/12/2026):** planejamento do drone fechado; versão final **v4** (`cad/v4/`). Resumo, números e o que falta medir em `docs/handoff/fechamento-planejamento.md`. A seção "A v4 em 3D" do site (`assets/v4/v4-3d.js`) mostra os voos do ArduPilot no simulador (PID × MPC) e cada parte do drone funcionando.

## Estrutura

| Pasta / arquivo | O que tem |
|---|---|
| `index.html` | o site (conceitos, decisões, simulações, plano de construção, referências) |
| `assets/sim.js` | os modelos em JavaScript (gangorra virtual, contraesterço, carga no servo, propulsão) |
| `assets/app.js` | controles e gráficos do site |
| `assets/cad3d.js`, `assets/cad-dados.js` | visualizador 3D do CAD e tabelas da seção CAD |
| `assets/vendor/` | cópias locais do Chart.js e do three.js (licença MIT) |
| `simulacoes/` | os scripts Python originais que geraram os números |
| `cad/bicoptero_cad.py` | o CAD paramétrico (CadQuery): gera STEP, STL, o modelo 3D do site e `massas.json` |
| `cad/conferir_com_cad.js` | refaz gangorra, contraesterço e propulsão com os números do CAD |
| `assets/sim3d.js`, `assets/app3d.js` | simulação de 3 eixos (drone solto no ar) e a parte interativa dela na página |
| `simulacoes/sim3eixos.js` | confere os 3 eixos contra a gangorra, ajusta o PID de cada eixo e roda os testes → `cad/sim3eixos.json` |
| `cad/stl/` | peças para imprimir (PETG); `cubo_do_servo_tiltrotor.stl` é só para o tiltrotor (futuro) |
| `cad/analises/` | testes de desempenho: vibração dos braços (v1, opções e v2), arrasto e bloqueio da hélice (v1 × v2), rotação do motor, tamanho de asa para o tiltrotor (`tiltrotor_asa.json`) |
| `cad/v1/` | o CAD v1 e os números dele, para comparação |

## Rodar as simulações em Python

```bash
pip install numpy pandas
python simulacoes/gangorra_virtual.py
python simulacoes/dimensionamento_servo.py
python simulacoes/propulsao.py
```

Os modelos em JavaScript são portes diretos desses scripts e foram conferidos contra eles (mesmos números).

## Refazer o CAD

```bash
pip install cadquery trimesh
python cad/bicoptero_cad.py cad      # gera cad/bicoptero.step, cad/stl/*.stl, cad/bicoptero.glb e cad/massas.json
node cad/conferir_com_cad.js > cad/conferir_com_cad.json
```

Todas as medidas ficam no dicionário `P`, no começo do arquivo. As marcadas como ESTIMATIVA (orelhas e eixo do servo, por exemplo) devem ser medidas quando as peças chegarem.

## Estado (15/12/2026)

- CAD v1 (15/12): ~551 g, H ~68 mm. Os testes mostraram o braço (tubo 10 × 8 que girava) vibrando em 122–182 Hz, em cima da rotação do motor no pairado.
- CAD v2 (15/12): braço fixo 20 × 18 mm com eixo 12 × 10 mm girando por dentro (rolamentos 6701ZZ), bateria deitada, corpo estreito com a controladora dentro. ~551 g, braço vibrando em 396–648 Hz, 14% menos área contra o vento, 7% da área da hélice bloqueada (era 3,5%).
- CAD v2.1 (15/12): preparado para virar tiltrotor depois do mestrado (escolha do Artur). Um segundo cubo, com os furos do disco e a janela dos fios girados 32,5°, leva o curso do rotor a −37,5° … +102,5°; folgas e fio do motor conferidos de −77° a +110°. Nada muda no drone do mestrado (massa, CG e inércias iguais). A asa fica para o doutorado: as contas mostram que ela precisa de 44 a 97 cm de ponta a ponta, mais do que o braço segura sozinho.
- CAD v2.3 (15/12): checagem completa. Servo e controladora com as medidas dos desenhos oficiais (KST e Holybro); corpo de 27 mm (a controladora não cabia); braço de alumínio KST 25T no lugar de um disco que não existe; bateria apoiada no patim, que pendura em 4 pilares de carbono 12 × 10 (os espaçadores da v2.2 não tinham onde pôr o parafuso, e a bateria pendurada vibraria em ~215 Hz). ~582 g, braço do empuxo 48,5 mm. Contas em `cad/analises/checagem_v23.json`.
- CAD v2.2 (15/12): sem trem de pouso. A bateria fica numa gaiola (placa + 4 colunas + patim) e o patim é o apoio no chão (ideia do Artur); bateria 45 mm abaixo do corpo (espaçadores de 30, 45 ou 60 mm). ~567 g, braço do empuxo 47 mm; na gangorra, o erro do PID com servo de 40 ms cai 43%. Os pinos da gangorra vão numa peça de teste separada (`stl/suporte_da_gangorra.stl`).
- Correção (15/12): o braço do empuxo na arfagem é a distância do CG até o **eixo de inclinação** (35 mm; ~39 mm contando o motor que inclina junto), porque a linha do empuxo passa por esse eixo. A gangorra com o CAD usava 69 mm (CG até a hélice). Refeita: o PID piora 3 a 45%, e sem a bateria rebaixada não há PID estável com 40 ms de atraso.
- Simulação de 3 eixos (15/12): confere com a gangorra (diferença ≤ 0,5%); a arfagem é o eixo que mais sofre com o atraso do servo; rolagem forte puxa 6–7° de guinada (torque de reação); o servo usa no máximo 0,9 kgf·cm.

- Decidido: sem modo avião no mestrado (futuro da plataforma: tiltrotor); servos no corpo girando os braços; ArduPilot; hélice de 6" com bateria 4S; voo só em ambiente fechado.
- Recomendado (a confirmar depois das simulações): servo KST DS215MG V8.0; motor 2506 ~1500KV; controladora STM32H7.
- Regra do projeto: **simular antes de comprar** e **tudo com um porquê**.

Valores marcados como hipótese no site ainda não foram medidos.
