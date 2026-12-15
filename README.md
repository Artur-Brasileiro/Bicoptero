# Bicóptero com rotores inclináveis

Caderno vivo de um projeto de **bicóptero** (duas hélices lado a lado, com servos que inclinam os rotores) usado como plataforma experimental para comparar o **PID em cascata do ArduPilot** com um **controle preditivo (MPC)** que conhece os limites do servo.

**Site de estudo:** https://artur-brasileiro.github.io/Bicoptero/

O site explica os conceitos com analogias, registra cada decisão com o seu porquê e traz simulações interativas que rodam no navegador.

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
| `cad/stl/` | peças para imprimir (PETG) |
| `cad/analises/` | testes de desempenho: vibração dos braços (v1, opções e v2), arrasto e bloqueio da hélice (v1 × v2), rotação do motor |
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
- CAD v2 (15/12): braço fixo 20 × 18 mm com eixo 12 × 10 mm girando por dentro (rolamentos 6701ZZ), bateria deitada, corpo estreito com a controladora dentro. ~551 g, H ~69 mm, braço vibrando em 396–648 Hz, 14% menos área contra o vento, 7% da área da hélice bloqueada (era 3,5%).

- Decidido: sem modo avião; servos no corpo girando os braços; ArduPilot; hélice de 6" com bateria 4S; voo só em ambiente fechado.
- Recomendado (a confirmar depois das simulações): servo KST DS215MG V8.0; motor 2506 ~1500KV; controladora STM32H7.
- Regra do projeto: **simular antes de comprar** e **tudo com um porquê**.

Valores marcados como hipótese no site ainda não foram medidos.
