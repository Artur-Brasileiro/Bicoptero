# Página: a v4 como principal e as cenas 3D (16/12/2026, tarde)

Pedido do Artur (16/12, 14h51 e 14h53): fechar por enquanto o planejamento da montagem, pôr a v4 como principal na
página e juntar "todos os tipos de visualização 3D" que ajudem a explicar cada parte do funcionamento do drone,
"as dos testes dele voando" de preferência.

## O que mudou na página (`index.html`)

- Início: os números e as caixas agora são da v4 (773,3 g, ~27 min, 8" + 4S Li-ion, F90 1500 KV, DS215MG ±25°,
  ArduPilot + MPC). A caixa da v3 em V ficou num `<details>`.
- Seção nova **"A v4 em 3D"** (`#v4-3d`), logo depois da seção da v4, com 9 cenas.
- Seção nova **"Lista de peças v4"** (`#pecas-v4`), gerada de `docs/handoff/lista-de-pecas-v4.md`.
- A lista de peças v2 e o CAD v2.3 viraram "histórico" (conteúdo dentro de `<details>`).
- O id `mpc` estava repetido: o do conceito virou `mpc-conceito`; `#mpc` é a seção "O MPC contra o PID" da v4.
- A figura do SITL apontava para `cad/v4/sitl_contra_modelo_v4.png`, que não existe no repositório; agora aponta
  para `sitl/sitl_contra_modelo_v4.png`.

## As cenas (`assets/v4/v4-3d.js`)

Um renderizador WebGL só para a página inteira (o navegador limita os contextos WebGL); cada cena desenha no seu
`<canvas>` 2D e só quando está na tela. Cada cena é um `<div class="viz3d" data-viz="...">` e só é montada quando
chega perto da tela. O modelo é `cad/v4/saida/bicoptero_v4_gltf.json` (o glb da v4 em glTF de texto, porque o
servidor do artefato do claude.ai não entrega .glb).

| data-viz | Cena | De onde vêm os números |
|---|---|---|
| `voo` | Os voos do SITL lado a lado (PID × MPC), com seletor de servo, linha do tempo, eventos, setas de empuxo e da rajada, rastro, painel e gráfico | `assets/v4/voos/*.json` (exportados dos voos `sitl/saida/*_comparacao*`, 50 Hz) |
| `explorar` | A v4 por dentro: clique em cada peça (nome, massa, fonte, porquê), vista explodida, ver por dentro, CG e eixo | `cad/v4/saida/massas_v4.json` + textos `PORQUE` no próprio arquivo |
| `eixos` | Rolar, arfar e guinar, com as setas | desenho para explicar (não é simulação) |
| `contraesterco` | Contraesterço em câmera lenta na gangorra, com a reação do rotor e o empuxo inclinado | `assets/sim.js` com a planta da v4 (M 0,7733; H 0,0506; Ib 0,0021003; Im 2,8496e-5), servo de 20 ms, degrau de 10° sem controlador: o nariz desce 0,10° até ~49 ms e volta a zero em ~61 ms |
| `giro` | Efeito giroscópio e torque de reação: degrau de 30° de rolagem com e sem | `assets/v4/dados/giroscopio.json` (gerado por `assets/v4/dados/gerar_giroscopio.js` com `assets/sim3d.js`); guinada máx. 6,96° e arfagem 4,87° com os efeitos, 0 sem |
| `futuro` | O que o MPC prevê: gangorra com rajada, PID × MPC, "fantasmas" da previsão a 25/50/100/150 ms | `assets/v4/dados/mpc_futuro.json` (gerado por `mpc/exportar_futuro.py`; laço conferido contra a gangorra em C: 0,017°). Maior desvio: PID 3,97°, MPC 3,21° |
| `sombra` | Sombra embaixo da hélice, calculada na hora (câmera ortográfica no eixo do motor) | CAD: 4,7 % da coroa de 0,2R a R coberta com os rotores a 0°, 7,1 % a ±25°. É área, não a perda de empuxo (3,9 % na seção da v4) |
| `manutencao` | Bateria por trás, capota, chassi da eletrônica por cima, servo pela frente | desenho, com os textos da seção da v4 |
| `modos` | Como a asa vibra: formas de modo da meia asa com o rotor, espelhada | `assets/v4/dados/modos_asa.json`, gerado por `cad/v4/modos_para_pagina.py` (modelo "asa" de `modos_v4.py`, PETG 2,1 GPa, fita 135 GPa, servo médio; 33 292 elementos). Modos abaixo de 600 Hz: 79,2 / 83,8 / **150,6** (dentro da faixa 117–158 Hz) / 163,2 / 174,2 / 186,4 / 360,1 / 371,4 / 489,9 / 547,6 Hz |

Também na seção: links para baixar os dois registros `.BIN` do ArduPilot (`sitl/registros_ardupilot/`, servo de
20 ms, PID e MPC) e abrir no UAV Log Viewer (plot.ardupilot.org), que refaz o voo em 3D.

## Conferência

Todas as cenas foram abertas no Chrome sem tela (SwiftShader) e olhadas por captura: carregam sem erro de
JavaScript, o clique, a vista explodida, os passos da manutenção, a troca de servo do voo e a inclinação da sombra
funcionam. Convenções conferidas com os dados: δ > 0 = empuxo para a frente; no degrau de arfagem o servo vai
primeiro a −3,8° (empuxo para trás) e o nariz sobe, com o pequeno mergulho do contraesterço antes.

## Para refazer os dados

- `node assets/v4/dados/gerar_giroscopio.js > assets/v4/dados/giroscopio.json`
- `python mpc/exportar_futuro.py` (precisa da biblioteca da gangorra compilada por `mpc/simular.py`)
- `python cad/v4/modos_para_pagina.py PASTA_TEMPORÁRIA assets/v4/dados/modos_asa.json` (~5 min; depois o filtro
  dos modos abaixo de 600 Hz foi feito à mão no JSON)
- glTF de texto: converter `cad/v4/saida/bicoptero_v4.glb` (o buffer binário vira `data:` base64 em `buffers[0].uri`).
