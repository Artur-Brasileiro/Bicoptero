# CAD v4 — asa-longarina monobloco em gaivota (documento de projeto)

Data: 16/12/2026 (madrugada). Ramo: `cad-v4` (saiu de `cad-v32`; **não** foi para o `main`).
Quem decidiu: o chat (Claude), sozinho, a pedido do Artur ("adote você as escolhas que achar melhores e registre
cada uma com o porquê"). Tudo aqui é proposta até o Artur ler e aprovar.

Números: **não estão neste arquivo**. Ficam em `docs/handoff/tabela-v32-v4.md` (gerada por
`cad/v4/comparar_v32_v4.py` a partir dos arquivos de resultado) e no diário `docs/handoff/diario-v4.md`.

## 1. Para que serve (não pode se perder)

Plataforma de pesquisa do mestrado: comparar o PID em cascata do ArduPilot com um MPC que conhece a dinâmica do
servo. Dois rotores que inclinam ±25° por servo. Três números mandam na pesquisa e **não foram mexidos de propósito**:

| Número | Por que importa | O que a v4 fez |
|---|---|---|
| Inércia da parte que gira (Im) | é a "carga" que o servo acelera | igual à da v3.2 a menos de 2 % (mesmo motor, mesma hélice, mesma altura da hélice) |
| Braço do empuxo | transforma inclinação em momento de arfagem | igual (50,7 contra 50,9 mm) |
| Folga e mola entre o servo e o rotor | é o que o MPC tem de conhecer | menor: caixão fechado + carenagem da raiz (seção 3) |

## 2. A ideia em uma frase

A v3.2 tinha, em cada lado, três peças em fila (cápsula + tubo de carbono + copo) presas num soquete do corpo.
A v4 troca tudo isso por **uma asa só, de motor a motor**, com o servo e os rolamentos dentro dela, pousada no teto
da fuselagem como a asa alta de um avião de treinamento.

Analogia: a v3.2 era um varal com dois postes; a v4 é uma ponte de viga única apoiada num pilar no meio.

## 3. As peças e o porquê de cada uma

### Asa (1 peça impressa, 192 mm de ponta a ponta, imprime deitada)
- **Caixão fechado** de 17,4 mm de corda por 45 mm de altura. Porquê: o torque do servo só chega ao corpo pela
  torção da asa; tubo fechado torce ~10 vezes menos que duas meias-canas parafusadas (v4.2).
- **Corda de 17,4 mm**: é a largura mínima que cabe o servo (12 mm) com parede. Corda estreita = pouca sombra
  embaixo das hélices.
- **Gaivota** (o meio desce 17 mm): o topo fica sempre a mais de 10 mm das hélices inclinadas e a asa "nasce" do
  corpo em curva, sem degrau.
- **Fitas de carbono coladas por fora** (ficam à vista, pretas): uma em cima (2 lâminas de 5 × 0,6 mm, acompanha a
  curva) e duas baixas, na frente e atrás (5 × 1 mm, retas). Porquê: PETG é ~60 vezes mais mole que carbono; as
  fitas são as "mesas" da viga, como as abas de um perfil I.
- **Janela do servo** na face da frente (tampa com 3 parafusos M2,5): o servo sai sem desmontar mais nada.
- **Bolhas das orelhas**: a orelha de cima do servo não cabe debaixo do canto arredondado; duas quinas de 0,42 mm de
  casca a cobrem.
- **Carenagem da raiz** (v4.4): o pé da asa alarga para a frente (40 mm de largura, 22 mm de comprimento) e termina na
  espinha da capota. Porquê: o pilar de 17 mm era a mola dos dois modos de frente-trás (seção "v4.3 → v4.4" do
  diário). Fica em cima do corpo: não faz sombra nova.
- 4 parafusos M3 por dentro do túnel da bateria, na faixa y = ±12,5 mm; a gaveta tem dois canais por onde as cabeças
  passam.

### Ponta (por lado)
- Eixo de alumínio 8 × 6 mm em 2 rolamentos MR128ZZ a 18 mm um do outro, dentro do nariz da asa.
- **Copo do motor** (1 peça por lado, laranja): quilha + aletas a 45°, imprime em pé sem suporte; cubo de 11 mm no eixo.
- Acoplamento impresso entre o braço do servo e o eixo (o servo aciona direto: o que o servo faz, o rotor faz).
- Fios do motor por dentro do eixo oco.

### Fuselagem (1 peça, imprime em pé sobre a boca de trás)
- Seção de 55 × 51 mm com cantos arredondados, nariz em ogiva truncada, casca de 1,2 mm, patins de pouso moldados.
- **Capota** = metade de cima do nariz (3 parafusos M2,5). Debaixo dela: **chassi da eletrônica**, uma peça só que
  sai para cima com controladora, ESC, capacitor, receptor e o XT60 fixo presos nela.
- **Gaveta da bateria por trás**: bandeja (imprime deitada) + cauda aparafusada (carenagem e puxador). O XT60 da
  bateria encaixa sozinho no fim do curso; trava de lingueta na cauda.

## 4. Regras que a v4 tem de cumprir (todas automáticas)

| Script | O que confere | Sai com 0 quando |
|---|---|---|
| `cad/v4/checar_v4.py` | peças não se atravessam; folga das hélices ≥ 10 mm; curso ±30°; gaveta, capota, chassi, tampa e servo saem sem bater; XT60 alinha; cada peça cabe na mesa e imprime sem suporte; massa ≤ 783 g | todas as regras passam |
| `cad/v4/aero_propulsao_v4.py` | sombra ≤ 5 %; pairado; empuxo/peso ≥ 2 no fim da bateria; folga dos motores | idem |
| `cad/v4/resistencia_v4.py` | 17 casos de carga com fator 3 sobre o limite do material | idem |
| `cad/v4/modos_v4.py` + `cad/v4/vibracao_v4.py` | regra de vibração V1–V7 (diário) | idem |
| `cad/v4/conferir_v4.js`, `simulacoes/ajuste_rg.py`, `simulacoes/conferir_rg.js` | controle: gangorra, rolagem e guinada | estável com folga |

## 5. O que ficou igual à v3.2 (decisões anteriores mantidas)

Braços fixos, sem dobradiça. Gaveta da bateria por trás. Corpo em fuselagem. Motor num copo. Servo KST DS215MG.
Motor T-Motor F90 1500KV, hélice Gemfan F8041, Li-ion 4S1P de 21700, Kakute H743-Wing, Tekko32 4 em 1.
Nenhuma peça comprada mudou; saiu o tubo de carbono e entraram as fitas de carbono.

## 6. O que este projeto **não** resolve (depende de medir no drone de verdade)

1. Rigidez e folga reais do servo (decidem onde cai o modo de inclinação: regra V5).
2. Módulo real da fita de carbono comprada (regra: medir antes de colar; mínimo 100 GPa).
3. Hélice de 3 pás: não há dados de empuxo e potência publicados; só bancada.
4. Tudo o que é "colado" nos elementos finitos e parafusado na vida real (tampa do servo, asa no corpo).

## Adendo da manhã de 16/12 (ver o diário, seção 10)

- **Linha da raiz da asa:** é fixa em relação ao corpo (passa por y = `raiz_y` na altura `raiz_zref` abaixo do eixo,
  a 58°, e morre na parede do corpo logo abaixo do ombro). O fundo da asa (`asa_zb`) pode subir ou descer sem mexer
  nela. Antes as duas cotas tinham de mudar juntas e nada dizia isso.
- **Fundo da asa:** fica em −33 mm (13 mm acima do teto do corpo). A variante com o fundo em −41 (v4.5) foi medida e
  descartada: +0,4 % no frente-trás antissimétrico, −3 % no simétrico, +1,4 g, +6,8 cm² de área de frente.
- **Geometria:** toda limpeza de sólido é feita numa cópia e só vale se o resultado for válido e tiver o mesmo volume.
  O verificador confere que cada peça impressa é válida, é uma peça só e, no caso da asa, é igual ao próprio espelho.
- **O que as contas mostraram sobre o frente-trás:** a flexibilidade está espalhada (asa sobre o corpo 34 %, resto da
  asa 22 %, corpo 18 %, outras peças 26 % da energia de deformação no caso de material mole e servo mole). Tirar esse
  modo da faixa de 1× com folga pede redesenhar a raiz da asa e o teto do corpo juntos; não é um ajuste de cota.
