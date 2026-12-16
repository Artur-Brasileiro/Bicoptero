# Aquecimento da bateria na gaveta fechada — v4 (16/12/2026)

**Resumo:** num pairado inteiro (~27 min, até 80 % da carga), as células sobem de 12 a 21 °C com bateria nova e de
19 a 33 °C com bateria gasta, conforme a troca de calor com o ar. Voando em lugar fechado (o voo do mestrado é só em
ambiente fechado, ~25–30 °C), fica longe do limite. O cuidado é com dia muito quente, bateria velha ou voar de novo a
mesma bateria ainda quente: aí passa de 60 °C. A gaveta não precisa mudar; ficam três regras de uso.

## Como foi feito (`cad/v4/bateria_termica_v4.py` → `cad/analises/bateria_termica_v4.json`)

- **Célula de referência: Molicel INR-21700-P50B** (ficha): 5,0 Ah típicos, 70 g, resistência DC 12,8 mΩ;
  descarga permitida com o **ambiente de −40 a 60 °C**; 60 A contínuos com **corte a 80 °C**. A ficha não diz se o
  80 °C é da célula ou do ambiente; aqui o critério de projeto é a célula não passar de 60 °C.
- **Corrente:** a bateria dá a potência do pairado com a perda de sombra alta, 129,9 W (inclui 6 W de aviônicos;
  `cad/analises/aero_propulsao_v4.json`). Corrente média de 8,7 A (~1,7C).
- **Calor:** perda ôhmica I²R nas 4 células, 3,9 W em média (6,0 W com R ×1,5). O calor reversível (entrópico) ficou
  de fora (ESTIMATIVA: pequeno a ~2C e muda de sinal ao longo da descarga).
- **Calor específico:** 1000 J/(kg·K) (ESTIMATIVA; sensibilidade de 850 a 1100: 53,9 a 50,6 °C no caso de 35 °C).
- **Troca de calor (ESTIMATIVA, três cenários):** sem troca; **UA 0,10 W/K** (ar parado em volta da fuselagem:
  folga de ar, parede da gaveta e casca da fuselagem em PETG de 1,2 mm e convecção natural por fora); UA 0,25 W/K
  (algum jato das hélices na lateral).
- **"Gasta"**: resistência ×1,5 (célula velha, fria ou no fim da descarga).

## Resultados (temperatura no fim do pairado)

| Ar em volta | Troca de calor | Bateria nova | Bateria gasta (R ×1,5) |
|---|---|---|---|
| 25 °C | sem troca | 46,4 °C | 57,7 °C |
| 25 °C | ar parado | 41,7 °C | 50,6 °C |
| 25 °C | com vento das hélices | 37,1 °C | 43,6 °C |
| 35 °C | sem troca | 56,4 °C | **67,7 °C** |
| 35 °C | ar parado | 51,7 °C | **60,6 °C** |
| 35 °C | com vento das hélices | 47,1 °C | 53,6 °C |
| 40 °C | sem troca | **61,4 °C** | **72,7 °C** |
| 40 °C | ar parado | 56,7 °C | **65,6 °C** |
| 40 °C | com vento das hélices | 52,1 °C | 58,6 °C |

- Com ar parado, o voo termina abaixo de 60 °C com o ar até **43 °C** (bateria nova) ou **34 °C** (gasta).
- A **mesma bateria voando de novo** logo depois (recarregada quente, 35 °C de ar, ar parado): começa a 51,7 °C e
  termina a **61,4 °C**.
- A conta grosseira de antes (~31 °C de subida sem troca de calor) era pessimista: com a corrente do modelo de
  propulsão e a resistência da ficha, a subida sem troca é de 21 °C (bateria nova).

Figura: `cad/v4/bateria_termica_v4.png` (dia de 35 °C).

## O que isso muda

1. **A gaveta fica como está.** Furos de ventilação mexeriam na casca e na gaveta para um ganho que só aparece em
   dia quente com bateria velha.
2. **Regras de uso:** não deixar o drone nem a bateria no sol antes do voo; não recarregar e voar de novo uma
   bateria ainda quente (esperar ela esfriar, até ficar morna na mão); em dia acima de ~35 °C ao ar livre, encurtar o
   voo ou trocar a bateria antes do fim.
3. **Conferir na prática:** medir a bateria com um termômetro infravermelho logo depois dos primeiros voos longos
   (o número que mais incerteza tem aqui é a troca de calor).

## Limites

- Modelo de um nó (a célula do meio pode ficar 2–3 °C acima da média); troca de calor e calor específico estimados;
  sem calor entrópico; célula P50B como referência (a bateria pronta ainda não foi escolhida: com outra célula, trocar
  a resistência e a massa no script).
