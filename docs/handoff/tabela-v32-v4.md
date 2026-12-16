| Item | v3.2 | v4 | Nota |
|---|---|---|---|
| Massa total (g) | 778,7 | 771,5 | limite da regra: 783 g |
| Peças impressas (g) | 191,7 | 192,0 |  |
| Peças impressas diferentes (sem contar espelhadas) | 8 | 10 |  |
| Centro de gravidade x; z (mm) | -0,0; -3,2 | -0,0; -3,0 | x = 0 é a linha dos rotores |
| Inércia de rolagem Ixx (10⁻³ kg·m²) | 3,95 | 3,59 |  |
| Inércia de arfagem Iyy (10⁻³ kg·m²) | 2,12 | 2,16 |  |
| Inércia de guinada Izz (10⁻³ kg·m²) | 3,95 | 3,62 |  |
| Inércia da parte que gira, Im (10⁻⁵ kg·m²), hélice de 11,6 g | 3,67 | 3,73 | 11,6 g é a massa da hélice de 3 pás; a v3.2 foi toda calculada com ela |
| Im com a hélice de 2 pás, 7,79 g (10⁻⁵ kg·m²) | não calculado | 2,85 |  |
| Braço do empuxo (mm) | 50,9 | 50,7 |  |
| Massa da parte que gira, por lado (g) | 67,4 | 65,9 |  |
| Tempo de pairado sem perda de sombra (min) | 27,8 | 28,1 |  |
| Tempo de pairado com a perda de sombra alta (min) | 26,3 | 26,7 |  |
| Potência no pairado, sem perda (W) | 124,3 | 122,8 |  |
| Rotação de pairado, com perda alta (rpm) | 8298 | 8257 |  |
| Empuxo/peso no fim da bateria, com perda alta | 2,40 | 2,43 | regra: >= 2,0 |
| Empuxo/peso com a bateria cheia (16,8 V) | não calculado | 3,92 |  |
| Acelerador no pairado: bateria cheia / fim (%) | não calculado | 47 / 62 |  |
| Corrente por motor: pairado / máxima (A) | não calculado | 9,6 / 34,2 | pico de 60 s do motor: 47,4 A |
| Sombra nas hélices: área (%) | 5,41 | 4,64 |  |
| Sombra: perda de empuxo estimada, Cd baixo a alto (%) | 2,47 a 3,97 | 2,52 a 3,90 | regra: <= 5 % |
| Área vista de frente (cm²) | 129,1 | 138,3 |  |
| Velocidade máxima teórica (m/s) | 20,1 a 22,7 | 19,3 a 21,9 |  |
| Folga da hélice: ponta / miolo / entre as duas (mm) | 10,3 / 10,3 / 46,0 | 10,1 / 10,2 / 46,0 | regra: >= 10 / >= 4 / >= 10 |
| Folga mínima da parte que gira no curso de ±30° (mm) | 0,40 | 0,40 | regra: > 0,3 |
| Verificador automático | passa | passa | o da v4 tem 6 regras a mais (desmontagem e impressão) |
| Peças que pedem suporte na impressão | não conferido | 0 |  |
| 1º modo de frente-trás com o rotor (Hz): material mole a rígido | 71,4 a 85,8 | 136,0 a 158,4 | v3.2: braço preso no corpo (modelo antigo); v4: aeronave solta, servo mole e médio. Faixa de 1×: 117 a 158 Hz |
| 1º modo de sobe-desce com o rotor (Hz): material mole a rígido | 50,8 a 61,2 | 172,2 a 194,5 | v3.2: braço preso no corpo (modelo antigo); v4: aeronave solta, servo mole e médio. Faixa de 1×: 117 a 158 Hz |
| Modo mais baixo do corpo, sem contar a controladora nos coxins (Hz) | 23,7 | 136,0 | v3.2: bateria sobre a espuma; v4: bateria presa na gaveta |
| Regra de vibração da v4, hélice de 2 pás | não se aplica (reprovava na regra antiga) | reprova | pairado a 8257 rpm |
| Vibração na controladora na faixa do pairado, hélice balanceada G6,3 (m/s²), 2 pás | não calculado | 0,92 a 3,07 | servo mole e médio; limite da regra: 3; ArduPilot aceita até 30 |
| Idem, se o servo for duro (200 N·m/rad), 2 pás | não calculado | 9,00 | o modo de inclinação sobre o servo cai no 1×: medir o servo (regra V5) |
| Regra de vibração da v4, hélice de 3 pás | não se aplica (reprovava na regra antiga) | reprova | pairado a 8257 rpm |
| Vibração na controladora na faixa do pairado, hélice balanceada G6,3 (m/s²), 3 pás | não calculado | 1,03 a 3,42 | servo mole e médio; limite da regra: 3; ArduPilot aceita até 30 |
| Idem, se o servo for duro (200 N·m/rad), 3 pás | não calculado | 10,05 | o modo de inclinação sobre o servo cai no 1×: medir o servo (regra V5) |
| Resistência: menor folga sobre o critério (limite/3) | 1,05x (berço: rasgo do braço do servo (servo travado, 8,4 V)) | 1,05x (acoplamento: bolso do braço do servo (servo travado, 8,4 V)) | >= 1 passa |
| Trava da gaveta segura (N) | 96,0 | 96,0 | regra: >= 15 |
| Gangorra (arfagem): erro do PID com servo de 20 ms (graus·s) | 7,19 | 7,34 | menor é melhor |
| Gangorra (arfagem): erro do PID com servo de 40 ms (graus·s) | 14,71 | 13,46 | menor é melhor |
| Contraesterço para 5° de comando (graus) | -0,077 | -0,053 |  |
| Rolagem + guinada estáveis com folga em todos os atrasos do servo | sim | sim |  |
| Maior torque no servo, rolagem de 30° (kgf·cm) | 2,15 | 1,70 | o servo trava em 3,7 a 7,4 V |
