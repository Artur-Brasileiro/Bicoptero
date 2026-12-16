"""Quantas contas o mpc_passo faz por passo (multiplicações-somas, MAC) e uma ESTIMATIVA do tempo na H743.

As contas saem dos tamanhos das matrizes (o código em mpc/nucleo/mpc_nucleo.c só faz matriz × vetor):
  observador: Co·x (2×nxo) + L·inov (nxo×2) + previsão Ao·x (nxo×nxo) + 2·nxo
  custo: Fxi·ξ (nz×nxi) + nz;  teste sem restrição: Cq·w (m×nz) + Pa·ξ ((m−nz)×nxi);  comando: nz
  ADMM (só quando alguma restrição fica ativa): iters × (2·m·nz + nz² + nz)
Tempo na STM32H743 (Cortex-M7 a 480 MHz, FPU de precisão simples): ESTIMATIVA com 2 a 6 ciclos por MAC em laços
simples de C (o 1 ciclo do FMA mais leituras de memória e laços). Só a medida na placa fecha a H1.
"""
F_CPU = 480e6


def contas(m):
    nxo, nb, nz, M = 7, m.nb, m.nz, m.m
    nxi = nxo + nb
    obs = 2 * nxo + nxo * 2 + nxo * nxo + 2 * nxo
    custo = nz * nxi + nz
    teste = M * nz + (M - nz) * nxi
    admm = m.iters * (2 * M * nz + nz * nz + nz)
    sem = obs + custo + teste + nz
    com = sem + admm
    t = lambda mac, c: 1e6 * mac * c / F_CPU
    return dict(mac_sem_restricao=sem, mac_com_restricao=com,
                us_h743_sem=(t(sem, 2), t(sem, 6)), us_h743_com=(t(com, 2), t(com, 6)),
                fracao_do_laco_400Hz_pior=(t(com, 6) / 2500.0))
