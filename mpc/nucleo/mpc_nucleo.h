/* Núcleo do MPC de arfagem do bicóptero — C99 portável, só float, sem alocação dinâmica.
   O mesmo arquivo é usado na simulação da gangorra (mpc/nucleo/gangorra.c) e no firmware (AC_CustomControl_MPC).
   As matrizes são projetadas em Python (mpc/projeto_mpc.py) e entram prontas (dados constantes).

   Ideia, em uma frase: a cada 2,5 ms o observador corrige a estimativa do estado com o giroscópio e o ângulo,
   o MPC monta um problema quadrático pequeno (QP) com o que vai acontecer nos próximos ~0,25 s — contando os
   comandos que já foram enviados e o servo ainda não cumpriu — e o ADMM resolve esse QP respeitando ±25° e a
   velocidade do servo. Só o primeiro comando é usado; no passo seguinte tudo se repete. */
#ifndef MPC_NUCLEO_H
#define MPC_NUCLEO_H

#ifdef __cplusplus
extern "C" {
#endif

#define MPC_NXO_MAX 8    /* estados do observador: θ, q, α, α̇, perturbação, filtro do giroscópio (2) */
#define MPC_NB_MAX 24    /* fila de comandos já enviados (atraso de até ~55 ms a 400 Hz) */
#define MPC_NZ_MAX 16    /* variáveis de decisão (blocos de comando) */
#define MPC_M_MAX 48     /* linhas de restrição (caixa dos blocos + velocidade do servo) */
#define MPC_NY 2         /* medidas: ângulo de arfagem e taxa do giroscópio filtrada */

typedef struct {
    int nxo, nb, nz, m;      /* tamanhos; nxi = nxo + nb */
    int n_atraso;            /* parte inteira do atraso em passos (a fila tem n_atraso + 1 comandos) */
    const float *Ao;         /* nxo×nxo: modelo discreto do observador */
    const float *G0, *G1;    /* nxo: efeito do comando u[k−n] e do comando u[k−n−1] (atraso fracionário) */
    const float *L;          /* nxo×NY: ganho do Kalman (correção) */
    const float *Co;         /* NY×nxo: o que se mede */
    /* O QP é resolvido na variável w = R·z (H = RᵀR), em que o custo vira ½|w|² + fᵀw: bem condicionado. */
    const float *Fxi;        /* nz×nxi: parte linear do custo, f = Fxi·ξ + Fr·ref */
    const float *Fr;         /* nz */
    const float *Kinv;       /* nz×nz: ((1+σ)I + ρCᵀC)⁻¹, pré-calculada */
    const float *W1;         /* nz: w que corresponde a "todos os blocos de comando = 1" (partida sem salto) */
    const float *Cq;         /* m×nz: restrições em w; linhas 0…nz−1 = valor de cada bloco (a linha 0 é o comando) */
    const float *Pa;         /* (m−nz)×nxi: parte da velocidade prevista do servo que vem do estado atual (escalada) */
    float umax, wmax;        /* curso (rad) e limite das linhas de velocidade (já escalado para a unidade de ângulo) */
    float rho, sigma, alfa;  /* parâmetros do ADMM */
    int iters;               /* iterações fixas do ADMM (tempo de cálculo previsível) */
    float gh;                /* G·H (N·m/rad): para começar a perturbação estimada sem salto */
} mpc_dados;

/* Índices dos estados do observador */
enum { MPC_TH = 0, MPC_Q = 1, MPC_AL = 2, MPC_ALD = 3, MPC_D = 4, MPC_F = 5, MPC_FD = 6 };

typedef struct {
    float xo[MPC_NXO_MAX];   /* estado estimado (antes da correção do passo atual) */
    float b[MPC_NB_MAX];     /* fila: b[0] = u[k−n−1] … b[nb−1] = u[k−1] */
    float z[MPC_NZ_MAX];     /* solução anterior (partida a quente) */
    float zc[MPC_M_MAX], y[MPC_M_MAX];
    float u;                 /* último comando aplicado */
} mpc_estado;

/* Zera o observador e enche a fila com o comando u0 (troca sem salto: u0 = o que o PID mandava). */
void mpc_iniciar(const mpc_dados *d, mpc_estado *e, float theta, float q, float u0);

/* Um passo do controle (2,5 ms). med = {θ medido (rad), taxa filtrada (rad/s)}; ref = θ desejado (rad).
   Devolve o comando de inclinação do servo (rad), dentro de ±umax. */
float mpc_passo(const mpc_dados *d, mpc_estado *e, const float med[MPC_NY], float ref);

/* QP denso por ADMM (forma do OSQP com ρ fixo):  min ½zᵀHz + fᵀz  sujeito a  lo ≤ C·z ≤ hi.
   Kinv = (H + σI + ρCᵀC)⁻¹. x, zc e y entram como partida a quente e saem com a solução. */
void mpc_qp_admm(int nz, int m, const float *Kinv, const float *C, const float *f, const float *lo, const float *hi,
                 float rho, float sigma, float alfa, int iters, float *x, float *zc, float *y);

#ifdef __cplusplus
}
#endif
#endif
