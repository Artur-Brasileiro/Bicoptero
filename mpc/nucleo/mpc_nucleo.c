/* Núcleo do MPC de arfagem — ver mpc_nucleo.h. C99, só float, sem alocação dinâmica. */
#include "mpc_nucleo.h"

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* ADMM (como o OSQP, com ρ fixo e fator pré-calculado):
     x̃  = Kinv·(σx − f + Cᵀ(ρ·zc − y))
     ẑ  = α·C·x̃ + (1−α)·zc ;  x = α·x̃ + (1−α)·x
     zc = recorta(ẑ + y/ρ, lo, hi) ;  y = y + ρ·(ẑ − zc)
   Cada iteração é só multiplicação de matriz por vetor: tempo de cálculo fixo e previsível. */
void mpc_qp_admm(int nz, int m, const float *Kinv, const float *C, const float *f, const float *lo, const float *hi,
                 float rho, float sigma, float alfa, int iters, float *x, float *zc, float *y) {
    float rhs[MPC_NZ_MAX], xt[MPC_NZ_MAX];
    for (int it = 0; it < iters; it++) {
        for (int i = 0; i < nz; i++) rhs[i] = sigma * x[i] - f[i];
        for (int r = 0; r < m; r++) {
            const float w = rho * zc[r] - y[r];
            const float *Cr = C + r * nz;
            for (int i = 0; i < nz; i++) rhs[i] += Cr[i] * w;
        }
        for (int i = 0; i < nz; i++) {
            const float *Ki = Kinv + i * nz;
            float s = 0.0f;
            for (int j = 0; j < nz; j++) s += Ki[j] * rhs[j];
            xt[i] = s;
        }
        for (int r = 0; r < m; r++) {
            const float *Cr = C + r * nz;
            float s = 0.0f;
            for (int i = 0; i < nz; i++) s += Cr[i] * xt[i];
            const float zh = alfa * s + (1.0f - alfa) * zc[r];
            const float zn = clampf(zh + y[r] / rho, lo[r], hi[r]);
            y[r] += rho * (zh - zn);
            zc[r] = zn;
        }
        for (int i = 0; i < nz; i++) x[i] = alfa * xt[i] + (1.0f - alfa) * x[i];
    }
}

void mpc_iniciar(const mpc_dados *d, mpc_estado *e, float theta, float q, float u0) {
    for (int i = 0; i < MPC_NXO_MAX; i++) e->xo[i] = 0.0f;
    e->xo[MPC_TH] = theta; e->xo[MPC_Q] = q; e->xo[MPC_F] = q;
    e->xo[MPC_AL] = u0;
    e->xo[MPC_D] = -d->gh * u0;          /* o servo parado em u0 equilibra uma perturbação −G·H·u0 */
    for (int i = 0; i < d->nb; i++) e->b[i] = u0;
    for (int i = 0; i < d->nz; i++) e->z[i] = d->W1[i] * u0;
    for (int r = 0; r < d->m; r++) { e->zc[r] = (r < d->nz) ? u0 : 0.0f; e->y[r] = 0.0f; }
    e->u = u0;
}

float mpc_passo(const mpc_dados *d, mpc_estado *e, const float med[MPC_NY], float ref) {
    const int nxo = d->nxo, nb = d->nb, nz = d->nz, m = d->m, nxi = nxo + nb;
    float xi[MPC_NXO_MAX + MPC_NB_MAX], f[MPC_NZ_MAX], z[MPC_NZ_MAX];
    float lo[MPC_M_MAX], hi[MPC_M_MAX];

    /* 1. observador: corrige a previsão com o que foi medido */
    float inov[MPC_NY];
    for (int j = 0; j < MPC_NY; j++) {
        float s = 0.0f;
        for (int i = 0; i < nxo; i++) s += d->Co[j * nxo + i] * e->xo[i];
        inov[j] = med[j] - s;
    }
    for (int i = 0; i < nxo; i++) {
        float s = e->xo[i];
        for (int j = 0; j < MPC_NY; j++) s += d->L[i * MPC_NY + j] * inov[j];
        xi[i] = s;
    }
    for (int i = 0; i < nb; i++) xi[nxo + i] = e->b[i];

    /* 2. parte linear do custo: f = Fxi·ξ + Fr·ref */
    for (int r = 0; r < nz; r++) {
        const float *Fr_ = d->Fxi + r * nxi;
        float s = d->Fr[r] * ref;
        for (int i = 0; i < nxi; i++) s += Fr_[i] * xi[i];
        f[r] = s;
    }

    /* 3. tenta a solução sem restrições (w = −f, exata e barata); se ela respeita tudo, é a resposta */
    for (int r = 0; r < nz; r++) z[r] = -f[r];
    int ok = 1;
    float cz[MPC_M_MAX];
    for (int r = 0; r < m; r++) {
        const float *Cr = d->Cq + r * nz;
        float v = 0.0f;
        for (int j = 0; j < nz; j++) v += Cr[j] * z[j];
        cz[r] = v;
        if (r < nz) {
            lo[r] = -d->umax; hi[r] = d->umax;
        } else {
            const float *Pr = d->Pa + (r - nz) * nxi;
            float s = 0.0f;
            for (int i = 0; i < nxi; i++) s += Pr[i] * xi[i];
            lo[r] = -d->wmax - s; hi[r] = d->wmax - s;
        }
        if (v > hi[r] || v < lo[r]) ok = 0;
    }
    if (ok) {
        for (int r = 0; r < nz; r++) e->z[r] = z[r];
        for (int r = 0; r < m; r++) { e->zc[r] = cz[r]; e->y[r] = 0.0f; }
    } else {
        /* 4. alguma restrição ativa: QP com ADMM, partindo da solução do passo anterior */
        mpc_qp_admm(nz, m, d->Kinv, d->Cq, f, lo, hi, d->rho, d->sigma, d->alfa, d->iters, e->z, e->zc, e->y);
    }
    float u0 = 0.0f;
    for (int j = 0; j < nz; j++) u0 += d->Cq[j] * e->z[j];
    const float u = clampf(u0, -d->umax, d->umax);

    /* 5. observador: prevê o próximo passo com os comandos que chegam ao servo nesse intervalo */
    const float u_n = (nb >= 2) ? e->b[1] : u;
    for (int i = 0; i < nxo; i++) {
        const float *Ai = d->Ao + i * nxo;
        float s = d->G1[i] * e->b[0] + d->G0[i] * u_n;
        for (int j = 0; j < nxo; j++) s += Ai[j] * xi[j];
        e->xo[i] = s;
    }
    /* 6. fila: sai o mais antigo, entra o novo */
    for (int i = 0; i < nb - 1; i++) e->b[i] = e->b[i + 1];
    e->b[nb - 1] = u;
    e->u = u;
    return u;
}
