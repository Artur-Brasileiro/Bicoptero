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
    (void)d; (void)e; (void)theta; (void)q; (void)u0;
}

float mpc_passo(const mpc_dados *d, mpc_estado *e, const float med[MPC_NY], float ref) {
    (void)d; (void)e; (void)med; (void)ref;
    return 0.0f;
}
