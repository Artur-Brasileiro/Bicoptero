/* Gangorra virtual (só arfagem, pivô no CG) — porte fiel de SIM.simulate de assets/sim.js, para o MPC.
   Mesma planta, mesmo servo (atraso puro + 2ª ordem + limites de velocidade e aceleração + curso ±25°),
   mesmo giroscópio filtrado a 20 Hz, controle a 400 Hz e pulso do servo a 333 Hz. O controlador pode ser o PID
   tipo ArduPilot (igual ao do JavaScript) ou o MPC (mpc_nucleo.c). Compilado como biblioteca e chamado por
   mpc/simular.py. Unidades SI; ângulos em rad. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#ifndef SEM_MPC
#include "mpc_nucleo.h"
#else
typedef struct mpc_dados mpc_dados;
typedef struct mpc_estado mpc_estado;
#endif

#define DEG (M_PI / 180.0)
#define AMP (25.0 * DEG)

typedef struct { double G, H, Ib, Im2, b; } planta_t;
typedef struct { double tau, atraso, wmax, amax; } servo_t;
typedef struct { double Kang, Kp, Ki, Kd; } pid_ganhos;
typedef struct {
    double T;                     /* duração (s) */
    double ref_rad, t_ref;        /* degrau de referência: ref_rad a partir de t_ref */
    double rajada, t0, t1;        /* torque (N·m) entre t0 e t1 */
    double turb_sigma, turb_fc;   /* turbulência: torque aleatório filtrado (RMS ≈ sigma), corte fc */
    uint32_t semente;
    double ruido_th, ruido_g;     /* ruído branco no ângulo medido (rad) e no giroscópio antes do filtro (rad/s) */
    uint32_t semente_ruido;
} teste_t;
typedef struct {
    double iae;            /* graus·s */
    double desvio_max;     /* maior |θ| (graus) */
    double dp_final;       /* desvio padrão de θ nos últimos 0,4 s (graus) */
    double rms;            /* RMS de θ depois de 1 s (graus) */
    double frac_lim;       /* fração dos passos de controle com o comando no batente (±25°) */
    double alfa_p_max;     /* maior velocidade do servo (rad/s) */
    double frac_wmax;      /* fração do tempo com o servo no limite de velocidade */
    double esforco;        /* soma de |variação do comando| por segundo (graus/s) */
    int estavel;
} metricas_t;

static void biquad(double fc, double fs, double c[5]) {
    double K = tan(M_PI * fc / fs), n = 1.0 / (1.0 + M_SQRT2 * K + K * K), b0 = K * K * n;
    c[0] = b0; c[1] = 2 * b0; c[2] = b0; c[3] = 2 * (K * K - 1) * n; c[4] = (1 - M_SQRT2 * K + K * K) * n;
}

/* mulberry32 + Box-Muller, como em assets/sim3d.js (sorteios repetíveis); um gerador para a turbulência e outro
   para o ruído dos sensores */
static double rng_u(uint32_t *a) {
    *a += 0x6D2B79F5u;
    uint32_t t = *a;
    t = (t ^ (t >> 15)) * (1u | t);
    t = (t + ((t ^ (t >> 7)) * (61u | t))) ^ t;
    return (double)(t ^ (t >> 14)) / 4294967296.0;
}
static double rng_gauss(uint32_t *a) { double r = sqrt(-2.0 * log(rng_u(a) + 1e-12)); return r * cos(2 * M_PI * rng_u(a)); }

static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* tipo_ctrl: 0 = PID, 1 = MPC, 2 = malha aberta (comando = ref_rad a partir de t_ref).
   ganho_servo: multiplica o comando antes do curso (1,6 = teste de robustez do ganho da malha).
   Gravação: a cada rec_cada passos, até rec_max pontos (t, θ, α, comando). Devolve o número de pontos gravados. */
int simular(int tipo_ctrl, const pid_ganhos *pid, const mpc_dados *mpc, mpc_estado *me,
            const servo_t *sv, const planta_t *pl, const teste_t *te, double ganho_servo, double dt,
            int rec_cada, int rec_max, double *rt, double *rth, double *ral, double *ru, metricas_t *out) {
    const long steps = lround(te->T / dt);
    const long L = lround(sv->atraso / dt) + 1;
    double buf[4096]; long bi = 0;
    if (L > 4096) return -1;
    memset(buf, 0, sizeof(buf));
    const double wn = 2.15 / sv->tau, amax = sv->amax, wmax = sv->wmax;
    double gc[5]; biquad(20.0, 1.0 / dt, gc);
    double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    const double dtc = 5 * dt, aD = dtc / (dtc + 1.0 / (2 * M_PI * 20.0));
    double th = 0, q = 0, al = 0, ald = 0, integ = 0, ef = 0, efPrev = 0, uHold = 0, srvIn = 0;
    double iae = 0, maxabs = 0, s1 = 0, s2 = 0, sr = 0; long nlate = 0, nr = 0, nctl = 0, nlim = 0, nw = 0;
    double apmax = 0;
    int nrec = 0;
    /* turbulência */
    double turbF = 0, aT = 0, sigT = 0;
    uint32_t rng_t = te->semente, rng_r = te->semente_ruido;
    const int ruido = (te->ruido_th > 0 || te->ruido_g > 0);
    double uPrev = 0, esf = 0;
    if (te->turb_sigma > 0) {
        aT = dt / (dt + 1.0 / (2 * M_PI * te->turb_fc));
        sigT = te->turb_sigma * sqrt((2 - aT) / aT);
    }
    for (long k = 0; k < steps; k++) {
        const double t = k * dt;
        const double ref = (t >= te->t_ref) ? te->ref_rad : 0.0;
        double dist = (t >= te->t0 && t < te->t1) ? te->rajada : 0.0;
        const double qm = ruido ? q + te->ruido_g * rng_gauss(&rng_r) : q;      /* giroscópio (com ruído) */
        const double qf = gc[0] * qm + gc[1] * x1 + gc[2] * x2 - gc[3] * y1 - gc[4] * y2;
        x2 = x1; x1 = qm; y2 = y1; y1 = qf;
        const double thm = ruido ? th + te->ruido_th * rng_gauss(&rng_r) : th;  /* ângulo medido (com ruído) */
        if (k % 5 == 0) {                                   /* controladora a 400 Hz */
            if (tipo_ctrl == 0) {
                const double e = pid->Kang * (ref - thm) - qf;
                integ = clamp(integ + pid->Ki * e * dtc, -0.5, 0.5);
                ef = ef + aD * (e - ef);
                const double D = pid->Kd * (ef - efPrev) / dtc; efPrev = ef;
                uHold = clamp(pid->Kp * e + integ + D, -1, 1) * AMP;
            }
#ifndef SEM_MPC
            else if (tipo_ctrl == 1) {
                const float med[2] = { (float)thm, (float)qf };
                uHold = (double)mpc_passo(mpc, me, med, (float)ref);
            }
#endif
            else {
                uHold = ref;
            }
            if (nctl > 0) esf += fabs(uHold - uPrev);
            uPrev = uHold;
            nctl++;
            if (fabs(uHold) >= AMP * 0.999) nlim++;
        }
        if (k % 6 == 0) srvIn = clamp(ganho_servo * uHold, -AMP, AMP);   /* pulso do servo a 333 Hz */
        buf[bi] = srvIn; bi = (bi + 1) % L; const double cmd = buf[bi];  /* atraso puro */
        double a = wn * wn * (cmd - al) - 2 * wn * ald;
        a = clamp(a, -amax, amax);
        const double aldNew = clamp(ald + a * dt, -wmax, wmax);
        const double alpp = (aldNew - ald) / dt; ald = aldNew;
        al = al + ald * dt;
        if (fabs(al) > AMP) { al = (al > 0 ? AMP : -AMP); ald = 0; }
        if (fabs(ald) > apmax) apmax = fabs(ald);
        if (fabs(ald) >= wmax * 0.999) nw++;
        if (te->turb_sigma > 0) { turbF += aT * (sigT * rng_gauss(&rng_t) - turbF); dist += turbF; }
        /* corpo: empuxo inclinado − reação do servo (contraesterço) − amortecimento + perturbação */
        const double thdd = (pl->G * pl->H * sin(al) - pl->Im2 * alpp - pl->b * q + dist) / (pl->Ib + pl->Im2);
        q += thdd * dt; th += q * dt;
        iae += fabs(ref - th) * dt;
        if (fabs(th) > maxabs) maxabs = fabs(th);
        if (t > te->T - 0.4) { s1 += th; s2 += th * th; nlate++; }
        if (t > 1.0) { sr += th * th; nr++; }
        if (rec_cada > 0 && k % rec_cada == 0 && nrec < rec_max) {
            rt[nrec] = t; rth[nrec] = th; ral[nrec] = al; ru[nrec] = uHold; nrec++;
        }
    }
    const double m = s1 / (nlate ? nlate : 1), var = s2 / (nlate ? nlate : 1) - m * m;
    out->iae = iae / DEG;
    out->desvio_max = maxabs / DEG;
    out->dp_final = sqrt(var > 0 ? var : 0) / DEG;
    out->rms = nr ? sqrt(sr / nr) / DEG : 0;
    out->frac_lim = nctl ? (double)nlim / nctl : 0;
    out->alfa_p_max = apmax;
    out->frac_wmax = (double)nw / (steps ? steps : 1);
    out->esforco = esf / te->T / DEG;
    out->estavel = (maxabs < 45 * DEG) && (sqrt(var > 0 ? var : 0) < 0.5 * DEG) && isfinite(th);
    return nrec;
}
