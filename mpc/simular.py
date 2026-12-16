"""Ponte Python → simulação da gangorra em C (mpc/nucleo/gangorra.c), com PID ou MPC.

Uso típico:
    import simular as S
    pl = S.Planta(M=0.7733, H=0.0506, Ib=2.1003e-3, Im=2.8496e-5)
    r = S.simular(S.PID(Kang=12, Kp=0.14, Ki=0.14, Kd=0.002), S.Servo(tau=0.02, atraso=0.02), pl, S.DEGRAU)
    r.iae, r.desvio_max, r.estavel
A biblioteca é compilada sozinha na primeira importação (gcc) e recompilada quando um .c ou .h muda.
"""
import ctypes as C
import math, os, subprocess
from dataclasses import dataclass, field
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
NUC = os.path.join(AQUI, "nucleo")
DEG = math.pi / 180
AMP = 25 * DEG


def _compilar():
    fontes = [os.path.join(NUC, "gangorra.c")]
    tem_mpc = os.path.exists(os.path.join(NUC, "mpc_nucleo.c"))
    if tem_mpc:
        fontes.append(os.path.join(NUC, "mpc_nucleo.c"))
    so = os.path.join(NUC, "build", "libgangorra.so")
    os.makedirs(os.path.dirname(so), exist_ok=True)
    todos = fontes + [os.path.join(NUC, f) for f in os.listdir(NUC) if f.endswith(".h")]
    if not os.path.exists(so) or any(os.path.getmtime(f) > os.path.getmtime(so) for f in todos):
        cmd = ["gcc", "-O2", "-std=c99", "-D_DEFAULT_SOURCE", "-fPIC", "-shared", "-o", so] + fontes + ["-lm"]
        if not tem_mpc:
            cmd.insert(1, "-DSEM_MPC")
        subprocess.run(cmd, check=True)
    return C.CDLL(so), tem_mpc


class _Planta(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("G", "H", "Ib", "Im2", "b")]


class _Servo(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("tau", "atraso", "wmax", "amax")]


class _PID(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("Kang", "Kp", "Ki", "Kd")]


class _Teste(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("T", "ref_rad", "t_ref", "rajada", "t0", "t1", "turb_sigma", "turb_fc")] + \
               [("semente", C.c_uint32), ("ruido_th", C.c_double), ("ruido_g", C.c_double),
                ("semente_ruido", C.c_uint32)]


class _Metricas(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("iae", "desvio_max", "dp_final", "rms", "frac_lim", "alfa_p_max",
                                          "frac_wmax", "esforco")] + [("estavel", C.c_int)]


_P = C.POINTER(C.c_float)


class MpcDados(C.Structure):
    _fields_ = [("nxo", C.c_int), ("nb", C.c_int), ("nz", C.c_int), ("m", C.c_int), ("n_atraso", C.c_int),
                ("Ao", _P), ("G0", _P), ("G1", _P), ("L", _P), ("Co", _P), ("Fxi", _P), ("Fr", _P),
                ("Kinv", _P), ("W1", _P), ("Cq", _P), ("Pa", _P),
                ("umax", C.c_float), ("wmax", C.c_float), ("rho", C.c_float), ("sigma", C.c_float),
                ("alfa", C.c_float), ("iters", C.c_int), ("gh", C.c_float)]


class MpcEstado(C.Structure):
    _fields_ = [("xo", C.c_float * 8), ("b", C.c_float * 24), ("z", C.c_float * 16), ("zc", C.c_float * 48),
                ("y", C.c_float * 48), ("u", C.c_float)]


LIB, TEM_MPC = _compilar()
LIB.simular.restype = C.c_int
LIB.simular.argtypes = [C.c_int, C.POINTER(_PID), C.c_void_p, C.c_void_p, C.POINTER(_Servo), C.POINTER(_Planta),
                        C.POINTER(_Teste), C.c_double, C.c_double, C.c_int, C.c_int] + [C.POINTER(C.c_double)] * 4 + \
                       [C.POINTER(_Metricas)]


@dataclass
class Planta:
    """Gangorra: massa M (kg), braço do empuxo H (m), inércia do corpo Ib (kg·m², sem as partes que giram),
    inércia de UMA parte que gira Im (kg·m²), amortecimento b (N·m·s/rad)."""
    M: float
    H: float
    Ib: float
    Im: float
    b: float = 2e-4

    def c(self):
        return _Planta(self.M * 9.81, self.H, self.Ib, 2 * self.Im, self.b)


@dataclass
class Servo:
    """Atraso puro (s) + 2ª ordem (τ, s) + velocidade de catálogo t60 (s/60°) × fração de carga."""
    tau: float = 0.020
    atraso: float = 0.020
    t60: float = 0.05
    carga: float = 0.75

    @property
    def wmax(self):
        return (math.pi / 3) / self.t60 * self.carga

    @property
    def amax(self):
        return (math.pi / 3) / self.t60 / 0.015

    def c(self):
        return _Servo(self.tau, self.atraso, self.wmax, self.amax)


@dataclass
class PID:
    Kang: float
    Kp: float
    Ki: float
    Kd: float


@dataclass
class Teste:
    T: float
    ref_graus: float = 0.0
    t_ref: float = 0.0
    rajada: float = 0.0
    t0: float = 0.0
    t1: float = 0.0
    turb_sigma: float = 0.0
    turb_fc: float = 2.0
    semente: int = 1
    ruido_th: float = 0.0       # rad, ruído branco no ângulo medido
    ruido_g: float = 0.0        # rad/s, ruído branco no giroscópio (antes do filtro de 20 Hz)
    semente_ruido: int = 7

    def c(self):
        return _Teste(self.T, self.ref_graus * DEG, self.t_ref, self.rajada, self.t0, self.t1, self.turb_sigma,
                      self.turb_fc, self.semente, self.ruido_th, self.ruido_g, self.semente_ruido)


DEGRAU = Teste(T=1.5, ref_graus=10.0, t_ref=0.05)


def rajada(Nm=0.02):
    return Teste(T=3.0, rajada=Nm, t0=0.2, t1=1.7)


def turbulencia(semente=1, sigma=0.01, fc=2.0, T=20.0):
    return Teste(T=T, turb_sigma=sigma, turb_fc=fc, semente=semente)


@dataclass
class Resultado:
    iae: float
    desvio_max: float
    dp_final: float
    rms: float
    frac_lim: float
    alfa_p_max: float
    frac_wmax: float
    esforco: float
    estavel: bool
    t: np.ndarray = field(default=None, repr=False)
    theta: np.ndarray = field(default=None, repr=False)
    alfa: np.ndarray = field(default=None, repr=False)
    u: np.ndarray = field(default=None, repr=False)


def simular(ctrl, servo, planta, teste, ganho_servo=1.0, dt=5e-4, gravar_cada=0):
    """ctrl: PID, ou um objeto com .dados() e .estado_inicial() (MPC de mpc/projeto_mpc.py), ou None (malha aberta:
    o comando é a referência do teste)."""
    m = _Metricas()
    n = int(round(teste.T / dt)) // gravar_cada + 1 if gravar_cada else 0
    arr = [np.zeros(max(n, 1)) for _ in range(4)]
    ptr = [a.ctypes.data_as(C.POINTER(C.c_double)) for a in arr]
    if isinstance(ctrl, PID):
        tipo, pid, dados, est = 0, _PID(ctrl.Kang, ctrl.Kp, ctrl.Ki, ctrl.Kd), None, None
    elif ctrl is None:
        tipo, pid, dados, est = 2, _PID(), None, None
    else:
        if not TEM_MPC:
            raise RuntimeError("mpc_nucleo.c ainda não existe")
        tipo, pid = 1, _PID()
        dados, est = ctrl.dados(), ctrl.estado_inicial()
    nrec = LIB.simular(tipo, C.byref(pid), C.byref(dados) if dados is not None else None,
                       C.byref(est) if est is not None else None, C.byref(servo.c()), C.byref(planta.c()),
                       C.byref(teste.c()), ganho_servo, dt, gravar_cada, n, *ptr, C.byref(m))
    if nrec < 0:
        raise ValueError("atraso grande demais para a fila da simulação")
    r = Resultado(m.iae, m.desvio_max, m.dp_final, m.rms, m.frac_lim, m.alfa_p_max, m.frac_wmax, m.esforco,
                  bool(m.estavel))
    if gravar_cada:
        r.t, r.theta, r.alfa, r.u = (a[:nrec].copy() for a in arr)
    return r
