"""Voa o bicóptero v4 no SITL do ArduPilot (ArduCopter 4.7.3) com a física de sitl/fisica_v4.py.

Uso: python3 sitl/voar_v4.py CASO [yaw_flte=0] [qual=nosso|padrao|comparacao] [pas=2] [mpc=0|1] [mpc_caso=CASO]
CASO: "5 ms", "10 ms", "20 ms", "30 ms", "40 ms" ou "literatura 30 ms + τ 33 ms" (atraso e τ do servo, como em
cad/v4/conferir_v4.js). Os ganhos "nosso" são os do nosso ajuste para esse caso: arfagem da gangorra
(cad/v4/conferir_v4.json, I = P) e rolagem + guinada do ajuste conjunto (cad/v4/ajuste_rg_v4.json).
Saída: sitl/saida/<nome>/ com fisica.csv (estado verdadeiro, 300 Hz), voo.json (mensagens) e os registros.

Roteiro do voo: arma em GUIDED, decola a 5 m, passa para ALT_HOLD (como um piloto) e faz, com 6 s de pairado entre
cada um: rajadas de 0,02 N·m por 1,5 s em arfagem, rolagem e guinada (as mesmas das nossas simulações); degraus de
10° de arfagem e de rolagem no manche (2 s); 30°/s de guinada (2 s); 20 s de turbulência (0,01 N·m RMS, até 2 Hz);
pousa em LAND.

qual=comparacao: arfagem com o PID reajustado pelas regras R1–R3 de mpc/comparar.py (mpc/resultados/comparacao_v4.json),
rolagem e guinada iguais às do "nosso". mpc=1: o MPC de arfagem (CC_TYPE = 3, firmware com firmware/aplicar.sh) é
ligado pelo canal 7 do rádio (função 109) logo depois de entrar em ALT_HOLD, antes do pairado e de todos os testes;
mpc_caso escolhe o servo que o MPC supõe (padrão: o próprio CASO).
"""
import json, os, shutil, signal, socket, subprocess, sys, time
from pymavlink import mavutil

RAIZ = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
AP = os.environ.get("ARDUPILOT", "/home/claude/ardupilot")
SERVO = {"5 ms": (0.020, 0.005), "10 ms": (0.020, 0.010), "20 ms": (0.020, 0.020), "30 ms": (0.020, 0.030),
         "40 ms": (0.020, 0.040), "literatura 30 ms + τ 33 ms": (0.033, 0.030)}
# números dos modos do Copter: o bicóptero se anuncia como VTOL e o pymavlink usaria a tabela do Plane
MODO = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LAND": 9}
PADRAO = {"ATC_ANG_RLL_P": 4.5, "ATC_ANG_PIT_P": 4.5, "ATC_ANG_YAW_P": 4.5,
          "ATC_RAT_RLL_P": 0.135, "ATC_RAT_RLL_I": 0.135, "ATC_RAT_RLL_D": 0.0036,
          "ATC_RAT_PIT_P": 0.135, "ATC_RAT_PIT_I": 0.135, "ATC_RAT_PIT_D": 0.0036,
          "ATC_RAT_YAW_P": 0.18, "ATC_RAT_YAW_I": 0.018, "ATC_RAT_YAW_D": 0.0}


def ganhos(caso, qual):
    if qual == "padrao":
        return dict(PADRAO)
    g = json.load(open(os.path.join(RAIZ, "cad/v4/conferir_v4.json")))["v4"]["melhor_IAE_grade_ampliada"][caso]
    rg = json.load(open(os.path.join(RAIZ, "cad/v4/ajuste_rg_v4.json")))["v4"]["casos"][caso]["ganhos"]
    out = {"ATC_ANG_PIT_P": g["Kang"], "ATC_RAT_PIT_P": g["Kp"], "ATC_RAT_PIT_I": g["Kp"], "ATC_RAT_PIT_D": g["Kd"]}
    if qual == "comparacao":
        pc = json.load(open(os.path.join(RAIZ, "mpc/resultados/comparacao_v4.json")))["casos"][caso]["pid"]["parametros"]
        out = {"ATC_ANG_PIT_P": pc["Kang"], "ATC_RAT_PIT_P": pc["Kp"], "ATC_RAT_PIT_I": pc.get("Ki", pc["Kp"]),
               "ATC_RAT_PIT_D": pc["Kd"]}
    for eixo, nome in (("r", "RLL"), ("y", "YAW")):
        k = rg[eixo]
        out.update({f"ATC_ANG_{nome}_P": k["Kang"], f"ATC_RAT_{nome}_P": k["Kp"], f"ATC_RAT_{nome}_I": k["Ki"],
                    f"ATC_RAT_{nome}_D": k["Kd"]})
    return out


def main(caso, yaw_flte=0.0, qual="nosso", pas=2, nome=None, ganhos_de="", mpc=0, mpc_caso="", cc3_caso=-1):
    tau, atraso = SERVO[caso]
    nome = nome or f"{caso.split()[0]}_{qual}_flte{yaw_flte:g}_{pas}pas" + (f"_ganhos{ganhos_de.split()[0]}" if ganhos_de else "") \
        + (f"_mpc{(mpc_caso or caso).split()[0]}" if mpc else "") + (f"_cc{cc3_caso}" if cc3_caso >= 0 else "")
    pasta = os.path.join(RAIZ, "sitl", "saida", nome)
    shutil.rmtree(pasta, ignore_errors=True)
    os.makedirs(pasta)
    g = ganhos(ganhos_de or caso, qual)
    g["ATC_RAT_YAW_FLTE"] = yaw_flte
    if mpc:
        g.update({"CC_TYPE": 3, "CC_AXIS_MASK": 2, "RC7_OPTION": 109,
                  "CC3_CASO": cc3_caso if cc3_caso >= 0 else list(SERVO).index(mpc_caso or caso)})
    with open(os.path.join(pasta, "caso.parm"), "w") as f:
        for k, v in g.items():
            f.write(f"{k} {v:.6g}\n")
    fis = subprocess.Popen([sys.executable, os.path.join(RAIZ, "sitl", "fisica_v4.py"), f"atraso={atraso}",
                            f"tau={tau}", f"pas={pas}", f"log={os.path.join(pasta, 'fisica.csv')}"],
                           stdout=open(os.path.join(pasta, "fisica.out"), "w"), stderr=subprocess.STDOUT)
    time.sleep(1.0)
    sitl = subprocess.Popen([os.path.join(AP, "build/sitl/bin/arducopter"), "--model", "JSON", "--speedup", "8",
                             "-w", "-I0", "--home", "-18.9186,-48.2772,870,0",
                             "--defaults", os.path.join(RAIZ, "sitl/v4_base.parm") + "," + os.path.join(pasta, "caso.parm")],
                            cwd=pasta, stdout=open(os.path.join(pasta, "sitl.out"), "w"), stderr=subprocess.STDOUT)
    ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    texto, eventos = [], []
    estado = {"t": 0.0, "alt": 0.0, "armado": False}

    def manda(msg):
        ctl.sendto(json.dumps(msg).encode(), ("127.0.0.1", 9010))

    try:
        m = None
        for _ in range(60):
            try:
                m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
                break
            except Exception:
                time.sleep(0.5)
        m.wait_heartbeat(timeout=60)
        m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
        rc = [1500, 1500, 1000, 1500, 0, 0, 1000 if mpc else 0, 0]

        def bombear(seg):
            t0 = estado["t"]
            fim_parede = time.time() + max(60, seg * 3)
            ultimo_rc = 0.0
            while estado["t"] - t0 < seg and time.time() < fim_parede:
                if time.time() - ultimo_rc > 0.05:
                    m.mav.rc_channels_override_send(m.target_system, m.target_component, *rc)
                    ultimo_rc = time.time()
                msg = m.recv_match(blocking=True, timeout=0.5)
                if msg is None:
                    continue
                tp = msg.get_type()
                if hasattr(msg, "time_boot_ms"):
                    estado["t"] = max(estado["t"], msg.time_boot_ms / 1000.0)
                if tp == "GLOBAL_POSITION_INT":
                    estado["alt"] = msg.relative_alt / 1000.0
                elif tp == "HEARTBEAT" and msg.get_srcSystem() == m.target_system:
                    estado["armado"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif tp == "STATUSTEXT":
                    texto.append([round(estado["t"], 2), msg.text])

        def evento(nome_ev):
            eventos.append([round(estado["t"], 2), nome_ev])
            manda({"marca": nome_ev})

        bombear(5)
        # armar (espera o EKF e o GPS)
        for _ in range(40):
            m.set_mode(MODO["GUIDED"])
            bombear(1)
            m.arducopter_arm()
            bombear(3)
            if estado["armado"]:
                break
        if not estado["armado"]:
            raise RuntimeError("não armou: " + "; ".join(t for _, t in texto[-5:]))
        evento("decolagem")
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                0, 0, 0, 0, 0, 0, 0, 5.0)
        for _ in range(30):
            bombear(1)
            if estado["alt"] > 4.6:
                break
        if estado["alt"] < 4.0:
            raise RuntimeError(f"não decolou (altura {estado['alt']:.1f} m)")
        bombear(4)
        rc[2] = 1500
        m.set_mode(MODO["ALT_HOLD"])
        if mpc:
            bombear(4)
            evento("mpc_ligado")
            rc[6] = 2000
            bombear(4)
        else:
            bombear(8)
        evento("pairado")
        bombear(6)
        for eixo, nm in ((1, "rajada_arfagem"), (0, "rajada_rolagem"), (2, "rajada_guinada")):
            tq = [0.0, 0.0, 0.0]
            tq[eixo] = 0.02
            evento(nm)
            manda({"torque": tq, "dur": 1.5})
            bombear(6)
        for ch, nm, val in ((1, "degrau_arfagem", 1667), (0, "degrau_rolagem", 1667), (3, "degrau_guinada", 1700)):
            evento(nm)
            rc[ch] = val
            bombear(2)
            rc[ch] = 1500
            evento(nm + "_volta")
            bombear(5)
        evento("turbulencia")
        manda({"turb": 0.01, "seed": 1})
        bombear(20)
        manda({"turb": 0.0})
        evento("pouso")
        m.set_mode(MODO["LAND"])
        for _ in range(40):
            bombear(1)
            if not estado["armado"]:
                break
        evento("fim")
        bombear(1)
        ok = True
    except Exception as e:
        texto.append([round(estado["t"], 2), "ERRO DO ROTEIRO: " + repr(e)])
        ok = False
    finally:
        sitl.send_signal(signal.SIGINT)
        time.sleep(1.0)
        sitl.kill()
        fis.kill()
    json.dump({"caso": caso, "ganhos": qual, "mpc": bool(mpc), "mpc_caso": (mpc_caso or caso) if mpc else None, "ganhos_do_caso": ganhos_de or caso, "yaw_flte": yaw_flte, "pas": pas, "ganhos_usados": g,
               "servo": {"tau_s": tau, "atraso_s": atraso}, "roteiro_ok": ok, "eventos": eventos,
               "statustext": texto}, open(os.path.join(pasta, "voo.json"), "w"), ensure_ascii=False, indent=1)
    print(nome, "ok" if ok else "FALHOU", len(eventos), "eventos;", "; ".join(t for _, t in texto[-3:]))
    return pasta


if __name__ == "__main__":
    a = dict(yaw_flte=0.0, qual="nosso", pas=2, ganhos_de="", mpc=0, mpc_caso="", cc3_caso=-1)
    caso = sys.argv[1]
    for arg in sys.argv[2:]:
        k, v = arg.split("=")
        a[k] = type(a[k])(v) if k not in ("qual", "ganhos_de", "mpc_caso") else v
    main(caso, **a)
