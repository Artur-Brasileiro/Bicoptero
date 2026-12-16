#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_MPC_ENABLED

#include "AC_CustomControl_MPC.h"
#include "AC_CustomControl_MPC_dados.h"
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>

// parâmetros (grupo CC3_)
const AP_Param::GroupInfo AC_CustomControl_MPC::var_info[] = {
    // @Param: CASO
    // @DisplayName: MPC: servo suposto
    // @Description: Conjunto de matrizes do MPC, um por atraso de servo suposto (ver AC_CustomControl_MPC_dados.h)
    // @User: Advanced
    AP_GROUPINFO("CASO", 1, AC_CustomControl_MPC, _caso, 2),

    // @Param: SINAL
    // @DisplayName: MPC: sinal da saída de arfagem
    // @Description: +1 quando comando positivo de arfagem levanta o nariz
    // @User: Advanced
    AP_GROUPINFO("SINAL", 2, AC_CustomControl_MPC, _sinal, 1.0f),

    AP_GROUPEND
};

AC_CustomControl_MPC::AC_CustomControl_MPC(AC_CustomControl& frontend, AP_AHRS_View*& ahrs,
                                           AC_AttitudeControl*& att_control, AP_MotorsMulticopter*& motors, float dt) :
    AC_CustomControl_Backend(frontend, ahrs, att_control, motors, dt)
{
    AP_Param::setup_object_defaults(this, var_info);
    _us_max = _us_soma = _n = _ultimo_aviso_ms = 0;
}

const mpc_dados *AC_CustomControl_MPC::dados() const
{
    const int c = constrain_int16(_caso.get(), 0, MPC_N_CASOS - 1);
    return MPC_CASOS[c];
}

Vector3f AC_CustomControl_MPC::update(void)
{
    switch (_motors->get_spool_state()) {
        case AP_Motors::SpoolState::SHUT_DOWN:
        case AP_Motors::SpoolState::GROUND_IDLE:
            reset();
            break;
        case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        case AP_Motors::SpoolState::SPOOLING_UP:
        case AP_Motors::SpoolState::SPOOLING_DOWN:
            break;
    }
    if (_caso_ativo != _caso.get()) {
        reset();
    }

    Quaternion att_corpo;
    _ahrs->get_quat_body_to_ned(att_corpo);
    const Quaternion att_alvo = _att_control->get_attitude_target_quat();
    const float med[MPC_NY] = { att_corpo.get_euler_pitch(), _ahrs->get_gyro_latest().y };
    const float ref = att_alvo.get_euler_pitch();

    // tempo de cálculo: na placa é o tempo real; no SITL o relógio é simulado e não anda durante a conta (dá 0)
    const uint32_t t0 = AP_HAL::micros();
    const float u = mpc_passo(dados(), &_estado, med, ref);       // inclinação do servo (rad), nariz para cima > 0
    const uint32_t dt_us = AP_HAL::micros() - t0;
    _us_max = MAX(_us_max, dt_us); _us_soma += dt_us; _n++;
    const uint32_t agora = AP_HAL::millis();
    if (agora - _ultimo_aviso_ms > 5000 && _n > 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "MPC: %u us medio, %u us max", (unsigned)(_us_soma / _n), (unsigned)_us_max);
        _ultimo_aviso_ms = agora;
        _us_max = _us_soma = _n = 0;
    }

    // registro para comparar com o PID: ângulo, alvo, comando, perturbação estimada
    AP::logger().WriteStreaming("MPC", "TimeUS,Th,Ref,U,D", "Qffff",
                                AP_HAL::micros64(), med[0], ref, u, _estado.xo[MPC_D]);

    // o misturador do bicóptero leva a arfagem ±1 para ±(curso do servo) = ±25°
    const float pitch = constrain_float(_sinal * u / dados()->umax, -1.0f, 1.0f);
    return Vector3f{_motors->get_roll(), pitch, _motors->get_yaw()};
}

// partida sem salto: o MPC começa com o servo onde o PID o deixou
void AC_CustomControl_MPC::reset(void)
{
    Quaternion att_corpo;
    _ahrs->get_quat_body_to_ned(att_corpo);
    const mpc_dados *d = dados();
    const float u0 = _sinal * _motors->get_pitch() * d->umax;
    mpc_iniciar(d, &_estado, att_corpo.get_euler_pitch(), _ahrs->get_gyro_latest().y, u0);
    _caso_ativo = _caso.get();
}

#endif  // AP_CUSTOMCONTROL_MPC_ENABLED
