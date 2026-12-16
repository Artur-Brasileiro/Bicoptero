#pragma once
/* MPC de arfagem do bicóptero como controlador personalizado do ArduCopter (CC_TYPE = 3).
   Só a arfagem (CC_AXIS_MASK = 2): rolagem e guinada continuam com o PID do ArduPilot.
   O núcleo (AC_CustomControl_MPC_nucleo.cpp) é o mesmo arquivo de mpc/nucleo/mpc_nucleo.c do repositório Bicoptero;
   as matrizes vêm de mpc/projeto_mpc.py (AC_CustomControl_MPC_dados.h, um conjunto por servo suposto). */

#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_MPC_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>

#include "AC_CustomControl_Backend.h"
#include "AC_CustomControl_MPC_nucleo.h"

class AC_CustomControl_MPC : public AC_CustomControl_Backend {
public:
    AC_CustomControl_MPC(AC_CustomControl& frontend, AP_AHRS_View*& ahrs, AC_AttitudeControl*& att_control,
                         AP_MotorsMulticopter*& motors, float dt);

    Vector3f update() override;
    void reset(void) override;

    static const struct AP_Param::GroupInfo var_info[];

protected:
    const mpc_dados *dados() const;

    AP_Int8 _caso;       // qual conjunto de matrizes (servo suposto): ver AC_CustomControl_MPC_dados.h
    AP_Float _sinal;     // +1 se comando positivo de arfagem = nariz para cima

    mpc_estado _estado;
    int8_t _caso_ativo = -1;
    // tempo de cálculo (na placa: tempo real; no SITL o relógio é simulado e dá 0)
    uint32_t _us_max, _us_soma, _n, _ultimo_aviso_ms;
};

#endif  // AP_CUSTOMCONTROL_MPC_ENABLED
