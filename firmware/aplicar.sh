#!/usr/bin/env bash
# Coloca o MPC de arfagem dentro de uma cópia do ArduPilot (testado no Copter-4.7.3) como CC_TYPE = 3.
# Uso: firmware/aplicar.sh /caminho/do/ardupilot   (depois: ./waf configure --board sitl && ./waf copter)
# Copia o núcleo de mpc/nucleo/ (mesmo código da simulação) e as matrizes geradas por mpc/gerar_firmware.py.
set -euo pipefail
AP="$1"
AQUI="$(cd "$(dirname "$0")" && pwd)"
RAIZ="$(dirname "$AQUI")"
CC="$AP/libraries/AC_CustomControl"
cp "$AQUI/AC_CustomControl_MPC/AC_CustomControl_MPC.h" "$AQUI/AC_CustomControl_MPC/AC_CustomControl_MPC.cpp" \
   "$AQUI/AC_CustomControl_MPC/AC_CustomControl_MPC_dados.h" "$CC/"
cp "$RAIZ/mpc/nucleo/mpc_nucleo.h" "$CC/AC_CustomControl_MPC_nucleo.h"
sed 's/#include "mpc_nucleo.h"/#include "AC_CustomControl_MPC_nucleo.h"/' "$RAIZ/mpc/nucleo/mpc_nucleo.c" > "$CC/AC_CustomControl_MPC_nucleo.cpp"
sed -i 's/#include "mpc_nucleo.h"/#include "AC_CustomControl_MPC_nucleo.h"/' "$CC/AC_CustomControl_MPC_dados.h"
python3 - "$CC" <<'PY'
import sys, re, os
cc = sys.argv[1]
def troca(arq, velho, novo):
    p = os.path.join(cc, arq); s = open(p).read()
    if novo in s:
        return
    assert velho in s, (arq, velho)
    open(p, "w").write(s.replace(velho, novo, 1))
troca("AC_CustomControl.h", "#define CUSTOMCONTROL_MAX_TYPES 2", "#define CUSTOMCONTROL_MAX_TYPES 3")
troca("AC_CustomControl.h", "        CONT_PID             = 2,\n", "        CONT_PID             = 2,\n        CONT_MPC             = 3,\n")
troca("AC_CustomControl.cpp", '#include "AC_CustomControl_PID.h"\n', '#include "AC_CustomControl_PID.h"\n#include "AC_CustomControl_MPC.h"\n')
troca("AC_CustomControl.cpp", "// @Values: 0:None, 1:Empty, 2:PID", "// @Values: 0:None, 1:Empty, 2:PID, 3:MPC")
troca("AC_CustomControl.cpp", '    AP_SUBGROUPVARPTR(_backend, "2_", 7, AC_CustomControl, _backend_var_info[1]),\n',
      '    AP_SUBGROUPVARPTR(_backend, "2_", 7, AC_CustomControl, _backend_var_info[1]),\n\n'
      '    // @Group: 3_\n    // @Path: AC_CustomControl_MPC.cpp\n'
      '    AP_SUBGROUPVARPTR(_backend, "3_", 8, AC_CustomControl, _backend_var_info[2]),\n')
troca("AC_CustomControl.cpp", "            _backend_var_info[get_type()] = AC_CustomControl_PID::var_info;\n            break;\n",
      "            _backend_var_info[get_type()] = AC_CustomControl_PID::var_info;\n            break;\n"
      "#if AP_CUSTOMCONTROL_MPC_ENABLED\n        case CustomControlType::CONT_MPC:\n"
      "            _backend = NEW_NOTHROW AC_CustomControl_MPC(*this, _ahrs, _att_control, _motors, _dt);\n"
      "            _backend_var_info[get_type()] = AC_CustomControl_MPC::var_info;\n            break;\n#endif\n")
troca("AC_CustomControl_config.h", "#ifndef AP_CUSTOMCONTROL_PID_ENABLED",
      "#ifndef AP_CUSTOMCONTROL_MPC_ENABLED\n#define AP_CUSTOMCONTROL_MPC_ENABLED AP_CUSTOMCONTROL_BACKEND_DEFAULT_ENABLED\n#endif\n\n#ifndef AP_CUSTOMCONTROL_PID_ENABLED")
print("ArduPilot preparado com o MPC (CC_TYPE = 3)")
PY
