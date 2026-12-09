#!/usr/bin/env bash
# ArduCopter SITL with our Lua bridge on a virtual CAN bus (VM).
#   bash sim/run_sitl_capstone.sh            # CAN on vcan0 (run sim/start_vcan.sh first; candump vcan0 works)
#   bash sim/run_sitl_capstone.sh mcast      # CAN over UDP multicast (Pi scripts use --iface mcast:0)
# Needs ArduPilot 4.7+ (master is fine) in ~/ardupilot.  Then, in other terminals:
#   python3 tests/test_bridge_sitl.py --iface vcan0
#   python3 onboard/precland.py --iface vcan0 --sim-pad 1.5 1.0     # + arm/takeoff (see docs/precision_landing.md)
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
RUN="$REPO/sim/sitl_run"
mkdir -p "$RUN/scripts"
cp "$REPO/lua/capstone_bridge.lua" "$RUN/scripts/"
CANTYPE=2; [ "$1" = "mcast" ] && CANTYPE=1
cat > "$RUN/capstone_sitl.parm" <<PARM
SCR_ENABLE 1
SCR_HEAP_SIZE 300000
CAN_P1_DRIVER 1
CAN_D1_PROTOCOL 1
CAN_D1_UC_NODE 10
SIM_CAN_TYPE1 $CANTYPE
RNGFND1_TYPE 100
RNGFND1_ORIENT 25
RNGFND1_MIN 0.1
RNGFND1_MAX 12
RTL_ALT 1500
RTL_ALT_FINAL 800
PARM
cd "$RUN"
exec ~/ardupilot/Tools/autotest/sim_vehicle.py -v ArduCopter --console --map -w \
    --use-dir="$RUN" --add-param-file="$RUN/capstone_sitl.parm"
