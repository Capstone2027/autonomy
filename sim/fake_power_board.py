#!/usr/bin/env python3
"""Fake dock power board (node 30) for bench and SITL tests.

    python3 sim/fake_power_board.py --iface vcan0              # docked, contacts live (Cube refuses ARM)
    python3 sim/fake_power_board.py --iface vcan0 --undocked   # contacts off (ARM allowed)

Sends CHARGE_STATUS at 1 Hz and obeys CHARGE_CMD (STOP turns contacts off; START refused unless docked).
Reports NodeStatus OPERATIONAL/OK: ArduPilot blocks arming while any DroneCAN node is unhealthy or
still initialising -- the real power board firmware must do the same.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "onboard"))
from airside_bus import NODE_POWER, AirsideBus  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--iface", default="vcan0")
ap.add_argument("--undocked", action="store_true")
a = ap.parse_args()

bus = AirsideBus(a.iface, node_id=NODE_POWER)
st = {"docked": 0 if a.undocked else 1, "live": 0 if a.undocked else 1}


def on_cmd(e):
    m = e.message
    if m.command == 2:
        st["live"] = 0
        print("STOP -> contacts off")
    elif m.command == 1:
        if st["docked"]:
            st["live"] = 1
            print("START -> contacts live")
        else:
            print("START refused: not docked")


bus.node.add_handler(bus.t.ChargeCmd, on_cmd)
print(f"power board on {a.iface}: docked={st['docked']} contacts_live={st['live']}")
while True:
    bus.node.broadcast(bus.t.ChargeStatus(docked=st["docked"], contacts_live=st["live"],
                                          charging=st["live"], fault_code=0))
    bus.spin(1.0)
