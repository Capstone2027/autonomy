#!/usr/bin/env python3
"""SITL helper: arm and take off to 8 m through the Lua bridge (as the Pi would), then exit.
    python3 sim/takeoff_for_precland.py --iface vcan0"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "onboard"))
from airside_bus import AirsideBus, Cmd  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--iface", default="vcan0")
ap.add_argument("--alt", type=float, default=8)
a = ap.parse_args()
b = AirsideBus(a.iface, node_id=22)
print("waiting for GPS ...", flush=True)
while b.state is None or b.state.gps_time_us == 0:
    b.spin(0.2)
b.spin(8)
for _ in range(30):
    ok, why = b.command(Cmd.ARM)
    print("ARM", why, flush=True)
    if ok:
        break
    b.spin(2)
ok, why = b.command(Cmd.TAKEOFF, a.alt)
print("TAKEOFF", why, flush=True)
import time  # noqa: E402
t0 = time.monotonic()
while b.state.alt_m < a.alt - 0.5 and b.state.precland_state == 0 and time.monotonic() - t0 < 60:
    b.spin(0.2)
print(f"at {b.state.alt_m:.1f} m", flush=True)
os._exit(0)
