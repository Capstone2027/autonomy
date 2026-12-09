#!/usr/bin/env python3
"""Check the Lua bridge and the DSDL agree, byte for byte.   python3 tests/test_bus_layout.py"""
import os
import re
import struct
import subprocess
import sys

import dronecan
from dronecan.transport import bytes_from_bits

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
dronecan.load_dsdl(os.path.join(ROOT, "dsdl", "capstone"))
cap = dronecan.thirdparty.capstone
lua = open(os.path.join(ROOT, "lua", "capstone_bridge.lua")).read()
fmt = {m.group(1): m.group(2) for m in re.finditer(r'local FMT_(\w+)\s*=\s*"([^"]+)"', lua)}
# Lua string.pack -> Python struct
py = lambda f: f.replace("I8", "Q").replace("i4i4", "Q")   # Lua sends uint64 as two int32 halves

samples = {
    "DRONECMD": cap.DroneCmd(command=5, seq=200, param_m=3.5),
    "CHARGESTATUS": cap.ChargeStatus(docked=1, contacts_live=1, charging=0, fault_code=7),
    "CMDACK": cap.CmdAck(to_node=20, seq=9, result=1, reason=5),
    "LANDTARGET": cap.LandTarget(x_m=0.31, y_m=-0.2, z_m=4.0, yaw_rad=0.1, valid=1, num_tags=3, frame_age_ms=120),
    "DRONESTATE": cap.DroneState(mode=4, armed=1, battery_pct=77, precland_state=2, lat_e7=-353632620,
                                 lon_e7=1491652370, alt_m=12.5, rng_m=3.25, roll_rad=0.01, pitch_rad=-0.02,
                                 yaw_rad=1.5, volt_v=15.9, gps_time_us=1764800000123456),
}
ok = True
for name, msg in samples.items():
    enc = bytes(bytes_from_bits(msg._pack(tao=True)))
    vals = [getattr(msg, f.name) for f in msg._type.fields]
    ref = struct.pack(py(fmt[name]), *vals)
    good = enc == ref
    ok &= good
    print(f"{name:13s} {fmt[name]:18s} {len(enc):3d} bytes  {'OK' if good else 'MISMATCH'}")
r = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "gen_lua_ids.py"), "--check"])
print("signatures   ", "OK" if r.returncode == 0 else "STALE")
ok &= r.returncode == 0
sys.exit(0 if ok else 1)
