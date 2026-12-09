#!/usr/bin/env python3
"""End-to-end test of lua/capstone_bridge.lua in ArduPilot SITL, with this script playing the Pi.

    # terminal 1 (VM): SITL with the bridge   (see docs/precision_landing.md, "Run it in SITL")
    # terminal 2:
    python3 tests/test_bridge_sitl.py --iface mcast:0          # SITL multicast CAN (default)
    python3 tests/test_bridge_sitl.py --iface vcan0            # SITL with SIM_CAN_TYPE1=2

Checks, in order:  DRONE_STATE arrives -> ARM refused while dock contacts live -> ARM ok ->
TAKEOFF 10 m -> LOITER -> Pi goes silent -> Cube's watchdog switches to RTL.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "onboard"))
from airside_bus import AirsideBus, Cmd, MODES, describe_state  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    return ok


def wait(bus, cond, timeout, step=0.1):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        bus.spin(step)
        if bus.state is not None and cond(bus.state):
            return True
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="mcast:0")
    ap.add_argument("--mav", help="optional MAVLink link to print CAPS messages, e.g. tcp:127.0.0.1:5762")
    a = ap.parse_args()
    bus = AirsideBus(a.iface)
    power = AirsideBus(a.iface, node_id=30)            # fake power board on the same bus
    mav = None
    if a.mav:
        from pymavlink import mavutil
        mav = mavutil.mavlink_connection(a.mav, source_system=254)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            bus.spin(0.05)
            power.spin(0)
            if mav:
                m = mav.recv_match(type="STATUSTEXT", blocking=False)
                if m and m.text.startswith("CAPS"):
                    print("     cube:", m.text, flush=True)

    print("1. DRONE_STATE from the Cube")
    ok = wait(bus, lambda s: True, 20)
    check("DRONE_STATE received", ok, describe_state(bus.state) if ok else "")
    if not ok:
        sys.exit(1)

    print("2. waiting for GPS (up to 60 s)")
    check("GPS time in DRONE_STATE", wait(bus, lambda s: s.gps_time_us > 0 and s.lat_e7 != 0, 60),
          f"gps_time_us={bus.state.gps_time_us}")
    pump(5)                                             # let EKF settle for arming checks

    print("3. arming interlock")
    for _ in range(5):
        power.node.broadcast(power.t.ChargeStatus(docked=1, contacts_live=1, charging=1, fault_code=0))
        pump(0.2)
    ok_arm, reason = bus.command(Cmd.ARM)
    check("ARM refused while contacts live", not ok_arm and reason == "CONTACTS_LIVE", reason)
    for _ in range(5):
        power.node.broadcast(power.t.ChargeStatus(docked=1, contacts_live=0, charging=0, fault_code=0))
        pump(0.2)

    print("4. arm + takeoff")
    for attempt in range(20):
        ok_arm, reason = bus.command(Cmd.ARM)
        if ok_arm:
            break
        pump(2)
    check("ARM accepted", ok_arm, reason)
    ok_to, reason = bus.command(Cmd.TAKEOFF, 10)
    check("TAKEOFF accepted", ok_to, reason)
    check("climbed to ~10 m", wait(bus, lambda s: s.alt_m > 9.0, 40), f"alt={bus.state.alt_m:.1f}")
    s = bus.state
    agree = wait(bus, lambda s: s.rng_m > 0 and abs(s.rng_m - s.alt_m) < 0.2 * s.alt_m + 0.3, 5)  # let the climb settle
    s = bus.state
    check("LiDAR reading in DRONE_STATE", agree, f"rng={s.rng_m:.2f} alt={s.alt_m:.2f}")

    print("5. LOITER")
    ok_l, reason = bus.command(Cmd.LOITER)
    check("LOITER accepted", ok_l and wait(bus, lambda s: s.mode == 5, 3), MODES.get(bus.state.mode))

    print("6. Pi goes silent -> watchdog")
    bus.node.close()                                    # stop all Pi traffic (NodeStatus included)
    t0 = time.monotonic()
    watcher = AirsideBus(a.iface, node_id=21)           # listen only, as a different node
    ok_wd = wait(watcher, lambda s: s.mode == 6, 6)
    check("Cube switched to RTL", ok_wd, f"after {time.monotonic() - t0:.1f} s")
    print(f"\n{sum(results)}/{len(results)} passed")
    os._exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
