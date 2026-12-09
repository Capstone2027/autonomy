#!/usr/bin/env python3
"""Bench check of the real Cube Orange+ over USB (PROPS OFF).

    python3 tests/cube_bench.py                       # Pi: /dev/ttyACM0, Mac: pass --port
    python3 tests/cube_bench.py --port /dev/tty.usbmodem*1
    python3 tests/cube_bench.py --arm                 # also does a 5 s props-off arm test
    python3 tests/cube_bench.py --port udp:127.0.0.1:14550   # against SITL

Checks: heartbeat, firmware version (needs ArduCopter 4.7+ for DroneCAN_Handle in Lua),
our key params, GPS fix, rangefinder reading, battery voltage, Lua scripts running.
Exit code 0 = everything PASS.
"""
import argparse
import sys
import time

from pymavlink import mavutil

# param: (expected, note). None = just print the value.
EXPECTED = {
    "SCR_ENABLE": (1, "Lua scripting on (reboot after changing)"),
    "CAN_P2_DRIVER": (1, "CAN 2 port uses driver 1"),
    "CAN_D1_PROTOCOL": (1, "driver 1 speaks DroneCAN"),
    "CAN_P2_BITRATE": (1000000, "1 Mbps -- must match Pi can0 + power board"),
    "CAN_D1_UC_NODE": (10, "Cube node id"),
    "SERIAL4_PROTOCOL": (5, "GPS on GPS 2 port"),
    "GPS1_TYPE": (1, "auto"),
    "SERIAL2_PROTOCOL": (9, "TELEM 2 = rangefinder (TFmini-S)"),
    "RNGFND1_TYPE": (20, "Benewake serial (TFmini-S)"),
    "RNGFND1_ORIENT": (25, "pointing down"),
    "BATT_MONITOR": (4, "analog V + I (PM02)"),
    "BRD_SAFETY_DEFLT": (0, "no safety switch fitted"),
    "SCR_HEAP_SIZE": (None, "300000 recommended for the bridge"),
    "RTL_ALT_FINAL": (800, "RTL hovers 8 m over the dock for precision landing"),
    "CAPS_WD_TIME": (None, "Lua bridge loaded? (param exists only when capstone_bridge.lua runs)"),
    "BATT_LOW_VOLT": (14.0, "4S: 3.5 V/cell -> RTL"),
    "BATT_CRT_VOLT": (13.2, "4S: 3.3 V/cell -> land"),
    "BATT_CAPACITY": (8400, "4S2P, 8.4 Ah"),
    "BATT_VOLT_MULT": (None, "calibrate against a multimeter"),
    "BATT_AMP_PERVLT": (None, "calibrate against a clamp meter / charger"),
}

results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def get_param(m, name, timeout=3):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg and msg.param_id.rstrip("\x00") == name:
            return msg.param_value
    return None


def wait(m, mtype, timeout=5):
    return m.recv_match(type=mtype, blocking=True, timeout=timeout)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--arm", action="store_true", help="props-off arm/disarm test")
    a = ap.parse_args()

    print(f"connecting to {a.port} ...")
    m = mavutil.mavlink_connection(a.port, baud=a.baud, source_system=250)
    hb = m.wait_heartbeat(timeout=10)
    if not hb:
        sys.exit("FAIL: no heartbeat (wrong port? USB cable data-capable? Mission Planner holding the port?)")
    check("heartbeat", True, f"sys {m.target_system} type {hb.type} autopilot {hb.autopilot}")

    # firmware version
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                            mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
    v = wait(m, "AUTOPILOT_VERSION")
    if v:
        sw = v.flight_sw_version
        maj, mnr, pat = sw >> 24 & 0xFF, sw >> 16 & 0xFF, sw >> 8 & 0xFF
        check("firmware >= 4.7", (maj, mnr) >= (4, 7), f"ArduPilot {maj}.{mnr}.{pat} (Lua DroneCAN_Handle needs 4.7+)")
    else:
        check("firmware version", False, "no AUTOPILOT_VERSION reply")

    print("\nparameters:")
    for name, (want, note) in EXPECTED.items():
        val = get_param(m, name)
        if val is None:
            check(name, False, f"not found ({note})")
        elif want is None:
            print(f"  [INFO] {name} = {val:g}  ({note})")
        else:
            check(name, abs(val - want) < 0.05, f"{val:g} (want {want}) -- {note}")

    print("\nsensors (give it 10 s):")
    t0, gps, rng, bat = time.time(), None, None, None
    while time.time() - t0 < 10 and not (gps and rng and bat):
        msg = m.recv_match(type=["GPS_RAW_INT", "DISTANCE_SENSOR", "RANGEFINDER", "SYS_STATUS"],
                           blocking=True, timeout=1)
        if not msg:
            continue
        t = msg.get_type()
        if t == "GPS_RAW_INT":
            gps = msg
        elif t in ("DISTANCE_SENSOR", "RANGEFINDER"):
            rng = msg
        elif t == "SYS_STATUS":
            bat = msg
    check("GPS", bool(gps) and gps.fix_type >= 3,
          f"fix {gps.fix_type if gps else '-'} sats {gps.satellites_visible if gps else '-'} (needs sky view)")
    if rng is None:
        check("rangefinder", False, "no DISTANCE_SENSOR (TFmini-S on TELEM 2? TX->RX crossed? 5 V power?)")
    else:
        d = rng.current_distance / 100 if rng.get_type() == "DISTANCE_SENSOR" else rng.distance
        check("rangefinder", 0.1 <= d <= 12, f"{d:.2f} m (hold a hand 30 cm under it, should change)")
    if bat:
        check("battery voltage", bat.voltage_battery > 1000, f"{bat.voltage_battery / 1000:.2f} V "
              "(compare with multimeter; on USB only this reads ~0)")

    print("\nstatus text (scripts announce themselves here):")
    t0 = time.time()
    while time.time() - t0 < 3:
        st = m.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
        if st:
            print("   ", st.text)

    if a.arm:
        print("\n*** ARM TEST: motors WILL spin at idle. ***")
        if input("Type PROPS OFF to continue: ").strip() != "PROPS OFF":
            sys.exit("aborted")
        m.set_mode("STABILIZE")
        m.arducopter_arm()
        try:
            m.motors_armed_wait()
            check("arm", True, "armed -- motors should spin at idle")
            time.sleep(5)
        finally:
            m.arducopter_disarm()
            m.motors_disarmed_wait()
            print("  disarmed")

    print(f"\n{sum(results)}/{len(results)} checks passed")
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
