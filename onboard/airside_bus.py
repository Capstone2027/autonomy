#!/usr/bin/env python3
"""Airside CAN bus for the Raspberry Pi (node 20): our DroneCAN messages, typed and in one place.

Every Pi script talks to the Cube and the power board through this module.

    from airside_bus import AirsideBus, Cmd
    bus = AirsideBus("can0")                 # real HAT;  "vcan0" for SITL in the VM;  "mcast:0" for SITL multicast
    bus.spin(1.0)                            # let DRONE_STATE arrive
    print(bus.state)                         # latest DroneState (or None)
    ok, reason = bus.command(Cmd.ARM)        # blocks until CmdAck (or timeout)
    bus.send_land_target(x, y, z, yaw, valid=True, num_tags=3)

Message IDs / layouts live in dsdl/capstone/*.uavcan.  Every field is byte-aligned so the Cube's
Lua bridge decodes them with string.unpack; tests/test_bus_layout.py checks both sides agree.

Run directly for a live bus monitor:
    python3 onboard/airside_bus.py --iface can0
"""
import argparse
import math
import os
import time

import dronecan

HERE = os.path.dirname(os.path.abspath(__file__))
DSDL_DIR = os.path.join(HERE, "..", "dsdl", "capstone")

NODE_CUBE, NODE_PI, NODE_POWER = 10, 20, 30
HEARTBEAT_S = 0.5            # Pi NodeStatus rate: the Cube's watchdog trips after 2 s of silence


class Cmd:
    ARM, DISARM, START_MISSION, RTL, PRECLAND, ABORT, LOITER, TAKEOFF, PRECLOITER = range(1, 10)
    NAMES = {1: "ARM", 2: "DISARM", 3: "START_MISSION", 4: "RTL", 5: "PRECLAND", 6: "ABORT", 7: "LOITER",
             8: "TAKEOFF", 9: "PRECLOITER"}


class Reason:
    NAMES = {0: "OK", 1: "CONTACTS_LIVE", 2: "NO_GPS", 3: "WRONG_STATE", 4: "ARMING_CHECK", 5: "NO_TARGET",
             6: "MODE_CHANGE_FAILED", 255: "TIMEOUT"}


class PL:  # precland_state in DroneState
    IDLE, ALIGNING, DESCENDING, BLIND, LANDED, LOST, FAILED, HOLDING = range(8)
    NAMES = ["IDLE", "ALIGNING", "DESCENDING", "BLIND", "LANDED", "LOST", "FAILED", "HOLDING"]


MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}

_loaded = False


def load_types():
    global _loaded
    if not _loaded:
        dronecan.load_dsdl(os.path.abspath(DSDL_DIR))
        _loaded = True
    return dronecan.thirdparty.capstone


class AirsideBus:
    def __init__(self, iface="can0", node_id=NODE_PI, bitrate=1000000):
        self.t = load_types()
        # mode OPERATIONAL + health OK: ArduPilot refuses to arm while any DroneCAN node on the bus
        # reports INITIALIZATION or unhealthy ("PreArm: DroneCAN: Node 20 unhealthy!")
        kw = {"node_id": node_id, "node_status_interval": HEARTBEAT_S,
              "mode": dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL}
        if not iface.startswith(("mcast:", "mavcan:", "slcan:", "/dev/")):
            kw["bitrate"] = bitrate
        self.node = dronecan.make_node(iface, **kw)
        self.state = None          # latest DroneState
        self.state_t = 0.0
        self.charge = None         # latest ChargeStatus
        self.charge_t = 0.0
        self.cube_seen_t = 0.0
        self._seq = int.from_bytes(os.urandom(1), "little")   # random start: no seq clash after restarts
        self._acks = {}
        self._listeners = []
        self.node.add_handler(self.t.DroneState, self._on_state)
        self.node.add_handler(self.t.ChargeStatus, self._on_charge)
        self.node.add_handler(self.t.CmdAck, self._on_ack)

    # ---------- receive ----------
    def _on_state(self, e):
        self.state, self.state_t = e.message, time.monotonic()
        self.cube_seen_t = self.state_t
        for f in self._listeners:
            f(e.message)

    def _on_charge(self, e):
        self.charge, self.charge_t = e.message, time.monotonic()

    def _on_ack(self, e):
        m = e.message
        if m.to_node == self.node.node_id:           # acks are broadcast: only ours
            self._acks[m.seq] = (m.result, m.reason)

    def on_state(self, fn):
        """Call fn(DroneState) on every DRONE_STATE (10 Hz)."""
        self._listeners.append(fn)

    def spin(self, seconds=0.0):
        self.node.spin(seconds)

    def cube_alive(self, max_age=1.0):
        return time.monotonic() - self.cube_seen_t < max_age

    # ---------- send ----------
    def command(self, cmd, param_m=0.0, timeout=1.5, retries=2):
        """Send DroneCmd, wait for the matching CmdAck.  Returns (ok: bool, reason_name: str)."""
        for _ in range(retries + 1):
            self._seq = (self._seq + 1) & 0xFF
            seq = self._seq
            self.node.broadcast(self.t.DroneCmd(command=cmd, seq=seq, param_m=float(param_m)))
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                self.node.spin(0.02)
                if seq in self._acks:
                    result, reason = self._acks.pop(seq)
                    return result == 0, Reason.NAMES.get(reason, str(reason))
        return False, "TIMEOUT"

    def send_land_target(self, x_m, y_m, z_m, yaw_rad, valid=True, num_tags=0, frame_age_ms=0):
        self.node.broadcast(self.t.LandTarget(x_m=float(x_m), y_m=float(y_m), z_m=float(z_m), yaw_rad=float(yaw_rad),
                                              valid=1 if valid else 0, num_tags=int(num_tags),
                                              frame_age_ms=int(max(0, min(65535, frame_age_ms)))))

    def send_no_target(self):
        self.send_land_target(0, 0, 0, 0, valid=False)

    def charge_command(self, start):
        self._seq = (self._seq + 1) & 0xFF
        self.node.broadcast(self.t.ChargeCmd(command=1 if start else 2, seq=self._seq))

    def close(self):
        self.node.close()


def describe_state(s):
    return (f"{MODES.get(s.mode, s.mode):9s} armed={s.armed} alt={s.alt_m:6.2f} rng={s.rng_m:5.2f} "
            f"yaw={math.degrees(s.yaw_rad):6.1f} batt={s.battery_pct}% {s.volt_v:5.2f}V "
            f"PL={PL.NAMES[s.precland_state] if s.precland_state < 8 else s.precland_state}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Monitor the airside bus")
    ap.add_argument("--iface", default="can0")
    ap.add_argument("--node-id", type=int, default=NODE_PI)
    a = ap.parse_args()
    bus = AirsideBus(a.iface, a.node_id)
    last = 0
    print(f"listening on {a.iface} as node {a.node_id} (Ctrl+C to stop)")
    while True:
        bus.spin(0.1)
        if time.monotonic() - last > 1:
            last = time.monotonic()
            st = describe_state(bus.state) if bus.state and bus.cube_alive() else "no DRONE_STATE from Cube"
            ch = (f"docked={bus.charge.docked} live={bus.charge.contacts_live}" if bus.charge and
                  time.monotonic() - bus.charge_t < 3 else "no CHARGE_STATUS")
            print(f"{st} | {ch}")
