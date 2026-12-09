#!/usr/bin/env python3
"""Pi side of precision landing: find the pad, stream LandTarget, hand the descent to the Cube, watch it land.

    # real drone (camera + CAN HAT):
    python3 onboard/precland.py --iface can0 --calib config/camera_calibration.yaml
    # ArduPilot SITL in the VM (camera images rendered from the simulated drone's pose):
    python3 onboard/precland.py --iface mcast:0 --sim-pad 1.5 1.0
    # M2 precision loiter: hold over the pad at 3 m for 30 s, report how tightly, then normal LOITER
    python3 onboard/precland.py --iface can0 --calib config/camera_calibration.yaml --loiter 3 --hold 30

Sequence (the Cube's Lua bridge does the flying; see docs/precision_landing.md):
  1. wait for DRONE_STATE, armed and flying
  2. --rtl: send RTL, the Cube flies home and hovers at RTL_ALT_FINAL_M (8 m) over the dock
  3. stream LandTarget every camera frame (valid or not) -- the Cube needs the stream to accept PRECLAND
  4. pad seen in 5 frames in a row -> send PRECLAND
  5. follow precland_state: ALIGNING -> DESCENDING -> BLIND (LAND mode) -> LANDED   (or LOST -> FAILED -> RTL)
  Ctrl+C at any time sends ABORT (Cube holds position in LOITER).
Logs every frame to logs/precland_<time>.csv.
"""
import argparse
import csv
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from airside_bus import PL, AirsideBus, Cmd, MODES  # noqa: E402
from tag_localizer import PadLocalizer, guess_K, load_calib  # noqa: E402

EARTH_R = 6378137.0


class PiCamera:
    def __init__(self, a):
        from picamera2 import Picamera2
        from libcamera import controls
        self.w, self.h = a.width, a.height
        self.cam = Picamera2()
        cfg = self.cam.create_video_configuration(main={"size": (1280, 720), "format": "YUV420"},
                                                  lores={"size": (a.width, a.height), "format": "YUV420"},
                                                  sensor={"output_size": (2304, 1296)}, buffer_count=3)
        self.cam.configure(cfg)
        self.cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": a.lens, "FrameRate": 15})
        self.cam.start()

    def grab(self, state):
        return self.cam.capture_array("lores")[:self.h, :self.w]


class SimCamera:
    """Renders what the down camera would see, from the SITL drone pose in DRONE_STATE."""

    def __init__(self, a, home_lat_e7, home_lon_e7):
        sys.path.insert(0, os.path.join(HERE, "..", "sim"))
        import numpy as np
        import precland_sim as S
        self.S, self.np = S, np
        S.set_lens(a.hfov)
        self.pad, self.ground = S.make_textures(0)
        self.rng = np.random.default_rng(0)
        self.home = (home_lat_e7 * 1e-7, home_lon_e7 * 1e-7)
        self.pad_ne = tuple(a.sim_pad)            # pad offset from home (m north, m east)

    def drone_rel_pad(self, s):
        dn = math.radians(s.lat_e7 * 1e-7 - self.home[0]) * EARTH_R
        de = math.radians(s.lon_e7 * 1e-7 - self.home[1]) * EARTH_R * math.cos(math.radians(self.home[0]))
        return dn - self.pad_ne[0], de - self.pad_ne[1]

    def grab(self, s):
        if s is None:
            return None
        h = s.rng_m if 0.05 < s.rng_m < 11.5 else max(0.05, s.alt_m)
        return self.S.render(self.pad, self.ground, self.drone_rel_pad(s), h, s.yaw_rad, s.pitch_rad, s.roll_rad,
                             self.rng)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="can0")
    ap.add_argument("--calib")
    ap.add_argument("--hfov", type=float, default=66)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=360)
    ap.add_argument("--lens", type=float, default=0.5)
    ap.add_argument("--rtl", action="store_true", help="send RTL first and wait over the dock")
    ap.add_argument("--sim-pad", nargs=2, type=float, metavar=("N", "E"),
                    help="SITL: render the camera; pad is N, E metres from home")
    ap.add_argument("--timeout", type=float, default=240)
    ap.add_argument("--fps", type=float, default=15)
    ap.add_argument("--loiter", type=float, metavar="HEIGHT_M",
                    help="M2 precision loiter instead of landing: hold over the pad at this height (0 = current)")
    ap.add_argument("--hold", type=float, default=30, help="with --loiter: seconds to hold before handing back")
    a = ap.parse_args()

    bus = AirsideBus(a.iface)
    print(f"waiting for DRONE_STATE on {a.iface} ...", flush=True)
    while bus.state is None or (a.sim_pad and (bus.state.lat_e7 == 0 or bus.state.gps_time_us == 0)):
        bus.spin(0.1)
    s = bus.state

    if a.sim_pad:
        cam = SimCamera(a, s.lat_e7, s.lon_e7)        # home = where the drone is when the script starts
        K, dist = cam.S.K, cam.np.zeros(5)
    else:
        cam = PiCamera(a)
        K, dist = load_calib(a.calib, a.width, a.height) if a.calib else guess_K(a.width, a.height, a.hfov)
    loc = PadLocalizer(K, dist)

    os.makedirs("logs", exist_ok=True)
    logf = open(os.path.join("logs", time.strftime("precland_%Y%m%d_%H%M%S.csv")), "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "mode", "pl_state", "alt", "rng", "found", "x", "y", "z", "yaw_deg", "ids", "fps"])

    print("waiting until armed and flying ...", flush=True)
    while not (bus.state.armed and bus.state.alt_m > 1.0):
        bus.spin(0.1)

    if a.rtl:
        ok, why = bus.command(Cmd.RTL)
        print(f"RTL -> {why}", flush=True)

    t0 = time.monotonic()
    streak, started, last_pl, n = 0, False, None, 0
    hold_t0, hold_err = None, []
    loiter = a.loiter is not None
    try:
        period = 1.0 / a.fps
        next_t = time.monotonic()
        while time.monotonic() - t0 < a.timeout:
            next_t += period
            bus.spin(max(0.0, next_t - time.monotonic()))      # camera rate; the real camera blocks anyway
            st = bus.state
            img = cam.grab(st)
            r = None
            if img is not None:
                rng = st.rng_m if 0.1 < st.rng_m < 11.5 else None
                r = loc.locate(img, st.roll_rad, st.pitch_rad, rng)
            if r:
                bus.send_land_target(r["x"], r["y"], r["z"], r["yaw"], True, len(r["ids"]))
                streak += 1
            else:
                bus.send_no_target()
                streak = 0
            n += 1
            fps = n / max(1e-3, time.monotonic() - t0)
            log.writerow([f"{time.monotonic() - t0:.2f}", st.mode, st.precland_state, f"{st.alt_m:.2f}",
                          f"{st.rng_m:.2f}", int(bool(r))] +
                         ([f"{r['x']:.3f}", f"{r['y']:.3f}", f"{r['z']:.2f}", f"{math.degrees(r['yaw']):.1f}",
                           " ".join(map(str, r["ids"]))] if r else ["", "", "", "", ""]) + [f"{fps:.1f}"])

            if not started and streak >= 5:
                cmd = Cmd.PRECLOITER if loiter else Cmd.PRECLAND
                ok, why = bus.command(cmd, a.loiter or 0)
                print(f"pad found ({r['ids']}, {math.hypot(r['x'], r['y']):.2f} m off, h={r['z']:.1f}) "
                      f"-> {Cmd.NAMES[cmd]} {why}", flush=True)
                started = ok
            if loiter and started and st.precland_state == PL.HOLDING:
                if hold_t0 is None:
                    hold_t0 = time.monotonic()
                    print(f"holding over the pad, measuring for {a.hold:.0f} s ...", flush=True)
                if a.sim_pad:
                    dn, de = cam.drone_rel_pad(st)
                    hold_err.append(math.hypot(dn, de))       # truth from the simulator
                elif r:
                    hold_err.append(math.hypot(r["x"], r["y"]))  # what the camera measures
                if time.monotonic() - hold_t0 >= a.hold:
                    e = sorted(hold_err)
                    rms = math.sqrt(sum(v * v for v in e) / len(e))
                    print(f"PRECISION LOITER: {len(e)} samples, RMS {100 * rms:.1f} cm, "
                          f"95% within {100 * e[int(0.95 * (len(e) - 1))]:.1f} cm, max {100 * e[-1]:.1f} cm "
                          f"({'truth' if a.sim_pad else 'camera estimate'})", flush=True)
                    ok, why = bus.command(Cmd.LOITER)
                    print(f"LOITER -> {why}", flush=True)
                    logf.close()
                    os._exit(0)
            if st.precland_state != last_pl:
                last_pl = st.precland_state
                extra = (f"  offset {100 * math.hypot(r['x'], r['y']):.0f} cm, yaw {math.degrees(r['yaw']):+.0f} deg"
                         if r else "")
                print(f"[{time.monotonic() - t0:5.1f} s] {PL.NAMES[st.precland_state]:10s} "
                      f"{MODES.get(st.mode, st.mode):7s} h={st.rng_m:5.2f}{extra}  ({fps:.0f} fps)", flush=True)
            if started and st.precland_state == PL.LANDED and not st.armed:
                msg = "LANDED"
                if a.sim_pad:
                    dn, de = cam.drone_rel_pad(st)
                    yaw_err = math.degrees(math.atan2(math.sin(st.yaw_rad), math.cos(st.yaw_rad)))
                    msg += (f": touchdown {100 * math.hypot(dn, de):.1f} cm from pad centre "
                            f"(N {100 * dn:+.1f}, E {100 * de:+.1f}), heading error {yaw_err:+.1f} deg")
                print(msg, flush=True)
                logf.close()
                os._exit(0)
            if st.precland_state == PL.FAILED:
                print("precision landing FAILED (Cube is returning home)", flush=True)
                logf.close()
                os._exit(1)
        print("timeout", flush=True)
        os._exit(1)
    except KeyboardInterrupt:
        ok, why = bus.command(Cmd.ABORT)
        print(f"ABORT -> {why}")
        logf.close()
        os._exit(2)


if __name__ == "__main__":
    main()
