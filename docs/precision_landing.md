# Precision landing, loiter and the airside bus

How the Pi, the Cube's Lua bridge and ArduPilot work together to put the drone on the dock.
Everything below was run in ArduCopter 4.7.3 SITL with the real Lua bridge and the real tag
localizer: **touchdown 1.1 cm from the pad centre, 0° heading error** in calm air.

## Who does what

| Piece | Runs on | Job |
|---|---|---|
| `onboard/tag_localizer.py` | Pi | Camera → AprilTags → where the pad is (x, y, height, yaw) |
| `onboard/precland.py` | Pi | Decides *when* to land, streams `LandTarget`, sends `PRECLAND`, watches the result |
| `onboard/airside_bus.py` | Pi | Our CAN messages, typed: commands with acks, state, targets |
| `lua/capstone_bridge.lua` | Cube | Translates CAN messages into ArduPilot actions; **flies** the precision descent |
| ArduPilot | Cube | Attitude/position control, GPS, EKF, failsafes, LAND touchdown + disarm |

**The Pi never flies the drone.** It sends a target and a request. The Cube decides and flies, so if
the Pi crashes the drone is still controlled (the watchdog sends it home after 2 s).

## Why the Lua script flies the descent (not ArduPilot's built-in precland)

ArduPilot's built-in precision landing (`PLND_*`) only takes targets from MAVLink `LANDING_TARGET`,
an IR-Lock sensor, or the simulator. Lua can read its state but cannot feed it. Our Pi talks to the
Cube over CAN, so the bridge runs its own small controller instead:

- It puts the Cube in **GUIDED** mode.
- It sends a velocity + yaw-rate command 20 times a second (`vehicle:set_target_velaccel_NED`).
- ArduPilot's normal position and attitude loops do the actual flying.

Backup option: the Pi could send `LANDING_TARGET` over a MAVLink cable (USB/TELEM) with
`PLND_TYPE=1`. Keep it in mind if the Lua controller misbehaves on the real drone.

## The airside bus (`dsdl/capstone/`)

| ID | Message | From → to | Rate |
|---|---|---|---|
| 21500 | DroneCmd: ARM, DISARM, START_MISSION, RTL, PRECLAND, ABORT, LOITER, TAKEOFF, PRECLOITER | Pi → Cube | on demand |
| 21502 | CmdAck: OK / REFUSED + reason | Cube → Pi | one per command |
| 21503 | LandTarget: pad x, y, z, yaw, valid, tags used | Pi → Cube | every camera frame (~15 Hz) |
| 21506 | DroneState: mode, armed, position, LiDAR, attitude, battery, precland state, GPS time | Cube → Pi | 10 Hz |
| 21501 | ChargeStatus: docked, contacts live, charging | power board → all | 1 Hz |
| 21505 | ChargeCmd: START / STOP | Pi → power board | on demand |
| 341 | NodeStatus (standard DroneCAN heartbeat) | every node | Pi: 2 Hz |

- **Every field is byte-aligned** (no 1-bit bools), so Lua decodes with `string.unpack`.
  `tests/test_bus_layout.py` checks the Python and Lua byte layouts match. After editing any
  `.uavcan`, run `python3 tools/gen_lua_ids.py` and then that test.
- **Node IDs:** Cube 10, Pi 20, power board 30.
- **Every node must report NodeStatus OPERATIONAL + health OK.** Otherwise ArduPilot refuses to arm
  ("PreArm: DroneCAN: Node 30 unhealthy"). This applies to the power board firmware too.

## Precision landing, step by step

```
 RTL ─▶ hover 8 m over home (RTL_ALT_FINAL_M)
   │      Pi: pad seen in 5 frames in a row ─▶ PRECLAND
   ▼
 ALIGNING ──centred within max(5 cm, 8% of height) and heading within 15° (6° below 2 m)──▶ DESCENDING
   ▲  │                                                                                        │
   │  └──────────────────── drifted off ◀─────────────────────────────────────────────────────┘
   │                                                                                        │
 LOST ◀── no tag for 0.3 s ──────────────────────────────────────────────────────────────────┤
   │  > 3 m up: keep descending slowly (tags may just be too small)                         │
   │  < 3 m up: hold, then climb (max 3 m) to see more of the pad                           │
   │  8 s without a tag ─▶ FAILED ─▶ RTL                                                    ▼
   │                         tags leave the view below ~0.6 m while centred (< 6 cm) ─▶ BLIND
   │                                                         ArduPilot LAND mode: final ~0.5 m
   │                                                         on LiDAR + GPS hold, touchdown, disarm
   └────────────────────────────────────────────────────────────────────────────────────▶ LANDED
```

**Each cycle (20 Hz) in the bridge:**

1. **Target:** the pad offset arrives in the drone's heading frame (x forward, y right). It is
   rotated into north/east with the current heading.
2. **Velocity:** `v = 1.1 × offset + 0.5 × ∫offset`. The integral term cancels steady wind. Max
   1 m/s above 3 m, 0.5 m/s below.
3. **Yaw:** turn rate = 1.5 × heading error, capped at 40°/s. This lines the drone up with the
   funnel (spec ±10°).
4. **Descent:** only when centred and lined up. 0.7 m/s above 4 m, 0.5 m/s above 1.5 m, then
   0.25 m/s.
5. **Height:** the LiDAR, else the tag distance, else altitude above home.

**Why there is a blind final stage:** below about 0.6 m the 360 mm centre tag no longer fits in the
standard camera's view, and the four 100 mm tags are already outside it. The bridge commits to
**ArduPilot LAND mode** once it is centred within 6 cm. LAND holds position, descends on the LiDAR,
detects touchdown and disarms. The wide-angle Camera Module 3 keeps the small tags in view lower
down, which is what raised simulated success from 94% to 99%.

## Precision loiter (M2)

`PRECLOITER` runs the same tracking as precision landing but never descends. With `param_m > 0` it
settles at that height. The state reads HOLDING once it is within 10 cm and lined up. If the pad
stays lost for `CAPS_PL_TOUT` seconds, it hands over to normal LOITER. Sending `PRECLAND` while it
is holding starts the descent without restarting. On the Pi: `onboard/precland.py --loiter 3 --hold 30`.
SITL, 5 m/s gusty wind: RMS 4.3 cm, 95% within 8.4 cm.

## Loiter vs GUIDED vs LAND (what the modes do here)

| Mode | Who controls position | Used for |
|---|---|---|
| **LOITER** (5) | ArduPilot holds the current GPS position. RC sticks nudge it | `LOITER` and `ABORT` commands: "stop and wait here" |
| **GUIDED** (4) | Our bridge, through velocity + yaw-rate targets | Takeoff, and precision landing while the tags are visible |
| **LAND** (9) | ArduPilot descends straight down with GPS hold | Final blind ~0.5 m, touchdown detection, disarm |
| **RTL** (6) | ArduPilot flies home at RTL_ALT_M, then hovers at RTL_ALT_FINAL_M | Getting back to the dock. Also watchdog/failsafe |
| **AUTO** (3) | ArduPilot flies the uploaded mission | Survey (`START_MISSION`) |

**Safety:**
- If the pilot flips the RC mode switch during precision landing, the bridge sees the mode change
  and stops. The pilot always wins.
- **Watchdog:** if the Pi goes silent for `CAPS_WD_TIME` (2 s) while the drone is in GUIDED, AUTO or
  LOITER and flying, the bridge sends it home (RTL). Tested in SITL: 2.0 s.
- **Arming interlock:** while ChargeStatus says `contacts_live`, the bridge marks arming as failed
  (ArduPilot aux-auth). The drone then can't be armed from anywhere, the RC included.

## Tuning parameters (CAPS_*, created by the script)

| Param | Default | Meaning |
|---|---|---|
| `CAPS_WD_TIME` | 2.0 | Seconds of Pi silence before the failsafe |
| `CAPS_WD_ACT` | 1 | 1 = RTL, 2 = LAND, 0 = warn only |
| `CAPS_NEED_PWR` | 0 | 1 = refuse ARM if the power board isn't on the bus |
| `CAPS_PL_KP` / `CAPS_PL_KI` | 1.1 / 0.5 | Horizontal gains. Lower KP first if it oscillates over the pad |
| `CAPS_PL_VMAX` | 1.0 | Max horizontal speed above 3 m (m/s) |
| `CAPS_PL_VZ` | 0.7 | Descent speed above 4 m (m/s) |
| `CAPS_PL_BLIND` | 1.0 | Height below which losing the tags while centred starts the blind stage |
| `CAPS_PL_TOUT` | 8.0 | Seconds without a tag before giving up (RTL) |
| `CAPS_PL_YAWTOL` | 6.0 | Heading error allowed below 2 m (deg) |

## Run it in SITL (VM)

```bash
# Once: ArduPilot 4.7+ in ~/ardupilot (master works); pydronecan WITHOUT python-can
bash sim/start_vcan.sh
bash sim/run_sitl_capstone.sh                       # terminal 1: SITL + Lua bridge on vcan0
python3 tests/test_bridge_sitl.py --iface vcan0     # terminal 2: bus/arming/watchdog checks
# precision landing:
python3 onboard/precland.py --iface vcan0 --sim-pad 1.5 1.0 &   # pad 1.5 m N, 1 m E of home
python3 sim/takeoff_for_precland.py --iface vcan0               # arm + climb to 8 m
```

`candump vcan0` shows the raw frames. `python3 onboard/airside_bus.py --iface vcan0` prints the
decoded state once a second.

## On the real drone (in this order)

1. Flash **ArduCopter 4.7.3** (4.6 and older have no `DroneCAN_Handle`, so the bridge won't load).
2. Copy `lua/capstone_bridge.lua` to `APM/scripts/` and load `config/cube_params.param`. Reboot,
   then load the param file again so the `CAPS_*` values apply.
3. Mission Planner Messages tab should show `CAPS: bridge v1 running (aux auth 0)`.
4. Pi: `python3 onboard/airside_bus.py --iface can0` should show DRONE_STATE.
5. **Props off:** `python3 tests/test_bridge_sitl.py --iface can0` covers state, interlock and ARM.
   Stop it before TAKEOFF.
6. Bench the localizer with the printed pad: `python3 onboard/tag_localizer.py --calib ...`.
   Move the pad and check that x/y/yaw signs make sense.
7. First flight: hover at 8 m over the pad in LOITER, run `precland.py` **without** `--rtl`, with
   the pilot's finger on the mode switch.
