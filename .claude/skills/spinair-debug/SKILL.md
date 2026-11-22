---
name: spinair-debug
description: Use when investigating a SpinAir flight or ground-stack problem - "look at the latest log", why did the drone do X, target hold / IR beacon / optical flow / swing damper misbehaving, drone_server not connecting, reading or setting PX4 params over the radio, mission stuck or paused, comparing a flight against the golden params.
---

# SpinAir debug

Rope-hung PX4 fork (micoair h743 v2). Moves only in x/y; altitude is the winch's, heading is yaw hold's.
Ground stack lives in `/Users/sshakuf/Development/SpinAir/DroneSpinAirCam` (full guide:
`documentation/DEBUG.md` there). Firmware repo: `/Users/sshakuf/Development/SpinAir/PX4-Autopilot_att`.

## 1. Where the evidence is

Three sources. Always say which one you used.

| Source | Path | Notes |
|---|---|---|
| QGC ulog downloads | `~/Documents/QGroundControl Daily/Logs/log_<n>_<YYYY-M-D-HH-MM-SS>.ulg` | timestamp is host clock |
| webui ulog downloads | `/Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/TestScripts/webui/downloads/log_<id>_<utc>.ulg` | date reads `2000-01-01` (GPS-denied, time_utc ~0); use file mtime. `.part` = incomplete |
| MAVLink telemetry log | `DroneSpinAirCam/logs/mav.tlog` | written live by MAVProxy; the only record of a flight whose ulog has not been downloaded yet |

"Latest log" = newest by mtime across all three:

```bash
ls -lt ~/Documents/QGroundControl\ Daily/Logs/*.ulg /Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/TestScripts/webui/downloads/*.ulg /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/logs/mav.tlog | head -3
```

If `mav.tlog` is newest, the last flight's ulog has not been downloaded. When the vehicle is
powered (sys 1 HEARTBEAT on udp 14550), download it first and analyse the ulog; fall back to the
tlog (section 3) only if the vehicle is off or the card no longer has the file.

**REQUIRED SUB-SKILL:** use spinair-log-download for the download (endpoint choice, the windowed
downloader for the thin radio link, where to save, and the truncated-format repair). Onboard ulogs
are announced in STATUSTEXT as `/fs/microsd/log/sessNNN/logNNN.ulg`; compare those with the
vehicle's log list before calling a local file "the latest". Do not search elsewhere for logs.

## 2. ulog analysis (pyulog)

`ulog_info` is at `~/.local/bin/ulog_info`. In Python:

```python
from pyulog import ULog
u = ULog(path)
u.initial_parameters            # state at boot; default-looking values (MPC_THR_MAX=1.0) => param wipe
u.changed_parameters            # [(t_us, name, value)] -- features get toggled MID-FLIGHT, always list these
u.msg_info_dict['ver_sw']       # firmware git hash that actually flew
d = u.get_dataset('target_hold_status'); d.data['timestamp'], d.data['active']
```

Topics to check first (custom fields in `msg/*.msg`):

| Topic | What it tells you |
|---|---|
| `target_hold_status` | `active`, `shadow` (= `!DF_TGT_HOLD_EN` or sticks deflected: tracks, integrator follows manual, commands nothing), `target_valid`, `height`, `offset_n/e`, `vel_cmd`, `acc_cmd`, `acc_int`, `acc_ff`, `height_scale` |
| `pos_control_health` | `input_valid`, `xy_vel_valid`, `height_valid`, `decay_scale`, `thrust_ctrl/sway/total`, `thrust_budget/demand/scale`, `target_hold_active`, `sway_active`, `heading_hold_active` |
| `swing_damper_status` | `active`, filtered `accel`, band-passed `vel`, `thrust_n/e` added |
| `ir_camera_report` | beacon pixel offset, angles, valid, spot id/score |
| `vehicle_optical_flow`, `estimator_optical_flow_vel` | flow quality, fused flow velocity |
| `distance_sensor` | rangefinder height (target hold needs `dist_bottom_valid`) |
| `vehicle_local_position` | vx/vy, `xy_valid`, `dist_bottom` |
| `vehicle_thrust_setpoint`, `vehicle_rates_setpoint`, `actuator_motors` | what was actually commanded (this fork publishes thrust_body from pos control) |
| `control_allocator_status.unallocated_torque` | yaw authority running out |

Custom topics are NOT on MAVLink; only `ir_camera_report` is bridged (as `DEBUG_FLOAT_ARRAY` `IRCAM`).

## 3. tlog analysis (pymavlink)

```python
import os, struct
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil
m = mavutil.mavlogfile('/Users/sshakuf/Development/SpinAir/DroneSpinAirCam/logs/mav.tlog')
while (msg := m.recv_match(blocking=False)) is not None:
    t = msg._timestamp          # wall clock, seconds; use for the timeline table
```

Messages and gotchas:

- **PARAM_SET / PARAM_VALUE**: `param_type == 6` is INT32 carried *by value* in the float field. Decode
  `struct.unpack('<i', struct.pack('<f', v))[0]`. A value like `1.4e-45` is integer 1, not garbage.
- **DEBUG_FLOAT_ARRAY name `IRCAM`**: `data[0]` dx_px, `[1]` dy_px, `[2]` angle_x (body forward, rad),
  `[3]` angle_y (body right, rad), `[4]` valid, `[5]` spot_id, `[6]` spot_score. Score gate is
  `DF_TGT_MIN_SCR` (default 60). `msg.time_usec` is onboard time: `time_usec/1000` is on the same clock as `ATTITUDE.time_boot_ms`.
- **POSITION_TARGET_LOCAL_NED**: `type_mask == 27` with `afx/afy` set (position and velocity NaN,
  acceleration commanded) is the target-hold-active signature.
- **MANUAL_CONTROL** at 50 Hz comes from the ground station's virtual sticks (`COM_RC_IN_MODE=1`).
  `|x|` or `|y|` above 100 (of 1000) = sticks deflected => target hold drops into shadow mode (no afx/afy).
- **Armed windows**: `HEARTBEAT.base_mode & 128`, or STATUSTEXT "Armed/Disarmed by external command".
- **STATUSTEXT**: onboard log filenames, mode changes, PX4 warnings.
- **AUTOPILOT_VERSION**: `flight_custom_version` bytes little-endian = git hash prefix of the flashed firmware.
- Timeline table columns (0.5 s bins on `_timestamp`): sticks x/y, IRCAM valid/score, afx/afy/type_mask,
  ATTITUDE roll/pitch, DISTANCE_SENSOR, LOCAL_POSITION_NED vx/vy, SERVO_OUTPUT_RAW, ATTITUDE_TARGET thrust.

## 4. Ground stack essentials

| Process | Port |
|---|---|
| `server-manager.js` (supervisor) | 3001 |
| `drone_server.py` (FastAPI + MAVSDK, `udp://:14551`) | 8000 |
| Next.js UI | 3000 |
| MAVProxy bridge (serial/ELRS -> UDP 14551/14553); PyMAVLink on `udpin:0.0.0.0:14553` | - |
| PX4 webui `TestScripts/webui/run.sh` (binds `udpin:0.0.0.0:14551`, so it cannot run alongside drone_server) | 8080 |

```bash
curl -s http://localhost:3001/services; curl -s http://localhost:8000/api/status | python3 -m json.tool | head -40   # health
cd /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/spinair_app && npm run dev:full                            # start all
pkill -9 -f mavsdk_server; pkill -9 -f drone_server.py; sleep 1; curl -s -X POST http://localhost:3001/services/python/start  # restart python
/Users/sshakuf/Development/SpinAir/DroneSpinAirCam/kill_server.sh                                                    # stop everything
```

Logs: `DroneSpinAirCam/drone_server.log` (app + MAVLink errors), `logs/mavproxy.log`, `logs/mav.parm`
(full param dump, `grep '^DF_'` offline), `logs/drone_flight_YYYYMMDD_HHMMSS.log` (per flight).
Not connected: check `px4_link.json`, grep `Connection ... failed|Host is down` in `drone_server.log`,
`pgrep -fl mavproxy.py`. Camera RTSP (`192.168.0.214:8554`) is independent of the PX4 link.

Params over the radio via drone_server :8000 (0.3 to 3 s each; full download is ~1030 round trips).
If only the PX4 webui is running use its `:8080` `GET /api/params?prefix=DF_` / `POST /api/param {"name","value"}` instead.

```bash
curl -s -X POST http://localhost:8000/api/param/get -H 'Content-Type: application/json' -d '{"name":"DF_TGT_HOLD_EN"}'
curl -s -X POST http://localhost:8000/api/param/set -H 'Content-Type: application/json' -d '{"name":"DF_SWAY_EN","value":1}'   # read back to confirm
curl -s http://localhost:8000/api/params | python3 -m json.tool | head -60   # cached, never downloads
```

Mission-owned flags (`DF_TGT_HOLD_EN`, `DF_YAW_HOLD`, `DF_YAW_HOLD_EN`, `DF_SWAY_EN`) are re-asserted by
the mission on every phase change, so a manual set may silently revert.

Mission state machine (most flight issues trace back here):
`curl -s http://localhost:8000/api/mission/status | python3 -m json.tool`. Read `phase`
(idle/guiding/beacon_centering/guidance_lost/paused), `owner` (a8mini/px4_beacon/pilot/none),
`paused` + `reason`, `telemetry.status` (fresh/stale), `transitions` (last 30). Code:
`pipeline/mission_manager.py`, `pipeline/mission_runtime.py`.

Bench IR orientation check (beacon in front should give positive angle_x, to the right positive angle_y):
`python3 /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tools/ircam_watch.py http://localhost:8000 --interval 0.3`.
Driver counters (camera silent vs. no beacon): nsh `ir_cam status` via SERIAL_CONTROL on udpin 14553.

## 5. Investigation checklist

1. Find the latest evidence by mtime across all three sources (section 1). If the vehicle is on and
   the newest evidence is the tlog, download the onboard ulog first (spinair-log-download). State
   which file and why.
2. List `changed_parameters` (ulog) or PARAM_SET/PARAM_VALUE (tlog, INT32 decode) for the flight.
3. Find armed windows and the enable/disable times of every `DF_*` flag inside them.
4. Build the 0.5 s timeline table (section 3) across the window of interest.
5. Compare params with the last known-good flight: golden set
   `/Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/drone_params_default.params` (`name value type` per
   line, type 6 = INT32, 9 = FLOAT) and the last ulog where target hold converged (`target_hold_status.active`
   with `offset_n/e` settling near zero).
6. Check what firmware flew: `git status` + `git rev-parse --short HEAD` versus `ver_sw` (ulog) or
   AUTOPILOT_VERSION `flight_custom_version` (tlog). Uncommitted working-tree changes may have been flashed.
7. Only then propose a cause. Cite timestamps and topic fields.

Firmware build / flash: `make micoair_h743-v2_default` / `... upload`. New `*_params.c` file needs
`touch src/modules/mc_pos_control/CMakeLists.txt` before it is picked up.

## 6. Physical facts (check hypotheses against these)

- Altitude is owned by the winch; heading by yaw hold. The firmware only commands horizontal thrust.
- The vehicle hangs on a rope: steady lateral thrust gives a steady displacement, not an acceleration.
  Expect pendulum dynamics, and `acc_ff` (rope stiffness feedforward) in `target_hold_status`.
- Thrust below about 0.25 produces no measurable acceleration (`THR_MDL_FAC` is 0). Thrust =
  `acc_cmd / DF_ACC_PER_THR` (golden 4.0, so ~1 m/s^2 of `acc_cmd` is the dead band). Small `acc_cmd`
  that "does nothing" is expected, not a bug.
- The IR camera saturates and the centroid jitters below about 0.3 m height. Jittery `offset_n/e` near
  the ground is a sensor limit.
- Sticks deflected (virtual, from the ground station) => target hold goes to `shadow`, integrator
  follows the manual command. Check MANUAL_CONTROL before blaming the controller.

## Common mistakes

| Mistake | Fix |
|---|---|
| Reading only `initial_parameters` | A flag toggled mid-flight lives in `changed_parameters` |
| Trusting the `2000-01-01` date on webui ulogs | Use file mtime |
| Treating `1.4e-45` in PARAM_VALUE as noise | It is INT32 1 by value (`param_type == 6`) |
| Looking for `target_hold_status` in the tlog | Not bridged; use `IRCAM` DEBUG_FLOAT_ARRAY + POSITION_TARGET_LOCAL_NED mask 27 |
| Assuming repo HEAD is what flew | Compare `ver_sw` / `flight_custom_version` with `git rev-parse HEAD`, check `git status` |
| Running the PX4 webui and drone_server together | Both bind 14551; use 14553 for ad-hoc pymavlink |
