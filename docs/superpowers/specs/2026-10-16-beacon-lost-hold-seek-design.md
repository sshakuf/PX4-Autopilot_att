# Beacon lost: hold, predict, seek

Design for what the IR-beacon target-hold controller does when the beacon
report goes invalid, and for the ground-side changes that let a recovery
finish. Covers both repos: `PX4-Autopilot_att` (branch `ir_cam_seek_beacon`)
and `DroneSpinAirCam`.

Date: 2026-10-16. Status: draft for review.

## 1. Problem

Today `TargetHold::update` declares the beacon lost on the first camera frame
whose `spot_score` is below `DF_TGT_MIN_SCR`, calls `reset()` (integrator and
tracking flag wiped) and returns inactive. The position controller falls back
to holding the current EKF position on optical flow. The push toward the beacon
disappears within one cycle and the motors drop to near idle (log_128,
2026-09-22, 214.7 s: thrust 0.23 to 0.00 within 0.5 s at 0.21 m height). The
beacon came back 2.3 s later only because the winch lifted the vehicle to 1 m
and the camera footprint grew.

Two loss types appear in the logs, and they need different handling:

| type | evidence (log_128) | returns by itself |
|---|---|---|
| dropout: score collapses with the spot mid-frame | 7 of 9 losses, spot at 30-50% of the half-frame | yes, in about 100 ms |
| geometric: spot walks off the image-y edge (the 24.3 deg axis) | 2 of 9 losses, at 0.07 m and 0.21 m, tilt 9-11 deg, spot at 92% of the half-frame | no |

Physics that shape the design (verified in log_128 unless marked estimate):

- Two pendulum modes: rope swing at 0.23 Hz (4.3 s period, 4.7 m effective
  length) and body tilt about the hook at 2.25 Hz (0.44 s period, 5 cm hook
  arm).
- The horizontal thrusters sit below the hook, so thrust tilts the body. While
  tracking, median tilt was 8.8 deg and 96% of the time the body tilted toward
  the beacon. The camera is body-fixed, so tilt shrinks the footprint on the
  beacon's side. On the narrow axis at 0.2 m the far-side visible distance is
  9 cm level, 5 cm at 10 deg, 3 cm at 15 deg. The controller's own correction
  is the main cause of the geometric losses.
- Against the rope's restoring force, sustained acceleration `a` holds the
  vehicle at most `(a/g) * L` from the carrier's plumb line. The 0.21 m loss
  was the vehicle dragged at +0.30 m/s against a -0.24 m/s command. The fans
  cannot win that; only the carrier stopping does.
- Camera: 17 Hz. Flow: onboard MAVLink flow+lidar module on TELEM3, 50 Hz,
  EKF velocity valid 100% through every logged loss including at 7-21 cm.
  Controller loop: 100 Hz.
- Dead-reckoning error after loss is bias times time (flow is not lost).
  Estimate, 1 sigma, at 0.2 m: 3 cm at 0.5 s, 5 cm at 1 s, 6.5 cm at 1.5 s,
  12 cm at 3 s while being carried at 0.3 m/s; about 60% of that when calm.
  The usable far-side footprint at 0.2 m is 3-5 cm. At 0.5 m the same 3 s is
  12 cm against a 22 cm half-footprint. Height is the strongest lever.

## 2. Goals and non-goals

Goals:

1. A dropout must not restart the PID or collapse thrust.
2. A geometric loss must keep the vehicle pushing toward where the beacon was,
   then seek along the direction it was last seen, within limits that do not
   excite the pendulum or the body tilt.
3. The ground station must know PX4 is recovering so it does not hand back
   mid-recovery, and must tell the operator to stop the carrier and raise.
4. Every stage must be visible in the log so timings can be tuned from data.
5. Behaviour today must be recoverable by parameters (coast and predict
   times set to 0).

Non-goals:

- No spiral or grid search. Below 0.5 m any lateral pattern is mostly swing,
  not search, and risks the landing structure.
- No automated winch or carrier control. The ground stack has none; the raise
  is an operator instruction.
- No change to the swing damper or the velocity loop gains.

## 3. State machine (PX4, `TargetHold`)

```
          beacon valid                      loss detected
  IDLE ──────────────► TRACK ─────────────────────────────► COAST (<= DF_TGT_COAST_T)
   ▲                     ▲                                     │ timer
   │                     │ reacquire gate passes               ▼
   │                     ├◄──────────────────────────── PREDICT (<= T_pred(h))
   │                     │                                     │ timer
   │                     ├◄──────────────────────────── SEEK (<= DF_TGT_SEEK_T)
   │                     │                                     │ timer
   │  flag off / disarm  │                                     ▼
   └─────────────────────┴──────────────────────────────── LOST
          (any state: sticks, disarm, flag off, flow velocity invalid -> LOST)
```

| state | commands | integrator | `update()` returns | `health.target_hold_active` |
|---|---|---|---|---|
| IDLE | nothing | zero | false | false |
| TRACK | today's PID on the measured offset | runs | true | true |
| COAST | PID on the predicted offset, output continuous | frozen | true | true |
| PREDICT | PID on the predicted offset, return motion under caps | frozen | true | true |
| SEEK | PID toward the seek point, then back to the predicted point | decays, tau 2 s | true | true |
| LOST | nothing (fallback holds EKF position on flow) | zero | false | false |

Shadow mode (flag off, sticks deflected, disarmed) keeps today's semantics in
TRACK. In COAST, PREDICT and SEEK any of those conditions exits to LOST with a
full reset. EKF horizontal velocity going invalid also exits to LOST: the
velocity loop cannot execute a setpoint without it and the invalid-decay fade
takes over regardless.

### 3.1 Loss detection

- Score hysteresis replaces the single threshold. Enter tracking at
  `spot_score >= DF_TGT_MIN_SCR` (60). Declare loss when `spot_score <
  DF_TGT_SCR_LO` (40) on two consecutive camera frames, or immediately when
  `report.valid` is false, the angles are not finite, or the report is older
  than 500 ms.
- Loss classification. When the normalised spot position `max(|dx_px| /
  (W/2), |dy_px| / (H/2))` exceeds 0.75 on a good frame, latch `edge_imminent`.
  A loss while latched is `LOSS_EDGE`, otherwise `LOSS_DROPOUT`. The class is
  logged and does not change the state sequence in this version.
- The driver freezes the last spot with `valid = true` for 1 s. The controller
  captures the last good frame's offset on the first frame that fails the
  score test, before the freeze can obscure it.

### 3.2 Prediction

At the moment of loss the controller freezes the target as an absolute EKF
position:

```
offset_0  = offset_f - v_ekf * tau_lpf        # undo the 2 Hz low-pass lag, tau_lpf = 0.08 s
p_target  = p_vehicle + offset_0              # NED, from vehicle_local_position x/y
```

Then on every cycle `offset_pred = p_target - p_vehicle`. If `xy_valid` is
false but `v_xy_valid` is true, integrate instead: `offset_pred -= v_ekf *
dt`. When `xy_reset_counter` changes, shift `p_target` by `delta_xy`.

The predicted offset is a ground-frame quantity and is not rotated by the
attitude. It is not low-passed. The PID runs on it exactly as on a measured
offset, with the integrator frozen at its last value (it holds the real
steady push against rope drag; integrating a prediction adds nothing).

`T_pred(h) = clamp((h * tan(24.3 deg) - 0.025) / DF_TGT_DR_BIAS, 1.0, DF_TGT_PRED_T)`
with `DF_TGT_DR_BIAS` 0.04 m/s and `DF_TGT_PRED_T` 5 s. This gives 1.6 s at
0.2 m and 5 s from 0.5 m up. `h` is the same height estimate TRACK uses
(lidar, or baro-extrapolated).

### 3.3 Seek

The last known offset vector `offset_0` already points from the vehicle to
where the beacon was. SEEK extends along it, which covers the case that the
beacon kept moving in that direction (carried away) or sits just past the
footprint edge:

```
u         = offset_0 / |offset_0|
d_ext     = DF_TGT_SEEK_EXT * h * tan(24.3 deg)     # 0.8 * narrow half-footprint; 7 cm at 0.2 m, 18 cm at 0.5 m
p_seek    = p_target + u * d_ext
```

SEEK drives toward `p_seek` with the PID; when within 2 cm of it or after half
of `DF_TGT_SEEK_T`, it drives back toward `p_target` for the rest of the time,
then exits to LOST. The integrator decays with a 2 s time constant throughout.
If `|offset_0|` is below 1 cm the direction is unknown and SEEK holds at
`p_target` for its duration instead.

### 3.4 Motion limits

Two caps apply to the velocity setpoint, both scaled linearly with height
between 0.2 m and 1.0 m:

| | at 0.2 m | at 1.0 m and above |
|---|---|---|
| velocity cap | `DF_TGT_VLOW` 0.15 m/s | `DF_TGT_VMAX * height_scale` (today's value) |
| acceleration cap (slew on the velocity setpoint) | `DF_TGT_ALOW` 0.5 m/s^2 (about 3 deg tilt) | `DF_TGT_AHI` 1.5 m/s^2 |

They are always active in COAST, PREDICT and SEEK. In TRACK they are gated by
`DF_TGT_LIM_EN` (default 0) so one flight can switch them on and isolate their
effect on the loss rate. Below `DF_TGT_H_MIN` (0.10 m) the recovery states
command zero velocity (hold on flow) and only run their timers; a 10 deg tilt
dips the low edge of the body by several centimetres there.

The rationale for not reducing P: at 0.2 m the height scale already makes the
position loop's time constant about 5 s. The damage comes from acceleration
steps exciting the tilt mode, so the protection is the slew limit.

### 3.5 Reacquisition

When a frame passes the score test while in COAST, PREDICT or SEEK:

```
innovation = offset_measured - offset_pred
sigma(T)   = 0.025 + DF_TGT_DR_BIAS * T          # T = seconds since loss
gate       = 0.6 * h * tan(24.3 deg) + 3 * sigma(T)
```

If `|innovation| <= gate`, resume TRACK with no reset: the offset low-pass is
re-seeded with the measured offset, the integrator and tracking flag are kept.
Otherwise the sighting is treated as a new capture through the existing
`DF_TGT_MAX_R` radius check with a full reset. The innovation and `T` are
logged on every reacquire; they are the numbers that calibrate `DF_TGT_DR_BIAS`.

### 3.6 Carried-away flag

In TRACK, if the EKF velocity opposes the commanded velocity by more than the
velocity cap for 0.5 s, set `carried = true` in the status. No action in this
version; it gives the ground an early warning and the log a marker.

## 4. Parameters

All in `src/modules/mc_pos_control/multicopter_target_hold_params.c` (already
globbed, no CMake reconfigure). Doc comments follow the file's existing style
and cite log_128.

| param | default | meaning |
|---|---|---|
| `DF_TGT_SCR_LO` | 40 | score below which, on two consecutive frames, the beacon is lost |
| `DF_TGT_COAST_T` | 0.35 s | COAST duration; 0 disables COAST and PREDICT (today's behaviour) |
| `DF_TGT_PRED_T` | 5.0 s | upper clamp of `T_pred(h)` |
| `DF_TGT_DR_BIAS` | 0.04 m/s | assumed dead-reckoning velocity bias; sets `T_pred` and the reacquire gate |
| `DF_TGT_SEEK_T` | 4.0 s | SEEK duration; 0 disables SEEK |
| `DF_TGT_SEEK_EXT` | 0.8 | seek extension as a fraction of the narrow half-footprint |
| `DF_TGT_VLOW` | 0.15 m/s | velocity cap at 0.2 m |
| `DF_TGT_ALOW` | 0.5 m/s^2 | acceleration cap at 0.2 m |
| `DF_TGT_AHI` | 1.5 m/s^2 | acceleration cap at 1.0 m and above |
| `DF_TGT_LIM_EN` | 0 | apply the caps in TRACK too |
| `DF_TGT_H_MIN` | 0.10 m | below this, recovery states hold on flow only |

Existing parameters keep their meaning. `DF_TGT_MIN_SCR` becomes the enter
threshold of the hysteresis.

## 5. Telemetry

### 5.1 `msg/TargetHoldStatus.msg` (appended, logged at 20 Hz as today)

```
uint8 state             # 0 idle, 1 track, 2 coast, 3 predict, 4 seek, 5 lost
float32 t_state         # seconds in the current state
uint8 loss_kind         # 0 none, 1 dropout, 2 edge (latched at loss)
float32 pred_n          # predicted offset NED north [m] (valid in coast/predict/seek)
float32 pred_e
float32 pred_sigma      # 1-sigma prediction error estimate [m]
float32 innov_n         # measured - predicted at the last reacquire [m]
float32 innov_e
float32 innov_t         # seconds since loss at the last reacquire
float32 vsp_raw_n       # velocity setpoint before caps/slew [m/s]
float32 vsp_raw_e
bool integ_frozen
bool carried            # EKF velocity opposing the command (3.6)
bool limits_active      # caps/slew applied this cycle
```

`vel_cmd_n/e` keep carrying the final (capped, slewed) setpoint.
`pos_control_health.target_hold_active` is true in TRACK, COAST, PREDICT and
SEEK.

### 5.2 Ground link: `DEBUG_FLOAT_ARRAY` layout `array_id = 1`

`src/drivers/ir_cam/IrCam.cpp` subscribes to `target_hold_status` and, when a
sample fresher than 500 ms exists, appends to the existing `IRCAM` array and
sets `array_id = 1`:

```
data[7]  state        data[8]  pred_n       data[9]  pred_e
data[10] t_state      data[11] loss_kind    data[12] height
```

`data[0..6]` and `array_id = 0` are unchanged when no status is available, so
older ground software keeps working. The debug stream moves from the
TEMPORARY define to a param `DF_IRC_DBG_EN` (default 1), as the 2026-09-09
handoff spec already proposed.

## 6. Ground side (`DroneSpinAirCam`)

1. `pipeline/mission_telemetry.py`: `parse_beacon_fields` accepts `array_id`
   0 and 1. With 1 it adds `hold_state`, `pred_n`, `pred_e`, `t_state`,
   `loss_kind`. `hold_active` becomes `state in (1, 2, 3, 4)`.
2. `pipeline/mission_manager.py`: when `hold_state` is available, "beacon
   present" means `state in (track, coast, predict, seek)`. The owner stays
   `px4_beacon` and `DF_TGT_HOLD_EN` stays 1 for the whole recovery. Handback
   happens when PX4 reports `lost` or `idle`, or when the array goes stale for
   `beacon_gap_tolerance_s`. Without `hold_state` (older firmware) the 3 s
   timer behaves as today.
3. `pipeline/operator_guidance.py`: new guidance state `px4_recovering` while
   `state in (predict, seek)`: tone `warn`, message "Beacon lost: STOP the
   mothership and raise the SpinAir to 0.5 m". `beacon_lost` is announced as
   today on handback.
4. Tactical UI: show the hold state and the predicted offset vector next to the
   beacon readout (same panel that shows `ir.offset_fwd/right`).

## 7. Code structure and tests (PX4)

- `TargetHold/` becomes a `px4_add_library(TargetHold ...)` with
  `add_subdirectory`, following `Takeoff/`. The class takes its inputs by
  value: `now`, the `ir_camera_report_s`, the attitude quaternion, height
  fields, `vx, vy, v_xy_valid`, `x, y, xy_valid, xy_reset_counter, delta_xy`,
  armed, sticks centered, dt. The uORB subscriptions move to a thin wrapper
  in `MulticopterPositionControl.cpp`. Parameters are read through plain
  setters (the `PositionControl` pattern) so the core compiles host-side.
- `TargetHoldTest.cpp` via `px4_add_unit_gtest`, covering: dropout of 2
  frames stays in COAST and resumes TRACK with the integrator intact;
  propagation sign (vehicle moving toward the target shrinks the predicted
  offset); `T_pred(h)` values at 0.2, 0.5, 1.0 m; reacquire gate accept and
  reject; seek point geometry and the unknown-direction case; velocity and
  slew caps; sticks, disarm, flag-off and flow-invalid exits from each state;
  EKF reset shift; `DF_TGT_COAST_T = 0` reproducing today's reset behaviour.
- Ground: pytest for the parser (both layouts), manager (no handback during
  recovery, handback on lost), guidance state. Files named explicitly per
  DEBUG.md.

## 8. Flight validation, in order

1. Occlusion test: cover the camera for 0.5, 1, 2, 3 s at 0.2, 0.5 and 1.0 m,
   calm and with the carrier translating at 0.3 m/s. The logged `innov_n/e`
   against `innov_t` gives the real bias; set `DF_TGT_DR_BIAS` from it.
2. Thrust step versus 0.7 s ramp at 0.2 m, measuring tilt peak and spot
   excursion, to confirm the acceleration cap value.
3. Measure acceleration per unit thrust (`DF_ACC_PER_THR`); the tilt numbers
   above assume 2.5 m/s^2 per unit.
4. Repeat the Sep 22 low-altitude approach with `DF_TGT_LIM_EN` 0 and 1 and
   compare the loss count.

## 9. Risks

- If the real bias is 8 cm/s rather than 4, `T_pred` at 0.2 m falls under
  1 s and the operator raise becomes mandatory rather than first choice.
- If the carrier is not stopped within about 1 s, the carried-away case is
  unrecoverable at 0.2 m whatever the vehicle does.
- The swing damper opposes 40-70% of the return acceleration; returns will be
  about twice as slow as the gains suggest. Feeding the commanded
  acceleration forward into the damper is a possible follow-up, not in scope.
- Raising while the pendulum swings pumps the amplitude slightly; the
  guidance asks for a moderate raise.
- The velocity-loop integrator is reset whenever no finite velocity setpoint
  is published; the recovery states must publish one every cycle.

## 10. Out of scope, noted for later

- Negative-information projection: when a geometric loss's prediction drifts
  back inside the tilt-shifted footprint with nothing seen, project it back
  to the footprint edge. Cheap but sensitive to tilt error; revisit after the
  occlusion test.
- Acceleration feed-forward into the swing damper.
- A `stale` flag in `ir_camera_report` to separate camera frames from driver
  heartbeats.
