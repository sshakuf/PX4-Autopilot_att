# Target hold: parameters and flags

Branch `ir_cam_seek_beacon`. Covers the IR-beacon target-hold controller and its
beacon-lost recovery (COAST, PREDICT, SEEK, LOST). Design:
`docs/superpowers/specs/2026-10-16-beacon-lost-hold-seek-design.md`.

## Flags that must be set

The recovery is on by default in the new firmware and only acts while target
hold is engaged. Nothing new has to be switched on, but these three must be
right:

| parameter | value | why |
|---|---|---|
| `DF_TGT_HOLD_EN` | 1 | Target hold itself. The ground station sets this every tick while PX4 owns the vehicle; recovery only runs inside an engaged hold. |
| `EKF2_OF_CTRL` | 1 | Optical flow fused into the EKF. COAST, PREDICT and SEEK dead-reckon on the EKF velocity and drop straight to LOST if it is invalid. The golden file `drone_params_default.params` still has 0; the Sep 22 flights had 1. |
| `DF_IRC_DBG_EN` | 1 (default) | Streams the beacon report plus the hold state to the ground as `DEBUG_FLOAT_ARRAY` "IRCAM". If 0, the ground never sees PX4's state and falls back to its 3 s handback timer. |

`DF_IRC_ROT`, the camera intrinsics (`DF_IRC_FX/FY/CX/CY/K1`) and the existing
`DF_TGT_P / I / D / VMAX / ILIM / MAX_R / OFS_FWD / OFS_SIDE / MIN_SCR / H_REF / H_K`
keep their meaning and values.

## New parameters (`DF_TGT_` group)

| parameter | default | meaning |
|---|---|---|
| `DF_TGT_SCR_LO` | 40 | Loss threshold. Tracking engages at `DF_TGT_MIN_SCR` (60). Once tracking, scores in 40..59 are still used; two consecutive reports below 40 declare the beacon lost. Must be at or below `DF_TGT_MIN_SCR`. |
| `DF_TGT_COAST_T` | 0.35 s | COAST length. Keeps commanding toward the last known offset with the integrator frozen, so 100 ms camera dropouts and tilt-induced edge losses heal without a reset. 0 restores the old behaviour (immediate reset on loss). |
| `DF_TGT_PRED_T` | 5.0 s | Upper limit of the PREDICT window. The actual window grows with height: about 1.6 s at 0.2 m, the full 5 s from 0.5 m up (at the default `DF_TGT_DR_BIAS`). 0 skips PREDICT. |
| `DF_TGT_DR_BIAS` | 0.04 m/s | Assumed dead-reckoning velocity error. Sets how fast the prediction window shrinks near the ground and how wide the reacquire gate opens over time. Calibrate from the logged `innov_n/e` against `innov_t` after the occlusion tests. |
| `DF_TGT_SEEK_T` | 4.0 s | SEEK length. Flies out along the last known beacon vector, then back to the predicted point, then gives up. 0 skips SEEK (recommended for the first flights). |
| `DF_TGT_SEEK_EXT` | 0.8 | How far past the predicted point SEEK extends, as a fraction of the camera's narrow half-footprint: about 7 cm at 0.2 m, 18 cm at 0.5 m. |
| `DF_TGT_VLOW` | 0.15 m/s | Velocity cap at 0.2 m height, rising linearly to `DF_TGT_VMAX` (times the height scale) at 1.0 m. Always applied in COAST, PREDICT and SEEK. |
| `DF_TGT_ALOW` | 0.5 m/s² | Acceleration cap (slew on the velocity setpoint) at 0.2 m, about 3 degrees of body tilt. Thrust-induced tilt is what pushed the beacon out of frame in log_128. |
| `DF_TGT_AHI` | 1.5 m/s² | Acceleration cap at 1.0 m and above. Interpolated between 0.2 m and 1.0 m. |
| `DF_TGT_LIM_EN` | 0 | Apply the velocity and acceleration caps during normal tracking too, not only during recovery. Off by default so one flight can compare loss counts with it on. |
| `DF_TGT_H_MIN` | 0.10 m | Below this height the recovery states command zero velocity (hold on flow) and only run their timers. |

## New parameter outside the group

| parameter | default | meaning |
|---|---|---|
| `DF_IRC_DBG_EN` | 1 | Replaces the old compile-time switch in the IR camera driver. Mirrors every beacon report to MAVLink; with a fresh `target_hold_status` it uses `array_id 1` and appends state, predicted offset, time in state, loss kind and height as `data[7..12]`. |

## What the log shows

`target_hold_status` (20 Hz): `state` (0 idle, 1 track, 2 coast, 3 predict,
4 seek, 5 lost), `t_state`, `loss_kind` (0 none, 1 dropout, 2 edge),
`pred_n/e`, `pred_sigma`, `innov_n/e`, `innov_t`, `vsp_raw_n/e` versus
`vel_cmd_n/e`, `integ_frozen`, `carried`, `limits_active`.
`pos_control_health.target_hold_active` is true in TRACK, COAST, PREDICT and
SEEK.

## Suggested first-flight settings

Keep all defaults except `DF_TGT_SEEK_T = 0`. Run the occlusion test (cover
the camera for 0.5, 1, 2, 3 s) at 0.2, 0.5 and 1.0 m, calm and with the
carrier moving. Read `innov_t` and `innov_n/e` from `target_hold_status` to set
`DF_TGT_DR_BIAS`, then enable SEEK. A second flight with `DF_TGT_LIM_EN = 1`
shows whether capping the tilt near the ground lowers the loss rate.
