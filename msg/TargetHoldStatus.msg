# Status of the IR-beacon stay-above-target controller (DF_TGT_*)

uint64 timestamp        # time since system start (microseconds)

bool active             # controller currently commanding velocity setpoints
bool target_valid       # fresh valid ir_camera_report with finite angles
float32 height          # height above ground used for projection [m]

float32 offset_n        # tilt-compensated hold error: vector to the hold point (beacon + lever arm), NED north [m]
float32 offset_e        # tilt-compensated hold error, NED east [m]
float32 beacon_n        # beacon on the ground relative to the camera, lever arm removed, NED north [m] (seen in TRACK, dead-reckoned in recovery)
float32 beacon_e        # beacon on the ground relative to the camera, NED east [m]
bool beacon_valid       # beacon_n/e and offset_n/e carry a measurement or a prediction this cycle
float32 meas_n          # this frame's raw tilt-compensated beacon position, lever removed, NED north [m] (unfiltered, never predicted)
float32 meas_e          # this frame's raw tilt-compensated beacon position, NED east [m]
bool meas_valid         # meas_n/e computed from a valid report with attitude and height this cycle
float32 ofs_fwd         # hold offset in use, body forward [m]: DF_TGT_OFS_FWD, or DF_BKN_OFS_* turned by (DF_BKN_TGT_HEAD - heading) when DF_BKN_HEAD_EN
float32 ofs_side        # hold offset in use, body right [m]

float32 vel_cmd_n       # commanded velocity setpoint, NED north [m/s]
float32 vel_cmd_e       # commanded velocity setpoint, NED east [m/s]

float32 integral_n      # integrator state contribution [m/s]
float32 integral_e      # integrator state contribution [m/s]

bool shadow             # tracking the beacon but NOT commanding (flag off, sticks deflected or disarmed); integrator held at zero
bool height_estimated   # true if height is baro-extrapolated (rangefinder/flow terrain invalid)
float32 height_scale    # DF_TGT_H_REF/DF_TGT_H_K agility factor applied to P/I/D and VMAX (1 = full)

uint8 state             # 0 idle, 1 track, 2 coast, 3 predict, 4 seek, 5 lost (DF_TGT_COAST_T/PRED_T/SEEK_T)
float32 t_state         # seconds in the current state
uint8 loss_kind         # 0 none, 1 dropout (spot mid-frame), 2 edge (spot >75% of the half-frame at loss)
float32 pred_n          # predicted beacon offset, NED north [m] (coast/predict/seek)
float32 pred_e          # predicted beacon offset, NED east [m]
float32 pred_sigma      # 1-sigma prediction error 0.025 + DF_TGT_DR_BIAS * t [m]
float32 innov_n         # measured - predicted offset at the last reacquire, north [m]
float32 innov_e         # measured - predicted offset at the last reacquire, east [m]
float32 innov_t         # seconds since loss at the last reacquire
float32 vsp_raw_n       # velocity setpoint before caps and slew, north [m/s]
float32 vsp_raw_e       # velocity setpoint before caps and slew, east [m/s]
bool integ_frozen       # integrator held (coast/predict)
bool carried            # EKF velocity opposing the command faster than the cap for 0.5 s
bool limits_active      # DF_TGT_VLOW/ALOW caps applied this cycle (recovery, or DF_TGT_LIM_EN)
