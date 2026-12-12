/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * Enable IR-beacon stay-above-target mode
 *
 * When enabled and the IR camera reports a valid beacon (ir_camera_report,
 * requires DF_IRC_FOVX/FOVY calibrated), the position controller commands
 * velocity setpoints that keep the vehicle above the beacon. Engages only
 * when the sticks are centered and the beacon is within DF_TGT_MAX_R.
 * Sticks always override; on release the beacon is re-captured. XY only:
 * altitude and heading are not touched.
 *
 * @boolean
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(DF_TGT_HOLD_EN, 0);

/**
 * Target hold proportional gain
 *
 * Velocity commanded per meter of beacon offset.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.05
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_P, 0.5f);

/**
 * Target hold integral gain
 *
 * Trims steady-state standoff caused by constant disturbances
 * (rope tension bias, wind). Integrator authority is limited by
 * DF_TGT_ILIM and reset on disengage/stick input/target loss.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_I, 0.05f);

/**
 * Target hold derivative gain
 *
 * Damping on the beacon offset rate. The inner velocity loop already
 * provides damping via optical flow, so this defaults to 0 - available
 * for tuning if extra damping on the camera signal is needed.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.05
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_D, 0.0f);

/**
 * Target hold maximum commanded velocity
 *
 * @unit m/s
 * @min 0.1
 * @max 3.0
 * @decimal 1
 * @increment 0.1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_VMAX, 0.5f);

/**
 * Target hold integrator limit
 *
 * Maximum velocity contribution of the integral term.
 *
 * @unit m/s
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_ILIM, 0.3f);

/**
 * Target hold capture radius
 *
 * Beacon offsets larger than this are not engaged (prevents chasing
 * distant or false detections). Once tracking, the radius no longer
 * applies so a correction in progress is not dropped.
 *
 * @unit m
 * @min 0.5
 * @max 10.0
 * @decimal 1
 * @increment 0.5
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_MAX_R, 3.0f);

/**
 * IR camera position offset, body forward
 *
 * Camera mounting position forward of the vehicle reference point
 * (positive = camera ahead of the point that should sit above the target).
 * Used so "beacon centered" means the vehicle - not the camera - is
 * above the target. At the hold point the beacon appears this far
 * behind the camera, so its forward bearing settles at -atan(ofs/height).
 *
 * @unit m
 * @min -1.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_OFS_FWD, 0.0f);

/**
 * IR camera position offset, body sideways
 *
 * Camera mounting position right of the vehicle reference point
 * (positive = camera to the right of the point that should sit above the target).
 *
 * @unit m
 * @min -1.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_OFS_SIDE, 0.0f);

/**
 * Beacon box heading: rotate the hold offset with the box
 *
 * 0: the hold offset is DF_TGT_OFS_FWD/SIDE, fixed to the vehicle (it turns
 * with the vehicle heading).
 * 1: DF_TGT_OFS_FWD/SIDE are not used. The hold offset is DF_BKN_OFS_FWD/SIDE,
 * fixed to the beacon box and rotated by the difference between
 * DF_BKN_TGT_HEAD and the vehicle heading, so the vehicle stops over the same
 * spot on the box whatever its own heading is. The offset actually used is
 * logged in target_hold_status.ofs_fwd/ofs_side.
 *
 * @boolean
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(DF_BKN_HEAD_EN, 0);

/**
 * Beacon box heading
 *
 * Heading of the beacon box forward axis, same reference as the vehicle
 * heading (and DF_YAW_HOLD). Used when DF_BKN_HEAD_EN is 1.
 *
 * @unit deg
 * @min -180
 * @max 360
 * @decimal 1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_BKN_TGT_HEAD, 0.0f);

/**
 * Landing point offset from the beacon, box forward
 *
 * Distance from the beacon to the point the vehicle should sit above, along
 * the box forward axis (DF_BKN_TGT_HEAD). Same sign as DF_TGT_OFS_FWD when the
 * vehicle heading equals the box heading. Used when DF_BKN_HEAD_EN is 1.
 *
 * @unit m
 * @min -1.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_BKN_OFS_FWD, 0.0f);

/**
 * Landing point offset from the beacon, box sideways
 *
 * Distance from the beacon to the point the vehicle should sit above, to the
 * right of the box forward axis. Used when DF_BKN_HEAD_EN is 1.
 *
 * @unit m
 * @min -1.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_BKN_OFS_SIDE, 0.0f);

/**
 * Target hold: minimum beacon spot score
 *
 * ir_camera_report.spot_score below this is treated as no target. Good
 * detections report 127; log_122 shows frames with score 6-22 carrying
 * frozen or bogus angles that jumped the offset by 0.2 m and kicked the
 * vehicle. Set 0 to accept every valid frame.
 *
 * @min 0
 * @max 255
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(DF_TGT_MIN_SCR, 60);

/**
 * Target hold: height below which the outer gains are scaled down
 *
 * Below this height the outer P, I, D gains and DF_TGT_VMAX are multiplied by
 *   s = constrain(height / DF_TGT_H_REF, DF_TGT_H_K, 1)
 * so the drone chases the beacon more gently as the camera footprint shrinks and
 * the beacon would otherwise be overshot out of the frame. The factor is
 * low-passed (0.5 Hz) to keep the transition smooth when the height estimate jumps.
 *
 * At or above this height the factor is 1 (no change). 0 disables the feature.
 *
 * @unit m
 * @min 0.0
 * @max 5.0
 * @decimal 2
 * @increment 0.05
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_H_REF, 0.5f);

/**
 * Target hold: floor of the height-scaled agility factor
 *
 * Minimum value of the DF_TGT_H_REF scaling factor, reached at zero height.
 * 1.0 disables the scaling; smaller = gentler near the ground.
 *
 * @min 0.05
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_H_K, 0.3f);

/**
 * Target hold: spot score below which the beacon is lost
 *
 * Hysteresis partner of DF_TGT_MIN_SCR. Tracking engages at MIN_SCR; once
 * tracking, frames with a score in [SCR_LO, MIN_SCR) are still used, and two
 * consecutive reports below SCR_LO declare the beacon lost. log_128 showed the
 * score stepping 127 -> 59 -> 5 as the spot left the frame; the old single
 * threshold reset the controller on the first of those frames.
 *
 * Must be <= DF_TGT_MIN_SCR: otherwise the tolerance band is empty and loss is
 * declared as soon as the score drops below MIN_SCR.
 *
 * @min 0
 * @max 255
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(DF_TGT_SCR_LO, 40);

/**
 * Target hold: coast time after beacon loss
 *
 * After a loss the controller keeps commanding toward the last known beacon
 * offset, propagated with the EKF velocity and with the integrator frozen, for
 * this long before entering the longer PREDICT phase. Covers the ~100 ms camera
 * dropouts seen in log_128 (7 of 9 losses) with margin and one half-period of
 * the 2.25 Hz body-tilt mode, so tilt-induced edge losses come back by
 * themselves. 0 disables COAST and PREDICT: the controller resets on loss as
 * before.
 *
 * @unit s
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.05
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_COAST_T, 0.35f);

/**
 * Target hold: maximum dead-reckoning time after loss
 *
 * Upper clamp of the PREDICT window. The actual window is
 * (h * tan(24.3 deg) - 0.025) / DF_TGT_DR_BIAS, clamped to [1, this]: about
 * 1.6 s at 0.2 m, 5 s from 0.5 m up. 0 skips PREDICT.
 *
 * @unit s
 * @min 0.0
 * @max 10.0
 * @decimal 1
 * @increment 0.5
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_PRED_T, 5.0f);

/**
 * Target hold: assumed dead-reckoning velocity bias
 *
 * Sets how fast the prediction error is assumed to grow (sigma = 0.025 m +
 * bias * t). Used for the PREDICT window and the reacquire gate. Estimate from
 * flow scale error at 0.2 m while being carried at 0.3 m/s; calibrate from the
 * logged innov_n/e vs innov_t after the occlusion flight tests.
 *
 * @unit m/s
 * @min 0.005
 * @max 0.5
 * @decimal 3
 * @increment 0.005
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_DR_BIAS, 0.04f);

/**
 * Target hold: seek time after the prediction window
 *
 * Duration of SEEK: outbound along the last known beacon vector by
 * DF_TGT_SEEK_EXT, then back to the predicted point, then LOST. 0 disables
 * SEEK.
 *
 * @unit s
 * @min 0.0
 * @max 10.0
 * @decimal 1
 * @increment 0.5
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_SEEK_T, 4.0f);

/**
 * Target hold: seek extension as a fraction of the half-footprint
 *
 * How far past the predicted beacon point SEEK flies along the last known
 * vector, as a fraction of the narrow-axis half-footprint h * tan(24.3 deg)
 * (7 cm at 0.2 m, 18 cm at 0.5 m with 0.8).
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_SEEK_EXT, 0.8f);

/**
 * Target hold: velocity cap at 0.2 m height
 *
 * Recovery states (and TRACK when DF_TGT_LIM_EN) cap the velocity setpoint
 * here at 0.2 m, scaling linearly to DF_TGT_VMAX * height scale at 1.0 m. A
 * 0.5 m/s step excites a 34 cm swing of the 0.23 Hz rope mode (log_128).
 *
 * @unit m/s
 * @min 0.05
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_VLOW, 0.15f);

/**
 * Target hold: acceleration cap at 0.2 m height
 *
 * Slew limit on the velocity setpoint at 0.2 m, scaling linearly to
 * DF_TGT_AHI at 1.0 m. Horizontal thrust tilts the body about its hook
 * (median 8.8 deg while tracking in log_128, toward the beacon 96% of the
 * time), which shrinks the camera footprint on the beacon side. 0.5 m/s^2
 * is about 3 deg of quasi-static tilt.
 *
 * @unit m/s^2
 * @min 0.1
 * @max 5.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_ALOW, 0.5f);

/**
 * Target hold: acceleration cap at 1.0 m height and above
 *
 * See DF_TGT_ALOW.
 *
 * @unit m/s^2
 * @min 0.1
 * @max 10.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_AHI, 1.5f);

/**
 * Target hold: apply the velocity/acceleration caps while tracking
 *
 * The caps always apply during COAST/PREDICT/SEEK. Enable to apply them in
 * normal tracking too, to test whether limiting the thrust-induced tilt near
 * the ground lowers the beacon loss rate.
 *
 * @boolean
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(DF_TGT_LIM_EN, 0);

/**
 * Target hold: minimum height for recovery manoeuvres
 *
 * Below this height the recovery states command zero velocity (hold on flow)
 * and only run their timers: a 10 deg tilt dips the low edge of the body by
 * several centimetres.
 *
 * @unit m
 * @min 0.0
 * @max 0.5
 * @decimal 2
 * @increment 0.01
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(DF_TGT_H_MIN, 0.10f);
