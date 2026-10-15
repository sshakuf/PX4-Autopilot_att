/****************************************************************************
 *
 *   Copyright (c) 2013-2020 PX4 Development Team. All rights reserved.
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

#include "MulticopterPositionControl.hpp"

#include "PositionControl/ControlMath.hpp"
#include <float.h>
#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>
#include <px4_platform_common/events.h>

using namespace matrix;

MulticopterPositionControl::MulticopterPositionControl(bool vtol)
    : ModuleParams(nullptr),
      ScheduledWorkItem(MODULE_NAME,
                        px4::wq_configurations::nav_and_controllers),
      _vehicle_attitude_setpoint_pub(vtol ? ORB_ID(mc_virtual_attitude_setpoint)
                                          : ORB_ID(vehicle_attitude_setpoint)) {
  _sample_interval_s.update(0.01f); // 100 Hz default
  parameters_update(true);
}

MulticopterPositionControl::~MulticopterPositionControl() {
  perf_free(_cycle_perf);
}

bool MulticopterPositionControl::init() {
  if (!_local_pos_sub.registerCallback()) {
    PX4_ERR("callback registration failed");
    return false;
  }

  _time_stamp_last_loop = hrt_absolute_time();
  ScheduleNow();

  return true;
}

void MulticopterPositionControl::parameters_update(bool force) {
  // check for parameter updates
  if (_parameter_update_sub.updated() || force) {
    // clear update
    parameter_update_s pupdate;
    _parameter_update_sub.copy(&pupdate);

    // update parameters from storage
    ModuleParams::updateParams();

    float sample_freq_hz = 1.f / _sample_interval_s.mean();

    // velocity notch filter
    if ((_param_mpc_vel_nf_frq.get() > 0.f) &&
        (_param_mpc_vel_nf_bw.get() > 0.f)) {
      _vel_xy_notch_filter.setParameters(sample_freq_hz,
                                         _param_mpc_vel_nf_frq.get(),
                                         _param_mpc_vel_nf_bw.get());
      _vel_z_notch_filter.setParameters(sample_freq_hz,
                                        _param_mpc_vel_nf_frq.get(),
                                        _param_mpc_vel_nf_bw.get());

    } else {
      _vel_xy_notch_filter.disable();
      _vel_z_notch_filter.disable();
    }

    // velocity xy/z low pass filter
    if (_param_mpc_vel_lp.get() > 0.f) {
      _vel_xy_lp_filter.setCutoffFreq(sample_freq_hz, _param_mpc_vel_lp.get());
      _vel_z_lp_filter.setCutoffFreq(sample_freq_hz, _param_mpc_vel_lp.get());

    } else {
      // disable filtering
      _vel_xy_lp_filter.setAlpha(1.f);
      _vel_z_lp_filter.setAlpha(1.f);
    }

    // velocity derivative xy/z low pass filter
    if (_param_mpc_veld_lp.get() > 0.f) {
      _vel_deriv_xy_lp_filter.setCutoffFreq(sample_freq_hz,
                                            _param_mpc_veld_lp.get());
      _vel_deriv_z_lp_filter.setCutoffFreq(sample_freq_hz,
                                           _param_mpc_veld_lp.get());

    } else {
      // disable filtering
      _vel_deriv_xy_lp_filter.setAlpha(1.f);
      _vel_deriv_z_lp_filter.setAlpha(1.f);
    }

    int num_changed = 0;

    if (_param_sys_vehicle_resp.get() >= 0.f) {
      // make it less sensitive at the lower end
      float responsiveness =
          _param_sys_vehicle_resp.get() * _param_sys_vehicle_resp.get();

      num_changed += _param_mpc_acc_hor.commit_no_notification(
          math::lerp(1.f, 15.f, responsiveness));
      num_changed += _param_mpc_acc_hor_max.commit_no_notification(
          math::lerp(2.f, 15.f, responsiveness));
      num_changed += _param_mpc_man_y_max.commit_no_notification(
          math::lerp(80.f, 450.f, responsiveness));

      if (responsiveness > 0.6f) {
        num_changed += _param_mpc_man_y_tau.commit_no_notification(0.f);

      } else {
        num_changed += _param_mpc_man_y_tau.commit_no_notification(
            math::lerp(0.5f, 0.f, responsiveness / 0.6f));
      }

      // Horizontal-only drone: no tilt allowed
      num_changed += _param_mpc_tiltmax_air.commit_no_notification(0.f);

      num_changed += _param_mpc_acc_down_max.commit_no_notification(
          math::lerp(0.8f, 15.f, responsiveness));
      num_changed += _param_mpc_acc_up_max.commit_no_notification(
          math::lerp(1.f, 15.f, responsiveness));
      num_changed += _param_mpc_jerk_max.commit_no_notification(
          math::lerp(2.f, 50.f, responsiveness));
      num_changed += _param_mpc_jerk_auto.commit_no_notification(
          math::lerp(1.f, 25.f, responsiveness));
    }

    if (_param_mpc_xy_vel_all.get() >= 0.f) {
      float xy_vel = _param_mpc_xy_vel_all.get();
      num_changed += _param_mpc_vel_manual.commit_no_notification(xy_vel);
      num_changed += _param_mpc_vel_man_back.commit_no_notification(-1.f);
      num_changed += _param_mpc_vel_man_side.commit_no_notification(-1.f);
      num_changed += _param_mpc_xy_cruise.commit_no_notification(xy_vel);
      num_changed += _param_mpc_xy_vel_max.commit_no_notification(xy_vel);
    }

    if (_param_mpc_z_vel_all.get() >= 0.f) {
      float z_vel = _param_mpc_z_vel_all.get();
      num_changed += _param_mpc_z_v_auto_up.commit_no_notification(z_vel);
      num_changed += _param_mpc_z_vel_max_up.commit_no_notification(z_vel);
      num_changed +=
          _param_mpc_z_v_auto_dn.commit_no_notification(z_vel * 0.75f);
      num_changed +=
          _param_mpc_z_vel_max_dn.commit_no_notification(z_vel * 0.75f);
    }

    if (num_changed > 0) {
      param_notify_changes();
    }

    // Horizontal-only drone: ensure tilt remains at 0
    if (_param_mpc_tiltmax_air.get() > 0.f) {
      _param_mpc_tiltmax_air.set(0.f);
      _param_mpc_tiltmax_air.commit();
    }

    _control.setPositionGains(Vector3f(
        _param_mpc_xy_p.get(), _param_mpc_xy_p.get(), _param_mpc_z_p.get()));
    _control.setVelocityGains(
        Vector3f(_param_mpc_xy_vel_p_acc.get(), _param_mpc_xy_vel_p_acc.get(),
                 _param_mpc_z_vel_p_acc.get()),
        Vector3f(_param_mpc_xy_vel_i_acc.get(), _param_mpc_xy_vel_i_acc.get(),
                 _param_mpc_z_vel_i_acc.get()),
        Vector3f(_param_mpc_xy_vel_d_acc.get(), _param_mpc_xy_vel_d_acc.get(),
                 _param_mpc_z_vel_d_acc.get()));
    _control.setHorizontalThrustMargin(_param_mpc_thr_xy_marg.get());
    _control.setAccelPerThrust(_param_df_acc_per_thr.get());
    _control.setInvalidDecayTime(_param_df_invalid_decay.get());
    _control.decoupleHorizontalAndVecticalAcceleration(
        _param_mpc_acc_decouple.get());
    _goto_control.setParamMpcAccHor(_param_mpc_acc_hor.get());
    _goto_control.setParamMpcAccDownMax(_param_mpc_acc_down_max.get());
    _goto_control.setParamMpcAccUpMax(_param_mpc_acc_up_max.get());
    _goto_control.setParamMpcJerkAuto(_param_mpc_jerk_auto.get());
    _goto_control.setParamMpcXyCruise(_param_mpc_xy_cruise.get());
    _goto_control.setParamMpcXyErrMax(_param_mpc_xy_err_max.get());
    _goto_control.setParamMpcXyVelMax(_param_mpc_xy_vel_max.get());
    _goto_control.setParamMpcYawrautoMax(_param_mpc_yawrauto_max.get());
    _goto_control.setParamMpcYawrautoAcc(_param_mpc_yawrauto_acc.get());
    _goto_control.setParamMpcZVAutoDn(_param_mpc_z_v_auto_dn.get());
    _goto_control.setParamMpcZVAutoUp(_param_mpc_z_v_auto_up.get());

    // Check that the design parameters are inside the absolute maximum
    // constraints
    if (_param_mpc_xy_cruise.get() > _param_mpc_xy_vel_max.get()) {
      _param_mpc_xy_cruise.set(_param_mpc_xy_vel_max.get());
      _param_mpc_xy_cruise.commit();
      mavlink_log_critical(&_mavlink_log_pub,
                           "Cruise speed has been constrained by max speed\t");
      /* EVENT
       * @description <param>MPC_XY_CRUISE</param> is set to {1:.0}.
       */
      events::send<float>(events::ID("mc_pos_ctrl_cruise_set"),
                          events::Log::Warning,
                          "Cruise speed has been constrained by maximum speed",
                          _param_mpc_xy_vel_max.get());
    }

    if (_param_mpc_vel_manual.get() > _param_mpc_xy_vel_max.get()) {
      _param_mpc_vel_manual.set(_param_mpc_xy_vel_max.get());
      _param_mpc_vel_manual.commit();
      mavlink_log_critical(&_mavlink_log_pub,
                           "Manual speed has been constrained by max speed\t");
      /* EVENT
       * @description <param>MPC_VEL_MANUAL</param> is set to {1:.0}.
       */
      events::send<float>(events::ID("mc_pos_ctrl_man_vel_set"),
                          events::Log::Warning,
                          "Manual speed has been constrained by maximum speed",
                          _param_mpc_xy_vel_max.get());
    }

    if (_param_mpc_vel_man_back.get() > _param_mpc_vel_manual.get()) {
      _param_mpc_vel_man_back.set(_param_mpc_vel_manual.get());
      _param_mpc_vel_man_back.commit();
      mavlink_log_critical(
          &_mavlink_log_pub,
          "Manual backward speed has been constrained by forward speed\t");
      /* EVENT
       * @description <param>MPC_VEL_MAN_BACK</param> is set to {1:.0}.
       */
      events::send<float>(
          events::ID("mc_pos_ctrl_man_vel_back_set"), events::Log::Warning,
          "Manual backward speed has been constrained by forward speed",
          _param_mpc_vel_manual.get());
    }

    if (_param_mpc_vel_man_side.get() > _param_mpc_vel_manual.get()) {
      _param_mpc_vel_man_side.set(_param_mpc_vel_manual.get());
      _param_mpc_vel_man_side.commit();
      mavlink_log_critical(
          &_mavlink_log_pub,
          "Manual sideways speed has been constrained by forward speed\t");
      /* EVENT
       * @description <param>MPC_VEL_MAN_SIDE</param> is set to {1:.0}.
       */
      events::send<float>(
          events::ID("mc_pos_ctrl_man_vel_side_set"), events::Log::Warning,
          "Manual sideways speed has been constrained by forward speed",
          _param_mpc_vel_manual.get());
    }

    if (_param_mpc_z_v_auto_up.get() > _param_mpc_z_vel_max_up.get()) {
      _param_mpc_z_v_auto_up.set(_param_mpc_z_vel_max_up.get());
      _param_mpc_z_v_auto_up.commit();
      mavlink_log_critical(&_mavlink_log_pub,
                           "Ascent speed has been constrained by max speed\t");
      /* EVENT
       * @description <param>MPC_Z_V_AUTO_UP</param> is set to {1:.0}.
       */
      events::send<float>(events::ID("mc_pos_ctrl_up_vel_set"),
                          events::Log::Warning,
                          "Ascent speed has been constrained by max speed",
                          _param_mpc_z_vel_max_up.get());
    }

    if (_param_mpc_z_v_auto_dn.get() > _param_mpc_z_vel_max_dn.get()) {
      _param_mpc_z_v_auto_dn.set(_param_mpc_z_vel_max_dn.get());
      _param_mpc_z_v_auto_dn.commit();
      mavlink_log_critical(&_mavlink_log_pub,
                           "Descent speed has been constrained by max speed\t");
      /* EVENT
       * @description <param>MPC_Z_V_AUTO_DN</param> is set to {1:.0}.
       */
      events::send<float>(events::ID("mc_pos_ctrl_down_vel_set"),
                          events::Log::Warning,
                          "Descent speed has been constrained by max speed",
                          _param_mpc_z_vel_max_dn.get());
    }

    if (_param_mpc_thr_hover.get() > _param_mpc_thr_max.get() ||
        _param_mpc_thr_hover.get() < _param_mpc_thr_min.get()) {
      _param_mpc_thr_hover.set(math::constrain(_param_mpc_thr_hover.get(),
                                               _param_mpc_thr_min.get(),
                                               _param_mpc_thr_max.get()));
      _param_mpc_thr_hover.commit();
      mavlink_log_critical(&_mavlink_log_pub,
                           "Hover thrust has been constrained by min/max\t");
      /* EVENT
       * @description <param>MPC_THR_HOVER</param> is set to {1:.0}.
       */
      events::send<float>(events::ID("mc_pos_ctrl_hover_thrust_set"),
                          events::Log::Warning,
                          "Hover thrust has been constrained by min/max thrust",
                          _param_mpc_thr_hover.get());
    }

    if (!_param_mpc_use_hte.get() || !_hover_thrust_initialized) {
      _control.setHoverThrust(_param_mpc_thr_hover.get());
      _hover_thrust_initialized = true;
    }

    // Set keep heading parameters
    _control.setKeepHeading(_param_df_yaw_hold_en.get(),
                            _param_df_yaw_hold.get());
    _control.setYawSpeedPidEnabled(_param_df_yawspeed_pid_en.get() != 0);
    _control.setFineYawEnabled(_param_df_yaw_fine_en.get() != 0);
    _control.setMaxYawRate(_param_df_yawspeed_maxr.get());
    _control.setMaxYawAcceleration(_param_df_yaw_acc_max.get());

    // Set yaw speed PID gains
    _control.setYawSpeedGains(
        _param_df_yawspeed_p.get(),
        _param_df_yawspeed_i.get(),
        _param_df_yawspeed_d.get()
    );
    _control.setFineYawSpeedGains(
        _param_df_yaw_fine_err.get(),
        _param_df_yaw_fine_rate.get(),
        _param_df_yaw_fine_p.get(),
        _param_df_yaw_fine_i.get(),
        _param_df_yaw_fine_d.get(),
        _param_df_yaw_fine_ilim.get(),
        _param_df_yaw_fine_acc.get(),
        _param_df_yaw_fine_tol.get(),
        _param_df_yaw_fine_minr.get()
    );

    // initialize vectors from params and enforce constraints
  }
}

PositionControlStates MulticopterPositionControl::set_vehicle_states(
    const vehicle_local_position_s &vehicle_local_position, const float dt_s) {
  PositionControlStates states;

  const Vector2f position_xy(vehicle_local_position.x,
                             vehicle_local_position.y);

  // only set position states if valid and finite
  if (vehicle_local_position.xy_valid && position_xy.isAllFinite()) {
    states.position.xy() = position_xy;

  } else {
    states.position(0) = states.position(1) = NAN;
  }

  if (PX4_ISFINITE(vehicle_local_position.z) &&
      vehicle_local_position.z_valid) {
    states.position(2) = vehicle_local_position.z;

  } else {
    states.position(2) = NAN;
  }

  const Vector2f velocity_xy(vehicle_local_position.vx,
                             vehicle_local_position.vy);

  if (vehicle_local_position.v_xy_valid && velocity_xy.isAllFinite()) {
    const Vector2f vel_xy_prev = _vel_xy_lp_filter.getState();

    // vel xy notch filter, then low pass filter
    states.velocity.xy() =
        _vel_xy_lp_filter.update(_vel_xy_notch_filter.apply(velocity_xy));

    // vel xy derivative low pass filter
    states.acceleration.xy() = _vel_deriv_xy_lp_filter.update(
        (_vel_xy_lp_filter.getState() - vel_xy_prev) / dt_s);

  } else {
    states.velocity(0) = states.velocity(1) = NAN;
    states.acceleration(0) = states.acceleration(1) = NAN;

    // reset filters to prevent acceleration spikes when regaining velocity
    _vel_xy_lp_filter.reset({});
    _vel_xy_notch_filter.reset();
    _vel_deriv_xy_lp_filter.reset({});
  }

  if (PX4_ISFINITE(vehicle_local_position.vz) &&
      vehicle_local_position.v_z_valid) {

    const float vel_z_prev = _vel_z_lp_filter.getState();

    // vel z notch filter, then low pass filter
    states.velocity(2) = _vel_z_lp_filter.update(
        _vel_z_notch_filter.apply(vehicle_local_position.vz));

    // vel z derivative low pass filter
    states.acceleration(2) = _vel_deriv_z_lp_filter.update(
        (_vel_z_lp_filter.getState() - vel_z_prev) / dt_s);

  } else {
    states.velocity(2) = NAN;
    states.acceleration(2) = NAN;

    // reset filters to prevent acceleration spikes when regaining velocity
    _vel_z_lp_filter.reset({});
    _vel_z_notch_filter.reset();
    _vel_deriv_z_lp_filter.reset({});
  }

  states.yaw = vehicle_local_position.heading;

  vehicle_angular_velocity_s angular_velocity{};

  if (_vehicle_angular_velocity_sub.copy(&angular_velocity) &&
      hrt_elapsed_time(&angular_velocity.timestamp_sample) < 100_ms &&
      PX4_ISFINITE(angular_velocity.xyz[2])) {
    states.yaw_rate = angular_velocity.xyz[2];
    return states;
  }

  // Fallback only; the gyro yaw rate above is preferred for braking.
  static float prev_heading = vehicle_local_position.heading;
  static uint64_t prev_timestamp = vehicle_local_position.timestamp;

  if (prev_timestamp > 0 && dt_s > 0.001f) {
    float heading_diff = vehicle_local_position.heading - prev_heading;
    // Wrap heading difference to [-pi, pi]
    while (heading_diff > M_PI_F) heading_diff -= 2.0f * M_PI_F;
    while (heading_diff < -M_PI_F) heading_diff += 2.0f * M_PI_F;
    states.yaw_rate = heading_diff / dt_s;
  } else {
    states.yaw_rate = 0.0f;
  }

  prev_heading = vehicle_local_position.heading;
  prev_timestamp = vehicle_local_position.timestamp;

  return states;
}

void MulticopterPositionControl::Run() {
  if (should_exit()) {
    _local_pos_sub.unregisterCallback();
    exit_and_cleanup();
    return;
  }

  // reschedule backup
  ScheduleDelayed(100_ms);

  parameters_update(false);

  perf_begin(_cycle_perf);
  vehicle_local_position_s vehicle_local_position;

  if (_local_pos_sub.update(&vehicle_local_position)) {
    const float dt = math::constrain(
        ((vehicle_local_position.timestamp_sample - _time_stamp_last_loop) *
         1e-6f),
        0.002f, 0.04f);
    _time_stamp_last_loop = vehicle_local_position.timestamp_sample;

    _sample_interval_s.update(dt);

    if (_vehicle_control_mode_sub.updated()) {
      const bool previous_position_control_enabled =
          _vehicle_control_mode.flag_multicopter_position_control_enabled;

      if (_vehicle_control_mode_sub.update(&_vehicle_control_mode)) {
        if (!previous_position_control_enabled &&
            _vehicle_control_mode.flag_multicopter_position_control_enabled) {
          _time_position_control_enabled = _vehicle_control_mode.timestamp;

        } else if (previous_position_control_enabled &&
                   !_vehicle_control_mode
                        .flag_multicopter_position_control_enabled) {
          // clear existing setpoint when controller is no longer active
          _setpoint = PositionControl::empty_trajectory_setpoint;
        }
      }
    }

    _vehicle_land_detected_sub.update(&_vehicle_land_detected);

    if (_param_mpc_use_hte.get()) {
      hover_thrust_estimate_s hte;

      if (_hover_thrust_estimate_sub.update(&hte)) {
        if (hte.valid) {
          _control.updateHoverThrust(hte.hover_thrust);
        }
      }
    }

    PositionControlStates states{
        set_vehicle_states(vehicle_local_position, dt)};

    // If a goto setpoint is available this publishes a trajectory setpoint to
    // go there If trajectory_setpoint is published elsewhere, do not use the
    // goto setpoint
    const bool goto_setpoint_enable =
        _vehicle_control_mode.flag_multicopter_position_control_enabled &&
        !_trajectory_setpoint_sub.updated();

    if (_goto_control.checkForSetpoint(vehicle_local_position.timestamp_sample,
                                       goto_setpoint_enable)) {
      _goto_control.update(dt, states.position, states.yaw);
    }

//     const bool traj_updated = _trajectory_setpoint_sub.update(&_setpoint);
    _trajectory_setpoint_sub.update(&_setpoint);

    adjustSetpointForEKFResets(vehicle_local_position, _setpoint);

//     // [DBG_POS] mc_pos_control: received setpoint and conditions
//     static int dbg_mc_cnt = 0;
//     const bool dbg = (++dbg_mc_cnt % 50) == 0;
//     if (dbg) {
//       PX4_INFO("[DBG_POS] mc_pos: pos_ctrl_en=%d traj_updated=%d sp_ge_enabled=%d",
//                _vehicle_control_mode.flag_multicopter_position_control_enabled, traj_updated,
//                (int)(_setpoint.timestamp >= _time_position_control_enabled));
//       PX4_INFO("[DBG_POS] mc_pos: acc_sp[%.3f,%.3f] vel_sp[%.2f,%.2f] pos_sp[%.1f,%.1f]",
//                (double)_setpoint.acceleration[0], (double)_setpoint.acceleration[1],
//                (double)_setpoint.velocity[0], (double)_setpoint.velocity[1],
//                (double)_setpoint.position[0], (double)_setpoint.position[1]);
//     }

    // Debug: Log control mode and setpoint status
    if (_vehicle_control_mode.flag_multicopter_position_control_enabled) {
      // set failsafe setpoint if there hasn't been a new
      // trajectory setpoint since position control started
      if ((_setpoint.timestamp < _time_position_control_enabled) &&
          (vehicle_local_position.timestamp_sample >
           _time_position_control_enabled)) {
        // if (dbg) {
        //   PX4_WARN("[DBG_POS] mc_pos: FAILSAFE - sp_ts < enabled_ts, using failsafe setpoint");
        // }
        _setpoint = generateFailsafeSetpoint(
            vehicle_local_position.timestamp_sample, states, false);
      }
      // If we don't have a valid position setpoint, use current position for hold
      else if (!PX4_ISFINITE(_setpoint.position[0]) || !PX4_ISFINITE(_setpoint.position[1])) {
        // No valid position setpoint - set to current position for position hold
        if (PX4_ISFINITE(states.position(0)) && PX4_ISFINITE(states.position(1))) {
          _setpoint.position[0] = states.position(0);
          _setpoint.position[1] = states.position(1);
          _setpoint.position[2] = states.position(2);
          // Clear velocity setpoints for position hold
          _setpoint.velocity[0] = NAN;
          _setpoint.velocity[1] = NAN;
          _setpoint.velocity[2] = NAN;

          static int hold_msg_counter = 0;
          if (++hold_msg_counter >= 100) {
            hold_msg_counter = 0;
            POS_CTRL_INFO("[POS_CTRL] No valid position SP - holding at current pos[%.2f,%.2f,%.2f]",
                     (double)_setpoint.position[0], (double)_setpoint.position[1],
                     (double)_setpoint.position[2]);
          }
        }
      } else {
        static int setpoint_counter = 0;
        if (++setpoint_counter >= 50) {
          setpoint_counter = 0;
          POS_CTRL_INFO("[POS_CTRL] Using SP: pos[%.2f,%.2f,%.2f] vel[%.2f,%.2f,%.2f]",
                   (double)_setpoint.position[0], (double)_setpoint.position[1],
                   (double)_setpoint.position[2], (double)_setpoint.velocity[0],
                   (double)_setpoint.velocity[1], (double)_setpoint.velocity[2]);
        }
      }
    } else {
      static int control_disable_counter = 0;
      if (++control_disable_counter >= 100) {
        control_disable_counter = 0;
        POS_CTRL_INFO("[POS_CTRL] Control DISABLED");
      }
    }

    const bool enter_pos_ctrl = _vehicle_control_mode.flag_multicopter_position_control_enabled &&
                                (_setpoint.timestamp >= _time_position_control_enabled);

//     if (dbg && _vehicle_control_mode.flag_multicopter_position_control_enabled && !enter_pos_ctrl) {
//       PX4_WARN("[DBG_POS] mc_pos: NOT entering pos ctrl - sp_ts < enabled_ts (stale setpoint)");
//     }

    if (enter_pos_ctrl) {

      // Update vehicle constraints
      _vehicle_constraints_sub.update(&_vehicle_constraints);

      // Horizontal-only drone: no takeoff/landing logic needed
      // Always considered flying when armed

      // Set hover thrust (simplified - no dynamic updates)
      _control.setHoverThrust(_param_mpc_thr_hover.get());

      // Horizontal-only drone: no tilt limit (always level)
      _control.setTiltLimit(0.0f);

      // Set horizontal thrust limits
      _control.setThrustLimits(_param_mpc_thr_min.get(), _param_mpc_thr_max.get());

      float max_speed_xy = _param_mpc_xy_vel_max.get();

      if (PX4_ISFINITE(vehicle_local_position.vxy_max)) {
        max_speed_xy = math::min(max_speed_xy, vehicle_local_position.vxy_max);
      }

      // Set velocity limits (horizontal only, vertical speeds are 0)
      _control.setVelocityLimits(max_speed_xy, 0.0f, 0.0f);

      // DF_TGT_HOLD: stay above the IR beacon. When engaged, command NED
      // velocity setpoints from the tilt-compensated camera offset and let
      // the existing velocity loop do the rest. Sticks always win: any
      // deflection pauses tracking (falls through to the normal manual
      // path below) and centering the sticks re-captures the beacon.
      bool target_hold_active = false;

      {
        // Sticks deflected -> manual wins. No valid manual input at all
        // (bench test without RC, or RC loss in flight) counts as centered:
        // the vehicle keeps holding above the beacon.
        manual_control_setpoint_s manual{};
        const bool manual_fresh = _manual_control_setpoint_sub.copy(&manual)
                                  && manual.valid
                                  && hrt_elapsed_time(&manual.timestamp) < 500_ms;
        const bool sticks_centered = !manual_fresh
                                     || (fabsf(manual.pitch) < 0.1f && fabsf(manual.roll) < 0.1f);

        matrix::Vector2f target_vel_sp_ne;

        if (_target_hold.update(vehicle_local_position.dist_bottom,
                                vehicle_local_position.dist_bottom_valid,
                                vehicle_local_position.z, vehicle_local_position.z_valid,
                                _vehicle_control_mode.flag_armed,
                                sticks_centered, dt, target_vel_sp_ne)) {
          _setpoint.position[0] = NAN;
          _setpoint.position[1] = NAN;
          _setpoint.velocity[0] = target_vel_sp_ne(0);
          _setpoint.velocity[1] = target_vel_sp_ne(1);
          _setpoint.acceleration[0] = NAN;
          _setpoint.acceleration[1] = NAN;
          target_hold_active = true;
        }
      }

      // Fix NAN position setpoint before sending to controller
      if (!target_hold_active &&
          (!PX4_ISFINITE(_setpoint.position[0]) || !PX4_ISFINITE(_setpoint.position[1]))) {
        // No valid position setpoint - set to current position for position hold
        if (PX4_ISFINITE(states.position(0)) && PX4_ISFINITE(states.position(1))) {
          _setpoint.position[0] = states.position(0);
          _setpoint.position[1] = states.position(1);
          _setpoint.position[2] = states.position(2);
          // Clear velocity setpoints for position hold
          _setpoint.velocity[0] = NAN;
          _setpoint.velocity[1] = NAN;
          _setpoint.velocity[2] = NAN;

          static int fix_nan_counter = 0;
          if (++fix_nan_counter >= 100) {
            fix_nan_counter = 0;
            PX4_INFO("[FIX_NAN] Setting position SP to current: [%.2f,%.2f,%.2f]",
                     (double)_setpoint.position[0], (double)_setpoint.position[1],
                     (double)_setpoint.position[2]);
          }
        }
      }

      // DF_POS_RELAX fallback: when trajectory has no valid acc_sp, use sticks directly
      // (flight task may fail when estimator invalid; guarantees stick response)
      if (!target_hold_active && _param_df_pos_relax.get() == 1 &&
          (!PX4_ISFINITE(_setpoint.acceleration[0]) || !PX4_ISFINITE(_setpoint.acceleration[1]))) {
        manual_control_setpoint_s manual{};
        if (_manual_control_setpoint_sub.copy(&manual) && manual.valid &&
            hrt_elapsed_time(&manual.timestamp) < 200_ms) {
          const float acc_scale = _param_mpc_acc_hor.get();
          // Sticks are body frame: pitch = body forward, roll = body right.
          // Rotate body->NED by current heading; the thrust output is rotated
          // NED->body by the same heading downstream, so stick = body thrust
          // at any heading.
          const float acc_fwd = manual.pitch * acc_scale;
          const float acc_right = manual.roll * acc_scale;

          if (PX4_ISFINITE(states.yaw)) {
            const float cos_y = cosf(states.yaw);
            const float sin_y = sinf(states.yaw);
            _setpoint.acceleration[0] = acc_fwd * cos_y - acc_right * sin_y;
            _setpoint.acceleration[1] = acc_fwd * sin_y + acc_right * cos_y;

          } else {
            // no valid heading: keep legacy NED mapping
            _setpoint.acceleration[0] = acc_fwd;
            _setpoint.acceleration[1] = acc_right;
          }

          _setpoint.acceleration[2] = 0.f;
        //   if (dbg) {
        //     PX4_INFO("[DBG_POS] mc_pos: STICK FALLBACK acc[%.2f,%.2f] pitch=%.2f roll=%.2f",
        //              (double)_setpoint.acceleration[0], (double)_setpoint.acceleration[1],
        //              (double)manual.pitch, (double)manual.roll);
        //   }
        }
      }

      _control.setInputSetpoint(_setpoint);

      // Debug: Check if we have valid position and velocity data
      static int state_debug_counter = 0;
      if (++state_debug_counter >= 50) {
        state_debug_counter = 0;
        POS_CTRL_INFO("[STATES] Pos[%.2f,%.2f,%.2f] Vel[%.2f,%.2f,%.2f] Valid:XY=%d,Z=%d,VXY=%d,VZ=%d",
                 (double)states.position(0), (double)states.position(1), (double)states.position(2),
                 (double)states.velocity(0), (double)states.velocity(1), (double)states.velocity(2),
                 vehicle_local_position.xy_valid, vehicle_local_position.z_valid,
                 vehicle_local_position.v_xy_valid, vehicle_local_position.v_z_valid);
        POS_CTRL_INFO("[STATES] Acc[%.2f,%.2f,%.2f] Yaw:%.2f deg",
                 (double)states.acceleration(0), (double)states.acceleration(1),
                 (double)states.acceleration(2), (double)math::degrees(states.yaw));
      }

      // Horizontal-only drone: no vertical state updates needed

      if ((!PX4_ISFINITE(_setpoint.velocity[0]) ||
           !PX4_ISFINITE(_setpoint.velocity[1])) &&
          (!PX4_ISFINITE(_setpoint.position[0]) ||
           !PX4_ISFINITE(_setpoint.position[1]))) {
        // Horizontal velocity is not controlled, reset the integrators to avoid
        // over-corrections when starting again.
        _control.resetIntegralXY();
      }

      // DF_POS_RELAX: allow sticks->thrust when estimator has no valid xy position/velocity
      const bool xy_invalid = !PX4_ISFINITE(states.position(0)) ||
                              !PX4_ISFINITE(states.velocity(0));
      const bool relaxed = _param_df_pos_relax.get() == 1 && xy_invalid;
      _control.setPositionRelaxed(relaxed);

//       if (dbg) {
//         PX4_INFO("[DBG_POS] mc_pos: xy_invalid=%d relaxed=%d pos(0)=%.1f vel(0)=%.1f",
//                  xy_invalid, relaxed, (double)states.position(0), (double)states.velocity(0));
//       }

      _control.setState(states);

      // Debug: Log control state before update
      static int pre_control_counter = 0;
      if (++pre_control_counter >= 50) {
        pre_control_counter = 0;
        POS_CTRL_INFO("[PRE_CTRL] Setpoint Input - Pos SP[%.2f,%.2f] Vel SP[%.2f,%.2f] Acc SP[%.2f,%.2f]",
                 PX4_ISFINITE(_setpoint.position[0]) ? (double)_setpoint.position[0] : (double)NAN,
                 PX4_ISFINITE(_setpoint.position[1]) ? (double)_setpoint.position[1] : (double)NAN,
                 PX4_ISFINITE(_setpoint.velocity[0]) ? (double)_setpoint.velocity[0] : (double)NAN,
                 PX4_ISFINITE(_setpoint.velocity[1]) ? (double)_setpoint.velocity[1] : (double)NAN,
                 PX4_ISFINITE(_setpoint.acceleration[0]) ? (double)_setpoint.acceleration[0] : (double)NAN,
                 PX4_ISFINITE(_setpoint.acceleration[1]) ? (double)_setpoint.acceleration[1] : (double)NAN);
      }

      const hrt_abstime now = hrt_absolute_time();

      // Run position control
      bool control_success = _control.update(dt);

//       if (dbg) {
//         Vector3f thr;
//         _control.getThrustSetpoint(thr);
//         PX4_INFO("[DBG_POS] mc_pos: ctrl_ok=%d thr_sp[%.3f,%.3f,%.3f]",
//                  control_success, (double)thr(0), (double)thr(1), (double)thr(2));
//       }

      if (control_success) {
        // Valid control update - store for fallback
        _last_valid_setpoint = _setpoint;

        // Debug: Log control outputs after successful update
        static int post_control_counter = 0;
        if (++post_control_counter >= 50) {
          post_control_counter = 0;
          Vector3f thrust_sp;
          _control.getThrustSetpoint(thrust_sp);
          POS_CTRL_INFO("[POST_CTRL] Thrust SP (NED): [%.3f,%.3f,%.3f]",
                   (double)thrust_sp(0), (double)thrust_sp(1), (double)thrust_sp(2));

          // Log the local position setpoint which contains velocity and acceleration info
          vehicle_local_position_setpoint_s local_sp_debug{};
          _control.getLocalPositionSetpoint(local_sp_debug);
          POS_CTRL_INFO("[POST_CTRL] Local SP - Vel[%.3f,%.3f,%.3f] Acc[%.3f,%.3f,%.3f]",
                   (double)local_sp_debug.vx, (double)local_sp_debug.vy, (double)local_sp_debug.vz,
                   (double)local_sp_debug.acceleration[0], (double)local_sp_debug.acceleration[1],
                   (double)local_sp_debug.acceleration[2]);
        }
      } else {
        // Initial update failed - Try fallback if within timeout
        if (now < _last_valid_setpoint.timestamp + 200_ms) {
          POS_CTRL_WARN("[CTRL_UPDATE] Using last valid setpoint as fallback");
          // Use last valid setpoint
          adjustSetpointForEKFResets(vehicle_local_position,
                                     _last_valid_setpoint);
          _control.setInputSetpoint(_last_valid_setpoint);
        }

        // Still failing / not within timeout - Go to failsafe
        if (!_control.update(dt)) {
          POS_CTRL_WARN("[CTRL_UPDATE] Failsafe triggered - control update failed");

          _vehicle_constraints = {0, NAN, NAN, false, {}}; // reset constraints

          _control.setInputSetpoint(generateFailsafeSetpoint(
              vehicle_local_position.timestamp_sample, states, true));
          _control.setVelocityLimits(_param_mpc_xy_vel_max.get(),
                                     _param_mpc_z_vel_max_up.get(),
                                     _param_mpc_z_vel_max_dn.get());

          _control.update(dt);
        }
      }

      // Publish internal position control setpoints
      // on top of the input/feed-forward setpoints these containt the PID
      // corrections This message is used by other modules (such as
      // Landdetector) to determine vehicle intention.
      vehicle_local_position_setpoint_s local_pos_sp{};
      _control.getLocalPositionSetpoint(local_pos_sp);
      local_pos_sp.timestamp = hrt_absolute_time();
      _local_pos_sp_pub.publish(local_pos_sp);

      // For horizontal-only drone: publish rates setpoint to rate controller
      // This bypasses the attitude controller completely

      // Get the thrust vector from position controller (in NED frame)
      Vector3f thrust_sp_ned;
      _control.getThrustSetpoint(thrust_sp_ned);

      // DF_SWAY: add pendulum swing damping. Placed here, after the position
      // controller and before the NED->body rotation, on purpose:
      //   * it is downstream of PositionControl, so it still runs when
      //     _inputValid() fails - which is exactly the flow-less case it exists
      //     for (that failure is what left the thrust frozen in the no-flow log)
      //   * it works in NED, matching the frame the swing velocity is estimated
      //     in, and gets rotated to body by the existing code below
      // Input is vehicle_local_position.ax/ay: IMU + attitude derived, published
      // even when xy_valid == 0, so it does not depend on horizontal aiding.
      //
      // Held in reset while disarmed. This loop runs whenever position control
      // is enabled, armed or not, so the leaky integrator used to accumulate
      // whatever the vehicle felt while hanging or being handled before arming.
      // log_25: at the first armed sample the damper already held a 0.68 m/s
      // swing estimate and commanded 0.51 thrust, so the motors got a kick the
      // instant they were allowed to spin. Gating on flag_armed clears the
      // state on the disarm->arm edge (setEnabled resets on both edges); the
      // filters then settle from zero in about 3/(2*pi*DF_SWAY_HP) seconds.
      {
        _swing_damper.setEnabled(_param_df_sway_en.get() != 0 &&
                                 _vehicle_control_mode.flag_armed);
        _swing_damper.setGains(_param_df_sway_d.get(), _param_df_sway_max.get());
        _swing_damper.setFilters(_param_df_sway_hp.get(), _param_df_sway_lp.get());

        const Vector2f accel_ne(vehicle_local_position.ax,
                                vehicle_local_position.ay);
        const Vector2f sway = _swing_damper.update(accel_ne, dt);

        // Position-control contribution before the damper is added, so the two
        // can be told apart in the log.
        const Vector2f thrust_ctrl(thrust_sp_ned(0), thrust_sp_ned(1));

        // ---- DF_YAW_RESERVE: arbitrate the horizontal thrust budget --------
        //
        // Several features write this vector independently and their sum used to
        // be unbounded: position control alone can reach MPC_THR_MAX and the
        // damper adds up to DF_SWAY_MAX on top. Past full authority the
        // allocator clips per motor, which changes the DIRECTION of the push,
        // and a motor pinned at zero cannot produce the yaw differential at all.
        //
        // log_14_2000-01-01-00-15-32: a sustained 0.12 damper bias held motor 1
        // at 0.000 for 92% of samples (actuator_saturation[1] mean -1.80),
        // unallocated_torque[2] reached 0.079, and the vehicle drifted 45 deg
        // off a heading it had already reached while asking for +22 deg/s.
        // DF_YAW_PRIO_EN cannot fix that: re-allocation has nothing left to give
        // once a motor is at its limit.
        //
        // So cap the summed demand, keeping DF_YAW_RESERVE in hand for yaw, and
        // SCALE rather than clip so the direction survives and both
        // contributions yield proportionally.
        Vector2f thrust_sum = thrust_ctrl + sway;

        const float thrust_demand = thrust_sum.norm();
        const float thrust_budget = math::max(
            _param_mpc_thr_max.get() - _param_df_yaw_reserve.get(), 0.f);
        float thrust_scale = 1.f;

        if (thrust_demand > thrust_budget && thrust_demand > FLT_EPSILON) {
          thrust_scale = thrust_budget / thrust_demand;
          thrust_sum *= thrust_scale;
        }

        thrust_sp_ned(0) = thrust_sum(0);
        thrust_sp_ned(1) = thrust_sum(1);

        // One record of how the independently-enabled features are composing.
        // Without this there is nothing to distinguish "position control is
        // running" from "position control is coasting on a faded setpoint", and
        // several flights this week were spent inferring that from thrust
        // signatures after the fact.
        pos_control_health_s health{};
        health.input_valid = _control.inputValid();
        health.xy_vel_valid = vehicle_local_position.v_xy_valid;
        health.height_valid = vehicle_local_position.dist_bottom_valid;
        health.decay_scale = _control.invalidDecayScale();
        health.thrust_ctrl_n = thrust_ctrl(0);
        health.thrust_ctrl_e = thrust_ctrl(1);
        health.thrust_sway_n = sway(0);
        health.thrust_sway_e = sway(1);
        health.thrust_total_n = thrust_sp_ned(0);
        health.thrust_total_e = thrust_sp_ned(1);
        health.thrust_budget = thrust_budget;
        health.thrust_demand = thrust_demand;
        health.thrust_scale = thrust_scale;
        health.yaw_rate_sp = _control.getYawRateSetpoint();
        health.yaw_rate_sp_valid = PX4_ISFINITE(health.yaw_rate_sp);
        health.target_hold_active = target_hold_active;
        health.sway_active = _swing_damper.enabled() && accel_ne.isAllFinite();
        health.heading_hold_active = (_param_df_yaw_hold_en.get() != 0);
        health.timestamp = hrt_absolute_time();
        _pos_control_health_pub.publish(health);

        swing_damper_status_s sway_status{};
        sway_status.active = _swing_damper.enabled() && accel_ne.isAllFinite();
        sway_status.accel_n = _swing_damper.accel()(0);
        sway_status.accel_e = _swing_damper.accel()(1);
        sway_status.vel_n = _swing_damper.velocity()(0);
        sway_status.vel_e = _swing_damper.velocity()(1);
        sway_status.thrust_n = sway(0);
        sway_status.thrust_e = sway(1);
        sway_status.timestamp = hrt_absolute_time();
        _swing_damper_status_pub.publish(sway_status);
      }

      // Transform from NED to body frame using current yaw
      // Body frame: X = forward, Y = right, Z = down
      // NED frame: X = North, Y = East, Z = Down
      const float yaw = states.yaw;
      const float cos_yaw = cosf(yaw);
      const float sin_yaw = sinf(yaw);

      // Rotate from NED to body frame
      float thrust_body_x =
          thrust_sp_ned(0) * cos_yaw + thrust_sp_ned(1) * sin_yaw; // Forward
      float thrust_body_y =
          -thrust_sp_ned(0) * sin_yaw + thrust_sp_ned(1) * cos_yaw; // Right

      // Debug: Log thrust transformation
      static int thrust_transform_counter = 0;
      if (++thrust_transform_counter >= 50) {
        thrust_transform_counter = 0;
        POS_CTRL_INFO("[THRUST_TRANS] NED[%.3f,%.3f,%.3f] -> Body[%.3f,%.3f,0] | Yaw:%.1f deg",
                 (double)thrust_sp_ned(0), (double)thrust_sp_ned(1), (double)thrust_sp_ned(2),
                 (double)thrust_body_x, (double)thrust_body_y, (double)math::degrees(yaw));
      }

      // Publish rates setpoint with zero rates and our thrust values
      // The rate controller will use the thrust and apply zero rate control
      vehicle_rates_setpoint_s rates_sp{};
      rates_sp.roll = 0.0f;  // No roll rate
      rates_sp.pitch = 0.0f; // No pitch rate
      // Yaw rate from position controller, with a NAN backstop.
      //
      // A NAN here silently disables yaw control entirely: the rate loop cannot
      // act on it, torque collapses to ~0 and the vehicle spins freely. Seen in
      // log_5_2026-8-18-09-47-18: vehicle_rates_setpoint.yaw was NAN for all 646
      // armed samples and the airframe made three full turns (mean 86.8 deg/s,
      // peak 190) in 13 s while torque_z stayed inside +-0.03.
      //
      // The NAN originates upstream - the flight task publishes
      // trajectory_setpoint.yawspeed = NAN, and with no optical flow the heading
      // path that should overwrite it is not producing a finite value
      // (heading_good_for_control was true only 15% of the time).
      //
      // Falling back to zero is not merely "safe": commanding zero yaw RATE is
      // exactly the anti-spin behaviour wanted here, because the rate loop then
      // damps the spin using the gyro directly. Note that zero yaw ACCELERATION
      // would be the wrong target - a constant-rate spin already has that.
      const float yaw_rate_sp_raw = _control.getYawRateSetpoint();
      rates_sp.yaw = PX4_ISFINITE(yaw_rate_sp_raw) ? yaw_rate_sp_raw : 0.f;

      // Set thrust in body frame - this is what actually moves the drone
      rates_sp.thrust_body[0] = thrust_body_x; // Forward/backward thrust
      rates_sp.thrust_body[1] = thrust_body_y; // Left/right thrust
      rates_sp.thrust_body[2] = 0.0f;          // No vertical thrust

      // Debug: Log thrust body (removed - already logged above)

      rates_sp.timestamp = hrt_absolute_time();
      _vehicle_rates_setpoint_pub.publish(rates_sp);

      // Still publish attitude setpoint for compatibility (but it won't be
      // used)
      vehicle_attitude_setpoint_s attitude_setpoint{};
      _control.getAttitudeSetpoint(attitude_setpoint);
      attitude_setpoint.timestamp = hrt_absolute_time();
      _vehicle_attitude_setpoint_pub.publish(attitude_setpoint);

    } else {
      // Horizontal-only drone: no takeoff state machine needed
      // Just reset integral when not in position control mode
      _control.resetIntegral();
    }

    // Horizontal-only drone: no takeoff status to publish
  }

  perf_end(_cycle_perf);
}

trajectory_setpoint_s MulticopterPositionControl::generateFailsafeSetpoint(
    const hrt_abstime &now, const PositionControlStates &states, bool warn) {
  // rate limit the warnings
  warn = warn && (now - _last_warn) > 2_s;

  if (warn) {
    PX4_WARN("invalid setpoints");
    _last_warn = now;
  }

  trajectory_setpoint_s failsafe_setpoint =
      PositionControl::empty_trajectory_setpoint;
  failsafe_setpoint.timestamp = now;

  if (Vector2f(states.velocity).isAllFinite()) {
    // For horizontal-only drone: set position setpoint to current position for
    // position hold
    if (PX4_ISFINITE(states.position(0)) && PX4_ISFINITE(states.position(1))) {
      failsafe_setpoint.position[0] =
          states.position(0); // Hold current X position
      failsafe_setpoint.position[1] =
          states.position(1); // Hold current Y position
    }
    // Set velocity to zero for smooth stop
    failsafe_setpoint.velocity[0] = failsafe_setpoint.velocity[1] = 0.f;

    if (warn) {
      PX4_WARN("Failsafe: stop and hold position");
    }

  } else {
    // Horizontal-only drone: no vertical control in failsafe
    failsafe_setpoint.acceleration[0] = failsafe_setpoint.acceleration[1] = 0.f;
    failsafe_setpoint.velocity[2] = 0.0f;  // No vertical velocity

    if (warn) {
      PX4_WARN("Failsafe: horizontal hold only");
    }
  }

  if (PX4_ISFINITE(states.velocity(2))) {
    // don't move along z if we can stop in all dimensions
    if (!PX4_ISFINITE(failsafe_setpoint.velocity[2])) {
      failsafe_setpoint.velocity[2] = 0.f;
    }

  } else {
    // emergency descend with a bit below hover thrust
    failsafe_setpoint.velocity[2] = NAN;
    failsafe_setpoint.acceleration[2] = .3f;

    if (warn) {
      PX4_WARN("Failsafe: blind descent");
    }
  }

  return failsafe_setpoint;
}

void MulticopterPositionControl::adjustSetpointForEKFResets(
    const vehicle_local_position_s &vehicle_local_position,
    trajectory_setpoint_s &setpoint) {
  if ((setpoint.timestamp != 0) &&
      (setpoint.timestamp < vehicle_local_position.timestamp)) {
    if (vehicle_local_position.vxy_reset_counter != _vxy_reset_counter) {
      setpoint.velocity[0] += vehicle_local_position.delta_vxy[0];
      setpoint.velocity[1] += vehicle_local_position.delta_vxy[1];
    }

    if (vehicle_local_position.vz_reset_counter != _vz_reset_counter) {
      setpoint.velocity[2] += vehicle_local_position.delta_vz;
    }

    if (vehicle_local_position.xy_reset_counter != _xy_reset_counter) {
      setpoint.position[0] += vehicle_local_position.delta_xy[0];
      setpoint.position[1] += vehicle_local_position.delta_xy[1];
    }

    if (vehicle_local_position.z_reset_counter != _z_reset_counter) {
      setpoint.position[2] += vehicle_local_position.delta_z;
    }

    if (vehicle_local_position.heading_reset_counter !=
        _heading_reset_counter) {
      setpoint.yaw =
          wrap_pi(setpoint.yaw + vehicle_local_position.delta_heading);
    }
  }

  if (vehicle_local_position.vxy_reset_counter != _vxy_reset_counter) {
    _vel_xy_lp_filter.reset(_vel_xy_lp_filter.getState() +
                            Vector2f(vehicle_local_position.delta_vxy));
    _vel_xy_notch_filter.reset();
  }

  if (vehicle_local_position.vz_reset_counter != _vz_reset_counter) {
    _vel_z_lp_filter.reset(_vel_z_lp_filter.getState() +
                           vehicle_local_position.delta_vz);
    _vel_z_notch_filter.reset();
  }

  // save latest reset counters
  _vxy_reset_counter = vehicle_local_position.vxy_reset_counter;
  _vz_reset_counter = vehicle_local_position.vz_reset_counter;
  _xy_reset_counter = vehicle_local_position.xy_reset_counter;
  _z_reset_counter = vehicle_local_position.z_reset_counter;
  _heading_reset_counter = vehicle_local_position.heading_reset_counter;
}

int MulticopterPositionControl::task_spawn(int argc, char *argv[]) {
  bool vtol = false;

  if (argc > 1) {
    if (strcmp(argv[1], "vtol") == 0) {
      vtol = true;
    }
  }

  MulticopterPositionControl *instance = new MulticopterPositionControl(vtol);

  if (instance) {
    _object.store(instance);
    _task_id = task_id_is_work_queue;

    if (instance->init()) {
      return PX4_OK;
    }

  } else {
    PX4_ERR("alloc failed");
  }

  delete instance;
  _object.store(nullptr);
  _task_id = -1;

  return PX4_ERROR;
}

int MulticopterPositionControl::custom_command(int argc, char *argv[]) {
  return print_usage("unknown command");
}

int MulticopterPositionControl::print_usage(const char *reason) {
  if (reason) {
    PX4_WARN("%s\n", reason);
  }

  PRINT_MODULE_DESCRIPTION(
      R"DESCR_STR(
### Description
The controller has two loops: a P loop for position error and a PID loop for velocity error.
Output of the velocity controller is thrust vector that is split to thrust direction
(i.e. rotation matrix for multicopter orientation) and thrust scalar (i.e. multicopter thrust itself).

The controller doesn't use Euler angles for its work, they are generated only for more human-friendly control and
logging.
)DESCR_STR");

  PRINT_MODULE_USAGE_NAME("mc_pos_control", "controller");
  PRINT_MODULE_USAGE_COMMAND("start");
  PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
  PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

  return 0;
}

extern "C" __EXPORT int mc_pos_control_main(int argc, char *argv[]) {
  return MulticopterPositionControl::main(argc, argv);
}
