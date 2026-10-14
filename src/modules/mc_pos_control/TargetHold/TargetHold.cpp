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

#include "TargetHold.hpp"

#include <mathlib/mathlib.h>

using namespace matrix;

bool TargetHold::computeOffset(const float height_m, Vector2f &offset_ne)
{
	// line-of-sight unit direction to the beacon in body frame
	// angle_x: + = target toward body +X (forward), angle_y: + = target toward +Y (right)
	Vector3f los_body(tanf(_report.angle_x), tanf(_report.angle_y), 1.f);
	los_body.normalize();

	// body -> NED with the full attitude: removes the pendulum-swing phantom
	// motion (a tilted camera otherwise reports the beacon shifted by the
	// tilt angle even when nothing moved)
	const Vector3f los_ned = _q.rotateVector(los_body);

	if (los_ned(2) < MIN_DOWN_COMPONENT) {
		// line of sight not pointing sufficiently down: bogus geometry
		return false;
	}

	const float h = math::max(height_m, MIN_HEIGHT);
	const float scale = h / los_ned(2);

	offset_ne(0) = los_ned(0) * scale;
	offset_ne(1) = los_ned(1) * scale;

	// camera lever arm: beacon centered in image means the CAMERA is above
	// the target; shift so the hold point puts the vehicle reference over it
	const Vector3f lever_body(_param_df_tgt_ofs_x.get(), _param_df_tgt_ofs_y.get(), 0.f);
	const Vector3f lever_ned = _q.rotateVector(lever_body);
	offset_ne(0) += lever_ned(0);
	offset_ne(1) += lever_ned(1);

	return offset_ne.isAllFinite();
}

bool TargetHold::update(const float height_m, const bool height_valid, const float baro_z,
			const bool baro_z_valid, const bool armed, const bool sticks_centered,
			const float dt, Vector2f &vel_sp_ne)
{
	_ir_camera_report_sub.update(&_report);

	vehicle_attitude_s att;

	if (_vehicle_attitude_sub.update(&att)) {
		_q = Quatf(att.q);
		_have_attitude = true;
	}

	const hrt_abstime now = hrt_absolute_time();

	// spot_score gate: good detections report 127, junk frames 6-22 (log_122)
	const bool target_valid = _report.valid
				  && PX4_ISFINITE(_report.angle_x) && PX4_ISFINITE(_report.angle_y)
				  && (now - _report.timestamp < REPORT_TIMEOUT)
				  && ((int32_t)_report.spot_score >= _param_df_tgt_min_scr.get());

	// while the rangefinder/flow terrain estimate is invalid, extrapolate the last
	// known height using the (always-fused) baro/EKF down-position delta rather than
	// dropping height-above-target entirely
	float height_est = height_m;
	bool height_ok = height_valid;
	bool height_estimated = false;

	if (height_valid) {
		_last_valid_height = height_m;
		_last_valid_baro_z = baro_z;
		_have_valid_height = true;

	} else if (_have_valid_height && baro_z_valid) {
		height_est = _last_valid_height + (_last_valid_baro_z - baro_z);
		height_ok = true;
		height_estimated = true;
	}

	Vector2f offset_ne{};
	bool offset_ok = false;

	if (target_valid && _have_attitude && height_ok) {
		offset_ok = computeOffset(height_est, offset_ne);
	}

	if (!offset_ok) {
		reset();
		publishStatus(false, false, target_valid, height_est, height_estimated, offset_ne, Vector2f{});
		return false;
	}

	// Shadow mode: beacon in view but we must not command - the flag is off, the
	// sticks/commander are driving, or the vehicle is disarmed. The filters keep
	// running so the first command after engage starts from a settled offset and
	// derivative instead of a cold filter, and the integrator is held at zero so
	// nothing winds up while the motors cannot act (log_6 2026-10-14: a flag left
	// on while disarmed had 2.1 m/s^2 stored at the moment of arming).
	// Nothing is seeded from the sticks: the velocity setpoint feeds PX4's own
	// velocity loop, which already makes the handover smooth.
	const bool shadow = !enabled() || !sticks_centered || !armed;

	// engage only within the capture radius (don't chase distant/false spots);
	// once tracking, keep following without a radius so we don't drop mid-correction
	if (!_tracking) {
		if (offset_ne.norm() > _param_df_tgt_max_r.get()) {
			publishStatus(false, false, target_valid, height_est, height_estimated, offset_ne, Vector2f{});
			return false;
		}

		_tracking = true;
		_offset_lpf.reset(offset_ne);
		_derivative_lpf.reset(Vector2f{});
		_offset_prev_valid = false;
		_integral.zero();
		_height_scale = heightScaleRaw(height_est);
	}

	const float dt_c = math::constrain(dt, 0.002f, 0.1f);

	// DF_TGT_H_REF / DF_TGT_H_K: agility factor from height, low-passed so a
	// rangefinder glitch or the switch to the baro-extrapolated height cannot
	// step the gains. Applied to P/I/D and VMAX.
	{
		const float tau = 1.f / (2.f * (float)M_PI * HEIGHT_SCALE_LPF_HZ);
		const float alpha = dt_c / (tau + dt_c);
		_height_scale += alpha * (heightScaleRaw(height_est) - _height_scale);
	}

	const float hs = _height_scale;

	_offset_lpf.setParameters(dt_c, 1.f / (2.f * (float)M_PI * OFFSET_LPF_CUTOFF));
	_offset_lpf.update(offset_ne);
	const Vector2f offset_f = _offset_lpf.getState();

	// derivative on the filtered offset (DF_TGT_D, default 0)
	Vector2f derivative{};

	if (_offset_prev_valid) {
		derivative = (offset_f - _offset_prev) / dt_c;
	}

	_offset_prev = offset_f;
	_offset_prev_valid = true;

	_derivative_lpf.setParameters(dt_c, 1.f / (2.f * (float)M_PI * DERIVATIVE_LPF_CUTOFF));
	_derivative_lpf.update(derivative);

	const float vmax = math::max(_param_df_tgt_vmax.get() * hs, 0.05f);

	Vector2f vel_cmd = offset_f * (_param_df_tgt_p.get() * hs)
			   + _integral
			   + _derivative_lpf.getState() * (_param_df_tgt_d.get() * hs);

	if (shadow) {
		_integral.zero();
		const Vector2f vel_cmd_c = (vel_cmd.norm() > vmax) ? Vector2f(vel_cmd.unit_or_zero() * vmax) : vel_cmd;
		publishStatus(false, true, target_valid, height_est, height_estimated, offset_f, vel_cmd_c);
		return false;
	}

	// integrate only when the command is not saturated (anti-windup)
	if (vel_cmd.norm() < vmax) {
		_integral += offset_f * (_param_df_tgt_i.get() * hs) * dt_c;

		const float ilim = _param_df_tgt_ilim.get();

		if (_integral.norm() > ilim && ilim > FLT_EPSILON) {
			_integral = _integral.unit_or_zero() * ilim;
		}
	}

	if (vel_cmd.norm() > vmax) {
		vel_cmd = vel_cmd.unit_or_zero() * vmax;
	}

	vel_sp_ne = vel_cmd;

	publishStatus(true, false, target_valid, height_est, height_estimated, offset_f, vel_cmd);
	return true;
}

float TargetHold::heightScaleRaw(const float height_m) const
{
	const float h_ref = _param_df_tgt_h_ref.get();

	if (h_ref <= FLT_EPSILON) {
		return 1.f;  // disabled
	}

	const float k_min = math::constrain(_param_df_tgt_h_k.get(), 0.05f, 1.f);
	return math::constrain(math::max(height_m, 0.f) / h_ref, k_min, 1.f);
}

void TargetHold::reset()
{
	_tracking = false;
	_height_scale = 1.f;
	_integral.zero();
	_offset_prev_valid = false;
}

void TargetHold::publishStatus(const bool active, const bool shadow, const bool target_valid, const float height_m,
			       const bool height_estimated, const Vector2f &offset_ne, const Vector2f &vel_sp_ne)
{
	target_hold_status_s status{};
	status.active = active;
	status.shadow = shadow;
	status.target_valid = target_valid;
	status.height = height_m;
	status.height_estimated = height_estimated;
	status.height_scale = _height_scale;
	status.offset_n = offset_ne(0);
	status.offset_e = offset_ne(1);
	status.vel_cmd_n = vel_sp_ne(0);
	status.vel_cmd_e = vel_sp_ne(1);
	status.integral_n = _integral(0);
	status.integral_e = _integral(1);
	status.timestamp = hrt_absolute_time();
	_status_pub.publish(status);
}
