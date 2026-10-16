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

#include "TargetHoldCore.hpp"
#include <mathlib/mathlib.h>
#include <float.h>

using namespace matrix;

namespace target_hold
{

float TargetHoldCore::predictTime(const float h, const Gains &g)
{
	if (g.dr_bias <= FLT_EPSILON) {
		return g.pred_t;
	}

	return math::constrain((halfFootprintNarrow(h) - 0.025f) / g.dr_bias, 1.f, g.pred_t);
}

void TargetHoldCore::setState(const State s, const uint64_t now_us)
{
	_state = s;
	_state_enter_us = now_us;
}

void TargetHoldCore::reset()
{
	_state = State::IDLE;
	_height_scale = 1.f;
	_integral.zero();
	_offset_prev_valid = false;
}

bool TargetHoldCore::computeOffset(const Input &in, const float height_m, Vector2f &offset_ne) const
{
	// line-of-sight unit direction to the beacon in body frame
	Vector3f los_body(tanf(in.report.angle_x), tanf(in.report.angle_y), 1.f);
	los_body.normalize();

	// body -> NED with the full attitude removes the pendulum-swing phantom motion
	const Vector3f los_ned = in.q.rotateVector(los_body);

	if (los_ned(2) < MIN_DOWN_COMPONENT) {
		return false;
	}

	const float h = math::max(height_m, MIN_HEIGHT);
	const float scale = h / los_ned(2);
	offset_ne(0) = los_ned(0) * scale;
	offset_ne(1) = los_ned(1) * scale;

	// camera lever arm
	const Vector3f lever_body(_g.ofs_x, _g.ofs_y, 0.f);
	const Vector3f lever_ned = in.q.rotateVector(lever_body);
	offset_ne(0) += lever_ned(0);
	offset_ne(1) += lever_ned(1);

	return offset_ne.isAllFinite();
}

float TargetHoldCore::heightScaleRaw(const float height_m) const
{
	if (_g.h_ref <= FLT_EPSILON) {
		return 1.f;
	}

	const float k_min = math::constrain(_g.h_k, 0.05f, 1.f);
	return math::constrain(math::max(height_m, 0.f) / _g.h_ref, k_min, 1.f);
}

void TargetHoldCore::enterTrack(const Input &in, const Vector2f &offset, const float height_est)
{
	setState(State::TRACK, in.now_us);
	_offset_lpf.reset(offset);
	_derivative_lpf.reset(Vector2f{});
	_offset_prev_valid = false;
	_integral.zero();
	_height_scale = heightScaleRaw(height_est);
}

Output TargetHoldCore::update(const Input &in)
{
	Output out{};
	const float dt = math::constrain(in.dt, 0.002f, 0.1f);

	// ---- height: extrapolate from baro while the rangefinder is invalid ----
	float height_est = in.height_m;
	bool height_ok = in.height_valid;
	bool height_estimated = false;

	if (in.height_valid) {
		_last_valid_height = in.height_m;
		_last_valid_baro_z = in.baro_z;
		_have_valid_height = true;

	} else if (_have_valid_height && in.baro_z_valid) {
		height_est = _last_valid_height + (_last_valid_baro_z - in.baro_z);
		height_ok = true;
		height_estimated = true;
	}

	// ---- beacon validity (single threshold; hysteresis arrives in Task 3) ----
	const bool report_fresh = in.report.valid
				  && PX4_ISFINITE(in.report.angle_x) && PX4_ISFINITE(in.report.angle_y)
				  && (in.now_us - in.report.timestamp < REPORT_TIMEOUT_US);
	const bool target_valid = report_fresh && ((int32_t)in.report.spot_score >= _g.min_scr);

	Vector2f offset_meas{};
	const bool offset_ok = target_valid && in.have_attitude && height_ok && computeOffset(in, height_est, offset_meas);

	const bool shadow = !in.enabled || !in.sticks_centered || !in.armed;

	// ---- transitions ----
	switch (_state) {
	case State::IDLE:
	case State::LOST:
		if (offset_ok && offset_meas.norm() <= _g.max_r) {
			enterTrack(in, offset_meas, height_est);
		}

		break;

	case State::TRACK:
		if (!offset_ok) {
			reset();   // Task 3 replaces this with the COAST entry
		}

		break;

	default:
		break;
	}

	out.state = _state;
	out.t_state = tState(in.now_us);
	out.shadow = shadow;
	out.target_valid = target_valid;
	out.height = height_est;
	out.height_estimated = height_estimated;
	out.height_scale = _height_scale;
	out.integral = _integral;

	if (_state != State::TRACK) {
		return out;
	}

	// ---- height-based agility scale, low-passed ----
	{
		const float tau = 1.f / (2.f * (float)M_PI * HEIGHT_SCALE_LPF_HZ);
		const float alpha = dt / (tau + dt);
		_height_scale += alpha * (heightScaleRaw(height_est) - _height_scale);
	}

	const float hs = _height_scale;
	out.height_scale = hs;

	_offset_lpf.setParameters(dt, 1.f / (2.f * (float)M_PI * OFFSET_LPF_CUTOFF));
	_offset_lpf.update(offset_meas);
	const Vector2f offset_f = _offset_lpf.getState();

	Vector2f derivative{};

	if (_offset_prev_valid) {
		derivative = (offset_f - _offset_prev) / dt;
	}

	_offset_prev = offset_f;
	_offset_prev_valid = true;
	_derivative_lpf.setParameters(dt, 1.f / (2.f * (float)M_PI * DERIVATIVE_LPF_CUTOFF));
	_derivative_lpf.update(derivative);

	const float vmax = math::max(_g.vmax * hs, 0.05f);
	Vector2f vel_cmd = offset_f * (_g.p * hs) + _integral + _derivative_lpf.getState() * (_g.d * hs);

	out.offset = offset_f;

	if (shadow) {
		_integral.zero();
		out.integral.zero();
		out.vsp_raw = vel_cmd;
		out.vel_sp = (vel_cmd.norm() > vmax) ? Vector2f(vel_cmd.unit_or_zero() * vmax) : vel_cmd;
		out.active = false;
		return out;
	}

	// integrate only when not saturated (anti-windup)
	if (vel_cmd.norm() < vmax) {
		_integral += offset_f * (_g.i * hs) * dt;

		if (_integral.norm() > _g.ilim && _g.ilim > FLT_EPSILON) {
			_integral = _integral.unit_or_zero() * _g.ilim;
		}
	}

	out.vsp_raw = vel_cmd;

	if (vel_cmd.norm() > vmax) {
		vel_cmd = vel_cmd.unit_or_zero() * vmax;
	}

	out.vel_sp = vel_cmd;
	out.integral = _integral;
	out.active = true;
	return out;
}

} // namespace target_hold
