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
	_low_frames = 0;
	_edge_imminent = false;
	_loss_kind = LossKind::NONE;
	_use_pos = false;
	_vel_prev.zero();
	_carried_t = 0.f;
	_innov.zero();
	_innov_t = 0.f;
}

void TargetHoldCore::toLost(const uint64_t now_us)
{
	reset();
	_state = State::LOST;
	_state_enter_us = now_us;
}

void TargetHoldCore::tryReacquire(const Input &in, const Vector2f &offset_meas, const float height_est)
{
	const float t_loss = (float)(in.now_us - _loss_us) * 1e-6f;
	const float sigma = 0.025f + _g.dr_bias * t_loss;
	const float gate = 0.6f * halfFootprintNarrow(height_est) + 3.f * sigma;
	const Vector2f innov = offset_meas - _pred_offset;

	if (innov.norm() <= gate) {
		// same target: resume without a reset
		_innov = innov;
		_innov_t = t_loss;
		_loss_kind = LossKind::NONE;
		setState(State::TRACK, in.now_us);
		_offset_lpf.reset(offset_meas);
		_derivative_lpf.reset(Vector2f{});
		_offset_prev_valid = false;
		_low_frames = 0;
		return;
	}

	if (offset_meas.norm() <= _g.max_r) {
		// a different (or badly predicted) target: new capture
		_innov = innov;
		_innov_t = t_loss;
		_loss_kind = LossKind::NONE;
		enterTrack(in, offset_meas, height_est);
	}

	// else: far false spot, keep recovering
}

float TargetHoldCore::velCap(const float h, const float hs) const
{
	const float f = math::constrain((h - CAP_H_LO) / (CAP_H_HI - CAP_H_LO), 0.f, 1.f);
	return _g.vlow + f * (_g.vmax * hs - _g.vlow);
}

float TargetHoldCore::accCap(const float h) const
{
	const float f = math::constrain((h - CAP_H_LO) / (CAP_H_HI - CAP_H_LO), 0.f, 1.f);
	return _g.alow + f * (_g.ahi - _g.alow);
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
	offset_ne += leverNed(in);

	return offset_ne.isAllFinite();
}

// v turned clockwise (north toward east) by yaw
static Vector2f rotateYaw(const Vector2f &v, const float yaw)
{
	const float c = cosf(yaw);
	const float s = sinf(yaw);
	return Vector2f(c * v(0) - s * v(1), s * v(0) + c * v(1));
}

Vector2f TargetHoldCore::offsetBody(const Input &in) const
{
	if (_g.bkn_head_en) {
		// box-fixed offset seen from the vehicle: turned by the heading difference
		return rotateYaw(Vector2f(_g.bkn_ofs_fwd, _g.bkn_ofs_side), _g.bkn_head - matrix::Eulerf(in.q).psi());
	}

	return Vector2f(_g.ofs_x, _g.ofs_y);
}

Vector2f TargetHoldCore::leverNed(const Input &in) const
{
	if (_g.bkn_head_en) {
		// the box lies flat on the ground: heading only, independent of the vehicle attitude
		return rotateYaw(Vector2f(_g.bkn_ofs_fwd, _g.bkn_ofs_side), _g.bkn_head);
	}

	const Vector3f lever_ned = in.q.rotateVector(Vector3f(_g.ofs_x, _g.ofs_y, 0.f));
	return Vector2f(lever_ned(0), lever_ned(1));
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

void TargetHoldCore::onLoss(const Input &in, const bool flow_ok, const bool shadow)
{
	_loss_us = in.now_us;
	_loss_kind = _edge_imminent ? LossKind::EDGE : LossKind::DROPOUT;

	// undo the 2 Hz low-pass lag: d(offset)/dt = -v, so the true offset is
	// offset_f + tau * (-v)
	_offset_0 = _offset_lpf.getState();

	if (flow_ok) {
		_offset_0 -= vehicleVel(in) * TAU_LPF;
	}

	_pred_offset = _offset_0;
	_use_pos = in.xy_valid && PX4_ISFINITE(in.x) && PX4_ISFINITE(in.y);

	if (_use_pos) {
		_p_target = Vector2f(in.x, in.y) + _offset_0;
	}

	if (_g.coast_t <= FLT_EPSILON || !flow_ok || shadow) {
		// recovery disabled, nothing to dead-reckon with, or not allowed to command
		toLost(in.now_us);
		return;
	}

	setState(State::COAST, in.now_us);
}

Output TargetHoldCore::update(const Input &in)
{
	Output out{};

	if (_state_enter_us == 0) {
		_state_enter_us = in.now_us;
	}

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

	// ---- beacon validity with score hysteresis ----
	// enter at >= min_scr; while tracking, tolerate the band [scr_lo, min_scr);
	// below scr_lo on two consecutive reports (frames or heartbeats) is a loss.
	const bool new_report = in.report.timestamp != _last_report_ts;
	_last_report_ts = in.report.timestamp;

	const bool report_fresh = in.report.valid
				  && PX4_ISFINITE(in.report.angle_x) && PX4_ISFINITE(in.report.angle_y)
				  && (in.now_us - in.report.timestamp < REPORT_TIMEOUT_US);
	const int32_t score = (int32_t)in.report.spot_score;
	const bool in_track = (_state == State::TRACK);
	bool target_valid = false;

	if (!report_fresh) {
		_low_frames = 2;

	} else if (score >= _g.min_scr) {
		_low_frames = 0;
		target_valid = true;

	} else if (score >= _g.scr_lo && in_track) {
		_low_frames = 0;
		target_valid = true;

	} else {
		if (new_report && _low_frames < 2) {
			_low_frames++;
		}

		target_valid = in_track && _low_frames < 2;
	}

	// tolerated first low frame: stay in TRACK but do not integrate on it
	const bool suspect_frame = target_valid && report_fresh && score < _g.scr_lo;

	Vector2f offset_meas{};
	const bool offset_ok = target_valid && in.have_attitude && height_ok && computeOffset(in, height_est, offset_meas);

	// the unfiltered measurement of this frame: where the beacon is on the ground right now
	out.meas_valid = offset_ok;
	out.ofs_body = offsetBody(in);

	if (offset_ok) {
		out.meas = offset_meas - leverNed(in);
	}

	// geometric pre-warning: spot near the frame edge
	if (offset_ok && !suspect_frame && in.report.frame_width > 0 && in.report.frame_height > 0) {
		const float nx = fabsf(in.report.dx_px) / (0.5f * (float)in.report.frame_width);
		const float ny = fabsf(in.report.dy_px) / (0.5f * (float)in.report.frame_height);
		_edge_imminent = math::max(nx, ny) > EDGE_LATCH_FRACTION;
	}

	const bool shadow = !in.enabled || !in.sticks_centered || !in.armed;
	const bool flow_ok = in.v_xy_valid && PX4_ISFINITE(in.vx) && PX4_ISFINITE(in.vy);

	// EKF lateral position resets shift the stored target
	if (_use_pos && in.xy_reset_counter != _xy_reset_counter) {
		_p_target += in.delta_xy;
	}

	_xy_reset_counter = in.xy_reset_counter;

	// ---- transitions ----
	switch (_state) {
	case State::IDLE:
	case State::LOST:
		if (offset_ok && offset_meas.norm() <= _g.max_r) {
			enterTrack(in, offset_meas, height_est);
		}

		if (_state == State::LOST && (!in.enabled || !in.armed)) {
			setState(State::IDLE, in.now_us);
		}

		break;

	case State::TRACK:
		if (!offset_ok) {
			onLoss(in, flow_ok, shadow);
		}

		break;

	case State::COAST:
	case State::PREDICT:
	case State::SEEK:
		if (shadow || !flow_ok) {
			// sticks, disarm, flag off, or nothing to dead-reckon with
			toLost(in.now_us);
			break;
		}

		if (offset_ok) {
			tryReacquire(in, offset_meas, height_est);

		} else if (_state == State::COAST && tState(in.now_us) >= _g.coast_t) {
			if (_g.pred_t <= FLT_EPSILON) {
				toLost(in.now_us);

			} else {
				setState(State::PREDICT, in.now_us);
			}

		} else if (_state == State::PREDICT && tState(in.now_us) >= predictTime(height_est, _g)) {
			if (_g.seek_t <= FLT_EPSILON) {
				toLost(in.now_us);

			} else {
				setState(State::SEEK, in.now_us);
				_seek_outbound = true;
				_seek_u = (_offset_0.norm() >= 0.01f) ? Vector2f(_offset_0.unit_or_zero()) : Vector2f{};
			}

		} else if (_state == State::SEEK && tState(in.now_us) >= _g.seek_t) {
			toLost(in.now_us);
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
	out.loss_kind = _loss_kind;
	out.innov = _innov;
	out.innov_t = _innov_t;

	// keep logging a beacon seen outside the capture radius
	if (offset_ok && (_state == State::IDLE || _state == State::LOST)) {
		out.offset = offset_meas;
		out.beacon = offset_meas - leverNed(in);
		out.beacon_valid = true;
	}

	const bool recovering = (_state == State::COAST || _state == State::PREDICT || _state == State::SEEK);

	if (_state != State::TRACK && !recovering) {
		_vel_prev.zero();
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

	// ---- offset driving the PID ----
	Vector2f offset_ctrl{};
	Vector2f derivative_f{};

	if (_state == State::TRACK) {
		if (suspect_frame) {
			// tolerated low-score frame: its angles are junk. Coast on the last
			// good filtered offset; do not feed the filters (they seed the prediction).
			offset_ctrl = _offset_lpf.getState();
			derivative_f = _derivative_lpf.getState();

		} else {
			_offset_lpf.setParameters(dt, 1.f / (2.f * (float)M_PI * OFFSET_LPF_CUTOFF));
			_offset_lpf.update(offset_meas);
			offset_ctrl = _offset_lpf.getState();

			Vector2f derivative{};

			if (_offset_prev_valid) {
				derivative = (offset_ctrl - _offset_prev) / dt;
			}

			_offset_prev = offset_ctrl;
			_offset_prev_valid = true;
			_derivative_lpf.setParameters(dt, 1.f / (2.f * (float)M_PI * DERIVATIVE_LPF_CUTOFF));
			_derivative_lpf.update(derivative);
			derivative_f = _derivative_lpf.getState();
		}

	} else {
		// propagate the prediction: absolute target position when the EKF has
		// one (survives resets via delta_xy), else integrate the velocity
		if (_use_pos && in.xy_valid && PX4_ISFINITE(in.x) && PX4_ISFINITE(in.y)) {
			_pred_offset = _p_target - Vector2f(in.x, in.y);

		} else {
			_pred_offset -= vehicleVel(in) * dt;
			_use_pos = false;
		}

		offset_ctrl = _pred_offset;     // no low-pass, no D on a prediction
		out.pred = _pred_offset;
		out.loss_kind = _loss_kind;
		out.pred_sigma = 0.025f + _g.dr_bias * (float)(in.now_us - _loss_us) * 1e-6f;

		if (_state == State::SEEK && _seek_u.norm() > 0.5f) {
			const float d_ext = _g.seek_ext * halfFootprintNarrow(height_est);
			const Vector2f to_seek = _pred_offset + _seek_u * d_ext;

			if (_seek_outbound && (to_seek.norm() < SEEK_REACHED_M || tState(in.now_us) >= 0.5f * _g.seek_t)) {
				_seek_outbound = false;
			}

			if (_seek_outbound) {
				offset_ctrl = to_seek;
			}
		}
	}

	out.offset = offset_ctrl;
	// the same vector without the lever: where the beacon is (seen, or dead-reckoned in recovery)
	out.beacon = offset_ctrl - leverNed(in);
	out.beacon_valid = true;

	const float vmax = math::max(_g.vmax * hs, 0.05f);
	Vector2f vel_cmd = offset_ctrl * (_g.p * hs) + _integral + derivative_f * (_g.d * hs);

	if (_state == State::TRACK && shadow) {
		_integral.zero();
		out.integral.zero();
		out.vsp_raw = vel_cmd;
		out.vel_sp = (vel_cmd.norm() > vmax) ? Vector2f(vel_cmd.unit_or_zero() * vmax) : vel_cmd;
		out.active = false;
		_vel_prev.zero();
		return out;
	}

	const bool limits_active = recovering || _g.lim_en;
	const float eff_cap = limits_active ? math::min(vmax, math::max(velCap(height_est, hs), 0.05f)) : vmax;

	// ---- integrator: runs in TRACK, frozen in COAST/PREDICT, decays in SEEK ----
	if (_state == State::TRACK) {
		if (suspect_frame) {
			out.integ_frozen = true;

		} else if (vel_cmd.norm() < eff_cap) {
			_integral += offset_ctrl * (_g.i * hs) * dt;

			if (_integral.norm() > _g.ilim && _g.ilim > FLT_EPSILON) {
				_integral = _integral.unit_or_zero() * _g.ilim;
			}
		}

	} else if (_state == State::SEEK) {
		_integral *= expf(-dt / 2.f);
		out.integ_frozen = false;

	} else {
		out.integ_frozen = true;
	}

	out.vsp_raw = vel_cmd;

	out.limits_active = limits_active;

	if (limits_active) {
		if (vel_cmd.norm() > eff_cap) {
			vel_cmd = vel_cmd.unit_or_zero() * eff_cap;
		}

		const float dv_max = accCap(height_est) * dt;
		const Vector2f dv = vel_cmd - _vel_prev;

		if (dv.norm() > dv_max) {
			vel_cmd = _vel_prev + dv.unit_or_zero() * dv_max;
		}

	} else if (vel_cmd.norm() > vmax) {
		vel_cmd = vel_cmd.unit_or_zero() * vmax;
	}

	if (recovering && height_est < _g.h_min) {
		// too low for any lateral manoeuvre: hold on flow, keep the timers running
		vel_cmd.zero();
	}

	// carried-away flag: EKF velocity opposing the command faster than the cap
	if (_state == State::TRACK && flow_ok) {
		const Vector2f v = vehicleVel(in);
		const bool opposing = (v.dot(vel_cmd) < 0.f) && (v.norm() > velCap(height_est, hs));
		_carried_t = opposing ? _carried_t + dt : 0.f;

	} else {
		_carried_t = 0.f;
	}

	out.carried = _carried_t >= CARRIED_T;

	_vel_prev = vel_cmd;
	out.vel_sp = vel_cmd;
	out.integral = _integral;
	out.active = true;
	return out;
}

} // namespace target_hold
