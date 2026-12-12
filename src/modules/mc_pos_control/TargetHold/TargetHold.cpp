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

using namespace matrix;
using namespace target_hold;

void TargetHold::loadGains()
{
	Gains g = _core.gains();
	g.p = _param_df_tgt_p.get();
	g.i = _param_df_tgt_i.get();
	g.d = _param_df_tgt_d.get();
	g.vmax = _param_df_tgt_vmax.get();
	g.ilim = _param_df_tgt_ilim.get();
	g.max_r = _param_df_tgt_max_r.get();
	g.ofs_x = _param_df_tgt_ofs_fwd.get();
	g.ofs_y = _param_df_tgt_ofs_side.get();
	g.bkn_head_en = _param_df_bkn_head_en.get() != 0;
	g.bkn_head = math::radians(_param_df_bkn_tgt_head.get());
	g.bkn_ofs_fwd = _param_df_bkn_ofs_fwd.get();
	g.bkn_ofs_side = _param_df_bkn_ofs_side.get();
	g.min_scr = _param_df_tgt_min_scr.get();
	g.h_ref = _param_df_tgt_h_ref.get();
	g.h_k = _param_df_tgt_h_k.get();
	g.scr_lo = _param_df_tgt_scr_lo.get();
	g.coast_t = _param_df_tgt_coast_t.get();
	g.pred_t = _param_df_tgt_pred_t.get();
	g.dr_bias = _param_df_tgt_dr_bias.get();
	g.seek_t = _param_df_tgt_seek_t.get();
	g.seek_ext = _param_df_tgt_seek_ext.get();
	g.vlow = _param_df_tgt_vlow.get();
	g.alow = _param_df_tgt_alow.get();
	g.ahi = _param_df_tgt_ahi.get();
	g.lim_en = _param_df_tgt_lim_en.get() != 0;
	g.h_min = _param_df_tgt_h_min.get();
	_core.setGains(g);
}

bool TargetHold::update(const vehicle_local_position_s &lpos, const bool armed, const bool sticks_centered,
			const float dt, Vector2f &vel_sp_ne)
{
	loadGains();

	ir_camera_report_s report;

	if (_ir_camera_report_sub.update(&report)) {
		_in.report.timestamp = report.timestamp;
		_in.report.valid = report.valid;
		_in.report.angle_x = report.angle_x;
		_in.report.angle_y = report.angle_y;
		_in.report.dx_px = report.dx_px;
		_in.report.dy_px = report.dy_px;
		_in.report.frame_width = report.frame_width;
		_in.report.frame_height = report.frame_height;
		_in.report.spot_score = report.spot_score;
	}

	vehicle_attitude_s att;

	if (_vehicle_attitude_sub.update(&att)) {
		_in.q = Quatf(att.q);
		_in.have_attitude = true;
	}

	_in.now_us = hrt_absolute_time();
	_in.dt = dt;
	_in.height_m = lpos.dist_bottom;
	_in.height_valid = lpos.dist_bottom_valid;
	_in.baro_z = lpos.z;
	_in.baro_z_valid = lpos.z_valid;
	_in.vx = lpos.vx;
	_in.vy = lpos.vy;
	_in.v_xy_valid = lpos.v_xy_valid;
	_in.x = lpos.x;
	_in.y = lpos.y;
	_in.xy_valid = lpos.xy_valid;
	_in.xy_reset_counter = lpos.xy_reset_counter;
	_in.delta_xy = Vector2f(lpos.delta_xy[0], lpos.delta_xy[1]);
	_in.armed = armed;
	_in.sticks_centered = sticks_centered;
	_in.enabled = enabled();

	const Output out = _core.update(_in);
	publishStatus(out);

	if (out.active) {
		vel_sp_ne = out.vel_sp;
	}

	return out.active;
}

void TargetHold::publishStatus(const Output &out)
{
	target_hold_status_s status{};
	status.active = out.active;
	status.shadow = out.shadow;
	status.target_valid = out.target_valid;
	status.height = out.height;
	status.height_estimated = out.height_estimated;
	status.height_scale = out.height_scale;
	status.offset_n = out.offset(0);
	status.offset_e = out.offset(1);
	status.beacon_n = out.beacon(0);
	status.beacon_e = out.beacon(1);
	status.beacon_valid = out.beacon_valid;
	status.meas_n = out.meas(0);
	status.meas_e = out.meas(1);
	status.meas_valid = out.meas_valid;
	status.ofs_fwd = out.ofs_body(0);
	status.ofs_side = out.ofs_body(1);
	status.vel_cmd_n = out.vel_sp(0);
	status.vel_cmd_e = out.vel_sp(1);
	status.integral_n = out.integral(0);
	status.integral_e = out.integral(1);
	status.state = (uint8_t)out.state;
	status.t_state = out.t_state;
	status.loss_kind = (uint8_t)out.loss_kind;
	status.pred_n = out.pred(0);
	status.pred_e = out.pred(1);
	status.pred_sigma = out.pred_sigma;
	status.innov_n = out.innov(0);
	status.innov_e = out.innov(1);
	status.innov_t = out.innov_t;
	status.vsp_raw_n = out.vsp_raw(0);
	status.vsp_raw_e = out.vsp_raw(1);
	status.integ_frozen = out.integ_frozen;
	status.carried = out.carried;
	status.limits_active = out.limits_active;
	status.timestamp = hrt_absolute_time();
	_status_pub.publish(status);
}
