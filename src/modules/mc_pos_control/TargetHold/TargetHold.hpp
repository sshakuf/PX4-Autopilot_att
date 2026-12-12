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
 * @file TargetHold.hpp
 *
 * Stay-above-target controller for the downward-facing IR beacon camera.
 *
 * Thin uORB/parameter wrapper around target_hold::TargetHoldCore, which
 * holds the tilt-compensated offset, PID and recovery state machine.
 *
 * XY only - altitude is owned by the winch, heading by DF keep-heading.
 */

#pragma once

#include <px4_platform_common/module_params.h>
#include <drivers/drv_hrt.h>
#include <matrix/matrix/math.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/ir_camera_report.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/target_hold_status.h>
#include <TargetHoldCore.hpp>

using namespace time_literals;

class TargetHold : public ModuleParams
{
public:
	explicit TargetHold(ModuleParams *parent) : ModuleParams(parent)
	{
		// advertise immediately so the logger's optional-topic scan at arming
		// always finds the topic (first real publish can be later)
		_status_pub.advertise();
	}

	bool enabled() const { return _param_df_tgt_hold_en.get() != 0; }

	/**
	 * Run the target-hold controller.
	 *
	 * @param lpos vehicle_local_position: height (dist_bottom), baro z, EKF xy position and velocity
	 *             with their validity flags and the xy reset counter/delta
	 * @param armed vehicle armed
	 * @param sticks_centered no manual override active
	 * @param dt loop time [s]
	 * @param vel_sp_ne output: NED velocity setpoint [m/s]
	 * @return true when the controller is commanding and vel_sp_ne is valid
	 */
	bool update(const vehicle_local_position_s &lpos, bool armed, bool sticks_centered, float dt,
		    matrix::Vector2f &vel_sp_ne);

	void reset() { _core.reset(); }

	target_hold::State state() const { return _core.state(); }

private:
	void loadGains();
	void publishStatus(const target_hold::Output &out);

	uORB::Subscription _ir_camera_report_sub{ORB_ID(ir_camera_report)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Publication<target_hold_status_s> _status_pub{ORB_ID(target_hold_status)};

	target_hold::TargetHoldCore _core{};
	target_hold::Input _in{};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::DF_TGT_HOLD_EN>) _param_df_tgt_hold_en,
		(ParamFloat<px4::params::DF_TGT_P>) _param_df_tgt_p,
		(ParamFloat<px4::params::DF_TGT_I>) _param_df_tgt_i,
		(ParamFloat<px4::params::DF_TGT_D>) _param_df_tgt_d,
		(ParamFloat<px4::params::DF_TGT_VMAX>) _param_df_tgt_vmax,
		(ParamFloat<px4::params::DF_TGT_ILIM>) _param_df_tgt_ilim,
		(ParamFloat<px4::params::DF_TGT_MAX_R>) _param_df_tgt_max_r,
		(ParamFloat<px4::params::DF_TGT_OFS_FWD>) _param_df_tgt_ofs_fwd,
		(ParamFloat<px4::params::DF_TGT_OFS_SIDE>) _param_df_tgt_ofs_side,
		(ParamInt<px4::params::DF_BKN_HEAD_EN>) _param_df_bkn_head_en,
		(ParamFloat<px4::params::DF_BKN_TGT_HEAD>) _param_df_bkn_tgt_head,
		(ParamFloat<px4::params::DF_BKN_OFS_FWD>) _param_df_bkn_ofs_fwd,
		(ParamFloat<px4::params::DF_BKN_OFS_SIDE>) _param_df_bkn_ofs_side,
		(ParamInt<px4::params::DF_TGT_MIN_SCR>) _param_df_tgt_min_scr,
		(ParamFloat<px4::params::DF_TGT_H_REF>) _param_df_tgt_h_ref,
		(ParamFloat<px4::params::DF_TGT_H_K>) _param_df_tgt_h_k,
		(ParamInt<px4::params::DF_TGT_SCR_LO>) _param_df_tgt_scr_lo,
		(ParamFloat<px4::params::DF_TGT_COAST_T>) _param_df_tgt_coast_t,
		(ParamFloat<px4::params::DF_TGT_PRED_T>) _param_df_tgt_pred_t,
		(ParamFloat<px4::params::DF_TGT_DR_BIAS>) _param_df_tgt_dr_bias,
		(ParamFloat<px4::params::DF_TGT_SEEK_T>) _param_df_tgt_seek_t,
		(ParamFloat<px4::params::DF_TGT_SEEK_EXT>) _param_df_tgt_seek_ext,
		(ParamFloat<px4::params::DF_TGT_VLOW>) _param_df_tgt_vlow,
		(ParamFloat<px4::params::DF_TGT_ALOW>) _param_df_tgt_alow,
		(ParamFloat<px4::params::DF_TGT_AHI>) _param_df_tgt_ahi,
		(ParamInt<px4::params::DF_TGT_LIM_EN>) _param_df_tgt_lim_en,
		(ParamFloat<px4::params::DF_TGT_H_MIN>) _param_df_tgt_h_min
	)
};
