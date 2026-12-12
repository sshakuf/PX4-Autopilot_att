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
 * @file TargetHoldCore.hpp
 *
 * Pure (no uORB, no params, no clock) core of the IR-beacon target-hold
 * controller: TRACK PID plus the COAST / PREDICT / SEEK / LOST recovery
 * state machine described in
 * docs/superpowers/specs/2026-10-16-beacon-lost-hold-seek-design.md.
 *
 * Host-testable: everything comes in through Input, everything goes out
 * through Output. TargetHold (the wrapper) owns the uORB plumbing.
 */

#pragma once

#include <stdint.h>
#include <px4_platform_common/defines.h>
#include <matrix/matrix/math.hpp>
#include <mathlib/math/filter/AlphaFilter.hpp>

namespace target_hold
{

// Wire contract with the ground station (DEBUG_FLOAT_ARRAY data[7]); do not renumber.
enum class State : uint8_t { IDLE = 0, TRACK = 1, COAST = 2, PREDICT = 3, SEEK = 4, LOST = 5 };
enum class LossKind : uint8_t { NONE = 0, DROPOUT = 1, EDGE = 2 };
static_assert((uint8_t)State::LOST == 5 && (uint8_t)LossKind::EDGE == 2, "wire contract with the ground station");

// Mirrors the DF_TGT_* parameters. Defaults equal the parameter defaults.
struct Gains {
	float p{0.5f};
	float i{0.05f};
	float d{0.f};
	float vmax{0.5f};       // m/s
	float ilim{0.3f};       // m/s
	float max_r{3.f};       // m, capture radius
	float ofs_x{0.f};       // m, camera lever arm body X
	float ofs_y{0.f};       // m, camera lever arm body Y
	bool bkn_head_en{false};  // DF_BKN_HEAD_EN: use bkn_ofs_* turned by bkn_head instead of ofs_x/y
	float bkn_head{0.f};      // rad, heading of the beacon box forward axis
	float bkn_ofs_fwd{0.f};   // m, beacon -> landing point along the box forward axis
	float bkn_ofs_side{0.f};  // m, beacon -> landing point to the right of the box forward axis
	int32_t min_scr{60};    // score to enter tracking
	int32_t scr_lo{40};     // score below which (2 frames) the beacon is lost
	float h_ref{0.5f};      // m, agility scale reference height
	float h_k{0.3f};        // agility scale floor
	float coast_t{0.35f};   // s
	float pred_t{5.f};      // s, upper clamp of predictTime()
	float dr_bias{0.04f};   // m/s, assumed dead-reckoning velocity bias
	float seek_t{4.f};      // s
	float seek_ext{0.8f};   // fraction of the narrow half-footprint
	float vlow{0.15f};      // m/s, velocity cap at 0.2 m
	float alow{0.5f};       // m/s^2, acceleration cap at 0.2 m
	float ahi{1.5f};        // m/s^2, acceleration cap at 1.0 m and above
	bool lim_en{false};     // apply caps in TRACK too
	float h_min{0.10f};     // m, below this recovery states hold on flow only
};

// Subset of ir_camera_report the core needs.
struct Report {
	uint64_t timestamp{0};
	bool valid{false};
	float angle_x{NAN};     // rad, + toward body +X
	float angle_y{NAN};     // rad, + toward body +Y
	float dx_px{0.f};
	float dy_px{0.f};
	uint16_t frame_width{1236};
	uint16_t frame_height{960};
	uint32_t spot_score{0};
};

struct Input {
	uint64_t now_us{0};
	float dt{0.01f};
	Report report{};
	matrix::Quatf q{};          // body -> NED
	bool have_attitude{false};
	float height_m{0.f};        // dist_bottom
	bool height_valid{false};
	float baro_z{0.f};          // vehicle_local_position.z (NED down)
	bool baro_z_valid{false};
	float vx{0.f};              // EKF NED velocity
	float vy{0.f};
	bool v_xy_valid{false};
	float x{0.f};               // EKF NED position
	float y{0.f};
	bool xy_valid{false};
	uint8_t xy_reset_counter{0};
	matrix::Vector2f delta_xy{};
	bool armed{false};
	bool sticks_centered{true};
	bool enabled{false};        // DF_TGT_HOLD_EN
};

struct Output {
	bool active{false};              // vel_sp is valid and must be commanded
	matrix::Vector2f vel_sp{};       // NED, after caps and slew
	State state{State::IDLE};
	float t_state{0.f};              // s in current state
	LossKind loss_kind{LossKind::NONE};
	bool shadow{false};
	bool target_valid{false};
	float height{0.f};
	bool height_estimated{false};
	float height_scale{1.f};
	matrix::Vector2f offset{};       // TRACK: filtered measured offset; recovery: predicted offset
	matrix::Vector2f beacon{};       // offset with the camera lever arm removed: the beacon on the ground relative to the camera, NED
	bool beacon_valid{false};        // beacon/offset carry a measurement (TRACK, IDLE/LOST sighting) or a prediction (recovery)
	matrix::Vector2f meas{};         // this frame's raw tilt-compensated measurement, lever removed (no filter, no prediction), NED
	bool meas_valid{false};          // meas computed from a valid report with attitude and height this cycle
	matrix::Vector2f ofs_body{};     // hold offset in use, body forward/right: DF_TGT_OFS_*, or DF_BKN_OFS_* turned by (box heading - vehicle heading)
	matrix::Vector2f pred{};         // predicted offset (recovery states), else zero
	float pred_sigma{0.f};           // m, 1 sigma of pred
	matrix::Vector2f innov{};        // measured - predicted at last reacquire
	float innov_t{0.f};              // s since loss at last reacquire
	matrix::Vector2f vsp_raw{};      // before caps/slew
	matrix::Vector2f integral{};
	bool integ_frozen{false};
	bool carried{false};
	bool limits_active{false};
};

class TargetHoldCore
{
public:
	void setGains(const Gains &g) { _g = g; }
	const Gains &gains() const { return _g; }

	Output update(const Input &in);
	void reset();
	State state() const { return _state; }
	float velCap(float h, float hs) const;
	matrix::Vector2f leverNed(const Input &in) const;  // hold offset in NED: DF_TGT_OFS_* by the current attitude, or DF_BKN_OFS_* by the box heading
	matrix::Vector2f offsetBody(const Input &in) const;  // the same offset as body forward/right
	float accCap(float h) const;

	static constexpr float TAN_HALF_FOV_Y = 0.4515f;   // tan(24.3 deg), narrow image axis
	static float halfFootprintNarrow(float h) { return h * TAN_HALF_FOV_Y; }
	static float predictTime(float h, const Gains &g);
	static constexpr uint64_t REPORT_TIMEOUT_US = 500000;

private:
	bool computeOffset(const Input &in, float height_m, matrix::Vector2f &offset_ne) const;
	float heightScaleRaw(float height_m) const;
	void enterTrack(const Input &in, const matrix::Vector2f &offset, float height_est);
	void setState(State s, uint64_t now_us);
	float tState(uint64_t now_us) const { return (float)(now_us - _state_enter_us) * 1e-6f; }
	void onLoss(const Input &in, bool flow_ok, bool shadow);
	void toLost(uint64_t now_us);
	void tryReacquire(const Input &in, const matrix::Vector2f &offset_meas, float height_est);
	matrix::Vector2f vehicleVel(const Input &in) const { return matrix::Vector2f(in.vx, in.vy); }

	static constexpr float TAU_LPF = 0.08f;              // s, 1/(2*pi*2 Hz)
	static constexpr float EDGE_LATCH_FRACTION = 0.75f;  // of the half-frame

	static constexpr float OFFSET_LPF_CUTOFF = 2.f;      // Hz
	static constexpr float DERIVATIVE_LPF_CUTOFF = 2.f;  // Hz
	static constexpr float MIN_HEIGHT = 0.1f;            // m, projection clamp
	static constexpr float HEIGHT_SCALE_LPF_HZ = 0.5f;
	static constexpr float MIN_DOWN_COMPONENT = 0.3f;
	static constexpr float CAP_H_LO = 0.2f;   // m
	static constexpr float CAP_H_HI = 1.0f;   // m
	static constexpr float CARRIED_T = 0.5f;  // s
	static constexpr float SEEK_REACHED_M = 0.02f;  // m

	Gains _g{};
	State _state{State::IDLE};
	uint64_t _state_enter_us{0};

	bool _have_valid_height{false};
	float _last_valid_height{0.f};
	float _last_valid_baro_z{0.f};

	AlphaFilter<matrix::Vector2f> _offset_lpf{};
	AlphaFilter<matrix::Vector2f> _derivative_lpf{};
	matrix::Vector2f _offset_prev{};
	bool _offset_prev_valid{false};
	matrix::Vector2f _integral{};
	float _height_scale{1.f};

	// loss detection
	uint64_t _last_report_ts{0};
	uint8_t _low_frames{0};
	bool _edge_imminent{false};

	// recovery
	uint64_t _loss_us{0};
	LossKind _loss_kind{LossKind::NONE};
	matrix::Vector2f _offset_0{};        // offset frozen at loss, lag-corrected
	matrix::Vector2f _pred_offset{};     // predicted offset to the target
	matrix::Vector2f _p_target{};        // absolute EKF position of the target (when _use_pos)
	bool _use_pos{false};
	uint8_t _xy_reset_counter{0};
	matrix::Vector2f _vel_prev{};        // last commanded velocity (continuity, slew)
	float _carried_t{0.f};
	bool _seek_outbound{true};
	matrix::Vector2f _seek_u{};          // unit vector of _offset_0, zero if unknown
	matrix::Vector2f _innov{};           // measured - predicted at last reacquire
	float _innov_t{0.f};                 // s since loss at last reacquire
};

} // namespace target_hold
