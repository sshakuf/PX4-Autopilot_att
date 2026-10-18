# Beacon Lost: Hold / Predict / Seek (PX4) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** When the IR beacon report goes invalid, the target-hold controller keeps commanding toward where the beacon was (coast, dead-reckon, seek along the last known vector) instead of resetting, and reports its state to the log and the ground station.

**Architecture:** The existing `TargetHold` class is split into a pure, host-testable core (`TargetHoldCore`: state machine, PID, prediction, limits; no uORB, no params, no clock) and a thin wrapper (`TargetHold`: params, subscriptions, status publication). The core is a `px4_add_library` with a gtest. The position controller passes the EKF position/velocity into the wrapper. The IR camera driver appends the hold state to its MAVLink debug array for the ground station.

**Tech Stack:** PX4 (C++14, matrix lib, AlphaFilter, uORB, px4_add_unit_gtest/gtest), board `micoair_h743-v2`.

**Spec:** `docs/superpowers/specs/2026-10-16-beacon-lost-hold-seek-design.md` (same worktree). Read it first; this plan argues from it.

## Global Constraints

- Work in the worktree `/Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/.worktrees/ir_cam_seek_beacon`, branch `ir_cam_seek_beacon`. Never `cd` to the main checkout.
- Firmware build: `make micoair_h743-v2_default`. Must stay warning-free in the touched files (PX4 builds with `-Werror`).
- Host unit tests: `make tests TESTFILTER=TargetHoldCore` (configures and builds `px4_sitl_test` the first time, several minutes; later runs are incremental). The test binary is `build/px4_sitl_test/unit-TargetHoldCore`.
- New params go in the existing `src/modules/mc_pos_control/multicopter_target_hold_params.c`; no CMake reconfigure needed. Param doc comments follow that file's style and cite `log_128` (2026-09-22).
- Fields appended to `.msg` files go at the end, each with a trailing `# comment` naming the param or condition (convention from commit `b566b277e7`).
- Camera geometry constants: narrow half-angle 24.3 deg, `tan(24.3 deg) = 0.4515`; frame 1236 x 960; `REPORT_TIMEOUT` 500 ms unchanged; offset low-pass 2 Hz (`tau_lpf = 0.08 s`).
- Default parameter values exactly as the spec section 4 table: `DF_TGT_SCR_LO 40`, `DF_TGT_COAST_T 0.35`, `DF_TGT_PRED_T 5.0`, `DF_TGT_DR_BIAS 0.04`, `DF_TGT_SEEK_T 4.0`, `DF_TGT_SEEK_EXT 0.8`, `DF_TGT_VLOW 0.15`, `DF_TGT_ALOW 0.5`, `DF_TGT_AHI 1.5`, `DF_TGT_LIM_EN 0`, `DF_TGT_H_MIN 0.10`.
- State enum values are a wire contract with the ground station: `0 idle, 1 track, 2 coast, 3 predict, 4 seek, 5 lost`. Loss kind: `0 none, 1 dropout, 2 edge`.
- Commit after every task with a message in the repo's style (`mc_pos_control: ...`, `ir_cam: ...`, `msg: ...`), ending with `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`.
- Do not refactor `SwingDamper`, `PositionControl` or the velocity loop.

## Review Focus

Inputs the spec implies but which are easy to get wrong; each has a pinned test in the owning task:

1. **Propagation sign.** A vehicle moving toward the target must shrink the predicted offset; the wrong sign diverges with a 5 s time constant and the vehicle flies away. Test in Task 4.
2. **Flow velocity dropping out mid-recovery.** The core must go to LOST and return inactive on that cycle, so the fallback and the invalid-decay fade run; it must not keep publishing a setpoint built from NaN velocity. Test in Task 8.
3. **Driver freeze window.** After a real loss the driver republishes the last spot with `valid = true`, a refreshed timestamp and the low score for 1 s, then zeros dx/dy and NaNs the angles. The core must declare loss on the low score, not wait for `valid` to drop, and the NaN-angle heartbeat afterwards must not crash or re-engage. Test in Task 3.
4. **A far false spot during recovery.** A sighting far outside the reacquire gate and outside the capture radius must not re-engage or abort the recovery. Test in Task 6.
5. **Disabling via parameters.** `DF_TGT_COAST_T = 0` must reproduce today's immediate-reset behaviour (loss -> inactive on the same cycle, integrator zero, re-engage through the radius). Test in Task 8.

---

### Task 1: Core library scaffold with a building gtest

**Files:**
- Create: `src/modules/mc_pos_control/TargetHold/CMakeLists.txt`
- Create: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.hpp`
- Create: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Create: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`
- Modify: `src/modules/mc_pos_control/CMakeLists.txt:34-56`

**Interfaces:**
- Produces: namespace `target_hold` with `enum class State`, `enum class LossKind`, structs `Gains`, `Report`, `Input`, `Output`, and class `TargetHoldCore` with `void setGains(const Gains &)`, `Output update(const Input &)`, `void reset()`, `State state() const`. Later tasks fill in behaviour; the types defined here are final.

- [ ] **Step 1: Write the failing test**

`src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`:

```cpp
#include <gtest/gtest.h>
#include <TargetHoldCore.hpp>

using namespace target_hold;

TEST(TargetHoldCore, StartsIdleAndInactive)
{
	TargetHoldCore core;
	Input in{};
	in.now_us = 1000000;
	in.dt = 0.01f;
	const Output out = core.update(in);
	EXPECT_EQ(core.state(), State::IDLE);
	EXPECT_FALSE(out.active);
	EXPECT_EQ(out.state, State::IDLE);
	EXPECT_FLOAT_EQ(out.vel_sp(0), 0.f);
	EXPECT_FLOAT_EQ(out.vel_sp(1), 0.f);
}
```

- [ ] **Step 2: Run it to verify it fails**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: CMake error, `TargetHoldCore.hpp` not found (the library does not exist yet).

- [ ] **Step 3: Create the header with the full public interface**

`src/modules/mc_pos_control/TargetHold/TargetHoldCore.hpp`:

```cpp
/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * (BSD 3-clause header: copy verbatim from TargetHold.hpp lines 1-32)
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

	static constexpr float TAN_HALF_FOV_Y = 0.4515f;   // tan(24.3 deg), narrow image axis
	static float halfFootprintNarrow(float h) { return h * TAN_HALF_FOV_Y; }
	static float predictTime(float h, const Gains &g);
	static constexpr uint64_t REPORT_TIMEOUT_US = 500000;

private:
	// filled in by later tasks
	Gains _g{};
	State _state{State::IDLE};
};

} // namespace target_hold
```

Copy the BSD header block from `TargetHold.hpp` lines 1-32 into the comment placeholder.

- [ ] **Step 4: Create the minimal source and CMake files**

`src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`:

```cpp
#include "TargetHoldCore.hpp"
#include <mathlib/mathlib.h>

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

void TargetHoldCore::reset()
{
	_state = State::IDLE;
}

Output TargetHoldCore::update(const Input &in)
{
	(void)in;
	Output out{};
	out.state = _state;
	return out;
}

} // namespace target_hold
```

`src/modules/mc_pos_control/TargetHold/CMakeLists.txt` (BSD header as in `Takeoff/CMakeLists.txt` lines 1-32, then):

```cmake
px4_add_library(TargetHoldCore
	TargetHoldCore.cpp
	TargetHoldCore.hpp
)
target_include_directories(TargetHoldCore PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(TargetHoldCore PUBLIC mathlib)

px4_add_unit_gtest(SRC TargetHoldCoreTest.cpp LINKLIBS TargetHoldCore)
```

Modify `src/modules/mc_pos_control/CMakeLists.txt`: add `add_subdirectory(TargetHold)` after `add_subdirectory(Takeoff)`, and add `TargetHoldCore` to `DEPENDS` (keep `TargetHold/TargetHold.cpp` and `.hpp` in `SRCS`; the wrapper stays in the module):

```cmake
add_subdirectory(GotoControl)
add_subdirectory(PositionControl)
add_subdirectory(Takeoff)
add_subdirectory(TargetHold)

px4_add_module(
	MODULE modules__mc_pos_control
	MAIN mc_pos_control
	COMPILE_FLAGS
	SRCS
		MulticopterPositionControl.cpp
		MulticopterPositionControl.hpp
		SwingDamper/SwingDamper.cpp
		SwingDamper/SwingDamper.hpp
		TargetHold/TargetHold.cpp
		TargetHold/TargetHold.hpp
	DEPENDS
		GotoControl
		PositionControl
		Takeoff
		TargetHoldCore
		controllib
		geo
		SlewRate
	)
```

- [ ] **Step 5: Run the test to verify it passes**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: `1/1 Test #...: unit-TargetHoldCore ... Passed`.

- [ ] **Step 6: Build the firmware to confirm the module still links**

Run: `make micoair_h743-v2_default`
Expected: success (the wrapper is unchanged so far).

- [ ] **Step 7: Commit**

```bash
git add src/modules/mc_pos_control/CMakeLists.txt src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: TargetHoldCore library scaffold with host gtest

Pure core for the target-hold controller so the recovery state machine
can be unit-tested on the host. No behaviour yet.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 2: Port today's TRACK behaviour into the core

**Files:**
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.hpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHold.hpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHold.cpp`
- Modify: `src/modules/mc_pos_control/MulticopterPositionControl.cpp:643-647`

**Interfaces:**
- Consumes: Task 1 types.
- Produces: `TargetHoldCore` reproducing the current `TargetHold::update` behaviour (height extrapolation, tilt-compensated offset, engage radius, shadow, PID with height scale, anti-windup). Wrapper signature becomes `bool TargetHold::update(const vehicle_local_position_s &lpos, bool armed, bool sticks_centered, float dt, matrix::Vector2f &vel_sp_ne)`. The test file gains a `Sim` fixture used by every later task.

- [ ] **Step 1: Write the failing tests**

Replace the contents of `TargetHoldCoreTest.cpp` with:

```cpp
#include <gtest/gtest.h>
#include <TargetHoldCore.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>
#include <math.h>

using namespace target_hold;
using matrix::Vector2f;
using matrix::Quatf;
using matrix::Eulerf;

// Level vehicle, yaw 0, so body X = north and body Y = east. A beacon at ground
// offset (n, e) from a camera at height h has bearing angle_x = atan(n/h),
// angle_y = atan(e/h).
struct Sim {
	TargetHoldCore core;
	Gains g{};
	Input in{};
	uint64_t t{1000000};

	Sim()
	{
		core.setGains(g);
		in.q = Quatf();
		in.have_attitude = true;
		in.height_m = 0.2f;
		in.height_valid = true;
		in.baro_z = -0.2f;
		in.baro_z_valid = true;
		in.armed = true;
		in.sticks_centered = true;
		in.enabled = true;
		in.v_xy_valid = true;
		in.xy_valid = true;
		in.dt = 0.01f;
		in.now_us = t;
	}

	void setGains() { core.setGains(g); }

	// beacon seen at ground offset (n, e) with the spot mid-frame
	void beacon(float n, float e, uint32_t score = 127)
	{
		in.report.valid = true;
		in.report.angle_x = atan2f(n, in.height_m);
		in.report.angle_y = atan2f(e, in.height_m);
		in.report.dx_px = 0.f;
		in.report.dy_px = 0.f;
		in.report.spot_score = score;
	}

	// what the driver publishes during its 1 s freeze: last spot, low score, valid
	void frozenLowScore(uint32_t score = 5)
	{
		in.report.valid = true;
		in.report.spot_score = score;
	}

	// what the driver publishes after the freeze: heartbeat, no target
	void heartbeat()
	{
		in.report.valid = false;
		in.report.angle_x = NAN;
		in.report.angle_y = NAN;
		in.report.dx_px = 0.f;
		in.report.dy_px = 0.f;
		in.report.spot_score = 0;
	}

	Output step(float dt = 0.01f)
	{
		t += (uint64_t)(dt * 1e6f);
		in.now_us = t;
		in.dt = dt;
		in.report.timestamp = t;   // every step delivers a report (frame or heartbeat)
		return core.update(in);
	}

	Output run(float seconds, float dt = 0.01f)
	{
		Output o{};
		const int n = (int)(seconds / dt + 0.5f);

		for (int k = 0; k < n; k++) { o = step(dt); }

		return o;
	}
};

TEST(TargetHoldCore, StartsIdleAndInactive)
{
	Sim s;
	const Output out = s.step();
	EXPECT_EQ(s.core.state(), State::IDLE);
	EXPECT_FALSE(out.active);
}

TEST(TargetHoldCore, EngagesWithinCaptureRadiusAndPushesTowardBeacon)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_TRUE(out.active);
	// P = 0.5, height scale at 0.2 m = max(0.2/0.5, 0.3) = 0.4 -> 0.5 * 0.4 * 0.10 = 0.02 m/s north
	EXPECT_NEAR(out.vel_sp(0), 0.02f, 0.002f);
	EXPECT_NEAR(out.vel_sp(1), 0.f, 0.001f);
	EXPECT_NEAR(out.offset(0), 0.10f, 0.005f);
}

TEST(TargetHoldCore, DoesNotEngageOutsideCaptureRadius)
{
	Sim s;
	s.in.height_m = 2.f;
	s.beacon(3.5f, 0.f);   // 3.5 m > DF_TGT_MAX_R 3.0
	const Output out = s.step();
	EXPECT_EQ(out.state, State::IDLE);
	EXPECT_FALSE(out.active);
}

TEST(TargetHoldCore, TiltCompensationRemovesPhantomOffset)
{
	// Beacon straight below, vehicle rolled +10 deg (right side down): the body
	// +Y axis now tips toward the ground, so the camera sees the spot 10 deg
	// toward +Y (NED->body of (0,0,1) is (0, sin(roll), cos(roll))), but the
	// ground offset must be ~0.
	Sim s;
	s.in.q = Quatf(Eulerf(math::radians(10.f), 0.f, 0.f));
	s.in.report.valid = true;
	s.in.report.angle_x = 0.f;
	s.in.report.angle_y = math::radians(10.f);    // spot appears toward +Y
	s.in.report.spot_score = 127;
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_NEAR(out.offset(1), 0.f, 0.01f);
}

TEST(TargetHoldCore, ShadowWhenDisabledKeepsIntegratorZeroAndReturnsInactive)
{
	Sim s;
	s.in.enabled = false;
	s.beacon(0.10f, 0.f);
	const Output out = s.run(2.f);
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_TRUE(out.shadow);
	EXPECT_FALSE(out.active);
	EXPECT_FLOAT_EQ(out.integral(0), 0.f);
}

TEST(TargetHoldCore, IntegratorAccumulatesAndIsClamped)
{
	Sim s;
	s.g.ilim = 0.05f;
	s.setGains();
	s.beacon(0.20f, 0.f);
	const Output out = s.run(20.f);
	EXPECT_GT(out.integral(0), 0.04f);
	EXPECT_LE(out.integral.norm(), 0.05f + 1e-4f);
}

TEST(TargetHoldCore, HeightExtrapolatedFromBaroWhenRangefinderInvalid)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.step();
	s.in.height_valid = false;
	s.in.baro_z = -0.5f;   // climbed 0.3 m by baro
	const Output out = s.step();
	EXPECT_TRUE(out.height_estimated);
	EXPECT_NEAR(out.height, 0.5f, 0.01f);
}

TEST(TargetHoldCore, PredictTimeFollowsHeight)
{
	Gains g{};
	EXPECT_NEAR(TargetHoldCore::predictTime(0.2f, g), 1.63f, 0.05f);
	EXPECT_NEAR(TargetHoldCore::predictTime(0.5f, g), 5.0f, 0.05f);
	EXPECT_NEAR(TargetHoldCore::predictTime(1.0f, g), 5.0f, 0.01f);
	EXPECT_NEAR(TargetHoldCore::predictTime(0.05f, g), 1.0f, 0.01f);   // clamped low
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: `EngagesWithinCaptureRadius...`, `TiltCompensation...`, `Shadow...`, `Integrator...`, `HeightExtrapolated...` FAIL (state stays IDLE); `StartsIdle` and `PredictTime` PASS.

- [ ] **Step 3: Implement TRACK in the core**

Add to the private section of `TargetHoldCore.hpp`:

```cpp
private:
	bool computeOffset(const Input &in, float height_m, matrix::Vector2f &offset_ne) const;
	float heightScaleRaw(float height_m) const;
	void enterTrack(const Input &in, const matrix::Vector2f &offset, float height_est);
	void setState(State s, uint64_t now_us);
	float tState(uint64_t now_us) const { return (float)(now_us - _state_enter_us) * 1e-6f; }

	static constexpr float OFFSET_LPF_CUTOFF = 2.f;      // Hz
	static constexpr float DERIVATIVE_LPF_CUTOFF = 2.f;  // Hz
	static constexpr float MIN_HEIGHT = 0.1f;            // m, projection clamp
	static constexpr float HEIGHT_SCALE_LPF_HZ = 0.5f;
	static constexpr float MIN_DOWN_COMPONENT = 0.3f;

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
```

Replace `TargetHoldCore.cpp` with:

```cpp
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
```

- [ ] **Step 4: Run the tests to verify they pass**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all 8 PASS.

- [ ] **Step 5: Slim the wrapper to delegate to the core**

Replace `TargetHold.hpp` (keep the BSD header and the `@file` comment, update the description) so the class becomes:

```cpp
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
		(ParamFloat<px4::params::DF_TGT_OFS_X>) _param_df_tgt_ofs_x,
		(ParamFloat<px4::params::DF_TGT_OFS_Y>) _param_df_tgt_ofs_y,
		(ParamInt<px4::params::DF_TGT_MIN_SCR>) _param_df_tgt_min_scr,
		(ParamFloat<px4::params::DF_TGT_H_REF>) _param_df_tgt_h_ref,
		(ParamFloat<px4::params::DF_TGT_H_K>) _param_df_tgt_h_k
	)
};
```

Replace `TargetHold.cpp` with:

```cpp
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
	g.ofs_x = _param_df_tgt_ofs_x.get();
	g.ofs_y = _param_df_tgt_ofs_y.get();
	g.min_scr = _param_df_tgt_min_scr.get();
	g.h_ref = _param_df_tgt_h_ref.get();
	g.h_k = _param_df_tgt_h_k.get();
	// recovery parameters are wired in Task 9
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
	status.vel_cmd_n = out.vel_sp(0);
	status.vel_cmd_e = out.vel_sp(1);
	status.integral_n = out.integral(0);
	status.integral_e = out.integral(1);
	// new fields are added in Task 9
	status.timestamp = hrt_absolute_time();
	_status_pub.publish(status);
}
```

Modify the call site in `MulticopterPositionControl.cpp` (currently lines 643-647):

```cpp
        if (_target_hold.update(vehicle_local_position,
                                _vehicle_control_mode.flag_armed,
                                sticks_centered, dt, target_vel_sp_ne)) {
```

- [ ] **Step 6: Build the firmware**

Run: `make micoair_h743-v2_default`
Expected: success, no warnings in `TargetHold*` or `MulticopterPositionControl.cpp`.

- [ ] **Step 7: Commit**

```bash
git add src/modules/mc_pos_control/TargetHold/ src/modules/mc_pos_control/MulticopterPositionControl.cpp
git commit -m "mc_pos_control: move target-hold TRACK logic into TargetHoldCore

Behaviour-preserving port: height extrapolation, tilt-compensated offset,
capture radius, shadow mode and the height-scaled PID now live in the pure
core and are covered by host tests. The wrapper takes
vehicle_local_position so the recovery states can use EKF xy/velocity.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 3: Loss detection with hysteresis, loss classification, COAST

**Files:**
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.hpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`

**Interfaces:**
- Consumes: Task 2 core.
- Produces: `State::COAST` entered on loss with `_offset_0`, `_pred_offset`, `_p_target`, `_use_pos`, `_loss_us`, `_loss_kind` set; `Output.loss_kind`, `Output.pred`, `Output.integ_frozen`. In COAST the PID runs on `_pred_offset` with the integrator frozen. COAST expires to LOST for now (PREDICT arrives in Task 4). Private helper `onLoss(const Input &, bool flow_ok)`.

- [ ] **Step 1: Write the failing tests**

Append to `TargetHoldCoreTest.cpp`:

```cpp
TEST(TargetHoldCore, ScoreInHysteresisBandKeepsTracking)
{
	Sim s;
	s.beacon(0.10f, 0.f, 127);
	s.step();
	s.beacon(0.10f, 0.f, 50);   // between scr_lo 40 and min_scr 60
	const Output out = s.run(0.5f);
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_TRUE(out.active);
}

TEST(TargetHoldCore, ScoreInBandDoesNotEngageFromIdle)
{
	Sim s;
	s.beacon(0.10f, 0.f, 50);
	const Output out = s.run(0.5f);
	EXPECT_EQ(out.state, State::IDLE);
}

TEST(TargetHoldCore, OneLowScoreFrameIsNotALoss)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.step();
	s.frozenLowScore(5);
	const Output out = s.step();   // one frame below scr_lo
	EXPECT_EQ(out.state, State::TRACK);
}

TEST(TargetHoldCore, TwoLowScoreFramesEnterCoastWithIntegratorFrozenAndOutputContinuous)
{
	Sim s;
	s.beacon(0.20f, 0.f);
	Output before = s.run(5.f);          // let the integrator build
	ASSERT_GT(before.integral(0), 0.f);
	s.frozenLowScore(5);                 // the driver's 1 s freeze: valid, low score
	s.step();
	const Output out = s.step();
	EXPECT_EQ(out.state, State::COAST);
	EXPECT_TRUE(out.active);
	EXPECT_TRUE(out.integ_frozen);
	EXPECT_FLOAT_EQ(out.integral(0), before.integral(0));
	EXPECT_EQ(out.loss_kind, LossKind::DROPOUT);
	// still pushing north, continuous with the pre-loss command (vehicle stationary)
	EXPECT_NEAR(out.vel_sp(0), before.vel_sp(0), 0.01f);
	EXPECT_NEAR(out.pred(0), before.offset(0), 0.01f);
}

TEST(TargetHoldCore, HeartbeatWithNanAnglesAfterFreezeDoesNotCrashOrEngage)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.step();
	s.frozenLowScore(5);
	s.run(0.2f);
	s.heartbeat();
	const Output out = s.run(0.2f);
	EXPECT_NE(out.state, State::TRACK);
	EXPECT_TRUE(PX4_ISFINITE(out.vel_sp(0)));
}

TEST(TargetHoldCore, LossWhileSpotNearEdgeIsClassifiedEdge)
{
	Sim s;
	s.beacon(0.08f, 0.f);
	s.in.report.dy_px = -0.9f * 480.f;   // 90% of the half-frame on the narrow axis
	s.step();
	s.frozenLowScore(5);
	s.step();
	const Output out = s.step();
	EXPECT_EQ(out.state, State::COAST);
	EXPECT_EQ(out.loss_kind, LossKind::EDGE);
}

TEST(TargetHoldCore, CoastExpiresAfterCoastTime)
{
	Sim s;
	s.g.pred_t = 0.f;   // no PREDICT yet (Task 4 wires it); COAST -> LOST
	s.setGains();
	s.beacon(0.10f, 0.f);
	s.step();
	s.frozenLowScore(5);
	s.step();
	s.step();
	ASSERT_EQ(s.core.state(), State::COAST);
	Output out = s.run(0.30f);
	EXPECT_EQ(out.state, State::COAST);
	out = s.run(0.10f);
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
}

TEST(TargetHoldCore, OffsetAtLossIsCorrectedForLowPassLag)
{
	// vehicle moving north at 0.3 m/s toward a beacon: the 2 Hz filter lags by
	// 0.08 s * 0.3 m/s = 2.4 cm; the frozen offset must be the filtered offset
	// minus v * tau, i.e. smaller than the lagging filter state.
	Sim s;
	s.in.vx = 0.3f;
	s.beacon(0.30f, 0.f);
	const Output before = s.run(1.f);
	s.frozenLowScore(5);
	s.step();
	const Output out = s.step();
	EXPECT_EQ(out.state, State::COAST);
	EXPECT_NEAR(out.pred(0), before.offset(0) - 0.3f * 0.08f, 0.012f);
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: the new tests FAIL (loss goes straight to IDLE; `LossKind`/`pred` never set).

- [ ] **Step 3: Implement hysteresis, classification and COAST**

Add to the private section of `TargetHoldCore.hpp`:

```cpp
	void onLoss(const Input &in, bool flow_ok);
	matrix::Vector2f vehicleVel(const Input &in) const { return matrix::Vector2f(in.vx, in.vy); }

	static constexpr float TAU_LPF = 0.08f;              // s, 1/(2*pi*2 Hz)
	static constexpr float EDGE_LATCH_FRACTION = 0.75f;  // of the half-frame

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
```

In `TargetHoldCore.cpp`:

Extend `reset()`:

```cpp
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
}
```

Add `onLoss`:

```cpp
void TargetHoldCore::onLoss(const Input &in, const bool flow_ok)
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

	if (_g.coast_t <= FLT_EPSILON || !flow_ok) {
		// recovery disabled, or nothing to dead-reckon with: today's behaviour
		reset();
		_state = State::LOST;
		_state_enter_us = in.now_us;
		return;
	}

	setState(State::COAST, in.now_us);
}
```

Replace the validity block and the transition switch in `update()`:

```cpp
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
		target_valid = true;

	} else {
		if (new_report && _low_frames < 2) {
			_low_frames++;
		}

		target_valid = in_track && _low_frames < 2;
	}

	Vector2f offset_meas{};
	const bool offset_ok = target_valid && in.have_attitude && height_ok && computeOffset(in, height_est, offset_meas);

	// geometric pre-warning: spot near the frame edge
	if (offset_ok && in.report.frame_width > 0 && in.report.frame_height > 0) {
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

		break;

	case State::TRACK:
		if (!offset_ok) {
			onLoss(in, flow_ok);
		}

		break;

	case State::COAST:
		if (tState(in.now_us) >= _g.coast_t) {
			// PREDICT is wired in Task 4; until then COAST gives up
			reset();
			_state = State::LOST;
			_state_enter_us = in.now_us;
		}

		break;

	default:
		break;
	}
```

Then, after the `out.*` assignments and the early return for non-TRACK states, restructure the command section so recovery states share the PID. Replace from `if (_state != State::TRACK) { return out; }` to the end of `update()` with:

```cpp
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

	} else {
		// propagate the prediction (Task 4 adds the position-based form)
		_pred_offset -= vehicleVel(in) * dt;
		offset_ctrl = _pred_offset;     // no low-pass, no D on a prediction
		out.pred = _pred_offset;
		out.loss_kind = _loss_kind;
		out.pred_sigma = 0.025f + _g.dr_bias * (float)(in.now_us - _loss_us) * 1e-6f;
	}

	out.offset = offset_ctrl;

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

	// ---- integrator: runs in TRACK, frozen in COAST/PREDICT, decays in SEEK ----
	if (_state == State::TRACK) {
		if (vel_cmd.norm() < vmax) {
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

	if (vel_cmd.norm() > vmax) {
		vel_cmd = vel_cmd.unit_or_zero() * vmax;
	}

	// caps and slew arrive in Task 5
	_vel_prev = vel_cmd;
	out.vel_sp = vel_cmd;
	out.integral = _integral;
	out.active = true;
	return out;
```

Also set `out.loss_kind = _loss_kind;` in the common `out.*` block (before the early return) so LOST reports the kind too.

- [ ] **Step 4: Run the tests to verify they pass**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all PASS (16 tests).

- [ ] **Step 5: Build the firmware**

Run: `make micoair_h743-v2_default`
Expected: success.

- [ ] **Step 6: Commit**

```bash
git add src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: target hold score hysteresis, loss classification, COAST state

Loss is now declared below DF_TGT_SCR_LO on two consecutive reports instead
of on the first frame under DF_TGT_MIN_SCR. On loss the controller enters
COAST: the lag-corrected offset is frozen, propagated with the EKF velocity
and the PID keeps commanding with the integrator frozen, so a 100 ms
dropout (7 of 9 losses in log_128) no longer restarts the controller cold.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 4: PREDICT state with position-based propagation and EKF reset handling

**Files:**
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`

**Interfaces:**
- Consumes: Task 3 COAST and `_p_target/_use_pos`.
- Produces: `State::PREDICT` lasting `predictTime(h)`; prediction uses `_p_target - p_vehicle` when `_use_pos && xy_valid`, else velocity integration. PREDICT expires to LOST for now (SEEK arrives in Task 7).

- [ ] **Step 1: Write the failing tests**

Append to `TargetHoldCoreTest.cpp`:

```cpp
// enter COAST from a steady track at ground offset (n, e); returns the last TRACK output
static Output loseBeacon(Sim &s, float n, float e, float settle_s = 1.f)
{
	s.beacon(n, e);
	const Output before = s.run(settle_s);
	s.frozenLowScore(5);
	s.step();
	s.step();
	EXPECT_EQ(s.core.state(), State::COAST);
	return before;
}

TEST(TargetHoldCore, CoastBecomesPredictAndLastsPredictTime)
{
	Sim s;
	s.g.seek_t = 0.f;   // SEEK wired in Task 7; PREDICT -> LOST
	s.setGains();
	loseBeacon(s, 0.10f, 0.f);
	Output out = s.run(0.40f);
	EXPECT_EQ(out.state, State::PREDICT);
	EXPECT_TRUE(out.active);
	EXPECT_TRUE(out.integ_frozen);
	out = s.run(1.50f);                    // 1.63 s predict window at 0.2 m
	EXPECT_EQ(out.state, State::PREDICT);
	out = s.run(0.30f);
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
}

TEST(TargetHoldCore, MovingTowardTargetShrinksPredictedOffset)
{
	// Review Focus 1: propagation sign. Vehicle flies north 0.05 m during
	// recovery; the predicted offset to a target 0.10 m north must drop to 0.05.
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	s.in.vx = 0.1f;

	for (int k = 0; k < 50; k++) {       // 0.5 s at 0.1 m/s = 0.05 m
		s.in.x += 0.1f * 0.01f;
		s.step();
	}

	const Output out = s.step();
	EXPECT_NEAR(out.pred(0), 0.05f, 0.012f);
	EXPECT_GT(out.vel_sp(0), 0.f);       // still pushing north
}

TEST(TargetHoldCore, VelocityIntegrationWhenPositionInvalid)
{
	Sim s;
	s.in.xy_valid = false;
	loseBeacon(s, 0.10f, 0.f);
	s.in.vx = 0.1f;
	s.run(0.5f);
	const Output out = s.step();
	EXPECT_NEAR(out.pred(0), 0.05f, 0.012f);
}

TEST(TargetHoldCore, EkfPositionResetDoesNotMoveThePrediction)
{
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	const Output before = s.step();
	s.in.x += 1.0f;                         // estimator jumped 1 m north
	s.in.delta_xy = Vector2f(1.0f, 0.f);
	s.in.xy_reset_counter++;
	const Output out = s.step();
	EXPECT_NEAR(out.pred(0), before.pred(0), 0.005f);
}

TEST(TargetHoldCore, PredictionSigmaGrowsWithTime)
{
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	const Output a = s.step();
	const Output b = s.run(1.0f);
	EXPECT_NEAR(b.pred_sigma - a.pred_sigma, 0.04f, 0.005f);
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: `CoastBecomesPredict...` FAIL (goes to LOST at 0.35 s); `EkfPositionReset...` FAIL (prediction uses velocity only).

- [ ] **Step 3: Implement PREDICT**

In the transition switch of `update()`, replace the `COAST` case and add `PREDICT`:

```cpp
	case State::COAST:
		if (tState(in.now_us) >= _g.coast_t) {
			if (_g.pred_t <= FLT_EPSILON) {
				reset();
				_state = State::LOST;
				_state_enter_us = in.now_us;

			} else {
				setState(State::PREDICT, in.now_us);
			}
		}

		break;

	case State::PREDICT:
		if (tState(in.now_us) >= predictTime(height_est, _g)) {
			// SEEK is wired in Task 7; until then PREDICT gives up
			reset();
			_state = State::LOST;
			_state_enter_us = in.now_us;
		}

		break;
```

Replace the propagation line in the command section:

```cpp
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
		out.pred_sigma = 0.025f + _g.dr_bias * (float)(in.now_us - _loss_us) * 1e-6f;
	}
```

- [ ] **Step 4: Run the tests to verify they pass**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all PASS (21 tests).

- [ ] **Step 5: Commit**

```bash
git add src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: target hold PREDICT state, EKF-position dead reckoning

After COAST the controller keeps driving toward the stored absolute target
position for predictTime(h): 1.6 s at 0.2 m, 5 s from 0.5 m, from the
dead-reckoning error budget in the spec. Position resets shift the stored
target by delta_xy; velocity integration is the fallback without xy_valid.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 5: Height-scaled velocity and acceleration caps, low-height hold, carried flag

**Files:**
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.hpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`

**Interfaces:**
- Consumes: Task 4 core.
- Produces: `float velCap(float h, float hs) const`, `float accCap(float h) const`; slew-limited `vel_sp` in recovery (always) and TRACK (`lim_en`); zero velocity below `h_min` in recovery; `Output.limits_active`, `Output.carried`.

- [ ] **Step 1: Write the failing tests**

Append to `TargetHoldCoreTest.cpp`:

```cpp
TEST(TargetHoldCore, RecoveryVelocityCappedAtLowHeight)
{
	Sim s;
	s.g.p = 5.f;   // make the raw command large
	s.setGains();
	loseBeacon(s, 0.25f, 0.f);
	const Output out = s.run(1.0f);
	EXPECT_TRUE(out.limits_active);
	EXPECT_LE(out.vel_sp.norm(), 0.15f + 1e-3f);
	EXPECT_GT(out.vsp_raw.norm(), 0.15f);
}

TEST(TargetHoldCore, RecoveryAccelerationIsSlewLimited)
{
	Sim s;
	s.g.p = 5.f;
	s.setGains();
	s.beacon(0.0f, 0.f);           // centred: command ~0 before loss
	s.run(1.f);
	s.frozenLowScore(5);
	s.step();
	s.step();
	// jump the prediction by moving the EKF position 0.2 m south (target now 0.2 m north)
	s.in.x -= 0.2f;
	const Output a = s.step();
	const Output b = s.step();
	// 0.5 m/s^2 * 0.01 s = 0.005 m/s per cycle at 0.2 m
	EXPECT_LE((b.vel_sp - a.vel_sp).norm(), 0.005f + 1e-4f);
	EXPECT_LE(a.vel_sp.norm(), 0.005f + 1e-4f);
}

TEST(TargetHoldCore, TrackLimitsOnlyWhenEnabled)
{
	Sim s;
	s.g.p = 5.f;
	s.setGains();
	s.beacon(0.25f, 0.f);
	Output out = s.step();
	EXPECT_FALSE(out.limits_active);
	EXPECT_GT(out.vel_sp.norm(), 0.15f);   // vmax*hs = 0.2 applies, not the 0.15 cap

	Sim t;
	t.g.p = 5.f;
	t.g.lim_en = true;
	t.setGains();
	t.beacon(0.25f, 0.f);
	out = t.run(1.f);
	EXPECT_TRUE(out.limits_active);
	EXPECT_LE(out.vel_sp.norm(), 0.15f + 1e-3f);
}

TEST(TargetHoldCore, CapsScaleWithHeight)
{
	Gains g{};
	TargetHoldCore core;
	core.setGains(g);
	EXPECT_NEAR(core.velCap(0.2f, 0.4f), 0.15f, 1e-4f);
	EXPECT_NEAR(core.velCap(1.0f, 1.0f), 0.5f, 1e-4f);
	EXPECT_NEAR(core.velCap(0.6f, 0.8f), 0.15f + 0.5f * (0.5f * 0.8f - 0.15f), 1e-3f);
	EXPECT_NEAR(core.accCap(0.2f), 0.5f, 1e-4f);
	EXPECT_NEAR(core.accCap(1.0f), 1.5f, 1e-4f);
	EXPECT_NEAR(core.accCap(0.6f), 1.0f, 1e-3f);
}

TEST(TargetHoldCore, BelowMinHeightRecoveryHoldsOnFlow)
{
	Sim s;
	s.in.height_m = 0.08f;
	s.in.baro_z = -0.08f;
	loseBeacon(s, 0.05f, 0.f);
	const Output out = s.run(0.5f);
	EXPECT_TRUE(out.active);
	EXPECT_FLOAT_EQ(out.vel_sp(0), 0.f);
	EXPECT_FLOAT_EQ(out.vel_sp(1), 0.f);
}

TEST(TargetHoldCore, CarriedFlagWhenVelocityOpposesCommand)
{
	Sim s;
	s.beacon(0.20f, 0.f);      // command north
	s.in.vx = -0.3f;           // dragged south faster than the cap
	Output out = s.run(0.3f);
	EXPECT_FALSE(out.carried);
	out = s.run(0.4f);
	EXPECT_TRUE(out.carried);
	s.in.vx = 0.f;
	out = s.step();
	EXPECT_FALSE(out.carried);
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: compile error (`velCap`/`accCap` undefined) then, after stubbing, FAIL on caps and slew.

- [ ] **Step 3: Implement caps, slew, low-height hold and the carried flag**

Add to `TargetHoldCore.hpp` public section:

```cpp
	float velCap(float h, float hs) const;
	float accCap(float h) const;
```

and private:

```cpp
	static constexpr float CAP_H_LO = 0.2f;   // m
	static constexpr float CAP_H_HI = 1.0f;   // m
	static constexpr float CARRIED_T = 0.5f;  // s
	float _carried_t{0.f};
```

In `TargetHoldCore.cpp`:

```cpp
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
```

Replace the tail of `update()` from `out.vsp_raw = vel_cmd;` (after the integrator block) to the end with:

```cpp
	out.vsp_raw = vel_cmd;

	const bool limits_active = recovering || _g.lim_en;
	out.limits_active = limits_active;

	if (limits_active) {
		const float vcap = math::max(velCap(height_est, hs), 0.05f);

		if (vel_cmd.norm() > vcap) {
			vel_cmd = vel_cmd.unit_or_zero() * vcap;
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
```

Also reset `_carried_t = 0.f;` inside `reset()`.

- [ ] **Step 4: Run the tests to verify they pass**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all PASS (27 tests). If `RecoveryAccelerationIsSlewLimited` fails on the first step, check that `_vel_prev` is carried from TRACK into COAST (it must not be zeroed on `onLoss`).

- [ ] **Step 5: Commit**

```bash
git add src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: target hold velocity/acceleration caps, low-height hold, carried flag

Recovery states cap the velocity setpoint at DF_TGT_VLOW and slew it at
DF_TGT_ALOW near the ground (0.15 m/s, 0.5 m/s^2 at 0.2 m, scaling to the
normal limits at 1 m), because the thrust-induced body tilt is what pushed
the beacon out of frame in log_128 (median 8.8 deg, toward the beacon 96%
of the time). DF_TGT_LIM_EN applies the same caps in TRACK for comparison
flights. Below DF_TGT_H_MIN recovery holds on flow only.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 6: Reacquisition gate

**Files:**
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.hpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`

**Interfaces:**
- Consumes: Task 5 core.
- Produces: in COAST/PREDICT/SEEK a good frame either resumes TRACK seamlessly (gate pass: LPF re-seeded, integrator kept) or re-engages through the radius (gate fail), or is ignored (far). `Output.innov`, `Output.innov_t` latched at the last reacquire.

- [ ] **Step 1: Write the failing tests**

Append to `TargetHoldCoreTest.cpp`:

```cpp
TEST(TargetHoldCore, ReacquireWithinGateResumesTrackKeepingIntegrator)
{
	Sim s;
	const Output before = loseBeacon(s, 0.20f, 0.f, 5.f);
	ASSERT_GT(before.integral(0), 0.f);
	s.run(0.5f);                        // in PREDICT
	s.beacon(0.21f, 0.f);               // 1 cm off the prediction
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_FLOAT_EQ(out.integral(0), before.integral(0));
	EXPECT_NEAR(out.innov(0), 0.01f, 0.01f);
	EXPECT_NEAR(out.innov_t, 0.52f, 0.05f);
	EXPECT_NEAR(out.offset(0), 0.21f, 0.01f);   // LPF re-seeded, no step from stale state
}

TEST(TargetHoldCore, ReacquireOutsideGateButInsideRadiusIsANewCapture)
{
	Sim s;
	const Output before = loseBeacon(s, 0.20f, 0.f, 5.f);
	ASSERT_GT(before.integral(0), 0.f);
	s.run(0.5f);
	// gate at 0.2 m after ~0.5 s: 0.6*0.09 + 3*(0.025+0.04*0.5) = 0.054 + 0.135 = 0.19 m
	s.beacon(0.60f, 0.f);
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_FLOAT_EQ(out.integral(0), 0.f);      // full reset
}

TEST(TargetHoldCore, FarFalseSpotDuringRecoveryIsIgnored)
{
	// Review Focus 4
	Sim s;
	loseBeacon(s, 0.20f, 0.f);
	s.run(0.5f);
	s.in.height_m = 2.0f;
	s.beacon(3.5f, 0.f);                // beyond DF_TGT_MAX_R
	const Output out = s.step();
	EXPECT_EQ(out.state, State::PREDICT);
	EXPECT_TRUE(out.active);
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: `ReacquireWithinGate...` FAIL (stays in PREDICT: recovery states ignore good frames so far).

- [ ] **Step 3: Implement the gate**

Add to the private section of `TargetHoldCore.hpp`:

```cpp
	void tryReacquire(const Input &in, const matrix::Vector2f &offset_meas, float height_est);
	matrix::Vector2f _innov{};
	float _innov_t{0.f};
```

In `TargetHoldCore.cpp` add:

```cpp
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
		enterTrack(in, offset_meas, height_est);
	}

	// else: far false spot, keep recovering
}
```

In the transition switch, add handling at the top of the `COAST` and `PREDICT` cases (and later `SEEK`): since the switch has separate cases, restructure as:

```cpp
	case State::COAST:
	case State::PREDICT:
	case State::SEEK:
		if (offset_ok) {
			tryReacquire(in, offset_meas, height_est);

		} else if (_state == State::COAST && tState(in.now_us) >= _g.coast_t) {
			if (_g.pred_t <= FLT_EPSILON) {
				reset();
				_state = State::LOST;
				_state_enter_us = in.now_us;

			} else {
				setState(State::PREDICT, in.now_us);
			}

		} else if (_state == State::PREDICT && tState(in.now_us) >= predictTime(height_est, _g)) {
			// SEEK is wired in Task 7
			reset();
			_state = State::LOST;
			_state_enter_us = in.now_us;
		}

		break;
```

Set `out.innov = _innov; out.innov_t = _innov_t;` in the common `out.*` block. Zero `_innov` and `_innov_t` in `reset()`.

- [ ] **Step 4: Run the tests to verify they pass**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all PASS (30 tests).

- [ ] **Step 5: Commit**

```bash
git add src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: target hold reacquire gate with logged innovation

A returning beacon within 0.6 half-footprint + 3 sigma(T) of the prediction
resumes TRACK without a reset; otherwise it is a new capture through
DF_TGT_MAX_R. The innovation and time since loss are the numbers that
calibrate DF_TGT_DR_BIAS from the occlusion flight tests.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 7: SEEK along the last known vector

**Files:**
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.hpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`

**Interfaces:**
- Consumes: Task 6 core.
- Produces: `State::SEEK` after PREDICT: outbound toward `pred + u * d_ext` until within 2 cm or half of `seek_t`, then inbound toward `pred`, then LOST; integrator decays with tau 2 s.

- [ ] **Step 1: Write the failing tests**

Append to `TargetHoldCoreTest.cpp`:

```cpp
TEST(TargetHoldCore, SeekExtendsAlongLastVectorThenReturns)
{
	Sim s;
	loseBeacon(s, 0.10f, 0.f);           // beacon was north
	s.run(0.40f + 1.70f);                // through COAST and the 1.63 s PREDICT
	Output out = s.step();
	ASSERT_EQ(out.state, State::SEEK);
	// outbound target = pred (0.10 north) + 0.8 * 0.0903 = 0.172 north -> offset driving the PID is larger than pred
	EXPECT_NEAR(out.offset(0), 0.10f + 0.8f * 0.0903f, 0.01f);
	EXPECT_GT(out.vel_sp(0), 0.f);
	// after half the seek time without reaching it, head back to pred
	out = s.run(2.1f);
	EXPECT_EQ(out.state, State::SEEK);
	EXPECT_NEAR(out.offset(0), 0.10f, 0.01f);
	// then give up
	out = s.run(2.0f);
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
}

TEST(TargetHoldCore, SeekTurnsBackWhenOutboundPointReached)
{
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	s.run(2.10f);
	ASSERT_EQ(s.core.state(), State::SEEK);
	// teleport the vehicle onto the outbound point
	s.in.x += 0.10f + 0.8f * 0.0903f;
	const Output out = s.step();
	EXPECT_NEAR(out.offset(0), -0.8f * 0.0903f, 0.01f);   // now aiming back at pred
}

TEST(TargetHoldCore, SeekIntegratorDecays)
{
	Sim s;
	const Output before = loseBeacon(s, 0.20f, 0.f, 5.f);
	ASSERT_GT(before.integral(0), 0.01f);
	s.run(2.10f);
	ASSERT_EQ(s.core.state(), State::SEEK);
	const Output out = s.run(2.0f);      // one time constant
	EXPECT_LT(out.integral(0), before.integral(0) * 0.45f);
	EXPECT_GT(out.integral(0), before.integral(0) * 0.30f);
}

TEST(TargetHoldCore, SeekWithUnknownDirectionHoldsAtPrediction)
{
	Sim s;
	loseBeacon(s, 0.005f, 0.f);          // |offset_0| < 1 cm
	s.run(2.10f);
	const Output out = s.step();
	ASSERT_EQ(out.state, State::SEEK);
	EXPECT_NEAR(out.offset(0), out.pred(0), 1e-3f);
}

TEST(TargetHoldCore, SeekDisabledGoesStraightToLost)
{
	Sim s;
	s.g.seek_t = 0.f;
	s.setGains();
	loseBeacon(s, 0.10f, 0.f);
	const Output out = s.run(2.10f);
	EXPECT_EQ(out.state, State::LOST);
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: SEEK tests FAIL (PREDICT goes to LOST).

- [ ] **Step 3: Implement SEEK**

Add to the private section of `TargetHoldCore.hpp`:

```cpp
	static constexpr float SEEK_REACHED_M = 0.02f;
	bool _seek_outbound{true};
	matrix::Vector2f _seek_u{};         // unit vector of _offset_0, zero if unknown
```

In the transition switch replace the PREDICT expiry branch:

```cpp
		} else if (_state == State::PREDICT && tState(in.now_us) >= predictTime(height_est, _g)) {
			if (_g.seek_t <= FLT_EPSILON) {
				reset();
				_state = State::LOST;
				_state_enter_us = in.now_us;

			} else {
				setState(State::SEEK, in.now_us);
				_seek_outbound = true;
				_seek_u = (_offset_0.norm() >= 0.01f) ? Vector2f(_offset_0.unit_or_zero()) : Vector2f{};
			}

		} else if (_state == State::SEEK && tState(in.now_us) >= _g.seek_t) {
			reset();
			_state = State::LOST;
			_state_enter_us = in.now_us;
		}
```

In the command section, after `_pred_offset` is updated for recovery states, choose the PID target:

```cpp
		offset_ctrl = _pred_offset;
		out.pred = _pred_offset;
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
```

- [ ] **Step 4: Run the tests to verify they pass**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all PASS (35 tests).

- [ ] **Step 5: Commit**

```bash
git add src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: target hold SEEK along the last known beacon vector

After the prediction window the controller extends past the predicted
beacon point along the last offset direction by DF_TGT_SEEK_EXT of the
narrow half-footprint, then returns, then gives up. No spiral: below
0.5 m a lateral pattern is mostly swing and risks the landing structure.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 8: Exits, LOST semantics and parameter-disable behaviour

**Files:**
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCore.cpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHoldCoreTest.cpp`

**Interfaces:**
- Consumes: Task 7 core.
- Produces: sticks, disarm, flag off or flow-invalid during recovery -> LOST with reset; LOST -> IDLE when disabled or disarmed; `coast_t = 0` reproduces today's behaviour.

- [ ] **Step 1: Write the failing tests**

Append to `TargetHoldCoreTest.cpp`:

```cpp
TEST(TargetHoldCore, SticksDuringRecoveryAbortToLost)
{
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	s.in.sticks_centered = false;
	const Output out = s.step();
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
	EXPECT_FLOAT_EQ(out.integral(0), 0.f);
}

TEST(TargetHoldCore, DisarmDuringRecoveryGoesToIdle)
{
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	s.in.armed = false;
	s.step();
	const Output out = s.step();
	EXPECT_EQ(out.state, State::IDLE);
}

TEST(TargetHoldCore, FlagOffDuringRecoveryGoesToIdle)
{
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	s.in.enabled = false;
	s.step();
	const Output out = s.step();
	EXPECT_EQ(out.state, State::IDLE);
	EXPECT_FALSE(out.active);
}

TEST(TargetHoldCore, FlowVelocityInvalidDuringRecoveryGoesToLostImmediately)
{
	// Review Focus 2
	Sim s;
	loseBeacon(s, 0.10f, 0.f);
	s.in.v_xy_valid = false;
	s.in.vx = NAN;
	s.in.vy = NAN;
	const Output out = s.step();
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
	EXPECT_TRUE(PX4_ISFINITE(out.vel_sp(0)));
}

TEST(TargetHoldCore, FlowInvalidAtLossSkipsRecovery)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.step();
	s.in.v_xy_valid = false;
	s.frozenLowScore(5);
	s.step();
	const Output out = s.step();
	EXPECT_EQ(out.state, State::LOST);
}

TEST(TargetHoldCore, LostReengagesThroughCaptureRadius)
{
	Sim s;
	s.g.coast_t = 0.f;
	s.setGains();
	loseBeacon(s, 0.10f, 0.f);          // with coast_t = 0 this lands in LOST
	ASSERT_EQ(s.core.state(), State::LOST);
	s.beacon(0.10f, 0.f);
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_FLOAT_EQ(out.integral(0), 0.f);
}

TEST(TargetHoldCore, CoastTimeZeroReproducesTodaysImmediateReset)
{
	// Review Focus 5
	Sim s;
	s.g.coast_t = 0.f;
	s.setGains();
	s.beacon(0.20f, 0.f);
	const Output before = s.run(5.f);
	ASSERT_GT(before.integral(0), 0.f);
	s.frozenLowScore(5);
	s.step();
	const Output out = s.step();
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
	EXPECT_FLOAT_EQ(out.integral(0), 0.f);
}
```

Note: `loseBeacon` asserts COAST with `EXPECT_EQ`; for the `coast_t = 0` tests that expectation prints a failure. Change the helper to accept the expected state:

```cpp
static Output loseBeacon(Sim &s, float n, float e, float settle_s = 1.f, State expect = State::COAST)
{
	s.beacon(n, e);
	const Output before = s.run(settle_s);
	s.frozenLowScore(5);
	s.step();
	s.step();
	EXPECT_EQ(s.core.state(), expect);
	return before;
}
```

and call `loseBeacon(s, 0.10f, 0.f, 1.f, State::LOST)` in `LostReengagesThroughCaptureRadius`.

- [ ] **Step 2: Run the tests to verify they fail**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: `Sticks...`, `Disarm...`, `FlagOff...`, `FlowVelocityInvalid...` FAIL (recovery continues).

- [ ] **Step 3: Implement the exits**

In the transition switch, at the top of the combined `COAST/PREDICT/SEEK` case, insert before `if (offset_ok)`:

```cpp
		if (shadow || !flow_ok) {
			// sticks, disarm, flag off, or nothing to dead-reckon with
			reset();
			_state = State::LOST;
			_state_enter_us = in.now_us;
			break;
		}
```

In the `IDLE/LOST` case add after the engage check:

```cpp
		if (_state == State::LOST && (!in.enabled || !in.armed)) {
			setState(State::IDLE, in.now_us);
		}
```

The `FlowInvalidAtLoss` case is already handled by `onLoss` (`!flow_ok` -> LOST).

- [ ] **Step 4: Run the tests to verify they pass**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all PASS (42 tests).

- [ ] **Step 5: Commit**

```bash
git add src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: target hold recovery exits and LOST semantics

Sticks, disarm, flag off or an invalid EKF velocity abort any recovery to
LOST with a full reset; LOST drops to IDLE when disabled or disarmed and
re-engages through the capture radius. DF_TGT_COAST_T 0 gives today's
immediate reset.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 9: Parameters, status message fields, wrapper wiring, health flag

**Files:**
- Modify: `src/modules/mc_pos_control/multicopter_target_hold_params.c` (append)
- Modify: `msg/TargetHoldStatus.msg` (append)
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHold.hpp`
- Modify: `src/modules/mc_pos_control/TargetHold/TargetHold.cpp`
- Modify: `src/modules/mc_pos_control/MulticopterPositionControl.cpp:930` (health flag)

**Interfaces:**
- Consumes: Task 8 core (`Gains` fields, `Output` fields).
- Produces: all `DF_TGT_*` recovery params; `target_hold_status` with the new fields (used by the ir_cam driver in Task 10 and logged at 20 Hz); `pos_control_health.target_hold_active` true through recovery.

- [ ] **Step 1: Append the parameters**

Append to `multicopter_target_hold_params.c`:

```c
/**
 * Target hold: spot score below which the beacon is lost
 *
 * Hysteresis partner of DF_TGT_MIN_SCR. Tracking engages at MIN_SCR; once
 * tracking, frames with a score in [SCR_LO, MIN_SCR) are still used, and two
 * consecutive reports below SCR_LO declare the beacon lost. log_128 showed the
 * score stepping 127 -> 59 -> 5 as the spot left the frame; the old single
 * threshold reset the controller on the first of those frames.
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
```

- [ ] **Step 2: Append the status fields**

Append to `msg/TargetHoldStatus.msg`:

```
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
```

- [ ] **Step 3: Wire the params and status in the wrapper**

Add to `DEFINE_PARAMETERS` in `TargetHold.hpp`:

```cpp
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
```

In `TargetHold::loadGains()` replace the `// recovery parameters are wired in Task 9` comment with:

```cpp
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
```

In `TargetHold::publishStatus()` replace `// new fields are added in Task 9` with:

```cpp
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
```

`pos_control_health.target_hold_active` at `MulticopterPositionControl.cpp:930` already uses `target_hold_active`, which is `update()`'s return value; the core returns `active = true` in COAST/PREDICT/SEEK, so no change is needed there. Verify by reading the line.

- [ ] **Step 4: Build the firmware and confirm the params landed**

Run: `make micoair_h743-v2_default`
Expected: success.

Run: `grep -c "DF_TGT_COAST_T\|DF_TGT_SEEK_T\|DF_TGT_LIM_EN" build/micoair_h743-v2_default/src/lib/parameters/px4_parameters.hpp`
Expected: `3` or more.

- [ ] **Step 5: Run the host tests once more**

Run: `make tests TESTFILTER=TargetHoldCore`
Expected: all PASS.

- [ ] **Step 6: Commit**

```bash
git add src/modules/mc_pos_control/multicopter_target_hold_params.c msg/TargetHoldStatus.msg src/modules/mc_pos_control/TargetHold/
git commit -m "mc_pos_control: DF_TGT recovery parameters and target_hold_status state fields

Eleven parameters for the COAST/PREDICT/SEEK recovery (defaults from the
2026-10-16 spec) and the status fields needed to tune them from the log:
state, time in state, loss kind, prediction and its sigma, reacquire
innovation, raw vs limited setpoint, integrator/carried/limits flags.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 10: IR camera debug array layout 1 for the ground station

**Files:**
- Modify: `src/drivers/ir_cam/IrCam.hpp:56-75, 100-160`
- Modify: `src/drivers/ir_cam/IrCam.cpp:324-346`
- Modify: `src/drivers/ir_cam/ir_cam_params.c` (append)

**Interfaces:**
- Consumes: `target_hold_status` fields from Task 9.
- Produces: `DEBUG_FLOAT_ARRAY` name `IRCAM`, `array_id = 1` with `data[7] state, data[8] pred_n, data[9] pred_e, data[10] t_state, data[11] loss_kind, data[12] height` whenever a status sample fresher than 500 ms exists; `array_id = 0` with the legacy 7 fields otherwise. Stream gated by `DF_IRC_DBG_EN` (default 1). This is the contract the ground plan implements against.

- [ ] **Step 1: Replace the compile-time switch with a parameter**

In `IrCam.hpp` delete the `#define IR_CAM_DEBUG_MAVLINK 1` block (lines 56-75 comment and define) and the `#if IR_CAM_DEBUG_MAVLINK` / `#endif` guards around the include, the member declarations and the `publishDebugArray` declaration, keeping their contents unconditional. Replace the comment above the include with:

```cpp
/**
 * Ground-station mirror of ir_camera_report (+ target_hold_status) as
 * DEBUG_FLOAT_ARRAY, gated by DF_IRC_DBG_EN. ir_camera_report is a custom uORB
 * topic no MAVLink client can subscribe to; this array is how the mission
 * software on the ground sees the beacon and PX4's hold state.
 *
 * Layout (array_id 0 = beacon only, array_id 1 = beacon + hold state):
 *   0 dx_px  1 dy_px  2 angle_x  3 angle_y  4 valid  5 spot_id  6 spot_score
 *   7 state  8 pred_n 9 pred_e   10 t_state 11 loss_kind 12 height
 *
 * One debug_array is used rather than several DEBUG_VECTs on purpose:
 * MavlinkStreamDebugVect does a single _debug_sub.update() per tick and
 * debug_vect has queue depth 1, so back-to-back publications silently drop all
 * but the last. A single array publication has no such race.
 */
#include <uORB/topics/debug_array.h>
#include <uORB/topics/target_hold_status.h>
```

Add members (next to `_debug_array_pub`):

```cpp
	uORB::Subscription _target_hold_status_sub{ORB_ID(target_hold_status)};
	target_hold_status_s _hold_status{};
```

Add to `DEFINE_PARAMETERS`:

```cpp
		(ParamInt<px4::params::DF_IRC_DBG_EN>) _param_df_irc_dbg_en,
```

- [ ] **Step 2: Append the parameter**

Append to `ir_cam_params.c`:

```c
/**
 * IR camera: mirror the beacon report to MAVLink DEBUG_FLOAT_ARRAY
 *
 * Publishes every ir_camera_report (and, when available, the target-hold
 * state from target_hold_status) as debug_array "IRCAM", which the mavlink
 * module streams as DEBUG_FLOAT_ARRAY. The ground mission software reads the
 * beacon and PX4's hold/seek state from it. array_id 0 carries data[0..6]
 * (beacon), array_id 1 adds data[7..12] (state, predicted offset, time in
 * state, loss kind, height).
 *
 * @boolean
 * @group Sensors
 */
PARAM_DEFINE_INT32(DF_IRC_DBG_EN, 1);
```

- [ ] **Step 3: Publish layout 1 when hold status is fresh**

Replace `IrCam::publishDebugArray` in `IrCam.cpp`:

```cpp
void IrCam::publishDebugArray(const ir_camera_report_s &report)
{
	if (_param_df_irc_dbg_en.get() == 0) {
		return;
	}

	// Ground side unpacks data[] by this layout (see IrCam.hpp). NaN angles are
	// passed through so the receiver can tell "intrinsics not configured" apart
	// from "angle is genuinely zero".
	debug_array_s dbg{};
	dbg.id = 0;
	static constexpr char NAME[] = "IRCAM";
	memcpy(dbg.name, NAME, sizeof(NAME));

	dbg.data[0] = report.dx_px;
	dbg.data[1] = report.dy_px;
	dbg.data[2] = report.angle_x;
	dbg.data[3] = report.angle_y;
	dbg.data[4] = report.valid ? 1.f : 0.f;
	dbg.data[5] = (float)report.spot_id;
	dbg.data[6] = (float)report.spot_score;

	_target_hold_status_sub.update(&_hold_status);
	const hrt_abstime now = hrt_absolute_time();

	if (_hold_status.timestamp != 0 && now - _hold_status.timestamp < 500_ms) {
		dbg.id = 1;
		dbg.data[7] = (float)_hold_status.state;
		dbg.data[8] = _hold_status.pred_n;
		dbg.data[9] = _hold_status.pred_e;
		dbg.data[10] = _hold_status.t_state;
		dbg.data[11] = (float)_hold_status.loss_kind;
		dbg.data[12] = _hold_status.height;
	}

	dbg.timestamp = now;
	_debug_array_pub.publish(dbg);
}
```

and change the call in `publishReport` from the guarded block to an unconditional `publishDebugArray(report);`.

- [ ] **Step 4: Build the firmware**

Run: `make micoair_h743-v2_default`
Expected: success; `grep -c DF_IRC_DBG_EN build/micoair_h743-v2_default/src/lib/parameters/px4_parameters.hpp` prints at least `1`.

- [ ] **Step 5: Bench check (if the vehicle is on the bench)**

With the webui running (`TestScripts/webui/run.sh`), `curl -s http://localhost:8080/api/state | python3 -c 'import json,sys; d=json.load(sys.stdin); print(d["ir"], d.get("debug_arrays"))'` should show the IRCAM array; with `DF_TGT_HOLD_EN 1` and the vehicle armed-disabled on the bench the `array_id` field reads 1 and `data[7]` reads 0 (idle) or 1 (track) when a beacon is shown to the camera. If the vehicle is not available, skip and note it in the commit body.

- [ ] **Step 6: Commit**

```bash
git add src/drivers/ir_cam/
git commit -m "ir_cam: DEBUG_FLOAT_ARRAY layout 1 with target-hold state, DF_IRC_DBG_EN

The ground mission software needs to know PX4 is in COAST/PREDICT/SEEK so
it does not hand control back mid-recovery, and needs the predicted offset
to display. Appends state, pred_n/e, t_state, loss_kind and height as
data[7..12] with array_id 1 when target_hold_status is fresh; array_id 0
and data[0..6] are unchanged for older ground software. The TEMPORARY
compile-time switch becomes the DF_IRC_DBG_EN parameter.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

## Self-review

**Spec coverage.** 3 state machine: Tasks 3, 4, 7, 8. 3.1 loss detection and classification: Task 3. 3.2 prediction incl. lag correction, no LPF/D, EKF reset, absolute position: Tasks 3, 4. 3.3 seek: Task 7. 3.4 motion limits and h_min: Task 5. 3.5 reacquire: Task 6. 3.6 carried flag: Task 5. 4 parameters: Task 9. 5.1 status fields: Task 9. 5.2 debug array: Task 10. 7 code structure and tests: Tasks 1-8. 6 ground side: separate plan (`2026-10-16-beacon-lost-hold-seek-ground.md`). 8 flight validation: not a code task; listed in the spec. Not covered on purpose (spec section 10): negative-information projection, damper feed-forward, `stale` flag in the report.

**Type consistency.** `Output.pred/innov/vsp_raw/vel_sp/offset/integral` are `matrix::Vector2f` everywhere; `State`/`LossKind` cast to `uint8_t` only in `publishStatus` and `publishDebugArray`; `velCap(h, hs)` and `accCap(h)` signatures match between Task 5 header, source and tests; `loseBeacon` helper gains the `expect` parameter in Task 8 and earlier calls keep the default.

**Review Focus pins.** 1 -> `MovingTowardTargetShrinksPredictedOffset` (Task 4). 2 -> `FlowVelocityInvalidDuringRecoveryGoesToLostImmediately` (Task 8). 3 -> `TwoLowScoreFramesEnterCoast...` and `HeartbeatWithNanAnglesAfterFreeze...` (Task 3). 4 -> `FarFalseSpotDuringRecoveryIsIgnored` (Task 6). 5 -> `CoastTimeZeroReproducesTodaysImmediateReset` (Task 8).
