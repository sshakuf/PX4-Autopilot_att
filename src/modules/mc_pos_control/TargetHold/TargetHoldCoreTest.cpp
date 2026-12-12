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
	bool bump_report{true};   // false: step() re-delivers the previous report (same timestamp)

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
		if (bump_report) { in.report.timestamp = t; }   // every step delivers a report (frame or heartbeat)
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
	s.g.pred_t = 0.f;   // no PREDICT yet ; COAST -> LOST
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

TEST(TargetHoldCore, BandFrameBetweenLowFramesResetsTheLossCount)
{
	Sim s;
	s.beacon(0.10f, 0.f, 127);
	s.step();
	s.frozenLowScore(5);
	s.step();                       // low #1
	s.beacon(0.10f, 0.f, 50);
	s.step();                       // band: still tracking, count resets
	s.frozenLowScore(5);
	const Output out = s.step();    // low #1 again, not #2
	EXPECT_EQ(out.state, State::TRACK);
}

TEST(TargetHoldCore, SticksDuringRecoveryAbortToLost)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.step();
	s.frozenLowScore(5);
	s.step();
	s.step();
	ASSERT_EQ(s.core.state(), State::COAST);
	s.in.sticks_centered = false;
	const Output out = s.step();
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
	EXPECT_FLOAT_EQ(out.integral(0), 0.f);
}

TEST(TargetHoldCore, FlowVelocityInvalidDuringRecoveryGoesToLostImmediately)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.step();
	s.frozenLowScore(5);
	s.step();
	s.step();
	ASSERT_EQ(s.core.state(), State::COAST);
	s.in.v_xy_valid = false;
	s.in.vx = NAN;
	s.in.vy = NAN;
	const Output out = s.step();
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
	EXPECT_TRUE(PX4_ISFINITE(out.vel_sp(0)));
}

// enter COAST from a steady track at ground offset (n, e); returns the last TRACK output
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

TEST(TargetHoldCore, CoastBecomesPredictAndLastsPredictTime)
{
	Sim s;
	s.g.seek_t = 0.f;   // PREDICT -> LOST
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

TEST(TargetHoldCore, ReacquireWithinGateResumesTrackKeepingIntegrator)
{
	Sim s;
	const Output before = loseBeacon(s, 0.20f, 0.f, 5.f);
	ASSERT_GT(before.integral(0), 0.f);
	s.run(0.5f);                        // in PREDICT
	s.beacon(0.21f, 0.f);               // 1 cm off the prediction
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_NEAR(out.integral(0), before.integral(0), 1e-4f);  // kept, plus at most one integration step
	EXPECT_NEAR(out.innov(0), 0.01f, 0.01f);
	EXPECT_NEAR(out.innov_t, 0.52f, 0.05f);
	EXPECT_NEAR(out.offset(0), 0.21f, 0.01f);   // LPF re-seeded, no step from stale state
}

TEST(TargetHoldCore, ReacquireOutsideGateButInsideRadiusIsANewCapture)
{
	Sim s;
	const Output before = loseBeacon(s, 0.20f, 0.f, 5.f);
	ASSERT_GT(before.integral(0), 0.01f);
	s.run(0.5f);
	// gate at 0.2 m after ~0.5 s: 0.6*0.09 + 3*(0.025+0.04*0.5) = 0.054 + 0.135 = 0.19 m
	s.beacon(0.60f, 0.f);
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_LT(out.integral(0), 1e-3f);  // zeroed by the new capture, plus at most one integration step (before was > 0.01)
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
	loseBeacon(s, 0.10f, 0.f, 1.f, State::LOST);
	ASSERT_EQ(s.core.state(), State::LOST);
	s.beacon(0.10f, 0.f);
	const Output out = s.step();
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_LT(out.integral(0), 1e-3f);  // zeroed by the capture, plus at most one integration step
}

TEST(TargetHoldCore, CoastTimeZeroReproducesTodaysImmediateReset)
{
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

TEST(TargetHoldCore, LossWhileInShadowGoesStraightToLost)
{
	Sim s;
	s.in.enabled = false;   // shadow
	s.beacon(0.10f, 0.f);
	s.step();
	s.frozenLowScore(5);
	s.step();
	Output out = s.step();
	EXPECT_EQ(out.state, State::LOST);
	EXPECT_FALSE(out.active);
	out = s.step();   // LOST -> IDLE while the flag is off (existing rule); never commanding
	EXPECT_TRUE(out.state == State::LOST || out.state == State::IDLE);
	EXPECT_FALSE(out.active);
}

TEST(TargetHoldCore, SuspectFrameDoesNotMoveTheFilterOrThePrediction)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.run(1.f);
	// low-score frame whose angles point at junk (0.10, 0.30)
	s.in.report.spot_score = 5;
	s.in.report.angle_y = atan2f(0.30f, s.in.height_m);
	s.in.report.timestamp = s.t + 10000;   // one new report, then re-delivered
	s.bump_report = false;
	Output out{};

	for (int k = 0; k < 10; k++) { out = s.step(); }

	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_NEAR(out.offset(0), 0.10f, 0.01f);
	EXPECT_NEAR(out.offset(1), 0.f, 0.01f);

	s.bump_report = true;
	out = s.step();   // second low frame (new timestamp)
	EXPECT_EQ(out.state, State::COAST);
	EXPECT_NEAR(out.pred(0), 0.10f, 0.01f);
	EXPECT_NEAR(out.pred(1), 0.f, 0.01f);
}

TEST(TargetHoldCore, AntiWindupUsesTheActiveCap)
{
	Sim s;
	s.g.lim_en = true;
	s.g.p = 5.f;
	s.setGains();
	s.beacon(0.25f, 0.f);
	const Output out = s.run(20.f);
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_LT(out.integral.norm(), 0.15f);
	EXPECT_LE(out.vel_sp.norm(), 0.15f + 1e-3f);
}

TEST(TargetHoldCore, OneLowFrameHeldAcrossManyCyclesIsStillOneFrame)
{
	Sim s;
	s.beacon(0.10f, 0.f);
	s.step();
	s.frozenLowScore(5);
	Output out = s.step();   // new report
	EXPECT_EQ(out.state, State::TRACK);
	s.bump_report = false;

	for (int k = 0; k < 10; k++) {
		out = s.step();
		EXPECT_EQ(out.state, State::TRACK);
	}

	s.bump_report = true;
	out = s.step();   // a second distinct low frame
	EXPECT_EQ(out.state, State::COAST);
}

TEST(TargetHoldCore, LostStaysLostWhileEnabledAndArmed)
{
	Sim s;
	s.g.coast_t = 0.f;
	s.setGains();
	loseBeacon(s, 0.10f, 0.f, 1.f, State::LOST);
	s.heartbeat();

	for (int k = 0; k < 200; k++) {
		const Output out = s.step();
		EXPECT_EQ(out.state, State::LOST);
		EXPECT_FALSE(out.active);
	}
}

TEST(TargetHoldCore, AntiWindupStopsAtTheActiveCapNotVmax)
{
	// raw command (P 0.05 + integral) saturates the 0.15 cap before the 0.20 vmax:
	// the integrator must stop at ~0.10, not wind up to ~0.15
	Sim s;
	s.g.lim_en = true;
	s.g.i = 0.5f;
	s.setGains();
	s.beacon(0.25f, 0.f);
	const Output out = s.run(20.f);
	EXPECT_EQ(out.state, State::TRACK);
	EXPECT_LT(out.integral.norm(), 0.12f) << "I=" << out.integral.norm();
	EXPECT_LE(out.vel_sp.norm(), 0.15f + 1e-3f);
}

// DF_BKN_HEAD_EN: beacon straight below the camera, so the hold error is the offset alone.
static Output beaconBelow(Sim &s, const float vehicle_yaw_deg)
{
	s.in.q = Quatf(Eulerf(0.f, 0.f, math::radians(vehicle_yaw_deg)));
	s.setGains();
	s.beacon(0.f, 0.f);
	return s.step();
}

TEST(TargetHoldCore, BeaconHeadingDisabledUsesTheVehicleFixedOffset)
{
	Sim s;
	s.g.ofs_x = 0.20f;
	s.g.bkn_ofs_fwd = 0.30f;   // ignored while disabled
	s.g.bkn_head = math::radians(90.f);
	const Output out = beaconBelow(s, 90.f);   // vehicle facing east: body forward = east
	EXPECT_NEAR(out.offset(0), 0.f, 0.005f);
	EXPECT_NEAR(out.offset(1), 0.20f, 0.005f);
	EXPECT_NEAR(out.ofs_body(0), 0.20f, 1e-4f);
	EXPECT_NEAR(out.ofs_body(1), 0.f, 1e-4f);
}

TEST(TargetHoldCore, BeaconHeadingEqualToVehicleHeadingMatchesTheVehicleFixedOffset)
{
	Sim s;
	s.g.bkn_head_en = true;
	s.g.ofs_x = 0.50f;         // not used while enabled
	s.g.bkn_ofs_fwd = 0.30f;
	s.g.bkn_ofs_side = 0.10f;
	s.g.bkn_head = math::radians(90.f);
	const Output out = beaconBelow(s, 90.f);
	EXPECT_NEAR(out.offset(0), -0.10f, 0.005f);
	EXPECT_NEAR(out.offset(1), 0.30f, 0.005f);
	EXPECT_NEAR(out.ofs_body(0), 0.30f, 1e-4f);
	EXPECT_NEAR(out.ofs_body(1), 0.10f, 1e-4f);
	// beacon telemetry still has the offset removed
	EXPECT_NEAR(out.beacon.norm(), 0.f, 0.005f);
}

TEST(TargetHoldCore, BeaconHeadingKeepsTheGroundPointWhenTheVehicleTurns)
{
	// box facing east, landing point 0.30 m along it: always 0.30 m east of the beacon
	const float yaws[] = {0.f, 90.f, 180.f, -45.f};
	// the same offset seen from the vehicle: forward, right
	const float fwd[] = {0.f, 0.30f, 0.f, -0.2121f};
	const float side[] = {0.30f, 0.f, -0.30f, 0.2121f};

	for (int k = 0; k < 4; k++) {
		Sim s;
		s.g.bkn_head_en = true;
		s.g.bkn_ofs_fwd = 0.30f;
		s.g.bkn_head = math::radians(90.f);
		const Output out = beaconBelow(s, yaws[k]);
		EXPECT_NEAR(out.offset(0), 0.f, 0.005f) << "yaw " << yaws[k];
		EXPECT_NEAR(out.offset(1), 0.30f, 0.005f) << "yaw " << yaws[k];
		EXPECT_NEAR(out.ofs_body(0), fwd[k], 1e-3f) << "yaw " << yaws[k];
		EXPECT_NEAR(out.ofs_body(1), side[k], 1e-3f) << "yaw " << yaws[k];
	}
}

TEST(TargetHoldCore, BeaconHeadingOffsetIgnoresVehicleTilt)
{
	Sim s;
	s.g.bkn_head_en = true;
	s.g.bkn_ofs_fwd = 0.30f;
	s.setGains();
	s.in.q = Quatf(Eulerf(0.f, math::radians(15.f), 0.f));
	EXPECT_NEAR(s.core.leverNed(s.in)(0), 0.30f, 1e-5f);
	EXPECT_NEAR(s.core.leverNed(s.in)(1), 0.f, 1e-5f);
}
