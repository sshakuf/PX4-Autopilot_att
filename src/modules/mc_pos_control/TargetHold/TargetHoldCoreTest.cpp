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
