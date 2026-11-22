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

#include <gtest/gtest.h>
#include "YawPriorityAllocation.hpp"

using namespace yaw_priority;

// Pseudo-inverse solution for differentials (cx, cy, cz) on the symmetric horizontal airframe.
static void solution(const float cx, const float cy, const float cz, float u[4])
{
	u[0] = cx - cy - cz;
	u[1] = -cx + cy - cz;
	u[2] = cx + cy + cz;
	u[3] = -cx - cy + cz;
}

static void expectInRange(const float u[4])
{
	for (int j = 0; j < 4; j++) {
		EXPECT_GE(u[j], -1e-6f);
		EXPECT_LE(u[j], 1.f + 1e-6f);
	}
}

TEST(YawPriorityAllocation, PureForwardPushIsLegacy)
{
	float u[4];
	solution(0.3f, 0.f, 0.f, u);
	EXPECT_FLOAT_EQ(reallocate(u), 1.f);
	EXPECT_NEAR(u[0], 0.3f, 1e-6f);
	EXPECT_NEAR(u[1], 0.f, 1e-6f);
	EXPECT_NEAR(u[2], 0.3f, 1e-6f);
	EXPECT_NEAR(u[3], 0.f, 1e-6f);
	EXPECT_NEAR(yawOf(u), 0.f, 1e-6f);
}

TEST(YawPriorityAllocation, PureSidewaysPushIsLegacy)
{
	float u[4];
	solution(0.f, 0.25f, 0.f, u);
	reallocate(u);
	EXPECT_NEAR(u[0], 0.f, 1e-6f);
	EXPECT_NEAR(u[1], 0.25f, 1e-6f);
	EXPECT_NEAR(u[2], 0.25f, 1e-6f);
	EXPECT_NEAR(u[3], 0.f, 1e-6f);
	EXPECT_NEAR(yawOf(u), 0.f, 1e-6f);
}

TEST(YawPriorityAllocation, PureYawIsLiftedToTwiceTheDifferential)
{
	float u[4];
	solution(0.f, 0.f, 0.1f, u);
	reallocate(u);
	EXPECT_NEAR(u[0], 0.f, 1e-6f);
	EXPECT_NEAR(u[1], 0.f, 1e-6f);
	EXPECT_NEAR(u[2], 0.2f, 1e-6f);
	EXPECT_NEAR(u[3], 0.2f, 1e-6f);
	EXPECT_NEAR(yawOf(u), 0.1f, 1e-6f);
}

// Flight 2026-10-19 12:36: mixed push with yaw. The clipped translation (motors 0 and 2
// only) twists against the yaw term; the realized yaw must still equal the command.
TEST(YawPriorityAllocation, MixedPushRealizesCommandedYawDespiteTranslationResidue)
{
	float u[4];
	const float cx = 0.19f, cy = -0.14f, cz = 0.09f;
	solution(cx, cy, cz, u);
	const float s = reallocate(u);
	EXPECT_FLOAT_EQ(s, 1.f);
	expectInRange(u);
	EXPECT_NEAR(yawOf(u), cz, 1e-6f);
	// the clipped translation alone would have twisted the other way ...
	float legacy[4];
	solution(cx, cy, 0.f, legacy);

	for (int j = 0; j < 4; j++) {
		legacy[j] = math::max(legacy[j], 0.f);
	}

	const float residue = yawOf(legacy);
	EXPECT_LT(residue, 0.f);
	// ... so the yaw term is enlarged by exactly that residue, on top of the unscaled push
	const float z = cz - residue;
	EXPECT_NEAR(u[0] - u[2], (legacy[0] - legacy[2]) - 2.f * z, 1e-6f);
	EXPECT_NEAR(u[3] - u[1], 2.f * z, 1e-6f);
}

TEST(YawPriorityAllocation, OppositeSidewaysSignResidueIsAlsoCancelled)
{
	float u[4];
	solution(0.2f, 0.12f, -0.08f, u);
	reallocate(u);
	expectInRange(u);
	EXPECT_NEAR(yawOf(u), -0.08f, 1e-6f);
}

TEST(YawPriorityAllocation, TranslationYieldsWhenYawDoesNotFit)
{
	float u[4];
	solution(0.7f, 0.3f, 0.2f, u);  // motor 2 alone would need 0.7+0.3+0.2+lift > 1
	const float s = reallocate(u);
	EXPECT_LT(s, 1.f);
	EXPECT_GT(s, 0.f);
	expectInRange(u);
	EXPECT_NEAR(yawOf(u), 0.2f, 1e-4f);
	// motor range fully used
	float mx = 0.f;

	for (int j = 0; j < 4; j++) {
		mx = math::max(mx, u[j]);
	}

	EXPECT_NEAR(mx, 1.f, 1e-3f);
}

TEST(YawPriorityAllocation, YawBeyondPhysicalMaximumSaturatesCleanly)
{
	float u[4];
	solution(0.f, 0.f, 0.8f, u);
	reallocate(u);
	expectInRange(u);
	EXPECT_NEAR(yawOf(u), YAW_MAX, 1e-6f);
	EXPECT_NEAR(u[2], 1.f, 1e-6f);
	EXPECT_NEAR(u[3], 1.f, 1e-6f);
}
