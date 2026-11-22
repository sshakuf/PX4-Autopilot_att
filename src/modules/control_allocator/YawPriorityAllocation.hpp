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
 * @file YawPriorityAllocation.hpp
 *
 * DF_YAW_PRIO: yaw-priority re-allocation for the symmetric horizontal airframe
 * (4 motors on the corners with diagonal, horizontal thrust axes, no vertical lift).
 *
 * The pseudo-inverse solution u decomposes into orthogonal Fx / Fy / yaw differentials
 * (basis (1,-1,1,-1), (-1,1,1,-1), (-1,-1,1,1)) plus a wrench-neutral uniform part.
 * Motors cannot push backwards, so the legacy allocation clips every negative half
 * and a motor pinned at zero deletes the yaw differential. This rebuild keeps the
 * legacy translation (negative halves clipped), realizes the yaw exactly, scales the
 * translation down only as far as needed to fit the motor range, and lifts the
 * minimum to zero. Pure translation and pure yaw reproduce the legacy behaviour.
 *
 * Clipping the translation has a side effect that the first version missed: for a
 * push with both X and Y components only two motors run, and they sit on opposite
 * yaw signs, so the sideways share leaves a yaw residue of its own. Flight
 * 2026-10-19 12:36 (thrust (0.19, -0.14) body): the clipped translation twisted at
 * -0.11 against a yaw term of +0.15, net +0.04 of a 0.09 command, and the heading
 * sat 18 deg short of DF_YAW_HOLD with the yaw-rate integrator held by anti-windup.
 * The yaw term now cancels that residue, so the realized yaw equals the command
 * whenever it fits, and a true saturation is the only thing the allocator reports.
 *
 * NOTE: the plant gain seen by the yaw-rate loop is 2x the legacy clipped allocation
 * (pure yaw becomes {0,0,2cz,2cz}); compensate with MC_YAWRATE_K.
 *
 * Pure functions, host-testable (YawPriorityAllocationTest.cpp).
 */

#pragma once

#include <mathlib/math/Limits.hpp>

namespace yaw_priority
{

static constexpr float YAW_MAX = 0.5f;  // |cz| of the pure-yaw solution {0,0,1,1}

/** Yaw differential, in cz units, of any 4-motor vector: (-u0 - u1 + u2 + u3) / 4. */
inline float yawOf(const float u[4])
{
	return (-u[0] - u[1] + u[2] + u[3]) * 0.25f;
}

/** Yaw term that, added to s * u_trans, realizes the commanded cz (clamped to the physical maximum). */
inline float yawTerm(const float s, const float cz, const float translation_yaw)
{
	return math::constrain(cz - s * translation_yaw, -YAW_MAX, YAW_MAX);
}

/**
 * Motor-range spread of s * u_trans + z(s), seeded with 0 so the baseline lift (raising
 * the minimum to zero) is included: spread <= 1 means the solution fits in [0, 1].
 */
inline float spreadOf(const float s, const float u_trans[4], const float cz, const float translation_yaw)
{
	const float z = yawTerm(s, cz, translation_yaw);
	const float zs[4] = {-z, -z, z, z};
	float mn = 0.f;
	float mx = 0.f;

	for (int j = 0; j < 4; j++) {
		const float v = s * u_trans[j] + zs[j];
		mn = math::min(mn, v);
		mx = math::max(mx, v);
	}

	return mx - mn;
}

/**
 * Rebuild the pseudo-inverse solution u (in place) with yaw priority.
 * @return the translation scale s in [0, 1] that was applied (1 = nothing given up).
 */
inline float reallocate(float u[4])
{
	const float cx = (u[0] - u[1] + u[2] - u[3]) * 0.25f;
	const float cy = (-u[0] + u[1] + u[2] - u[3]) * 0.25f;
	const float cz = math::constrain(yawOf(u), -YAW_MAX, YAW_MAX);

	// legacy translation behaviour: negative half of each differential clipped
	const float t[4] = {cx - cy, -cx + cy, cx + cy, -cx - cy};
	float u_trans[4];

	for (int j = 0; j < 4; j++) {
		u_trans[j] = math::max(t[j], 0.f);
	}

	// yaw residue of the clipped translation per unit of scale (zero for a pure X or pure Y push)
	const float translation_yaw = yawOf(u_trans);

	// largest translation scale s in [0,1] such that the solution fits the motor range.
	// s=0 always fits because |cz| <= YAW_MAX. Bisection; a feasible s is kept at every step.
	float s = 1.f;

	if (spreadOf(1.f, u_trans, cz, translation_yaw) > 1.f) {
		float lo = 0.f;
		float hi = 1.f;

		for (int iter = 0; iter < 16; iter++) {
			const float mid = 0.5f * (lo + hi);

			if (spreadOf(mid, u_trans, cz, translation_yaw) <= 1.f) {
				lo = mid;

			} else {
				hi = mid;
			}
		}

		s = lo;
	}

	const float z = yawTerm(s, cz, translation_yaw);
	const float zs[4] = {-z, -z, z, z};
	float mn = 0.f;

	for (int j = 0; j < 4; j++) {
		mn = math::min(mn, s * u_trans[j] + zs[j]);
	}

	const float lift = -mn;

	for (int j = 0; j < 4; j++) {
		u[j] = s * u_trans[j] + zs[j] + lift;
	}

	return s;
}

} // namespace yaw_priority
