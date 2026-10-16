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
