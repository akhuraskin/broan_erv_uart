#include "intermittent_period_number.h"

namespace esphome {
namespace broan {

void IntermittentPeriodNumber::control(float value)
{
	if (!std::isfinite(value) || value < 0.f || value >= 4294967296.0f)
		return;
	this->parent_->setIntermittentPeriod( static_cast<uint32_t>(value) );
}

}  // namespace broan
}  // namespace esphome