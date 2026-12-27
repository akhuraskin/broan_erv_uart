#include "broan.h"

namespace esphome {
namespace broan {

void BroanComponent::setFanMode( std::string mode )
{
	uint8_t value = 0x01;

	if( mode == "min")
		value = BroanFanMode::Min;
	else if (mode == "max" )
		value = BroanFanMode::Max;
	else if( mode == "manual" )
		value = BroanFanMode::Manual;
	else if( mode == "int" )
		value = BroanFanMode::Intermittent;
	else if( mode == "turbo" )
		value = BroanFanMode::Turbo;
	else if( mode == "humidity" )
		value = BroanFanMode::Humidity;
	else if( mode == "recirculate" )
		value = BroanFanMode::Recirculate;
	else if( mode == "smart" )
		value = BroanFanMode::Smart;
	else if( mode == "auto" )
		value = BroanFanMode::Auto;
	else if( mode == "away" )
		value = BroanFanMode::Away;
	else if( mode == "off" )
		value = BroanFanMode::Off;
	else if( mode == "ovr" )
	{
		ESP_LOGW("broan", "Ignoring manual selection of 'ovr' mode (hardware override only)");
#ifdef USE_SELECT
		if (fan_mode_select_ && m_vecFields[FanMode].m_bHasValue)
		{
			std::string cur = fanModeToString(m_vecFields[FanMode].m_value.m_chValue);
			if (!cur.empty())
				fan_mode_select_->publish_state(cur);
		}
#endif
		return;
	}
	else
	{
		ESP_LOGW("broan", "Ignoring unknown fan mode '%s'", mode.c_str());
#ifdef USE_SELECT
		if (fan_mode_select_ && m_vecFields[FanMode].m_bHasValue)
		{
			std::string cur = fanModeToString(m_vecFields[FanMode].m_value.m_chValue);
			if (!cur.empty())
				fan_mode_select_->publish_state(cur);
		}
#endif
		return;
	}


	std::vector<BroanField_t> vecFields;
	vecFields.push_back( m_vecFields[FanMode].copyForUpdate( value ) );

	m_vecFields[FanMode].markDirty();

	writeRegisters( vecFields );

}

void BroanComponent::setFanSpeed( float input )
{
	if (!std::isfinite(input))
	{
		ESP_LOGW("broan", "Ignoring non-finite fan speed");
		return;
	}
	if (!m_vecFields[CFMIn_Min].m_bHasValue || !m_vecFields[CFMIn_Max].m_bHasValue)
	{
		ESP_LOGE("broan","Failed to set fan speed: Min/max CFM not yet received");
		return;
	}
	float flMin = m_vecFields[CFMIn_Min].m_value.m_flValue;
	float flMax = m_vecFields[CFMIn_Max].m_value.m_flValue;
	if( !std::isfinite(flMin) || !std::isfinite(flMax) || !(flMin > 0.f && flMax > flMin) )
	{
		ESP_LOGE("broan","Failed to set fan speed: Invalid min/max state");
		return;
	}
	float clamped = std::clamp( input, 0.f, 100.f );
	float valueIn = remap( clamped, 0.f, 100.f, flMin, flMax );
	float valueOut = valueIn;

	if (m_vecFields[CFMOut_Min].m_bHasValue && m_vecFields[CFMOut_Max].m_bHasValue)
	{
		float flOutMin = m_vecFields[CFMOut_Min].m_value.m_flValue;
		float flOutMax = m_vecFields[CFMOut_Max].m_value.m_flValue;
		if (std::isfinite(flOutMin) && std::isfinite(flOutMax) && flOutMin > 0.f && flOutMax > flOutMin)
			valueOut = remap( clamped, 0.f, 100.f, flOutMin, flOutMax );
	}

	std::vector<BroanField_t> vecFields;

	vecFields.push_back( m_vecFields[CFMIn_Medium].copyForUpdate( valueIn ) );
	vecFields.push_back( m_vecFields[CFMOut_Medium].copyForUpdate( valueOut ) );

	m_vecFields[CFMIn_Medium].markDirty();
	m_vecFields[CFMOut_Medium].markDirty();

	writeRegisters( vecFields );

}


void BroanComponent::setFanSpeedCFM( BroanFanMode mode, BroanCFMMode direction, float flTargetCFM )
{
	if (!std::isfinite(flTargetCFM) || flTargetCFM <= 0.f)
	{
		ESP_LOGW("broan", "Ignoring invalid target CFM");
		return;
	}
	std::vector<BroanField_t> vecFields;


	switch( mode )
	{
		case BroanFanMode::Max:
		{
			if( ( direction & BroanCFMMode::Input ) != 0 )
			{
				vecFields.push_back( m_vecFields[CFMIn_Max].copyForUpdate( flTargetCFM ) );
				m_vecFields[CFMIn_Max].markDirty();
			}
			if( ( direction & BroanCFMMode::Output ) != 0 )
			{
				vecFields.push_back( m_vecFields[CFMOut_Max].copyForUpdate( flTargetCFM ) );
				m_vecFields[CFMOut_Max].markDirty();
			}
		}
		break;

		case BroanFanMode::Min:
		{
			if( ( direction & BroanCFMMode::Input ) != 0 )
			{
				vecFields.push_back( m_vecFields[CFMIn_Min].copyForUpdate( flTargetCFM ) );
				m_vecFields[CFMIn_Min].markDirty();
			}
			if( ( direction & BroanCFMMode::Output ) != 0 )
			{
				vecFields.push_back( m_vecFields[CFMOut_Min].copyForUpdate( flTargetCFM ) );
				m_vecFields[CFMOut_Min].markDirty();
			}
		}
		break;


		default:
			ESP_LOGW("broan","Unhandled: Setting fan speed limits for  mode %02X", mode );

	}

	writeRegisters( vecFields );
}

// Sends new filter life to ERV in three steps (to mimic wall controller)
// 1. Write new filter life with FilterLifeStage (09:30)
// 2. Write FilterReset=1 + filter life in (08:30)
// 3. Write new filter life again, alone
// Not sure why new filter life needs to be repeated three times
// and if all this is necessary.
void BroanComponent::resetFilter()
{
	if (!m_bERVReady)
	{
		ESP_LOGW("broan", "ERV not ready, skipping filter reset");
		return;
	}
	if (m_vecSendQueue.size() + 3 > MAX_SEND_QUEUE)
	{
		ESP_LOGW("broan", "Queue too full (%zu/%d) for 3-step filter reset, skipping", m_vecSendQueue.size(), MAX_SEND_QUEUE);
		return;
	}

	uint32_t unNewFilterLife = FILTER_LIFE_MAX;

	std::vector<BroanField_t> vecStage;
	vecStage.push_back( m_vecFields[FilterLifeStage].copyForUpdate( unNewFilterLife ) );
	writeRegisters( vecStage );

	std::vector<BroanField_t> vecFields;
	uint8_t unFilterReset = 1;

	vecFields.push_back( m_vecFields[FilterLife].copyForUpdate( unNewFilterLife ) );
	vecFields.push_back( m_vecFields[FilterReset].copyForUpdate( unFilterReset ) );

	m_vecFields[FilterReset].markDirty();
	m_vecFields[FilterLife].markDirty();

	writeRegisters( vecFields );

	std::vector<BroanField_t> vecConfirm;
	vecConfirm.push_back( m_vecFields[FilterLife].copyForUpdate( unNewFilterLife ) );
	m_vecFields[FilterLife].markDirty();
	writeRegisters( vecConfirm );
}

void BroanComponent::setHumidityControl( bool enable ) {
	std::vector<BroanField_t> vecFields;

	uint8_t value = 0;

	if (enable) {
		value = 0x01;
	}

	vecFields.push_back( m_vecFields[HumidityControl].copyForUpdate( value ) );

	m_vecFields[HumidityControl].markDirty();

	writeRegisters( vecFields );
}

void BroanComponent::setHumiditySetpoint( float humidity ) {
	if (!std::isfinite(humidity))
	{
		ESP_LOGW("broan", "Ignoring non-finite humidity setpoint");
		return;
	}
	humidity = std::clamp(humidity, 0.f, 100.f);
	std::vector<BroanField_t> vecFields;

	vecFields.push_back( m_vecFields[TargetHumidityA].copyForUpdate( humidity ) );
	vecFields.push_back( m_vecFields[TargetHumidityB].copyForUpdate( humidity ) );

	m_vecFields[TargetHumidityA].markDirty();
	m_vecFields[TargetHumidityB].markDirty();

	writeRegisters( vecFields );
}

void BroanComponent::setCurrentHumidity( float humidity ) {
	if (!std::isfinite(humidity))
	{
		ESP_LOGW("broan_control", "Ignoring non-finite current humidity");
		return;
	}
	humidity = std::clamp(humidity, 0.f, 100.f);
	std::vector<BroanField_t> vecFields;
  
	ESP_LOGI("broan_control", "Set current humidity: %0.1f%%", humidity);

	vecFields.push_back( m_vecFields[ControllerHumidity].copyForUpdate( humidity ) );

	writeRegisters( vecFields );
}

void BroanComponent::setIntermittentPeriod( uint32_t period ) {
	std::vector<BroanField_t> vecFields;

	// S -> MS
	//period *= 1000;
  
	ESP_LOGI("broan_control", "Set int period: %u", static_cast<unsigned>(period));

	vecFields.push_back( m_vecFields[IntModeDuration].copyForUpdate( period ) );
	m_vecFields[IntModeDuration].markDirty();

	writeRegisters( vecFields );
}

}  // namespace broan
}  // namespace esphome
