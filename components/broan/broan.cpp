#include "broan.h"

namespace esphome {
namespace broan {

static const char *const TAG = "broan";


void BroanComponent::setup()
{
	//uart::UARTDevice::setup();
	Component::setup();
	//esp_log_level_set("broan", ESP_LOG_DEBUG);

	m_vecHeader.clear();
	m_vecHeader.reserve(5);
	m_nLastHadControl = millis();

	for( int i=0; i<BroanField::MAX_FIELDS; i++ )
		m_vecFields[i].markDirty();

  	if(flow_control_pin_)
	{
    	this->flow_control_pin_->setup();
		this->flow_control_pin_->digital_write(false);
	}
}


void BroanComponent::loop()
{
	int maxFrames = 8;
	while ( maxFrames-- > 0 )
	{
		if( !readHeader() ) break;
		bool bRead = readMessage();
		if( !bRead && m_bHaveHeader ) break; // Waiting for remaining payload bytes
	}

	replyIfAllowed();

	runTasks();
}

void BroanComponent::dump_config()
{
	ESP_LOGCONFIG(TAG, "Broan:");
	LOG_PIN("  Flow Control Pin: ", this->flow_control_pin_);
}

float BroanComponent::get_setup_priority() const
{
  // After UART bus
  return setup_priority::BUS - 1.0f;
}

bool BroanComponent::readHeader()
{
	if( m_bHaveHeader )
	{
		if (static_cast<int>(available()) < static_cast<int>(m_vecHeader[4]) + 2 &&
			millis() - m_unHeaderTime > FRAME_TIMEOUT)
		{
			ESP_LOGW(TAG, "Partial frame timeout (expected %u payload bytes, have %d), resyncing", m_vecHeader[4], static_cast<int>(available()));
			if (m_vecHeader.size() >= 2 && m_vecHeader[1] == m_nClientAddress)
				failPendingSend();
			m_bHaveHeader = false;
			m_vecHeader.clear();
		}
		else
		{
			return true;
		}
	}
	else if (!m_vecHeader.empty() &&
		m_vecHeader.size() + static_cast<size_t>(available()) < 5 &&
		millis() - m_unHeaderTime > FRAME_TIMEOUT)
	{
		ESP_LOGW(TAG, "Partial header timeout (%zu bytes), resyncing", m_vecHeader.size());
		m_vecHeader.clear();
	}

	int budget = 64;
	int dropped = 0;
	uint8_t firstDropped = 0;
	while (budget > 0)
	{
		while (budget > 0 && m_vecHeader.size() < 5 && available() > 0)
		{
			uint8_t byte = 0;
			if (!read_byte(&byte))
				return false;
			--budget;
			if (m_vecHeader.empty())
			{
				if (byte != 0x01)
				{
					if (dropped == 0)
						firstDropped = byte;
					++dropped;
					continue;
				}
				m_unHeaderTime = millis();
			}
			m_vecHeader.push_back(byte);
		}

		if (dropped > 0)
		{
			ESP_LOGW(TAG, "Alignment: Skipped %d unexpected byte(s) before 0x01 (first: %02X)", dropped, firstDropped);
			dropped = 0;
		}

		if (m_vecHeader.size() < 5)
			return false;

		if (m_vecHeader[0] == 0x01 && m_vecHeader[3] == 0x01 && m_vecHeader[1] <= 32 && m_vecHeader[2] <= 32 && m_vecHeader[4] > 0)
		{
			m_bHaveHeader = true;
			m_unHeaderTime = millis();
			return true;
		}

		ESP_LOGW(TAG, "Alignment: Unexpected %02X %02X %02X %02X %02X",
			m_vecHeader[0], m_vecHeader[1], m_vecHeader[2], m_vecHeader[3], m_vecHeader[4]);
		// Slide window by 1 byte instead of discarding bytes that may contain a valid 0x01 start
		m_vecHeader.erase(m_vecHeader.begin());
		while (!m_vecHeader.empty() && m_vecHeader[0] != 0x01)
			m_vecHeader.erase(m_vecHeader.begin());
		if (!m_vecHeader.empty())
			m_unHeaderTime = millis();
		--budget;
	}

	return false;
}

void BroanComponent::writeRegisters( const std::vector<BroanField_t> &values )
{
	if (values.empty())
		return;
	if (!m_bERVReady)
	{
		ESP_LOGW(TAG, "ERV not ready, skipping register write");
		return;
	}

	std::vector<uint8_t> message;

	message.push_back(0x40); // Write

	for( const BroanField_t &value : values )
	{
		if (!value.m_bValid)
		{
			ESP_LOGE(TAG, "Skipping invalid register write for %02X%02X", value.m_nOpcodeHigh, value.m_nOpcodeLow);
			continue;
		}
		uint8_t len = 0;
		switch (value.m_nType)
		{
			case BroanFieldType::Byte: len = 0x01; break;
			case BroanFieldType::Int:
			case BroanFieldType::Float: len = 0x04; break;
			case BroanFieldType::Void: len = 0x00; break;
			default:
				ESP_LOGW(TAG, "Skipping write for non-writable field %02X%02X (type %u)", value.m_nOpcodeHigh, value.m_nOpcodeLow, value.m_nType);
				continue;
		}
		message.push_back( value.m_nOpcodeHigh );
		message.push_back( value.m_nOpcodeLow );
		message.push_back( len );
		for( int i=0; i<len; i++ )
			message.push_back( static_cast<uint8_t>(value.m_value.m_rgBytes[i]) );
	}

	if (message.size() <= 1)
		return;

	queueMessage( message );
}

bool BroanComponent::readMessage()
{
	if( !m_bHaveHeader || m_vecHeader.size() < 5 )
		return false;

	uint8_t target = m_vecHeader[1];
	uint8_t sender = m_vecHeader[2];
	int len = m_vecHeader[4];

	if( static_cast<int>(available()) < len + 2 )
	{
		//ESP_LOGD(TAG, "Waiting for rest of packet to show up in buffer (Want %i have %i)", len + 2, available() );
		return false;
	}

	m_bHaveHeader = false;
	m_vecHeader.clear();

	std::vector<uint8_t> message(len);

	if (!read_array(message.data(), len))
	{
		ESP_LOGE(TAG, "Failed to read %d payload bytes from UART", len);
		if (target == m_nClientAddress)
			failPendingSend();
		return false;
	}

	uint8_t checksum = 0;
	if (!read_byte(&checksum))
	{
		ESP_LOGE(TAG, "Failed to read checksum byte from UART");
		if (target == m_nClientAddress)
			failPendingSend();
		return false;
	}
	uint8_t expected_checksum = calculateChecksum(sender, target, message);
	if (checksum != expected_checksum)
	{
		ESP_LOGE(TAG, "Checksum mismatch: got %02X, expected %02X", checksum, expected_checksum);
		uint8_t next = 0;
		if (peek_byte(&next) && next == 0x04)
			read_byte(&next);
		if (target == m_nClientAddress)
			failPendingSend();
		return false;
	}

	uint8_t footer = 0;
	if (!read_byte(&footer) || footer != 0x04)
	{
		ESP_LOGE(TAG, "Missing 0x04 footer, incomplete read??");
		if (target == m_nClientAddress)
			failPendingSend();
		return false;
	}

	handleMessage(sender, target, message);

	return true;
}

void esp_log_vector_hex(const char* tag, const std::vector<uint8_t>& message) {
    if (message.empty()) {
        ESP_LOGW(tag, "Message vector is empty");
        return;
    }
    std::string hex_string;
    for (size_t i = 0; i < message.size(); ++i) {
        char buf[4];
        snprintf(buf, sizeof(buf), "%02X ", message[i]);
        hex_string += buf;
        // Optional: newline every 16 bytes for readability
        if ((i + 1) % 16 == 0) {
            ESP_LOGW(tag, "%s", hex_string.c_str());
            hex_string.clear();
        }
    }
    if (!hex_string.empty()) {
        ESP_LOGW(tag, "%s", hex_string.c_str());
    }
}

void BroanComponent::handleMessage(uint8_t sender, uint8_t target, const std::vector<uint8_t>& message)
{
	if (message.empty())
	{
		ESP_LOGW(TAG, "Ignoring empty message");
		if (target == m_nClientAddress)
			failPendingSend();
		return;
	}

	if( target == m_nServerAddress )
	{
		if( message[0] == 0x03 )
			m_bWaitForRemote = false;
	}
#ifndef LISTEN_ONLY
	if (target != m_nClientAddress) return;
#endif

	int m_nType = message[0];
	switch (m_nType)
	{
		case 0x02:
		{
			// Respond to ping
			std::vector<uint8_t> reply = {0x03};
			reply.insert(reply.end(), message.begin() + 1, message.end());

			send(reply);

			ESP_LOGD(TAG,"0x02 Ping");
			m_nLastHadControl = millis();
			failPendingSend();
			m_bHaveControl = false;
			m_bERVReady = true;
			break;
		}
		case 0x04:
		{
			// Flow control
			m_nLastHadControl = millis();
			failPendingSend();
			m_bHaveControl = true;
			// ERV won't re-ping us if we drop, so just assume if we're getting flow
			// control messages it's ready for us to start feeding it data.
			m_bERVReady = true;

			// Ack that we have control. We'll send any queued messages then release with 0x04
			send({ 0x05 });
			//ESP_LOGD(TAG,"Got flow control");
			break;
		}
		case 0x05:
			// ERV has confirmed it has control, no-op
			break;

		case 0x41:
		{
			// set register ACK, mark all fields dirty
			for( size_t i=1; i + 1 < message.size(); i+=2)
			{
				BroanField_t *pField = lookupField(message[i], message[i+1]);
				if( !pField )
				{
					ESP_LOGW(TAG, "Got write response for unknown field %02X %02X", message[i], message[i+1]);
					continue;
				}
				pField->markDirty();
			}
			if (m_bExpectingReply && !m_vecSendQueue.empty() && ackMatchesWrite(message, m_vecSendQueue.front()))
			{
				m_vecSendQueue.pop_front();
				m_unSendRetries = 0;
				m_bExpectingReply = false;
			}

			break;
		}
		case 0x21:
		{
			// Request register response
			parseBroanFields(message);
			if (m_bExpectingReply && !m_vecSendQueue.empty() && m_vecSendQueue.front()[0] == 0x20)
			{
				m_vecSendQueue.pop_front();
				m_unSendRetries = 0;
				m_bExpectingReply = false;
			}

			break;
		}
#ifdef LISTEN_ONLY
		case 0x03:
		case 0x20:
		case 0x40:
			break;
#endif
		default:
		{
			// Log unhandled m_nType
			ESP_LOGW(TAG, "Unhandled m_nType %02X", m_nType);
			esp_log_vector_hex(TAG, message );
			break;
		}
	}
}

bool BroanComponent::ackMatchesWrite(const std::vector<uint8_t>& ack, const std::vector<uint8_t>& write)
{
	if (write.empty() || write[0] != 0x40)
		return false;

	for (size_t i = 1; i + 1 < ack.size(); i += 2)
	{
		uint8_t hi = ack[i];
		uint8_t lo = ack[i + 1];
		bool found = false;
		for (size_t j = 1; j + 3 <= write.size(); )
		{
			uint8_t wHi = write[j];
			uint8_t wLo = write[j + 1];
			uint8_t wLen = write[j + 2];
			if (wHi == hi && wLo == lo)
			{
				found = true;
				break;
			}
			j += 3 + wLen;
		}
		if (!found)
			return false;
	}
	return true;
}

void BroanComponent::failPendingSend()
{
	if (!m_bExpectingReply)
		return;

	m_bExpectingReply = false;
	if (m_vecSendQueue.empty())
	{
		m_unSendRetries = 0;
		return;
	}

	// Only retry 0x40 writes; drop un-acked 0x20 reads immediately so unsupported read batches don't risk CONTROL_TIMEOUT
	if (m_vecSendQueue.front()[0] != 0x40)
	{
		m_vecSendQueue.pop_front();
		m_unSendRetries = 0;
		return;
	}

	m_unSendRetries++;
	if (m_unSendRetries >= MAX_SEND_RETRIES)
	{
		ESP_LOGW(TAG, "Write command failed after %u attempts, dropping", static_cast<unsigned>(m_unSendRetries));
		m_vecSendQueue.pop_front();
		m_unSendRetries = 0;
	}
}

void BroanComponent::replyIfAllowed()
{
#ifdef LISTEN_ONLY
	return;
#endif
	uint32_t time = millis();
	if( time - m_nLastHadControl > CONTROL_TIMEOUT )
	{
		ESP_LOGW(TAG,"ERV has not yielded control in over %ims, communication has likely failed. Please restart the device.", CONTROL_TIMEOUT);
		m_bERVReady = false;
		m_bHaveControl = false;
		m_bExpectingReply = false;
		m_bHaveHeader = false;
		m_vecHeader.clear();
		m_vecSendQueue.clear();
		m_unSendRetries = 0;
		for( int i=0; i<BroanField::MAX_FIELDS; i++ )
			m_vecFields[i].markDirty();
		m_nLastHadControl = time;
	}

	if (m_bExpectingReply && (time - m_unReplyStartTime > REPLY_TIMEOUT))
	{
		ESP_LOGW(TAG, "Reply timeout after %ims, handling pending send", REPLY_TIMEOUT);
		failPendingSend();
	}

	if( !m_bHaveControl || m_bExpectingReply )
		return;

	if( m_vecSendQueue.size() > 0 )
	{
		bool sent = send( m_vecSendQueue.front() );
		if (sent)
		{
			m_bExpectingReply = true;
			m_unReplyStartTime = time;
			m_bHaveSentMessage = true;
		}
		else
		{
			m_vecSendQueue.pop_front();
			m_unSendRetries = 0;
		}
		return;
	}

	if( m_bHaveControl && !m_bExpectingReply && m_vecSendQueue.size() == 0 )
	{
		// Release control.
		send( { 0x04 } );
		m_bHaveControl = false;
		m_bERVReady = true;
		m_bHaveSentMessage = false;
		return;
	}

}

bool BroanComponent::queueMessage(const std::vector<uint8_t>& message)
{
	if (message.empty())
		return false;
	if( m_vecSendQueue.size() >= MAX_SEND_QUEUE )
	{
		ESP_LOGW(TAG,"Dropping queued message: Queue is full. (Tried to queue %02X)", message[0]);
		return false;
	}
	m_vecSendQueue.push_back(message);
	return true;
}


void BroanComponent::parseBroanFields(const std::vector<uint8_t>& message)
{
    size_t i = 1;
	bool bPublish = false;

	std::string strBuf;

    while (i + 3 <= message.size())
    {
        uint8_t nOpcodeHigh = message[i++];
        uint8_t nOpcodeLow  = message[i++];
		uint16_t nOpcode = ( nOpcodeHigh << 8 ) | nOpcodeLow;
		size_t len = message[i++];
		uint32_t nDataPos = i;

		if (nDataPos + len > message.size())
		{
			ESP_LOGW(TAG, "Truncated field %02X%02X (len %zu, remaining %zu)", nOpcodeHigh, nOpcodeLow, len, message.size() - nDataPos);
			break;
		}

		i += len;

		uint32_t unField = lookupFieldIndex(nOpcodeHigh, nOpcodeLow);
		if( unField == INVALID_FIELD )
		{
			handleUnknownField(nOpcodeHigh, nOpcodeLow, len, nDataPos, message);
			continue;
		}

		BroanField_t *pField = &m_vecFields[unField];

		switch( pField->m_nType )
		{
			case BroanFieldType::String:
				strBuf.assign( reinterpret_cast<const char*>(message.data() + nDataPos), len );
				pField->m_bHasValue = true;
				if (pField->m_unPollRate == UPDATE_RATE_ONCE)
					pField->m_unPollRate = UPDATE_RATE_NEVER;
			break;
			case BroanFieldType::Void:
				if (len != 0)
				{
					ESP_LOGW(TAG, "Void field %02X%02X unexpected length %zu", nOpcodeHigh, nOpcodeLow, len);
					continue;
				}
				pField->m_bHasValue = true;
				if (pField->m_unPollRate == UPDATE_RATE_ONCE)
					pField->m_unPollRate = UPDATE_RATE_NEVER;
			break;
			default:
			{
				bool validLen = false;
				if (pField->m_nType == BroanFieldType::Byte)
					validLen = (len == 1);
				else if (pField->m_nType == BroanFieldType::Int)
					validLen = (len == 4) || (len == 1 && (unField == BroanField::BaseMode || unField == BroanField::ActiveMode));
				else
					validLen = (len == 4);
				if (!validLen)
				{
					ESP_LOGW(TAG, "Field %02X%02X unexpected length %zu (type %u), skipping", nOpcodeHigh, nOpcodeLow, len, pField->m_nType);
					continue;
				}
				uint32_t oldVal = pField->m_value.m_nValue;
				bool bHadValue = pField->m_bHasValue;
				pField->m_value.m_nValue = 0;
				for (size_t b = 0; b < len; ++b)
					pField->m_value.m_rgBytes[b] = static_cast<char>(message[nDataPos+b]);
				pField->m_bHasValue = true;
				if (pField->m_unPollRate == UPDATE_RATE_ONCE)
					pField->m_unPollRate = UPDATE_RATE_NEVER;

				if( bHadValue && oldVal == pField->m_value.m_nValue )
					continue;
			}
			break;
		}

		
		switch(unField)
		{
#ifdef USE_SELECT
			case BroanField::FanMode:
			{
				if( !fan_mode_select_ )
					continue;

				std::string modeStr = fanModeToString(pField->m_value.m_chValue);
				if (!modeStr.empty())
					fan_mode_select_->publish_state( modeStr );
			}
			break;
#endif
#ifdef USE_SENSOR
			case BroanField::Wattage:
				if( !power_sensor_ )
					continue;

				power_sensor_->publish_state(pField->m_value.m_flValue);
			break;

			case BroanField::FilterLife:
				if( !filter_life_sensor_ )
					continue;

				// Seconds -> Days (signed cast handles overdue negative values safely)
				filter_life_sensor_->publish_state(static_cast<int32_t>(pField->m_value.m_nValue) / 86400 );
			break;

			case BroanField::TemperatureIn:
				if( !temperature_sensor_ )
					continue;

				temperature_sensor_->publish_state(pField->m_value.m_flValue);
			break;

			case BroanField::SupplyCFM:
				if( !supply_cfm_sensor_ )
					continue;

				supply_cfm_sensor_->publish_state(pField->m_value.m_flValue);
			break;

			case BroanField::ExhaustCFM:
				if( !exhaust_cfm_sensor_ )
					continue;

				exhaust_cfm_sensor_->publish_state(pField->m_value.m_flValue);
			break;

			case BroanField::SupplyRPM:
				if( !supply_rpm_sensor_ )
					continue;

				supply_rpm_sensor_->publish_state(pField->m_value.m_flValue);
			break;

			case BroanField::ExhaustRPM:
				if( !exhaust_rpm_sensor_ )
					continue;

				exhaust_rpm_sensor_->publish_state(pField->m_value.m_flValue);
			break;
				
			case BroanField::TemperatureOut:
			{
				// @todo: We should stop querying NaN fields...
				if( !temperature_out_sensor_ || std::isnan( pField->m_value.m_flValue ) )
					continue;

				temperature_out_sensor_->publish_state(pField->m_value.m_flValue);		
			}
			break;

#endif	
#ifdef USE_NUMBER
			case BroanField::TargetHumidityA:
				if( !humidity_setpoint_number_ || !std::isfinite(pField->m_value.m_flValue) )
					continue;
				humidity_setpoint_number_->publish_state(pField->m_value.m_flValue);
			break;

			// @todo: We don't support unbalanced values here currently....
			case BroanField::CFMIn_Medium:
			case BroanField::CFMIn_Min:
			case BroanField::CFMIn_Max:
				publishFanSpeed();
			break;

			case BroanField::IntModeDuration:
				if( !intermittent_period_number_ )
					continue;

				intermittent_period_number_->publish_state(pField->m_value.m_nValue /* / 1000 */ );
			break;
#endif
#ifdef USE_SWITCH
			case BroanField::HumidityControl:
				if( !humidity_control_switch_ )
						continue;
				
				humidity_control_switch_->publish_state(pField->m_value.m_chValue==1);
			break;
#endif
#ifdef USE_TEXT_SENSOR
			case BroanField::Firmware: 
				if( !firmware_text_sensor_ )
						continue;
				
				firmware_text_sensor_->publish_state(strBuf);
			break;
			case BroanField::FirmwareVersion: 
			{
				if( !firmware_version_text_sensor_ || strBuf.size() < 3 )
						continue;

				char buf[16];
				snprintf( buf, sizeof(buf), "%u.%u.%u",
					static_cast<uint8_t>(strBuf[0]),
					static_cast<uint8_t>(strBuf[1]),
					static_cast<uint8_t>(strBuf[2]) );
				
				firmware_version_text_sensor_->publish_state(buf);
			}
			break;
			case BroanField::Model: 
				if( !model_text_sensor_ )
						continue;
				
				model_text_sensor_->publish_state(strBuf);
			break;
			case BroanField::HardwareRevision: 
			{
				if( !hardware_revision_text_sensor_ || strBuf.size() < 3 )
						continue;
				
				char buf[16];
				snprintf( buf, sizeof(buf), "%u.%u.%u",
					static_cast<uint8_t>(strBuf[0]),
					static_cast<uint8_t>(strBuf[1]),
					static_cast<uint8_t>(strBuf[2]) );

				hardware_revision_text_sensor_->publish_state(buf);
			}
			break;

			case BroanField::WarningCode: 
			{
				if( !warning_code_text_sensor_ )
						continue;

				if( pField->m_value.m_nValue == 0xFFFFFFFFu )
				{
					warning_code_text_sensor_->publish_state("OK");
					break;
				}
				
				char buf[16];
				snprintf( buf, sizeof(buf), "W%u", static_cast<unsigned>(pField->m_value.m_nValue) );

				warning_code_text_sensor_->publish_state(buf);
			}
			break;
			case BroanField::FaultCode: 
			{
				if( !fault_code_text_sensor_ )
						continue;

				if( pField->m_value.m_nValue == 0xFFFFFFFFu )
				{
					fault_code_text_sensor_->publish_state("OK");
					break;
				}
				
				char buf[16];
				snprintf( buf, sizeof(buf), "E%u", static_cast<unsigned>(pField->m_value.m_nValue) );

				fault_code_text_sensor_->publish_state(buf);
			}
			break;

			case BroanField::BaseMode: 
				if( !base_mode_text_sensor_ )
						continue;

				// @todo
				char buf[30];
				snprintf( buf, sizeof(buf), "%u", (unsigned)pField->m_value.m_nValue );
				base_mode_text_sensor_->publish_state( buf );
			break;


			case BroanField::ActiveMode: 
				if( !active_mode_text_sensor_ )
						continue;
						
				active_mode_text_sensor_->publish_state(activeModeToString( pField->m_value.m_nValue ));
			break;
#endif
		}
		// This is no longer useful outside of development, ifdefing out.
		switch( pField->m_nType )
		{
			case BroanFieldType::Byte:
				ESP_LOGD(TAG,"%02X%02X is now Byte %02X", nOpcodeHigh, nOpcodeLow, pField->m_value.m_chValue );
				break;
			case BroanFieldType::Int:
				ESP_LOGD(TAG,"%02X%02X is now Int %u", nOpcodeHigh, nOpcodeLow, static_cast<unsigned>(pField->m_value.m_nValue) );
				break;
			case BroanFieldType::Float:
				ESP_LOGD(TAG,"%02X%02X is now Float %f", nOpcodeHigh, nOpcodeLow, pField->m_value.m_flValue );
				break;
			case BroanFieldType::Void:
				ESP_LOGD(TAG,"%02X%02X is not set", nOpcodeHigh, nOpcodeLow );
				break;
			case BroanFieldType::String:
				ESP_LOGD(TAG,"%02X%02X is now %s", nOpcodeHigh, nOpcodeLow, strBuf.c_str() );
				break;
		}
    }
}

void BroanComponent::publishFanSpeed()
{
#ifdef USE_NUMBER
	if( !fan_speed_number_ )
		return;
	if( !m_vecFields[CFMIn_Medium].m_bHasValue || !m_vecFields[CFMIn_Min].m_bHasValue || !m_vecFields[CFMIn_Max].m_bHasValue )
		return;

	float flMin = m_vecFields[CFMIn_Min].m_value.m_flValue;
	float flMax = m_vecFields[CFMIn_Max].m_value.m_flValue;
	float flMed = m_vecFields[CFMIn_Medium].m_value.m_flValue;
	if( !std::isfinite(flMin) || !std::isfinite(flMax) || !std::isfinite(flMed) )
		return;
	if( !(flMin > 0.f && flMax > flMin) )
		return;

	float flAdjusted = std::clamp( remap( flMed, flMin, flMax, 0.f, 100.f ), 0.f, 100.f );
	fan_speed_number_->publish_state(flAdjusted);
#endif
}

void BroanComponent::handleUnknownField(uint8_t nOpcodeHigh, uint8_t nOpcodeLow, uint8_t len, uint32_t i, const std::vector<uint8_t>& message )
{
#ifdef SCAN_UNKNOWN
	uint16_t kv = ( nOpcodeHigh << 8 ) | nOpcodeLow;
	if( m_vecFieldData.contains( kv ) )
	{
		BroanField_t copy = m_vecFieldData[ kv ];
		m_vecFieldData[kv].m_value.m_nValue = 0;

		for (size_t b = 0; b < len && b < 4; ++b)
			m_vecFieldData[kv].m_value.m_rgBytes[b] = static_cast<char>(message[i+b]);

		if( m_vecFieldData[kv].m_value.m_nValue != copy.m_value.m_nValue )
		{


			if( len == 4)
				ESP_LOGD(TAG,"%02X%02X field is unmapped. Value: %f / %u -->  %f / %u", nOpcodeHigh, nOpcodeLow,
					copy.m_value.m_flValue, static_cast<unsigned>(copy.m_value.m_nValue),
					m_vecFieldData[kv].m_value.m_flValue, static_cast<unsigned>(m_vecFieldData[kv].m_value.m_nValue) ) ;
			else if (len == 1)
				ESP_LOGD(TAG,"%02X%02X field is unmapped. Value: %u --> %u", nOpcodeHigh, nOpcodeLow,
					static_cast<unsigned>(copy.m_value.m_chValue),
					static_cast<unsigned>(m_vecFieldData[kv].m_value.m_chValue) ) ;
		}
	}
	else
#endif
	{
		BroanField_t newField{};
		newField.m_nOpcodeHigh = nOpcodeHigh;
		newField.m_nOpcodeLow = nOpcodeLow;
		newField.m_nType = len == 4 ? BroanFieldType::Float : BroanFieldType::Byte;

		for (size_t b = 0; b < len && b < 4; ++b)
			newField.m_value.m_rgBytes[b] = static_cast<char>(message[i+b]);


		if( len == 4)
			ESP_LOGD(TAG,"%02X%02X field is unmapped. Value: %f / %u", nOpcodeHigh, nOpcodeLow, newField.m_value.m_flValue, static_cast<unsigned>(newField.m_value.m_nValue) );
		else if( len == 1 )
			ESP_LOGD(TAG,"%02X%02X field is unmapped. Value: %u", nOpcodeHigh, nOpcodeLow, static_cast<unsigned>(newField.m_value.m_chValue));
		else if( len == 0 )
			ESP_LOGD(TAG,"%02X%02X field is unmapped (void/empty)", nOpcodeHigh, nOpcodeLow);
		else
		{
			char hex[64];
			size_t pos = 0;
			size_t shown = std::min<size_t>(len, 16);
			for (size_t b = 0; b < shown && pos + 3 < sizeof(hex); ++b)
				pos += snprintf(hex + pos, sizeof(hex) - pos, b ? " %02X" : "%02X", message[i + b]);
			hex[pos] = '\0';
			ESP_LOGD(TAG,"%02X%02X has unhandled field length %u: %s%s", nOpcodeHigh, nOpcodeLow, static_cast<unsigned>(len), hex, len > shown ? " ..." : "");
		}
#ifdef SCAN_UNKNOWN
		m_vecFieldData[kv] = newField;
#endif

	}

}

bool BroanComponent::send(const std::vector<uint8_t>& vecMessage)
{
#ifndef LISTEN_ONLY
	if (vecMessage.size() > 255)
	{
		ESP_LOGE(TAG, "Refusing to send oversized message (%zu bytes)", vecMessage.size());
		return false;
	}

	std::vector<uint8_t> frame;
	frame.reserve(vecMessage.size() + 7);
	frame.push_back(0x01);
	frame.push_back(m_nServerAddress);
	frame.push_back(m_nClientAddress);
	frame.push_back(0x01);
	frame.push_back(static_cast<uint8_t>(vecMessage.size()));
	frame.insert(frame.end(), vecMessage.begin(), vecMessage.end());
	frame.push_back(calculateChecksum(m_nClientAddress, m_nServerAddress, vecMessage));
	frame.push_back(0x04);

 	if(flow_control_pin_)
    	flow_control_pin_->digital_write(true);

	write_array(frame);
	flush();

 	if(flow_control_pin_)
    	flow_control_pin_->digital_write(false);
	return true;
#else
	(void)vecMessage;
	return false;
#endif
}

uint8_t BroanComponent::calculateChecksum(uint8_t sender, uint8_t receiver, const std::vector<uint8_t>& message)
{
	uint8_t total = 0x01 + sender + receiver + 0x01 + message.size();
	for (uint8_t b : message) total += b;
	return 0xFF & (0 - (total - 1));
}

BroanField_t* BroanComponent::lookupField( uint8_t opcodeHigh, uint8_t opcodeLow )
{
	uint32_t unField = lookupFieldIndex( opcodeHigh, opcodeLow );
	if( unField != INVALID_FIELD )
	{
		return &m_vecFields[unField];
	}

	return nullptr;
}

uint32_t BroanComponent::lookupFieldIndex( uint8_t opcodeHigh, uint8_t opcodeLow )
{
	for( int i=0; i<BroanField::MAX_FIELDS; i++ )
	{
		BroanField_t *pField = &m_vecFields[i];
		if( pField->m_nOpcodeHigh == opcodeHigh && pField->m_nOpcodeLow == opcodeLow )
			return i;
	}

	return INVALID_FIELD;
}

void BroanComponent::runTasks()
{
#ifdef LISTEN_ONLY
	return;
#endif
	uint32_t time = millis();

	if( m_bERVReady )
	{
		// Leave headroom for user control writes (e.g. 3-step resetFilter) and avoid log/alloc churn when queue is full
		if (m_vecSendQueue.size() >= MAX_SEND_QUEUE - 4)
			return;

		//ESP_LOGD(TAG, "Reading values" );

		std::vector<unsigned char> vecRequest;
		std::vector<int> vecPolledIndices;

		int nCount = 0;
		for( int i=0; i<BroanField::MAX_FIELDS && nCount < MAX_REQUEST_SIZE; i++ )
		{
			uint32_t pollRate = m_vecFields[i].m_unPollRate;
			if (pollRate == UPDATE_RATE_NEVER)
				continue;

			bool due = false;
			if (pollRate == UPDATE_RATE_ONCE)
				due = m_vecFields[i].m_bDirty || (time - m_vecFields[i].m_unLastUpdate >= UPDATE_RATE_FAST);
			else
				due = m_vecFields[i].m_bDirty || (time - m_vecFields[i].m_unLastUpdate >= pollRate);

			if (!due)
				continue;

			nCount++;
			vecPolledIndices.push_back(i);

			if( vecRequest.empty() )
				vecRequest.push_back(0x20);

			vecRequest.push_back( m_vecFields[i].m_nOpcodeHigh );
			vecRequest.push_back( m_vecFields[i].m_nOpcodeLow );
		}

		if( !vecRequest.empty() && queueMessage(vecRequest) )
		{
			for (int idx : vecPolledIndices)
			{
				m_vecFields[idx].m_unLastUpdate = time;
				m_vecFields[idx].m_bDirty = false;
				if (m_vecFields[idx].m_unPollRate == UPDATE_RATE_ONCE)
				{
					m_vecFields[idx].m_unOnceRetries++;
					if (m_vecFields[idx].m_unOnceRetries >= MAX_ONCE_RETRIES)
					{
						ESP_LOGD(TAG, "Field %02X%02X did not respond after %u attempts, disabling poll",
							m_vecFields[idx].m_nOpcodeHigh, m_vecFields[idx].m_nOpcodeLow,
							static_cast<unsigned>(m_vecFields[idx].m_unOnceRetries));
						m_vecFields[idx].m_unPollRate = UPDATE_RATE_NEVER;
					}
				}
			}
		}

		if( time - m_unLastHeartbeat > HEARTBEAT_RATE )
		{
			std::vector<unsigned char> vecHeartbeat = { 0x40, 0x00, 0x50, 0x00 };
			if (queueMessage(vecHeartbeat))
				m_unLastHeartbeat = time;
		}
	}

#ifdef SCAN_UNKNOWN

	if( m_nNextScan == 0 )
		m_nNextScan	= time + 15000;

	if( m_bERVReady && time > m_nNextScan )
	{
		m_nNextScan = time + 100;

		std::vector<unsigned char> vecRequest;
		vecRequest.push_back(0x20);

		for( int i=0; i<15;i++)
		{
			vecRequest.push_back(m_nFieldCursor);
			vecRequest.push_back(m_nGroupCursor);


			if( m_nFieldCursor == 0xFF)
			{

				switch( m_nGroupCursor )
				{
					case 0x20: m_nGroupCursor = 0x21; break;
					case 0x21: m_nGroupCursor = 0x22; break;
					case 0x22: m_nGroupCursor = 0x30; break;
					case 0x30: m_nGroupCursor = 0x40; break;
					case 0x40: m_nGroupCursor = 0x50; break;
					case 0x50: m_nGroupCursor = 0x60; break;
					case 0x60: m_nGroupCursor = 0xE0; break;
					case 0xE0: m_nGroupCursor = 0x20; break;
					//case 0xF0: m_nGroupCursor = 0x20; break;
				}
				//ESP_LOGD(TAG,"Brute force: Group is now %02X ", m_nGroupCursor );
			}
			m_nFieldCursor++;
		}

		queueMessage(vecRequest);

	}
#endif
}

std::string BroanComponent::fanModeToString( uint8_t code )
{
	switch( code )
	{
		case BroanFanMode::Off: return "off";
		case BroanFanMode::Ovr: return "ovr";
		case BroanFanMode::Intermittent: return "int";
		case BroanFanMode::Min: return "min";
		case BroanFanMode::Max: return "max";
		case BroanFanMode::Manual: return "manual";
		case BroanFanMode::Turbo: return "turbo";
		case BroanFanMode::Humidity: return "humidity";
		case BroanFanMode::Recirculate: return "recirculate";
		case BroanFanMode::Smart: return "smart";
		case BroanFanMode::Auto: return "auto";
		case BroanFanMode::Away: return "away";
		default:
			ESP_LOGW(TAG, "Unknown fan mode code 0x%02X", code);
			return "";
	}
}

std::string BroanComponent::activeModeToString( uint32_t code )
{
	// @todo: Figure these out
	
	// OFF returns code 0 / 1 (active / base)
	// MIN returns code 1 / 9
	// MED returns code 4 / 11
	// MAX returns code 2 / 10
	// INT returns code 0 / 8 (while idle)
	// INT returns code 1 / 8 (while running)
	// INT returns code 1 / 9 (while running)
	// TURBO returns    3 / 8 

	// Can make assumptions around active code, not quite about base mode.
	// Probably need more data for recirc/etc to know their running modes.
	
	switch( code )
	{
		case 0: return "Idle";
		case 1: return "Running";
		case 2: return "Max";
		case 3: return "Turbo";
		case 4: return "Manual";
	}
	

	char buf[30];
	snprintf( buf, sizeof(buf), "%u", (unsigned)code );
	return buf;
}

}
}
