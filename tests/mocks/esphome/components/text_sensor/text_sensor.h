#pragma once
#include <string>
#include "esphome/mock_entity.h"
namespace esphome::text_sensor {
struct TextSensor : test_env::MockEntity<std::string> {};
}
#define SUB_TEXT_SENSOR(name) MOCK_SUB(text_sensor, esphome::text_sensor::TextSensor, name)
