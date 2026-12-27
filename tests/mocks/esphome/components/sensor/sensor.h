#pragma once
#include "esphome/mock_entity.h"
namespace esphome::sensor {
struct Sensor : test_env::MockEntity<float> {};
}
#define SUB_SENSOR(name) MOCK_SUB(sensor, esphome::sensor::Sensor, name)
