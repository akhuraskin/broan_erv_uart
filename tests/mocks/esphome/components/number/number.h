#pragma once
#include "esphome/mock_entity.h"
namespace esphome::number {
struct Number : test_env::MockEntity<float> {
  virtual void control(float) {}
};
}
#define SUB_NUMBER(name) MOCK_SUB(number, esphome::number::Number, name)
