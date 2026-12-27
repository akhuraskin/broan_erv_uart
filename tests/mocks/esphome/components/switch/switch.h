#pragma once
#include "esphome/mock_entity.h"
namespace esphome::switch_ {
struct Switch : test_env::MockEntity<bool> {
  virtual void write_state(bool) {}
};
}
#define SUB_SWITCH(name) MOCK_SUB(switch, esphome::switch_::Switch, name)
