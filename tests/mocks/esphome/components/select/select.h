#pragma once
#include <string>
#include "esphome/mock_entity.h"
namespace esphome::select {
struct Select : test_env::MockEntity<std::string> {
  virtual void control(const std::string &) {}
};
}
#define SUB_SELECT(name) MOCK_SUB(select, esphome::select::Select, name)
