#pragma once
#include "esphome/mock_entity.h"
namespace esphome::button {
struct Button {
  virtual void press_action() {}
  virtual ~Button() = default;
};
}
#define SUB_BUTTON(name) MOCK_SUB(button, esphome::button::Button, name)
