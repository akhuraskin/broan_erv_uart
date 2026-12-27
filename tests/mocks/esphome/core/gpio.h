#pragma once
#include "esphome/core/log.h"
#include <vector>

namespace esphome {
struct GPIOPin {
  bool setup_called = false;
  bool state = false;
  std::vector<bool> writes;
  void setup() { setup_called = true; }
  void digital_write(bool v) {
    state = v;
    writes.push_back(v);
  }
};
}  // namespace esphome

#define LOG_PIN(prefix, pin) ESP_LOGCONFIG(TAG, "%s%p", prefix, (const void *)(pin))
