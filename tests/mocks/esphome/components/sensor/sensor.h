#pragma once
#include <vector>

namespace esphome {
namespace sensor {
struct Sensor {
  std::vector<float> published;
  void publish_state(float v) { published.push_back(v); }
  bool has_value() const { return !published.empty(); }
  float last() const { return published.back(); }
};
}  // namespace sensor
}  // namespace esphome

#define SUB_SENSOR(name) \
 protected: \
  esphome::sensor::Sensor *name##_sensor_{nullptr}; \
 public: \
  void set_##name##_sensor(esphome::sensor::Sensor *s) { name##_sensor_ = s; }
