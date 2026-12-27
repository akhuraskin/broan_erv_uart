#pragma once
#include <string>
#include <vector>

namespace esphome {
namespace text_sensor {
struct TextSensor {
  std::vector<std::string> published;
  void publish_state(const std::string &v) { published.push_back(v); }
  bool has_value() const { return !published.empty(); }
  const std::string &last() const { return published.back(); }
};
}  // namespace text_sensor
}  // namespace esphome

#define SUB_TEXT_SENSOR(name) \
 protected: \
  esphome::text_sensor::TextSensor *name##_text_sensor_{nullptr}; \
 public: \
  void set_##name##_text_sensor(esphome::text_sensor::TextSensor *s) { name##_text_sensor_ = s; }
