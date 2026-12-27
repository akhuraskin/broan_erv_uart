#pragma once
#include <vector>

namespace esphome {
namespace number {
struct Number {
  std::vector<float> published;
  virtual void control(float) {}
  void publish_state(float v) { published.push_back(v); }
  bool has_value() const { return !published.empty(); }
  float last() const { return published.back(); }
  virtual ~Number() = default;
};
}  // namespace number
}  // namespace esphome

#define SUB_NUMBER(name) \
 protected: \
  esphome::number::Number *name##_number_{nullptr}; \
 public: \
  void set_##name##_number(esphome::number::Number *s) { name##_number_ = s; }
