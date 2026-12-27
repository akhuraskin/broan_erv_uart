#pragma once
#include <vector>

namespace esphome {
namespace switch_ {
struct Switch {
  std::vector<bool> published;
  virtual void write_state(bool) {}
  void publish_state(bool v) { published.push_back(v); }
  bool has_value() const { return !published.empty(); }
  bool last() const { return published.back(); }
  virtual ~Switch() = default;
};
}  // namespace switch_
}  // namespace esphome

#define SUB_SWITCH(name) \
 protected: \
  esphome::switch_::Switch *name##_switch_{nullptr}; \
 public: \
  void set_##name##_switch(esphome::switch_::Switch *s) { name##_switch_ = s; }
