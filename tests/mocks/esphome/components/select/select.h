#pragma once
#include <string>
#include <vector>

namespace esphome {
namespace select {
struct Select {
  std::vector<std::string> published;
  virtual void control(const std::string &) {}
  void publish_state(const std::string &v) { published.push_back(v); }
  bool has_value() const { return !published.empty(); }
  const std::string &last() const { return published.back(); }
  virtual ~Select() = default;
};
}  // namespace select
}  // namespace esphome

#define SUB_SELECT(name) \
 protected: \
  esphome::select::Select *name##_select_{nullptr}; \
 public: \
  void set_##name##_select(esphome::select::Select *s) { name##_select_ = s; }
