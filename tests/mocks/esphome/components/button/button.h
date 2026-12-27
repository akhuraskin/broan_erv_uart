#pragma once
namespace esphome {
namespace button {
struct Button {
  virtual void press_action() {}
  virtual ~Button() = default;
};
}  // namespace button
}  // namespace esphome

#define SUB_BUTTON(name) \
 protected: \
  esphome::button::Button *name##_button_{nullptr}; \
 public: \
  void set_##name##_button(esphome::button::Button *s) { name##_button_ = s; }
