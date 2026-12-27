#pragma once
namespace esphome {
namespace setup_priority {
constexpr float BUS = 100.0f;
}
class Component {
 public:
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0.0f; }
  virtual ~Component() = default;
};
}  // namespace esphome
