#pragma once
#include <vector>

namespace test_env {
template <typename T>
struct MockEntity {
  std::vector<T> published;
  void publish_state(const T &v) { published.push_back(v); }
  bool has_value() const { return !published.empty(); }
  const T &last() const { return published.back(); }
  virtual ~MockEntity() = default;
};
}  // namespace test_env

#define MOCK_SUB(kind, type, name) \
 protected: \
  type *name##_##kind##_{nullptr}; \
 public: \
  void set_##name##_##kind(type *s) { name##_##kind##_ = s; }
