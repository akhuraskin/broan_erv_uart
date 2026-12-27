#pragma once
#include <cstdint>
#include <cstddef>

namespace test_env {
inline uint32_t g_millis = 0;
}

inline uint32_t millis() { return test_env::g_millis; }
