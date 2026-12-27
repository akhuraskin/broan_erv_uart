#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="$ROOT/tests/test_broan"

g++ -std=c++20 -Wall -Wextra -Werror=format -Werror=sign-compare \
  -I"$ROOT/tests/mocks" \
  -I"$ROOT/components/broan" \
  "$ROOT/tests/test_broan.cpp" \
  "$ROOT/components/broan/broan.cpp" \
  "$ROOT/components/broan/broan_control.cpp" \
  "$ROOT/components/broan/button/filter_reset_button.cpp" \
  "$ROOT/components/broan/number/fan_speed_number.cpp" \
  "$ROOT/components/broan/number/humidity_setpoint_number.cpp" \
  "$ROOT/components/broan/number/intermittent_period_number.cpp" \
  "$ROOT/components/broan/select/fan_mode_select.cpp" \
  "$ROOT/components/broan/switch/humidity_control_switch.cpp" \
  -o "$BIN"

"$BIN"
python3 "$ROOT/tests/test_python_schemas.py"
