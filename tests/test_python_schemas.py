#!/usr/bin/env python3
"""Verify Python schemas stay in sync with broan.h setters and fan_mode options."""

import ast
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
BROAN_DIR = ROOT / "components" / "broan"


def main() -> int:
    broan_h = (BROAN_DIR / "broan.h").read_text()
    broan_cpp = (BROAN_DIR / "broan.cpp").read_text()

    # Collect every SUB_*(name) -> set_<name>_<kind> declared in broan.h
    sub_kind_map = {
        "SUB_SENSOR": "sensor",
        "SUB_SELECT": "select",
        "SUB_NUMBER": "number",
        "SUB_TEXT_SENSOR": "text_sensor",
        "SUB_BUTTON": "button",
        "SUB_SWITCH": "switch",
    }
    declared_setters: set[str] = set()
    for macro, kind in sub_kind_map.items():
        for name in re.findall(rf"{macro}\(\s*([a-zA-Z0-9_]+)\s*\)", broan_h):
            declared_setters.add(f"set_{name}_{kind}")

    # Parse every Python file and check all broan_component.set_* calls exist in broan.h
    py_files = sorted(BROAN_DIR.rglob("*.py"))
    assert py_files, "No Python files found"
    called_setters: set[str] = set()
    for py in py_files:
        src = py.read_text()
        ast.parse(src, filename=str(py))
        for m in re.finditer(r"broan_component\.(set_[a-zA-Z0-9_]+)\(", src):
            setter = m.group(1)
            called_setters.add(setter)
            if setter not in declared_setters:
                print(f"FAIL: {py.relative_to(ROOT)} calls {setter}() not declared in broan.h")
                return 1

    assert called_setters, "Expected at least one setter call in Python schemas"

    # Check every select fan_mode option is handled in fanModeToString()
    select_src = (BROAN_DIR / "select" / "__init__.py").read_text()
    m = re.search(r"options=\[(.*?)\]", select_src, re.S)
    assert m, "Could not find fan_mode options in select/__init__.py"
    options = re.findall(r'"([^"]+)"', m.group(1))
    assert options, "Empty fan_mode options"

    fn_m = re.search(r"fanModeToString\([^)]*\)\s*\{(.*?)\n\}", broan_cpp, re.S)
    assert fn_m, "Could not find fanModeToString() in broan.cpp"
    fn_body = fn_m.group(1)
    for opt in options:
        if f'return "{opt}"' not in fn_body:
            print(f'FAIL: select option "{opt}" not returned by fanModeToString() in broan.cpp')
            return 1

    print(
        f"Python schema tests passed ({len(py_files)} files, "
        f"{len(called_setters)} setters, {len(options)} fan modes)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
