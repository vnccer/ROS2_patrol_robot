#!/usr/bin/env bash
# 使用 AddressSanitizer + LeakSanitizer + UndefinedBehaviorSanitizer 编译并运行全部纯 C++17 核心单测。
set -euo pipefail

TASK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
CXX_BIN="${CXX:-g++}"
BUILD_DIR="$(mktemp -d "${TMPDIR:-/tmp}/patrol_sanitizers.XXXXXX")"
trap 'rm -rf "$BUILD_DIR"' EXIT

export ASAN_OPTIONS="${ASAN_OPTIONS:-detect_leaks=1:halt_on_error=1:strict_string_checks=1}"
export UBSAN_OPTIONS="${UBSAN_OPTIONS:-print_stacktrace=1:halt_on_error=1}"

COMMON_FLAGS=(
  -std=c++17
  -O1
  -g
  -fno-omit-frame-pointer
  -Wall
  -Wextra
  -Wpedantic
  -Werror
  -fsanitize=address,undefined
)

run_suite() {
  local name="$1"
  local inc="$2"
  local src="$3"
  shift 3
  local bin="${BUILD_DIR}/${name}"
  echo "[sanitizer] Building ${name}..."
  "$CXX_BIN" "${COMMON_FLAGS[@]}" -I"${TASK_ROOT}/${inc}" "${TASK_ROOT}/${src}" "$@" -o "$bin"
  echo "[sanitizer] Running ${name}..."
  "$bin"
}

run_suite test_mission src/patrol_manager/include src/patrol_manager/test/test_mission.cpp
run_suite test_feedback_path src/patrol_manager/include src/patrol_manager/test/test_feedback_path.cpp
run_suite test_retreat_selector src/patrol_manager/include src/patrol_manager/test/test_retreat_selector.cpp
run_suite test_async_audit_logger src/patrol_manager/include src/patrol_manager/test/test_async_audit_logger.cpp -pthread
run_suite test_system_diagnostics src/patrol_manager/include src/patrol_manager/test/test_system_diagnostics.cpp
run_suite test_guard_policy src/patrol_safety/include src/patrol_safety/test/test_guard_policy.cpp

echo "[sanitizer] ALL 6 C++17 core test suites passed under ASan + LSan + UBSan."
