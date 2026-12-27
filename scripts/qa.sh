#!/usr/bin/env bash
# scripts/qa.sh — QA gates for ROS 2 examples (ament_cmake C++ packages)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
PKG_DIR="$REPO_ROOT/rclcpp/topics/pointcloud_publisher"

PASS=0; FAIL=0
gate() {
  local name="$1"; shift
  echo "=== GATE: $name ==="
  if "$@"; then
    echo "--- $name: PASS ---"; PASS=$((PASS+1))
  else
    echo "--- $name: FAIL ---"; FAIL=$((FAIL+1))
  fi
}

# --- lint: check copyright headers and basic style ---
lint_check() {
  local rc=0
  for f in "$PKG_DIR"/*.cpp; do
    if ! head -1 "$f" | grep -q "^// Copyright"; then
      echo "LINT: missing copyright header in $(basename "$f")"; rc=1
    fi
  done
  # Check for trailing whitespace
  if grep -rn ' $' "$PKG_DIR"/*.cpp "$PKG_DIR"/CMakeLists.txt 2>/dev/null; then
    echo "LINT: trailing whitespace found"; rc=1
  fi
  return $rc
}
gate lint lint_check

# --- types: validate XML and CMake syntax ---
types_check() {
  # Validate XML syntax
  python3 -c "import xml.etree.ElementTree as ET, sys; ET.parse(sys.argv[1])" "$PKG_DIR/package.xml" 2>&1
  # Basic CMake syntax: ensure required commands present
  grep -q "find_package(ament_cmake REQUIRED)" "$PKG_DIR/CMakeLists.txt"
  grep -q "ament_package()" "$PKG_DIR/CMakeLists.txt"
}
gate types types_check

# --- security: no secrets or hardcoded credentials ---
security_check() {
  local rc=0
  if grep -rniE '(password|secret|token|api_key|credential)\s*=' "$PKG_DIR"/*.cpp 2>/dev/null; then
    echo "SECURITY: potential hardcoded secret found"; rc=1
  fi
  return $rc
}
gate security security_check

# --- tests: verify ament lint test integration is configured ---
tests_check() {
  grep -q "ament_lint_auto" "$PKG_DIR/CMakeLists.txt"
  grep -q "ament_lint_auto" "$PKG_DIR/package.xml"
  grep -q "ament_lint_common" "$PKG_DIR/package.xml"
}
gate tests tests_check

# --- coverage: verify package completeness (all required files present) ---
coverage_check() {
  local rc=0
  for f in CMakeLists.txt package.xml pointcloud_publisher.cpp README.md; do
    if [ ! -f "$PKG_DIR/$f" ]; then
      echo "COVERAGE: missing $f"; rc=1
    fi
  done
  # Verify sensor_msgs dependency declared
  grep -q "sensor_msgs" "$PKG_DIR/package.xml" || { echo "COVERAGE: sensor_msgs dep missing"; rc=1; }
  grep -q "sensor_msgs" "$PKG_DIR/CMakeLists.txt" || { echo "COVERAGE: sensor_msgs in CMake missing"; rc=1; }
  return $rc
}
gate coverage coverage_check

echo ""
echo "QA Summary: $PASS passed, $FAIL failed (of $((PASS+FAIL)) gates)"
[ "$FAIL" -eq 0 ] && exit 0 || exit 1
