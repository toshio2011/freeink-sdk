#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
BUILD_DIR="${FREEINK_NEARBY_TEST_BUILD_DIR:-${TMPDIR:-/tmp}/freeink-nearby-radio-tests}"
mkdir -p "$BUILD_DIR"

c++ -std=c++17 -Wall -Wextra -Werror -I"$SCRIPT_DIR/../../src" \
  "$SCRIPT_DIR/test_wifi_radio_policy.cpp" -o "$BUILD_DIR/test_wifi_radio_policy"
"$BUILD_DIR/test_wifi_radio_policy"

c++ -std=c++17 -Wall -Wextra -Werror -DARDUINO_ARCH_ESP32 \
  -I"$SCRIPT_DIR/stubs" -I"$SCRIPT_DIR/../../include" -I"$SCRIPT_DIR/../../src" \
  "$SCRIPT_DIR/test_espnow_wifi_lifecycle.cpp" "$SCRIPT_DIR/../../src/NearbyTransfer.cpp" \
  -o "$BUILD_DIR/test_espnow_wifi_lifecycle"
"$BUILD_DIR/test_espnow_wifi_lifecycle"
printf '%s\n' "Nearby Wi-Fi policy and ESP-NOW lifecycle: passed"
