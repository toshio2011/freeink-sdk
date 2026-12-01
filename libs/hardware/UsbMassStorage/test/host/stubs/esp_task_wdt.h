#pragma once

#include <cstdint>

namespace freeink_usb_msc_test {
inline uint32_t watchdogResets = 0;
inline uint32_t taskYields = 0;
}

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;

inline esp_err_t esp_task_wdt_status(void*) { return ESP_OK; }
inline esp_err_t esp_task_wdt_reset() {
  ++freeink_usb_msc_test::watchdogResets;
  return ESP_OK;
}