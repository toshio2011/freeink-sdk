#pragma once

#include "esp_wifi.h"

enum wl_status_t : uint8_t { WL_IDLE_STATUS = 0, WL_CONNECTED = 3 };
constexpr wifi_mode_t WIFI_OFF = WIFI_MODE_NULL;
constexpr wifi_mode_t WIFI_STA = WIFI_MODE_STA;

class FakeWiFiClass {
 public:
  wifi_mode_t getMode() const { return fake_radio::state.mode; }
  wl_status_t status() const { return fake_radio::state.connected ? WL_CONNECTED : WL_IDLE_STATUS; }
  uint8_t channel() const { return fake_radio::state.channel; }
  bool mode(const wifi_mode_t value) {
    ++fake_radio::state.modeCalls;
    fake_radio::state.mode = value;
    return true;
  }
  bool disconnect(bool) {
    ++fake_radio::state.disconnectCalls;
    fake_radio::state.connected = false;
    return true;
  }
  void setSleep(bool) {}
};

inline FakeWiFiClass WiFi;
