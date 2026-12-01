#pragma once

#include <cstdint>

enum wifi_mode_t : uint8_t { WIFI_MODE_NULL = 0, WIFI_MODE_STA = 1, WIFI_MODE_AP = 2, WIFI_MODE_APSTA = 3 };
enum wifi_second_chan_t : uint8_t { WIFI_SECOND_CHAN_NONE = 0 };
enum wifi_ps_type_t : uint8_t { WIFI_PS_NONE = 0 };
enum wifi_interface_t : uint8_t { WIFI_IF_STA = 0, WIFI_IF_AP = 1 };
using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
constexpr esp_err_t ESP_FAIL = -1;
constexpr esp_err_t ESP_ERR_ESPNOW_EXIST = 123;

namespace fake_radio {
struct State {
  wifi_mode_t mode = WIFI_MODE_NULL;
  bool connected = false;
  uint8_t channel = 0;
  int modeCalls = 0;
  int disconnectCalls = 0;
  int setChannelCalls = 0;
  int setPowerSaveCalls = 0;
  int espNowInitCalls = 0;
  int espNowDeinitCalls = 0;
  int registerCallbackCalls = 0;
  int unregisterCallbackCalls = 0;
  esp_err_t setChannelResult = ESP_OK;
  esp_err_t setPowerSaveResult = ESP_OK;
  esp_err_t espNowInitResult = ESP_OK;
  esp_err_t registerCallbackResult = ESP_OK;
};
inline State state{};
inline void reset() { state = State{}; }
}

inline esp_err_t esp_wifi_set_channel(const uint8_t channel, wifi_second_chan_t) {
  ++fake_radio::state.setChannelCalls;
  fake_radio::state.channel = channel;
  return fake_radio::state.setChannelResult;
}
inline esp_err_t esp_wifi_set_ps(wifi_ps_type_t) {
  ++fake_radio::state.setPowerSaveCalls;
  return fake_radio::state.setPowerSaveResult;
}
inline esp_err_t esp_wifi_get_mac(wifi_interface_t, uint8_t* output) {
  if (!output) return ESP_FAIL;
  for (uint8_t i = 0; i < 6; ++i) output[i] = i;
  return ESP_OK;
}
