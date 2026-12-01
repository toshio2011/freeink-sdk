#pragma once

#include "esp_wifi.h"

#include <cstdint>

struct esp_now_recv_info_t { uint8_t src_addr[6]{}; };
struct esp_now_peer_info_t {
  uint8_t peer_addr[6]{};
  uint8_t channel = 0;
  wifi_interface_t ifidx = WIFI_IF_STA;
  bool encrypt = false;
};
using esp_now_recv_cb_t = void (*)(const esp_now_recv_info_t*, const uint8_t*, int);

inline esp_now_recv_cb_t fakeEspNowCallback = nullptr;
inline esp_err_t esp_now_init() {
  ++fake_radio::state.espNowInitCalls;
  return fake_radio::state.espNowInitResult;
}
inline esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t callback) {
  ++fake_radio::state.registerCallbackCalls;
  fakeEspNowCallback = callback;
  return fake_radio::state.registerCallbackResult;
}
inline esp_err_t esp_now_unregister_recv_cb() {
  ++fake_radio::state.unregisterCallbackCalls;
  fakeEspNowCallback = nullptr;
  return ESP_OK;
}
inline esp_err_t esp_now_deinit() {
  ++fake_radio::state.espNowDeinitCalls;
  return ESP_OK;
}
inline bool esp_now_is_peer_exist(const uint8_t*) { return false; }
inline esp_err_t esp_now_add_peer(const esp_now_peer_info_t*) { return ESP_OK; }
inline esp_err_t esp_now_send(const uint8_t*, const uint8_t*, size_t) { return ESP_OK; }
