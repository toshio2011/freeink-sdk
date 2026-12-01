#pragma once

#include <cstdint>

namespace freeink::nearby::detail {

enum class WifiMode : uint8_t { Off, Station, AccessPoint, StationAccessPoint, Unknown };

struct WifiRadioPlan {
  bool allowed = false;
  bool ownsRadio = false;
  uint8_t channel = 0;
};

// ESP-NOW can share an associated STA radio only when it uses that network's
// channel. Keep every other active Wi-Fi mode untouched and refuse the session.
// With Wi-Fi off, Nearby owns the radio for its complete ESP-NOW lifetime.
inline WifiRadioPlan planWifiRadio(const WifiMode mode, const bool stationConnected,
                                  const uint8_t requestedChannel, const uint8_t activeChannel) {
  if (requestedChannel == 0) return {};
  if (mode == WifiMode::Off) return {true, true, requestedChannel};

  const bool stationMode = mode == WifiMode::Station || mode == WifiMode::StationAccessPoint;
  if (stationMode && stationConnected && activeChannel != 0 && activeChannel == requestedChannel) {
    return {true, false, activeChannel};
  }
  return {};
}

}  // namespace freeink::nearby::detail
