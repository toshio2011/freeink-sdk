#include "WifiRadioPolicy.h"

#include <cassert>

using freeink::nearby::detail::WifiMode;
using freeink::nearby::detail::WifiRadioPlan;
using freeink::nearby::detail::planWifiRadio;

int main() {
  const WifiRadioPlan ownsOffRadio = planWifiRadio(WifiMode::Off, false, 6, 0);
  assert(ownsOffRadio.allowed && ownsOffRadio.ownsRadio && ownsOffRadio.channel == 6);
  assert(!planWifiRadio(WifiMode::Off, false, 0, 0).allowed);

  const WifiRadioPlan sharesConnectedStation = planWifiRadio(WifiMode::Station, true, 11, 11);
  assert(sharesConnectedStation.allowed && !sharesConnectedStation.ownsRadio && sharesConnectedStation.channel == 11);
  assert(!planWifiRadio(WifiMode::Station, true, 6, 11).allowed);
  assert(!planWifiRadio(WifiMode::Station, false, 11, 11).allowed);
  assert(!planWifiRadio(WifiMode::Station, true, 11, 0).allowed);

  const WifiRadioPlan sharesConnectedApSta = planWifiRadio(WifiMode::StationAccessPoint, true, 1, 1);
  assert(sharesConnectedApSta.allowed && !sharesConnectedApSta.ownsRadio && sharesConnectedApSta.channel == 1);
  assert(!planWifiRadio(WifiMode::StationAccessPoint, false, 1, 1).allowed);

  assert(!planWifiRadio(WifiMode::AccessPoint, true, 6, 6).allowed);
  assert(!planWifiRadio(WifiMode::Unknown, true, 6, 6).allowed);
  return 0;
}
