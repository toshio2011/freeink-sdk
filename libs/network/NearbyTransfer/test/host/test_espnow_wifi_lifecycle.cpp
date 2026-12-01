#include "NearbyTransfer.h"
#include "esp_now.h"

#include <cassert>

using freeink::nearby::EspNowTransport;

static void testOwnsAndReleasesOnlyTheRadioItStarts() {
  fake_radio::reset();
  EspNowTransport transport;
  assert(transport.begin(6));
  assert(fake_radio::state.mode == WIFI_MODE_STA);
  assert(fake_radio::state.channel == 6);
  assert(fake_radio::state.setChannelCalls == 1);
  assert(fake_radio::state.setPowerSaveCalls == 1);
  assert(fake_radio::state.espNowInitCalls == 1);
  transport.end();
  assert(fake_radio::state.mode == WIFI_MODE_NULL);
  assert(fake_radio::state.disconnectCalls == 2);
  assert(fake_radio::state.espNowDeinitCalls == 1);
}

static void testSharesSameChannelStationAndPreservesItOnEnd() {
  fake_radio::reset();
  fake_radio::state.mode = WIFI_MODE_STA;
  fake_radio::state.connected = true;
  fake_radio::state.channel = 11;
  EspNowTransport transport;
  assert(transport.begin(11));
  assert(fake_radio::state.modeCalls == 0);
  assert(fake_radio::state.disconnectCalls == 0);
  assert(fake_radio::state.setChannelCalls == 0);
  assert(fake_radio::state.setPowerSaveCalls == 0);
  transport.end();
  assert(fake_radio::state.mode == WIFI_MODE_STA);
  assert(fake_radio::state.connected);
  assert(fake_radio::state.channel == 11);
  assert(fake_radio::state.modeCalls == 0);
  assert(fake_radio::state.disconnectCalls == 0);
}

static void testRejectsIncompatibleRadioWithoutChangingIt() {
  fake_radio::reset();
  fake_radio::state.mode = WIFI_MODE_STA;
  fake_radio::state.connected = true;
  fake_radio::state.channel = 1;
  EspNowTransport transport;
  assert(!transport.begin(6));
  assert(fake_radio::state.mode == WIFI_MODE_STA);
  assert(fake_radio::state.connected);
  assert(fake_radio::state.modeCalls == 0);
  assert(fake_radio::state.disconnectCalls == 0);
  assert(fake_radio::state.espNowInitCalls == 0);
}

static void testRejectsAccessPointWithoutStoppingIt() {
  fake_radio::reset();
  fake_radio::state.mode = WIFI_MODE_AP;
  fake_radio::state.channel = 6;
  EspNowTransport transport;
  assert(!transport.begin(6));
  assert(fake_radio::state.mode == WIFI_MODE_AP);
  assert(fake_radio::state.modeCalls == 0);
  assert(fake_radio::state.disconnectCalls == 0);
}

static void testUnusedTransportDestructorLeavesWifiAlone() {
  fake_radio::reset();
  fake_radio::state.mode = WIFI_MODE_STA;
  fake_radio::state.connected = true;
  fake_radio::state.channel = 9;
  { EspNowTransport unused; }
  assert(fake_radio::state.mode == WIFI_MODE_STA);
  assert(fake_radio::state.connected);
  assert(fake_radio::state.disconnectCalls == 0);
  assert(fake_radio::state.espNowDeinitCalls == 0);
}

static void testPartialStartFailureReleasesOnlyOwnedRadio() {
  fake_radio::reset();
  fake_radio::state.espNowInitResult = ESP_FAIL;
  EspNowTransport transport;
  assert(!transport.begin(3));
  assert(fake_radio::state.mode == WIFI_MODE_NULL);
  assert(fake_radio::state.disconnectCalls == 2);
  assert(fake_radio::state.espNowDeinitCalls == 0);

  fake_radio::reset();
  fake_radio::state.mode = WIFI_MODE_STA;
  fake_radio::state.connected = true;
  fake_radio::state.channel = 3;
  fake_radio::state.registerCallbackResult = ESP_FAIL;
  EspNowTransport shared;
  assert(!shared.begin(3));
  assert(fake_radio::state.mode == WIFI_MODE_STA);
  assert(fake_radio::state.connected);
  assert(fake_radio::state.disconnectCalls == 0);
  assert(fake_radio::state.espNowDeinitCalls == 1);
}

int main() {
  testOwnsAndReleasesOnlyTheRadioItStarts();
  testSharesSameChannelStationAndPreservesItOnEnd();
  testRejectsIncompatibleRadioWithoutChangingIt();
  testRejectsAccessPointWithoutStoppingIt();
  testUnusedTransportDestructorLeavesWifiAlone();
  testPartialStartFailureReleasesOnlyOwnedRadio();
  return 0;
}
