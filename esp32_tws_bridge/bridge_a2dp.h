#pragma once
#include "BluetoothA2DPSource.h"

// The library keeps a device only when one inquiry event contains both an
// audio class-of-device and an EIR name. Pairing earbuds often send the name
// in a later event, or with no class bits, so that check returns an empty list.
class BridgeA2dp : public BluetoothA2DPSource {
 public:
  void filter_inquiry_scan_result(esp_bt_gap_cb_param_t* param) override;
  // Remember the address a direct page is about to use. disconnect() uses it.
  void notePeer(const uint8_t addr[6]);
  // The library leaves an inbound link in the unconnected state, so media
  // never starts. Accept that link and start the stream.
  void bt_app_av_state_unconnected_hdlr(uint16_t event, void* param) override;
};
