#include "bridge_a2dp.h"
#include <string.h>

void BridgeA2dp::filter_inquiry_scan_result(esp_bt_gap_cb_param_t* param) {
  uint32_t cod = 0;
  int32_t rssi = -129;
  uint8_t* eir = nullptr;
  const uint8_t* bdname = nullptr;
  int bdnameLen = 0;

  for (int i = 0; i < param->disc_res.num_prop; i++) {
    esp_bt_gap_dev_prop_t* prop = param->disc_res.prop + i;
    if (prop->val == nullptr) continue;
    switch (prop->type) {
      case ESP_BT_GAP_DEV_PROP_COD:
        memcpy(&cod, prop->val, sizeof(cod));
        break;
      case ESP_BT_GAP_DEV_PROP_RSSI:
        rssi = *static_cast<int8_t*>(prop->val);
        break;
      case ESP_BT_GAP_DEV_PROP_EIR:
        eir = static_cast<uint8_t*>(prop->val);
        break;
      case ESP_BT_GAP_DEV_PROP_BDNAME:
        bdname = static_cast<const uint8_t*>(prop->val);
        bdnameLen = prop->len;
        break;
      default:
        break;
    }
  }
  (void)cod;

  char name[ESP_BT_GAP_MAX_BDNAME_LEN + 1];
  name[0] = '\0';
  if (eir) get_name_from_eir(eir, reinterpret_cast<uint8_t*>(name), nullptr);
  if (name[0] == '\0' && bdname && bdnameLen > 0) {
    int n = bdnameLen;
    if (n > ESP_BT_GAP_MAX_BDNAME_LEN) n = ESP_BT_GAP_MAX_BDNAME_LEN;
    memcpy(name, bdname, n);
    name[n] = '\0';
  }
  // A pairing earbud often answers before its name is known. Keep the
  // address so the scan is not empty, then add the name when it arrives.
  if (name[0] == '\0') {
    const char* mac = to_str(param->disc_res.bda);
    if (mac == nullptr || mac[0] == '\0') return;
    strncpy(name, mac, sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
  }

  size_t nameLen = strlen(name);
  if (nameLen > ESP_BT_GAP_MAX_BDNAME_LEN) nameLen = ESP_BT_GAP_MAX_BDNAME_LEN;
  memcpy(s_peer_bdname, name, nameLen);
  s_peer_bdname[nameLen] = '\0';

  bool match = ssid_callback != nullptr &&
               ssid_callback(name, param->disc_res.bda, rssi);
  if (!match) return;

  s_a2d_state = APP_AV_STATE_DISCOVERED;
  memcpy(peer_bd_addr, param->disc_res.bda, ESP_BD_ADDR_LEN);
  set_last_connection(peer_bd_addr);
  esp_bt_gap_cancel_discovery();
}

void BridgeA2dp::notePeer(const uint8_t addr[6]) {
  if (addr == nullptr) return;
  memcpy(peer_bd_addr, addr, ESP_BD_ADDR_LEN);
  set_last_connection(peer_bd_addr);
}

void BridgeA2dp::bt_app_av_state_unconnected_hdlr(uint16_t event, void* param) {
  if (event == ESP_A2D_CONNECTION_STATE_EVT && param != nullptr) {
    esp_a2d_cb_param_t* a2d = static_cast<esp_a2d_cb_param_t*>(param);
    if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
      memcpy(peer_bd_addr, a2d->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
      set_last_connection(peer_bd_addr);
      s_a2d_state = APP_AV_STATE_CONNECTED;
      s_media_state = 0;
      esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
      return;
    }
  }
  BluetoothA2DPSource::bt_app_av_state_unconnected_hdlr(event, param);
}
