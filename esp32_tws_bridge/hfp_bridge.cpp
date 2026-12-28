#include "hfp_bridge.h"

#include <math.h>
#include <string.h>
#include "esp_bt_main.h"
#include "esp_hf_ag_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

static const size_t RB = 4096;
static uint8_t spkRb[RB];
static uint8_t micRb[RB];
static uint16_t spkR = 0;
static uint16_t spkW = 0;
static uint16_t micR = 0;
static uint16_t micW = 0;
static portMUX_TYPE rbMux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t peer[6];
static bool havePeer = false;
static bool ready = false;
static bool voiceOn = false;
static bool callActive = false;
static uint32_t voiceTryTick = 0;
static bool audioAsked = false;
static volatile bool slcUp = false;
static volatile bool scoUp = false;
static volatile bool loopMic = false;
static volatile int musicPct = 100;
static volatile int micPct = 100;
static volatile int scoRate = 0;
static volatile int micPeak = 0;
static uint32_t phase = 0;
static int fedSrc = 0;
static int fedDst = 0;
static int32_t resPrev = 0;
static int32_t resLp = 0;
static bool resHas = false;
static int resAlpha = 20000;
static uint8_t lastSpk[512];
static uint16_t lastSpkLen = 0;

static uint8_t txFrame[512];
static uint16_t txLen = 0;
static char callNumber[] = "100";

static size_t rbPush(uint8_t* rb, uint16_t* r, uint16_t* w, const uint8_t* src, size_t n) {
  size_t wrote = 0;
  portENTER_CRITICAL(&rbMux);
  while (wrote < n) {
    uint16_t next = (uint16_t)((*w + 1) % RB);
    if (next == *r) break;
    rb[*w] = src[wrote++];
    *w = next;
  }
  portEXIT_CRITICAL(&rbMux);
  return wrote;
}

static size_t rbPop(uint8_t* rb, uint16_t* r, uint16_t* w, uint8_t* dst, size_t n) {
  size_t got = 0;
  portENTER_CRITICAL(&rbMux);
  while (got < n && *r != *w) {
    dst[got++] = rb[*r];
    *r = (uint16_t)((*r + 1) % RB);
  }
  portEXIT_CRITICAL(&rbMux);
  return got;
}

static void rbClear(uint16_t* r, uint16_t* w) {
  portENTER_CRITICAL(&rbMux);
  *r = 0;
  *w = 0;
  portEXIT_CRITICAL(&rbMux);
}

static size_t rbAvail(uint16_t r, uint16_t w) {
  if (w >= r) return (size_t)(w - r);
  return (size_t)(RB - r + w);
}

// Copies n bytes only when the whole voice frame is waiting. A short piece
// followed by zeros is the low thump heard in the earbud.
static size_t rbPopFull(uint8_t* rb, uint16_t* r, uint16_t* w, uint8_t* dst, size_t n) {
  size_t got = 0;
  portENTER_CRITICAL(&rbMux);
  if (rbAvail(*r, *w) >= n) {
    while (got < n) {
      dst[got++] = rb[*r];
      *r = (uint16_t)((*r + 1) % RB);
    }
  }
  portEXIT_CRITICAL(&rbMux);
  return got;
}

static int32_t scaleSample(int32_t sample, int percent) {
  if (percent >= 100) return sample;
  if (percent <= 0) return 0;
  return (int32_t)(((int64_t)sample * percent) / 100);
}

void hfpSetMusicVolume(int percent) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  musicPct = percent;
}

void hfpSetMicVolume(int percent) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  micPct = percent;
}

static void notePeak(const uint8_t* buf, uint32_t len) {
  const int16_t* s = (const int16_t*)buf;
  uint32_t n = len / 2;
  int peak = micPeak;
  for (uint32_t i = 0; i < n; i++) {
    int v = s[i];
    if (v < 0) v = -v;
    if (v > peak) peak = v;
  }
  micPeak = peak;
}

static void openAudio(const uint8_t addr[6]) {
  callActive = true;
  esp_hf_ag_ciev_report((uint8_t*)addr, ESP_HF_IND_TYPE_CALL, ESP_HF_CALL_STATUS_CALL_IN_PROGRESS);
  esp_hf_ag_ciev_report((uint8_t*)addr, ESP_HF_IND_TYPE_CALLSETUP, ESP_HF_CALL_SETUP_STATUS_IDLE);
  esp_hf_ag_audio_connect((uint8_t*)addr);
  audioAsked = true;
}

extern "C" void hfpMicCb(const uint8_t* buf, uint32_t len) {
  if (buf == nullptr || len == 0 || !scoUp) return;
  notePeak(buf, len);
  uint8_t shaped[512];
  uint32_t n = len;
  if (n > sizeof(shaped)) n = sizeof(shaped);
  memcpy(shaped, buf, n);
  int pct = micPct;
  if (pct < 100) {
    int16_t* samples = (int16_t*)shaped;
    uint32_t count = n / 2;
    for (uint32_t i = 0; i < count; i++) {
      samples[i] = (int16_t)scaleSample(samples[i], pct);
    }
  }
  rbPush(micRb, &micR, &micW, shaped, n);

  if (n > sizeof(txFrame)) n = sizeof(txFrame);
  if (loopMic) {
    memcpy(txFrame, shaped, n);
  } else if (rbPopFull(spkRb, &spkR, &spkW, txFrame, n) == n) {
    memcpy(lastSpk, txFrame, n);
    lastSpkLen = (uint16_t)n;
  } else if (lastSpkLen == n) {
    memcpy(txFrame, lastSpk, n);
  } else {
    memset(txFrame, 0, n);
  }
  txLen = (uint16_t)n;
  esp_hf_ag_outgoing_data_ready();
}

extern "C" uint32_t hfpSpeakerCb(uint8_t* buf, uint32_t len) {
  if (buf == nullptr || len == 0 || txLen < len) return 0;
  memcpy(buf, txFrame, len);
  txLen = 0;
  return len;
}

extern "C" void hfpEventCb(esp_hf_cb_event_t event, esp_hf_cb_param_t* param) {
  if (param == nullptr) return;
  uint8_t addr[6];
  switch (event) {
    case ESP_HF_CONNECTION_STATE_EVT:
      memcpy(addr, param->conn_stat.remote_bda, 6);
      if (param->conn_stat.state == ESP_HF_CONNECTION_STATE_SLC_CONNECTED) {
        slcUp = true;
        memcpy(peer, addr, 6);
        havePeer = true;
        if (voiceOn && !audioAsked) openAudio(addr);
      } else if (param->conn_stat.state == ESP_HF_CONNECTION_STATE_DISCONNECTED) {
        slcUp = false;
        scoUp = false;
        callActive = false;
        audioAsked = false;
        scoRate = 0;
        txLen = 0;
        lastSpkLen = 0;
      }
      break;
    case ESP_HF_AUDIO_STATE_EVT:
      if (param->audio_stat.state == ESP_HF_AUDIO_STATE_CONNECTED_MSBC) {
        scoUp = true;
        scoRate = 16000;
        phase = 0;
        fedSrc = 0;
        fedDst = 0;
      } else if (param->audio_stat.state == ESP_HF_AUDIO_STATE_CONNECTED) {
        scoUp = true;
        scoRate = 8000;
        phase = 0;
        fedSrc = 0;
        fedDst = 0;
      } else if (param->audio_stat.state == ESP_HF_AUDIO_STATE_DISCONNECTED) {
        scoUp = false;
        scoRate = 0;
        txLen = 0;
        lastSpkLen = 0;
        audioAsked = false;
      }
      break;
    case ESP_HF_CIND_RESPONSE_EVT:
      esp_hf_ag_cind_response(param->cind_rep.remote_addr,
                              callActive ? ESP_HF_CALL_STATUS_CALL_IN_PROGRESS : ESP_HF_CALL_STATUS_NO_CALLS,
                              ESP_HF_CALL_SETUP_STATUS_IDLE,
                              ESP_HF_NETWORK_STATE_AVAILABLE,
                              5, ESP_HF_ROAMING_STATUS_INACTIVE, 5,
                              ESP_HF_CALL_HELD_STATUS_NONE);
      break;
    case ESP_HF_COPS_RESPONSE_EVT:
      esp_hf_ag_cops_response(param->cops_rep.remote_addr, callNumber);
      break;
    case ESP_HF_CLCC_RESPONSE_EVT:
      if (callActive) {
        esp_hf_ag_clcc_response(param->clcc_rep.remote_addr, 1,
                                ESP_HF_CURRENT_CALL_DIRECTION_OUTGOING,
                                ESP_HF_CURRENT_CALL_STATUS_ACTIVE,
                                ESP_HF_CURRENT_CALL_MODE_VOICE,
                                ESP_HF_CURRENT_CALL_MPTY_TYPE_SINGLE,
                                callNumber, ESP_HF_CALL_ADDR_TYPE_UNKNOWN);
      }
      esp_hf_ag_clcc_response(param->clcc_rep.remote_addr, 0,
                              ESP_HF_CURRENT_CALL_DIRECTION_OUTGOING,
                              ESP_HF_CURRENT_CALL_STATUS_ACTIVE,
                              ESP_HF_CURRENT_CALL_MODE_VOICE,
                              ESP_HF_CURRENT_CALL_MPTY_TYPE_SINGLE,
                              callNumber, ESP_HF_CALL_ADDR_TYPE_UNKNOWN);
      break;
    case ESP_HF_CNUM_RESPONSE_EVT:
      esp_hf_ag_cnum_response(param->cnum_rep.remote_addr, callNumber, 129,
                              ESP_HF_SUBSCRIBER_SERVICE_TYPE_VOICE);
      break;
    case ESP_HF_UNAT_RESPONSE_EVT:
      esp_hf_ag_unknown_at_send(param->unat_rep.remote_addr, nullptr);
      break;
    case ESP_HF_CHUP_RESPONSE_EVT:
      // The earbud button ends its idea of a phone call. Voice chat stays
      // armed, and hfpPoll opens the audio again.
      audioAsked = false;
      esp_hf_ag_ciev_report(param->chup_rep.remote_addr, ESP_HF_IND_TYPE_CALL,
                            ESP_HF_CALL_STATUS_CALL_IN_PROGRESS);
      break;
    case ESP_HF_ATA_RESPONSE_EVT:
      callActive = true;
      esp_hf_ag_answer_call(param->ata_rep.remote_addr, 1, 0,
                            ESP_HF_CALL_STATUS_CALL_IN_PROGRESS, ESP_HF_CALL_SETUP_STATUS_IDLE,
                            callNumber, ESP_HF_CALL_ADDR_TYPE_UNKNOWN);
      break;
    default:
      break;
  }
}

bool hfpStart() {
  if (ready) return true;
  if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) return false;
  if (esp_hf_ag_register_callback(hfpEventCb) != ESP_OK) return false;
  if (esp_hf_ag_register_data_callback(hfpMicCb, hfpSpeakerCb) != ESP_OK) return false;
  if (esp_hf_ag_init() != ESP_OK) return false;
  ready = true;
  return true;
}

void hfpSetPeer(const uint8_t addr[6], bool up) {
  if (!ready) return;
  if (!up) {
    callActive = false;
    audioAsked = false;
    if (havePeer) {
      if (scoUp) esp_hf_ag_audio_disconnect(peer);
      if (slcUp) esp_hf_ag_slc_disconnect(peer);
    }
    havePeer = false;
    rbClear(&spkR, &spkW);
    rbClear(&micR, &micW);
    return;
  }
  if (addr == nullptr) return;
  if (havePeer && memcmp(peer, addr, 6) == 0 && (slcUp || audioAsked)) return;
  memcpy(peer, addr, 6);
  havePeer = true;
  audioAsked = false;
  if (voiceOn) esp_hf_ag_slc_connect(peer);
}

void hfpSetVoice(bool on) {
  voiceOn = on;
  voiceTryTick = 0;
  if (!ready || !havePeer) return;
  if (!on) {
    callActive = false;
    audioAsked = false;
    if (slcUp) esp_hf_ag_ciev_report(peer, ESP_HF_IND_TYPE_CALL, ESP_HF_CALL_STATUS_NO_CALLS);
    if (scoUp) esp_hf_ag_audio_disconnect(peer);
    return;
  }
  if (!slcUp) {
    audioAsked = false;
    esp_hf_ag_slc_connect(peer);
    return;
  }
  if (!scoUp) openAudio(peer);
}

void hfpPoll() {
  if (!ready || !voiceOn || !havePeer || !slcUp || scoUp) return;
  uint32_t now = (uint32_t)xTaskGetTickCount();
  if (voiceTryTick != 0 && (now - voiceTryTick) < pdMS_TO_TICKS(1500)) return;
  voiceTryTick = now;
  openAudio(peer);
}

void hfpSetLoop(bool on) { loopMic = on; }

bool hfpReady() { return ready; }
bool hfpVoiceOn() { return voiceOn; }
bool hfpLoopOn() { return loopMic; }
bool hfpScoActive() { return scoUp; }
int hfpState() {
  if (scoUp) return 2;
  if (slcUp) return 1;
  return 0;
}
int hfpRate() { return scoRate; }
int hfpMicPeak() { return micPeak; }
void hfpClearPeak() { micPeak = 0; }

void hfpFeedSpeaker(const uint8_t* stereo, size_t bytes, int sampleRate) {
  int dst = scoRate;
  if (!scoUp || loopMic || stereo == nullptr || sampleRate <= 0 || dst <= 0) return;
  if (sampleRate != fedSrc || dst != fedDst) {
    phase = 0;
    resHas = false;
    resLp = 0;
    resPrev = 0;
    fedSrc = sampleRate;
    fedDst = dst;
    float fc = 6800.0f;
    if (fc > (float)dst * 0.45f) fc = (float)dst * 0.45f;
    float a = 1.0f - expf(-6.2831853f * fc / (float)sampleRate);
    int alpha = (int)(a * 32768.0f);
    if (alpha < 256) alpha = 256;
    if (alpha > 32767) alpha = 32767;
    resAlpha = alpha;
  }
  uint32_t step = ((uint32_t)sampleRate << 16) / (uint32_t)dst;
  if (step == 0) return;
  // The S3 clock and the Bluetooth voice clock are not the same. A one percent
  // nudge holds the buffer without the pitch wobble of a larger jump.
  portENTER_CRITICAL(&rbMux);
  size_t level = rbAvail(spkR, spkW);
  portEXIT_CRITICAL(&rbMux);
  if (level < 700) step = step * 99 / 100;
  else if (level > 3200) step = step * 101 / 100;
  if (step == 0) return;
  const int16_t* frames = (const int16_t*)stereo;
  int count = (int)(bytes / 4);
  int16_t out[128];
  int n = 0;
  for (int i = 0; i < count; i++) {
    int32_t cur = ((int32_t)frames[i * 2] + (int32_t)frames[i * 2 + 1]) / 2;
    resLp += (int32_t)(((int64_t)(cur - resLp) * resAlpha) >> 15);
    if (!resHas) {
      resPrev = resLp;
      resHas = true;
      continue;
    }
    uint32_t left = phase;
    phase += 1u << 16;
    while (phase >= step && n < 128) {
      uint32_t frac = step - left;
      if (frac > (1u << 16)) frac = 1u << 16;
      int32_t s = resPrev + (int32_t)(((int64_t)(resLp - resPrev) * (int32_t)frac) >> 16);
      s = scaleSample(s, musicPct);
      if (s > 32767) s = 32767;
      if (s < -32768) s = -32768;
      out[n++] = (int16_t)s;
      phase -= step;
      left += (1u << 16);
    }
    resPrev = resLp;
    if (n == 128) {
      rbPush(spkRb, &spkR, &spkW, (const uint8_t*)out, (size_t)n * 2);
      n = 0;
    }
  }
  if (n) rbPush(spkRb, &spkR, &spkW, (const uint8_t*)out, (size_t)n * 2);
}

size_t hfpTakeMic(uint8_t* dst, size_t maxBytes) {
  if (dst == nullptr || maxBytes == 0) return 0;
  return rbPop(micRb, &micR, &micW, dst, maxBytes);
}
