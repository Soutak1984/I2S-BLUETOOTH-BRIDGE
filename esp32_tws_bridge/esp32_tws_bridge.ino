#include "AudioTools.h"
#include "BluetoothA2DPSource.h"
#include "bridge_a2dp.h"
#include "bridge_devs.h"
#include "hfp_bridge.h"
#include <Preferences.h>
#if __has_include(<esp_gap_bt_api.h>)
#include <esp_gap_bt_api.h>
#elif __has_include(<esp_bt_gap.h>)
#include <esp_bt_gap.h>
#endif
#include <esp_bt_main.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <driver/dac.h>
#include <soc/rtc_io_struct.h>
#include <soc/sens_struct.h>
#include <vector>

// Arduino .ino preprocessing emits function prototypes before type definitions.
// Forward-declare this command type so those generated prototypes compile.
struct CtrlCmd;

// Serial AT configuration (8N1, command ends with CR or LF). Stored in NVS.
//   AT  ATE0  ATE1  ATI  AT+GMR  AT+RST  AT+HELP  AT+STATUS?
//   AT+SCAN[=seconds]  AT+DEVS?  AT+CONN=<name|serial|address>  AT+DISC  AT+FORGET
//   AT+I2S  AT+AUDIO  AT+VOL  AT+MICVOL  AT+AOUT  AT+AUTOCONN  AT+VOICE  AT+LOOP
//   AT+BTNAME  AT+PIN  AT+BAUD  AT+LOG  AT+RESTORE
// Query with AT+CMD? and set with AT+CMD=<value>. Text values may be quoted.

static const char* FW_NAME = "A2DP-I2S-Bridge";
static const char* FW_VERSION = "1.2.20";
static const char* NVS_NS = "twsbridge";
static const uint32_t SCAN_MS_DEFAULT = 10000;
static const int LED_PIN = 2;  // DevKit onboard LED.
static const uint32_t LED_BLINK_MS = 100;

// Core 0 runs the Bluetooth stack. Radio, I2S, and NVS changes stay on that
// core. Core 1 serves the AT port so a scan or a settings write cannot stall it.
static const BaseType_t CORE_RADIO = 0;
static const BaseType_t CORE_APP = 1;

// ---------- Runtime configuration (defaults match the original sketch) ----------
struct BridgeConfig {
  int bclk = 14;
  int ws = 15;
  int data = 22;
  int rate = 44100;
  int channels = 2;
  int bits = 16;
  int volume = 100;       // music level, 0..100, saved
  int micVolume = 100;    // microphone level, 0..100, saved
  int aout = 100;         // analog DAC gain, 0..100, saved. 0 is midscale silence
  bool autoConn = false;  // reconnect to the saved target after boot
  String lastTarget = "";
  String lastAddr = "";   // Bluetooth address of the saved target, when known
  uint32_t baud = 115200;
  bool echo = true;
  String btName = "ESP32-TWS-Bridge";
  String pin = "1234";
  int logLevel = 3;       // 0 debug, 1 info, 2 warning, 3 error
};

BridgeConfig bridge;

// ---------- Audio / Bluetooth ----------
AudioInfo info(44100, 2, 16);
I2SStream i2s;
BridgeA2dp a2dp_source;
volatile bool i2sOn = false;
volatile int i2sBits = 16;
volatile int i2sChannels = 2;
volatile uint32_t i2sRxBytes = 0;
SemaphoreHandle_t i2sMutex = nullptr;

// Built-in DAC mirror. I2S remains dedicated to the existing S3 bridge;
// a hardware timer clocks the classic ESP32's two 8-bit DAC channels.
static constexpr uint32_t DAC_RING_FRAMES = 4096;
static constexpr uint32_t DAC_RING_MASK = DAC_RING_FRAMES - 1;
static uint8_t dacLeft[DAC_RING_FRAMES];
static uint8_t dacRight[DAC_RING_FRAMES];
static volatile uint32_t dacHead = 0;
static volatile uint32_t dacTail = 0;
static portMUX_TYPE dacMux = portMUX_INITIALIZER_UNLOCKED;
static hw_timer_t* dacTimer = nullptr;
static volatile bool dacOutputOn = false;
static volatile int dacRequestedRate = 44100;
static int dacConfiguredRate = 0;
static volatile uint32_t dacUnderruns = 0;
static volatile int dacGain = 100;  // 100 keeps today's full scale. Read by the producer, not the ISR.
static volatile uint8_t dacHoldL = 128;
static volatile uint8_t dacHoldR = 128;

// RTC_IO_PDAC1_DAC and RTC_IO_PDAC2_DAC are bits [26:19]. A 32-bit
// read-modify-write stays in IRAM. dac_output_voltage lives in flash.
static inline void IRAM_ATTR dacPutPad(int channel, uint8_t code) {
  uint32_t reg = RTCIO.pad_dac[channel].val;
  reg = (reg & ~(0xFFu << 19)) | ((uint32_t)code << 19);
  RTCIO.pad_dac[channel].val = reg;
}

// Gain is applied before the 8-bit shift. 100 is unity. 0 is code 128.
static inline uint8_t pcm16ToDac8(int16_t sample, int gain) {
  int32_t scaled = ((int32_t)sample * gain) / 100;
  if (scaled > 32767) scaled = 32767;
  if (scaled < -32768) scaled = -32768;
  return (uint8_t)((scaled >> 8) + 128);
}

// Convert outside the lock, then copy a short chunk. The timer ISR needs
// dacMux once per sample. A full ring is left as-is; extra frames are dropped.
void dacQueuePcm(const uint8_t* pcm, size_t bytes) {
  if (!dacOutputOn || pcm == nullptr || bytes < 4) return;
  int gain = dacGain;
  if (gain < 0) gain = 0;
  if (gain > 100) gain = 100;
  const int16_t* samples = reinterpret_cast<const int16_t*>(pcm);
  const size_t frames = bytes / 4;
  size_t done = 0;
  while (done < frames) {
    uint8_t leftBuf[32];
    uint8_t rightBuf[32];
    size_t chunk = frames - done;
    if (chunk > 32) chunk = 32;
    for (size_t n = 0; n < chunk; ++n) {
      leftBuf[n] = pcm16ToDac8(samples[(done + n) * 2], gain);
      rightBuf[n] = pcm16ToDac8(samples[(done + n) * 2 + 1], gain);
    }
    portENTER_CRITICAL(&dacMux);
    uint32_t head = dacHead;
    const uint32_t tail = dacTail;
    size_t wrote = 0;
    for (; wrote < chunk; ++wrote) {
      const uint32_t next = (head + 1) & DAC_RING_MASK;
      if (next == tail) break;
      dacLeft[head] = leftBuf[wrote];
      dacRight[head] = rightBuf[wrote];
      head = next;
    }
    dacHead = head;
    portEXIT_CRITICAL(&dacMux);
    done += wrote;
    if (wrote < chunk) break;
  }
}

void IRAM_ATTR dacSampleIsr() {
  uint8_t left;
  uint8_t right;
  portENTER_CRITICAL_ISR(&dacMux);
  const uint32_t tail = dacTail;
  if (tail != dacHead) {
    left = dacLeft[tail];
    right = dacRight[tail];
    dacTail = (tail + 1) & DAC_RING_MASK;
    dacHoldL = left;
    dacHoldR = right;
  } else {
    left = dacHoldL;
    right = dacHoldR;
    ++dacUnderruns;
  }
  portEXIT_CRITICAL_ISR(&dacMux);
  dacPutPad(0, left);   // GPIO 25, left
  dacPutPad(1, right);  // GPIO 26, right
}

void startDacOutput(int rate) {
  if (rate < 8000) rate = 8000;
  if (rate > 96000) rate = 96000;
  dacOutputOn = false;
  if (dacTimer != nullptr) {
    timerEnd(dacTimer);
    dacTimer = nullptr;
  }
  dac_output_enable(DAC_CHANNEL_1);
  dac_output_enable(DAC_CHANNEL_2);
  // Cosine mode is on after reset and ignores the pad code. Clear both
  // channel enables with a 32-bit write. Direct voltage then follows the pad.
  uint32_t ctrl = SENS.sar_dac_ctrl2.val;
  ctrl &= ~((1u << 24) | (1u << 25));
  SENS.sar_dac_ctrl2.val = ctrl;
  dacHoldL = 128;
  dacHoldR = 128;
  dacPutPad(0, 128);
  dacPutPad(1, 128);
  portENTER_CRITICAL(&dacMux);
  dacHead = dacTail = 0;
  portEXIT_CRITICAL(&dacMux);

  // This function is called only from Core 1 (setup/loop), so timer ISR
  // allocation stays off the Bluetooth/I2S radio core.
  dacTimer = timerBegin((uint32_t)rate);
  if (dacTimer != nullptr) {
    timerAttachInterrupt(dacTimer, &dacSampleIsr);
    timerAlarm(dacTimer, 1, true, 0);
    dacConfiguredRate = rate;
    dacOutputOn = true;
  } else {
    dacConfiguredRate = 0;
  }
}

void serviceDacOutput() {
  const int requested = dacRequestedRate;
  if (requested > 0 && requested != dacConfiguredRate) {
    startDacOutput(requested);
  }
}

// ---------- Device list ----------
// A connect accepts the scan serial, the device name, or the Bluetooth address.
std::vector<FoundDev> foundDevices;
uint16_t nextSerial = 1;
String currentTarget;
char targetName[249] = {0};
uint8_t targetKind = TARGET_NAME;
uint8_t targetAddr[6] = {0};
bool targetHasAddr = false;
bool connectMetaSaved = false;
portMUX_TYPE targetMux = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t devMutex = nullptr;
SemaphoreHandle_t stateMutex = nullptr;
SemaphoreHandle_t serialMutex = nullptr;
QueueHandle_t ctrlQueue = nullptr;
EventGroupHandle_t bootGroup = nullptr;
TaskHandle_t atTaskHandle = nullptr;
volatile bool bootI2sOk = false;
volatile bool bootBtOk = false;
bool radioOn = false;
bool appOn = false;
static const EventBits_t BOOT_RADIO_DONE = (1 << 0);

// Commands executed only on the radio core.
enum CtrlOp : uint8_t {
  OP_SCAN = 1,
  OP_CONNECT,
  OP_DISCONNECT,
  OP_FORGET,
  OP_I2S,
  OP_AUDIO,
  OP_VOL,
  OP_MICVOL,
  OP_AOUT,
  OP_AUTOCONN,
  OP_BTNAME,
  OP_PIN,
  OP_RESTORE,
  OP_RST,
  OP_VOICE,
  OP_LOOP
};

struct CtrlCmd {
  CtrlOp op;
  uint8_t fromAt;
  int32_t a;
  int32_t b;
  int32_t c;
  char text[249];
};

// Scan timer is owned by the radio task. It never blocks that task.
bool scanActive = false;
bool scanFromAt = false;
bool scanSawInquiry = false;
bool scanDidGeneral = false;
uint8_t scanUnits = 8;
uint32_t scanDeadline = 0;
std::vector<ScanNote> scanSeen;

// Classic host is started once, before I2S. A second start() sends STACK_UP
// again and reinitializes A2DP.
bool btStackUp = false;
bool btStartTried = false;
bool connectPending = false;
volatile bool connectMatched = false;
uint32_t connectMatchAt = 0;
uint32_t connectStartAt = 0;
// After the earbuds drop the link, page their saved address until they answer.
// AT+DISC and AT+FORGET clear this. A restart still follows AT+AUTOCONN.
bool relink = false;
bool suppressRelink = false;
uint32_t relinkNext = 0;
uint32_t relinkAttemptAt = 0;
bool inquiryWasActive = false;
bool nextInquiryLimited = true;
uint32_t inquiryRequestedAt = 0;
esp_err_t lastInqErr = ESP_OK;

// ---------- Link announcements ----------
esp_a2d_connection_state_t linkState = ESP_A2D_CONNECTION_STATE_DISCONNECTED;

// ---------- AT line buffer ----------
// Long enough for AT+CONN= plus a 248-character Bluetooth name.
char atLine[320];
uint16_t atLen = 0;
bool atOverflow = false;

char btNameStable[33] = {0};

// ---------- Small helpers ----------
bool gpioOk(int pin) {
  if (pin < 0 || pin > 39) return false;
  if (pin >= 6 && pin <= 11) return false;  // SPI flash
  if (pin == 1 || pin == 3) return false;   // UART0, the AT port
  if (pin == LED_PIN) return false;         // status LED
  if (pin == 27) return false;              // microphone data out
  if (pin == 25 || pin == 26) return false; // built-in DAC, analog left and right
  switch (pin) {
    case 20: case 24: case 28: case 29: case 30: case 31:
      return false;
    default:
      return true;
  }
}

bool rateOk(int rate) {
  switch (rate) {
    case 8000: case 11025: case 16000: case 22050:
    case 32000: case 44100: case 48000: case 96000:
      return true;
    default:
      return false;
  }
}

bool baudOk(uint32_t baud) {
  switch (baud) {
    case 9600: case 19200: case 38400: case 57600:
    case 115200: case 230400: case 460800: case 921600:
      return true;
    default:
      return false;
  }
}

bool textOk(const String& s, size_t minLen, size_t maxLen) {
  if (s.length() < minLen || s.length() > maxLen) return false;
  for (unsigned i = 0; i < s.length(); i++) {
    unsigned char c = (unsigned char)s[i];
    if (c < 32 || c == 127) return false;
  }
  return true;
}

bool pinOk(const String& s) {
  if (s.length() < 4 || s.length() > 16) return false;
  for (unsigned i = 0; i < s.length(); i++) {
    if (s[i] < '0' || s[i] > '9') return false;
  }
  return true;
}

void formatAddr(const uint8_t* addr, char* out, size_t outLen) {
  snprintf(out, outLen, "%02x:%02x:%02x:%02x:%02x:%02x",
           addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
}

String addrText(const uint8_t* addr) {
  char buf[18];
  formatAddr(addr, buf, sizeof(buf));
  return String(buf);
}

bool parseAddr(const char* s, uint8_t out[6]) {
  if (s == nullptr) return false;
  char sep = 0;
  if (strchr(s, ':')) sep = ':';
  else if (strchr(s, '-')) sep = '-';
  else return false;
  const char* p = s;
  for (int i = 0; i < 6; i++) {
    if (i > 0) {
      if (*p != sep) return false;
      p++;
    }
    if (!isxdigit((unsigned char)p[0]) || !isxdigit((unsigned char)p[1])) return false;
    char tmp[3] = {p[0], p[1], '\0'};
    out[i] = (uint8_t)strtoul(tmp, nullptr, 16);
    p += 2;
  }
  return *p == '\0';
}

bool allDigits(const String& s) {
  if (!s.length()) return false;
  for (unsigned i = 0; i < s.length(); i++) {
    if (s[i] < '0' || s[i] > '9') return false;
  }
  return true;
}

void sanitizeConfig() {
  if (!gpioOk(bridge.bclk) || !gpioOk(bridge.ws) || !gpioOk(bridge.data) ||
      bridge.bclk == bridge.ws || bridge.bclk == bridge.data || bridge.ws == bridge.data) {
    bridge.bclk = 14;
    bridge.ws = 15;
    bridge.data = 22;
  }
  if (!rateOk(bridge.rate)) bridge.rate = 44100;
  if (bridge.channels != 1 && bridge.channels != 2) bridge.channels = 2;
  if (bridge.bits != 16 && bridge.bits != 32) bridge.bits = 16;
  if (bridge.volume < 0 || bridge.volume > 100) bridge.volume = 100;
  if (bridge.micVolume < 0 || bridge.micVolume > 100) bridge.micVolume = 100;
  if (bridge.aout < 0 || bridge.aout > 100) bridge.aout = 100;
  if (!baudOk(bridge.baud)) bridge.baud = 115200;
  if (bridge.logLevel < 0 || bridge.logLevel > 3) bridge.logLevel = 3;
  if (!textOk(bridge.btName, 1, 32)) bridge.btName = "ESP32-TWS-Bridge";
  if (!pinOk(bridge.pin)) bridge.pin = "1234";
  if (bridge.lastTarget.length() && !textOk(bridge.lastTarget, 1, 248)) bridge.lastTarget = "";
  if (bridge.lastAddr.length()) {
    uint8_t tmp[6];
    if (!parseAddr(bridge.lastAddr.c_str(), tmp)) bridge.lastAddr = "";
    else bridge.lastAddr = addrText(tmp);
  }
}

void lockState() {
  if (stateMutex) xSemaphoreTake(stateMutex, portMAX_DELAY);
}

void unlockState() {
  if (stateMutex) xSemaphoreGive(stateMutex);
}

void lockSerial() {
  if (serialMutex) xSemaphoreTakeRecursive(serialMutex, portMAX_DELAY);
}

void unlockSerial() {
  if (serialMutex) xSemaphoreGiveRecursive(serialMutex);
}

bool writePrefs(const BridgeConfig& cfg) {
  Preferences prefs;
  if (!prefs.begin(NVS_NS, false)) return false;
  prefs.putInt("bclk", cfg.bclk);
  prefs.putInt("ws", cfg.ws);
  prefs.putInt("din", cfg.data);
  prefs.putInt("rate", cfg.rate);
  prefs.putInt("ch", cfg.channels);
  prefs.putInt("bits", cfg.bits);
  prefs.putInt("vol", cfg.volume);
  prefs.putInt("mvol", cfg.micVolume);
  prefs.putInt("aout", cfg.aout);
  prefs.putBool("auto", cfg.autoConn);
  prefs.putString("target", cfg.lastTarget);
  prefs.putString("taddr", cfg.lastAddr);
  prefs.putUInt("baud", cfg.baud);
  prefs.putBool("echo", cfg.echo);
  prefs.putString("btname", cfg.btName);
  prefs.putString("pin", cfg.pin);
  prefs.putInt("log", cfg.logLevel);
  prefs.end();
  return true;
}

// Copies the settings under the lock, then writes NVS still holding it so two
// savers cannot interleave. Callers must not already hold stateMutex.
bool saveConfig() {
  lockState();
  BridgeConfig snap = bridge;
  bool ok = writePrefs(snap);
  unlockState();
  return ok;
}

BridgeConfig copyConfig() {
  lockState();
  BridgeConfig snap = bridge;
  unlockState();
  return snap;
}

String copyActive() {
  lockState();
  String name = currentTarget;
  unlockState();
  return name;
}

void loadConfig() {
  Preferences prefs;
  if (!prefs.begin(NVS_NS, true)) return;
  bridge.bclk = prefs.getInt("bclk", bridge.bclk);
  bridge.ws = prefs.getInt("ws", bridge.ws);
  bridge.data = prefs.getInt("din", bridge.data);
  bridge.rate = prefs.getInt("rate", bridge.rate);
  bridge.channels = prefs.getInt("ch", bridge.channels);
  bridge.bits = prefs.getInt("bits", bridge.bits);
  bridge.volume = prefs.getInt("vol", bridge.volume);
  bridge.micVolume = prefs.getInt("mvol", bridge.micVolume);
  bridge.aout = prefs.getInt("aout", bridge.aout);
  bridge.autoConn = prefs.getBool("auto", bridge.autoConn);
  bridge.lastTarget = prefs.getString("target", bridge.lastTarget);
  bridge.lastAddr = prefs.getString("taddr", bridge.lastAddr);
  bridge.baud = prefs.getUInt("baud", bridge.baud);
  bridge.echo = prefs.getBool("echo", bridge.echo);
  bridge.btName = prefs.getString("btname", bridge.btName);
  bridge.pin = prefs.getString("pin", bridge.pin);
  bridge.logLevel = prefs.getInt("log", bridge.logLevel);
  prefs.end();
  sanitizeConfig();
  dacGain = bridge.aout;
  hfpSetMusicVolume(bridge.volume);
  hfpSetMicVolume(bridge.micVolume);
}

void applyLogLevel(int level) {
  AudioToolsLogLevel lvl = AudioToolsLogLevel::Error;
  esp_log_level_t idf = ESP_LOG_ERROR;
  switch (level) {
    case 0: lvl = AudioToolsLogLevel::Debug;   idf = ESP_LOG_DEBUG; break;
    case 1: lvl = AudioToolsLogLevel::Info;    idf = ESP_LOG_INFO;  break;
    case 2: lvl = AudioToolsLogLevel::Warning; idf = ESP_LOG_WARN;  break;
    default: lvl = AudioToolsLogLevel::Error;  idf = ESP_LOG_ERROR; break;
  }
  AudioToolsLogger.begin(Serial, lvl);
  esp_log_level_set("*", idf);
  Serial.setDebugOutput(level <= 1);
}

// One I2S port, slave to the ESP32-S3 clocks. Music comes in on `data`.
// Microphone audio goes out on GPIO 27. BCLK and WS are the same wires.
bool applyI2s(int bclk, int ws, int data, int rate, int channels, int bits) {
  if (i2sMutex) xSemaphoreTake(i2sMutex, portMAX_DELAY);
  if (i2sOn) {
    i2sOn = false;
    i2s.end();
  }
  auto i2sCfg = i2s.defaultConfig(RXTX_MODE);
  i2sCfg.pin_bck = bclk;
  i2sCfg.pin_ws = ws;
  i2sCfg.pin_data = 27;
  i2sCfg.pin_data_rx = data;
  i2sCfg.is_master = false;
  i2sCfg.sample_rate = rate;
  i2sCfg.channels = channels;
  i2sCfg.bits_per_sample = bits;
  i2sCfg.i2s_format = I2S_STD_FORMAT;
  info.sample_rate = rate;
  info.channels = channels;
  info.bits_per_sample = bits;
  i2sOn = i2s.begin(i2sCfg);
  if (i2sOn) {
    // A missing clock must not block the Bluetooth media task forever.
    I2SDriver* drv = static_cast<I2SDriver*>(i2s.driver());
    drv->setWaitTimeReadMs(40);
    drv->setWaitTimeWriteMs(10);
  }
  i2sBits = bits;
  i2sChannels = channels;
  dacRequestedRate = rate;
  if (i2sMutex) xSemaphoreGive(i2sMutex);
  return i2sOn;
}

uint8_t volumeToA2dp(int percent) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  return (uint8_t)((percent * 127) / 100);
}

void prepareA2dp() {
  char name[33];
  char pin[17];
  int volume;
  lockState();
  strncpy(name, bridge.btName.c_str(), sizeof(name) - 1);
  name[sizeof(name) - 1] = '\0';
  strncpy(pin, bridge.pin.c_str(), sizeof(pin) - 1);
  pin[sizeof(pin) - 1] = '\0';
  volume = bridge.volume;
  unlockState();
  strncpy(btNameStable, name, sizeof(btNameStable) - 1);
  btNameStable[sizeof(btNameStable) - 1] = '\0';
  a2dp_source.set_local_name(btNameStable);
  a2dp_source.set_pin_code(pin, ESP_BT_PIN_TYPE_FIXED);
  // The library's own retry starts an inquiry after five misses. Paging the
  // saved address stays in this sketch, including after a dropped link.
  a2dp_source.set_auto_reconnect(false, 5);
  static A2DPLinearVolumeControl linearVolume;
  a2dp_source.set_volume_control(&linearVolume);
  a2dp_source.set_volume(volumeToA2dp(volume));
  hfpSetMusicVolume(volume);
}

void setTarget(const String& name, TargetKind kind, const uint8_t* addr) {
  lockState();
  currentTarget = name;
  unlockState();
  portENTER_CRITICAL(&targetMux);
  strncpy(targetName, name.c_str(), sizeof(targetName) - 1);
  targetName[sizeof(targetName) - 1] = '\0';
  targetKind = kind;
  targetHasAddr = addr != nullptr;
  if (addr) memcpy(targetAddr, addr, 6);
  else memset(targetAddr, 0, 6);
  portEXIT_CRITICAL(&targetMux);
}

void clearDevices() {
  if (devMutex && xSemaphoreTake(devMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    foundDevices.clear();
    nextSerial = 1;
    xSemaphoreGive(devMutex);
  } else if (!devMutex) {
    foundDevices.clear();
    nextSerial = 1;
  }
}

std::vector<FoundDev> snapshotDevices() {
  std::vector<FoundDev> copy;
  if (devMutex && xSemaphoreTake(devMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    copy = foundDevices;
    xSemaphoreGive(devMutex);
  } else if (!devMutex) {
    copy = foundDevices;
  }
  return copy;
}

void clearAllBonds() {
  if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) return;
  int count = esp_bt_gap_get_bond_device_num();
  if (count == 0) return;
  esp_bd_addr_t* list = (esp_bd_addr_t*)malloc(sizeof(esp_bd_addr_t) * count);
  if (!list) return;
  esp_bt_gap_get_bond_device_list(&count, list);
  for (int i = 0; i < count; i++) {
    esp_bt_gap_remove_bond_device(list[i]);
  }
  free(list);
}

// Discovery callback. One serial per Bluetooth address. A later result that
// carries the real name updates that same serial.
bool ssid_callback(const char* ssid, esp_bd_addr_t address, int rssi) {
  (void)rssi;
  if (ssid == nullptr || ssid[0] == '\0' || address == nullptr) return false;
  String name(ssid);
  String mac = addrText(address);
  if (devMutex && xSemaphoreTake(devMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    FoundDev* slot = nullptr;
    for (size_t i = 0; i < foundDevices.size(); i++) {
      if (memcmp(foundDevices[i].addr, address, 6) == 0) {
        slot = &foundDevices[i];
        break;
      }
    }
    if (slot) {
      if (name != mac) slot->name = name;
    } else if (nextSerial != 0) {
      FoundDev dev;
      dev.serial = nextSerial++;
      dev.name = name;
      memcpy(dev.addr, address, 6);
      foundDevices.push_back(dev);
    }
    xSemaphoreGive(devMutex);
  }
  return false;   // never auto-connect from a scan
}

bool connect_ssid_callback(const char* ssid, esp_bd_addr_t address, int rssi) {
  (void)rssi;
  if (ssid == nullptr || address == nullptr) return false;
  char local[249];
  uint8_t addr[6];
  uint8_t kind;
  bool hasAddr;
  portENTER_CRITICAL(&targetMux);
  kind = targetKind;
  hasAddr = targetHasAddr;
  memcpy(addr, targetAddr, 6);
  strncpy(local, targetName, sizeof(local) - 1);
  local[sizeof(local) - 1] = '\0';
  portEXIT_CRITICAL(&targetMux);

  bool hit = false;
  if (kind == TARGET_ADDR && hasAddr) hit = memcmp(address, addr, 6) == 0;
  else hit = strcmp(ssid, local) == 0;
  if (!hit) return false;

  char mac[18];
  formatAddr(address, mac, sizeof(mac));
  portENTER_CRITICAL(&targetMux);
  memcpy(targetAddr, address, 6);
  targetHasAddr = true;
  if (ssid[0] != '\0' && strcmp(ssid, mac) != 0) {
    strncpy(targetName, ssid, sizeof(targetName) - 1);
    targetName[sizeof(targetName) - 1] = '\0';
  }
  portEXIT_CRITICAL(&targetMux);
  // Latch before the stack pages the speaker. A new inquiry during that
  // page resets the controller.
  connectMatched = true;
  connectMatchAt = millis() | 1;
  return true;
}

// The A2DP source calls this for 16-bit stereo PCM. A full return length keeps
// the stream up. A short I2S read is padded with silence. The same samples
// also feed the voice-chat speaker while that link is open.
uint32_t a2dpPullMs = 0;

int32_t i2sPcmCallback(uint8_t* data, int32_t len) {
  if (data == nullptr || len <= 0) return 0;
  memset(data, 0, (size_t)len);
  if (!i2sOn || i2sMutex == nullptr) return len;
  if (xSemaphoreTake(i2sMutex, pdMS_TO_TICKS(30)) != pdTRUE) return len;
  size_t whole = 0;
  if (i2sOn && i2sBits == 16 && i2sChannels == 2) {
    size_t got = i2s.readBytes(data, (size_t)len);
    whole = got & ~((size_t)3);
    if (whole < (size_t)len) memset(data + whole, 0, (size_t)len - whole);
    i2sRxBytes += (uint32_t)whole;
  }
  xSemaphoreGive(i2sMutex);
  // A read that got nothing must not block the voice reader. The earbuds
  // pause A2DP while voice audio is up, and that reader is then the only
  // path into the earbud speaker.
  if (whole) {
    a2dpPullMs = millis();
    dacQueuePcm(data, whole);
  }
  if (whole && hfpScoActive()) hfpFeedSpeaker(data, whole, info.sample_rate);
  return len;
}

uint8_t inquiryUnits(uint32_t ms) {
  uint32_t units = (ms + 1279UL) / 1280UL;
  if (units < 1) units = 1;
  if (units > 0x30) units = 0x30;
  return (uint8_t)units;
}

// limited=true uses LIAC, which pairing earbuds answer. length is in 1.28 s
// units and is the whole phase, not a slice of it.
bool startInquiry(uint8_t units, bool limited) {
  if (!btStackUp) return false;
  if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) return false;
  if (a2dp_source.is_discovery_active()) {
    inquiryRequestedAt = 0;
    return true;
  }
  if (units < 1) units = 1;
  if (units > 0x30) units = 0x30;
  // Stack startup leaves the controller non-connectable. Inquiry results
  // show up when it is connectable and discoverable.
  a2dp_source.set_discoverability(ESP_BT_GENERAL_DISCOVERABLE);
  esp_bt_inq_mode_t mode = limited ? ESP_BT_INQ_MODE_LIMITED_INQUIRY
                                   : ESP_BT_INQ_MODE_GENERAL_INQUIRY;
  esp_err_t err = esp_bt_gap_start_discovery(mode, units, 0);
  inquiryRequestedAt = millis() | 1;
  if (err == ESP_OK) {
    lastInqErr = ESP_OK;
    lockSerial();
    Serial.println(limited ? F("+INQ:LIMITED") : F("+INQ:GENERAL"));
    unlockSerial();
    return true;
  }
  if (err == ESP_ERR_INVALID_STATE) return true;
  if (err != lastInqErr) {
    lastInqErr = err;
    lockSerial();
    Serial.print(F("+INQ:FAIL "));
    Serial.println((int)err);
    unlockSerial();
  }
  return false;
}

void stopInquiry() {
  inquiryRequestedAt = 0;
  inquiryWasActive = false;
  if (!btStackUp) return;
  a2dp_source.cancel_discovery();
}

// True when an inquiry is not running and the cooldown has elapsed. The
// cooldown covers the gap after a speaker is found, before the link reports
// "connecting", so a new inquiry does not start on top of that connect.
bool inquiryStalled(uint32_t ms) {
  if (!btStackUp) return false;
  if (a2dp_source.is_discovery_active()) {
    inquiryWasActive = true;
    inquiryRequestedAt = 0;
    return false;
  }
  if (inquiryWasActive) {
    inquiryWasActive = false;
    inquiryRequestedAt = millis() | 1;
  }
  if (inquiryRequestedAt == 0) return true;
  return (int32_t)(millis() - inquiryRequestedAt) >= (int32_t)ms;
}

// Runs on the radio task. Brings the Classic host up once, while internal
// RAM is still free, and refuses a second start().
bool ensureBt() {
  if (btStackUp) return true;
  if (btStartTried) return false;
  btStartTried = true;
  prepareA2dp();
  a2dp_source.set_auto_reconnect(false, 5);
  a2dp_source.set_ssid_callback(ssid_callback);
  a2dp_source.set_data_callback(i2sPcmCallback);
  a2dp_source.set_task_core(CORE_RADIO);
  size_t freeInternal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
  lockSerial();
  Serial.print(F("+BT:START "));
  Serial.print((uint32_t)freeInternal);
  Serial.print(' ');
  Serial.println((uint32_t)largest);
  unlockSerial();
  a2dp_source.start();
  btStackUp = esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED;
  if (btStackUp) a2dp_source.cancel_discovery();
  bool hfpOk = btStackUp && hfpStart();
  lockSerial();
  Serial.println(btStackUp ? F("+BT:OK") : F("+BT:FAIL"));
  if (btStackUp) Serial.println(hfpOk ? F("+HFP:READY") : F("+HFP:FAIL"));
  unlockSerial();
  return btStackUp;
}

bool beginDiscovery(uint32_t ms, uint32_t* waitMs) {
  clearDevices();
  if (!ensureBt()) return false;
  connectPending = false;
  connectMatched = false;
  connectMatchAt = 0;
  prepareA2dp();
  a2dp_source.set_auto_reconnect(false, 5);
  a2dp_source.set_ssid_callback(ssid_callback);
  uint8_t units = inquiryUnits(ms);
  if (units < 8) units = 8;
  if (units > 12) units = 12;
  scanUnits = units;
  scanSawInquiry = false;
  scanDidGeneral = false;
  if (!startInquiry(units, true)) return false;
  if (waitMs) *waitMs = (uint32_t)units * 1280UL + 3000UL;
  return true;
}

ConnChoice resolveConn(const String& token) {
  ConnChoice choice;
  choice.missing = false;
  choice.kind = TARGET_NAME;
  choice.name = token;
  choice.hasAddr = false;
  choice.serial = 0;
  memset(choice.addr, 0, sizeof(choice.addr));

  uint8_t addr[6];
  if (parseAddr(token.c_str(), addr)) {
    choice.kind = TARGET_ADDR;
    choice.hasAddr = true;
    memcpy(choice.addr, addr, 6);
    std::vector<FoundDev> list = snapshotDevices();
    for (size_t i = 0; i < list.size(); i++) {
      if (memcmp(list[i].addr, addr, 6) != 0) continue;
      choice.name = list[i].name;
      choice.serial = list[i].serial;
      break;
    }
    return choice;
  }

  if (allDigits(token)) {
    long serial = 0;
    if (!parseI32(token, serial) || serial < 1 || serial > 65535) {
      choice.missing = true;
      return choice;
    }
    std::vector<FoundDev> list = snapshotDevices();
    for (size_t i = 0; i < list.size(); i++) {
      if (list[i].serial != (uint16_t)serial) continue;
      choice.kind = TARGET_ADDR;
      choice.name = list[i].name;
      choice.hasAddr = true;
      choice.serial = list[i].serial;
      memcpy(choice.addr, list[i].addr, 6);
      return choice;
    }
    choice.missing = true;
    return choice;
  }

  std::vector<FoundDev> list = snapshotDevices();
  int hits = 0;
  size_t hit = 0;
  for (size_t i = 0; i < list.size(); i++) {
    if (list[i].name != token) continue;
    hits++;
    hit = i;
  }
  if (hits == 1) {
    choice.kind = TARGET_ADDR;
    choice.name = list[hit].name;
    choice.hasAddr = true;
    choice.serial = list[hit].serial;
    memcpy(choice.addr, list[hit].addr, 6);
  }
  return choice;
}

ConnResult connectToDevice(const String& token, ConnChoice* chosen) {
  if (!textOk(token, 1, 248)) return CONN_BAD;
  ConnChoice choice = resolveConn(token);
  if (choice.missing) return CONN_UNKNOWN;
  if (choice.hasAddr) {
    uint8_t scratch[6];
    // Keep the saved name when reconnecting to that same address.
    if (parseAddr(choice.name.c_str(), scratch)) {
      BridgeConfig saved = copyConfig();
      uint8_t savedAddr[6];
      uint8_t scratch2[6];
      bool same = parseAddr(saved.lastAddr.c_str(), savedAddr) &&
                  memcmp(savedAddr, choice.addr, 6) == 0;
      if (same && saved.lastTarget.length() && !parseAddr(saved.lastTarget.c_str(), scratch2)) {
        choice.name = saved.lastTarget;
      }
    }
  }
  if (!ensureBt()) return CONN_BT;
  relink = false;
  relinkAttemptAt = 0;
  connectPending = true;
  connectMatched = false;
  connectMatchAt = 0;
  connectMetaSaved = false;
  connectStartAt = millis() | 1;
  nextInquiryLimited = true;
  setTarget(choice.name, choice.kind, choice.hasAddr ? choice.addr : nullptr);
  lockState();
  bridge.lastTarget = choice.name;
  bridge.lastAddr = choice.hasAddr ? addrText(choice.addr) : String("");
  unlockState();
  prepareA2dp();
  a2dp_source.set_ssid_callback(connect_ssid_callback);
  // A result that already matched is paging. A new inquiry during that
  // page resets the controller.
  if (!connectMatched) startInquiry(10, true);
  if (chosen) *chosen = choice;
  if (!saveConfig()) return CONN_SAVE;
  return CONN_OK;
}

void releaseLink() {
  relink = false;
  relinkAttemptAt = 0;
  if (a2dp_source.get_connection_state() == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
    suppressRelink = false;
  } else {
    suppressRelink = true;
  }
  if (btStackUp) a2dp_source.set_connectable(false);
}

// Connectable, not discoverable. Earbuds that page this module on power-up
// can come back without pairing mode. connect_to() clears this, so call it
// again after every page.
void listenForRelink() {
  if (!btStackUp) return;
  a2dp_source.set_discoverability(ESP_BT_NON_DISCOVERABLE);
  a2dp_source.set_connectable(true);
}

void disconnectDevice() {
  releaseLink();
  connectPending = false;
  connectMatched = false;
  connectMatchAt = 0;
  connectStartAt = 0;
  stopInquiry();
  a2dp_source.disconnect();
  connectMetaSaved = false;
  setTarget("", TARGET_NAME, nullptr);
}

void forgetDevices() {
  releaseLink();
  connectPending = false;
  connectMatched = false;
  connectMatchAt = 0;
  connectStartAt = 0;
  connectMetaSaved = false;
  stopInquiry();
  clearAllBonds();
  a2dp_source.disconnect();
  setTarget("", TARGET_NAME, nullptr);
  lockState();
  bridge.lastTarget = "";
  bridge.lastAddr = "";
  unlockState();
  clearDevices();
  saveConfig();
}

// ---------- AT responses ----------
void atOk() {
  lockSerial();
  Serial.println(F("OK"));
  unlockSerial();
}

void atErr(const __FlashStringHelper* msg) {
  lockSerial();
  Serial.print(F("+ERR:"));
  Serial.println(msg);
  Serial.println(F("ERROR"));
  unlockSerial();
}

void printQuoted(const String& s) {
  Serial.print('"');
  for (unsigned i = 0; i < s.length(); i++) {
    unsigned char c = (unsigned char)s[i];
    if (c == '"' || c == '\\') Serial.print('\\');
    if (c >= 32 && c != 127) Serial.write(c);
  }
  Serial.print('"');
}

String unquote(String s) {
  s.trim();
  if (s.length() < 2 || s.charAt(0) != '"') return s;
  String out;
  out.reserve(s.length());
  bool closed = false;
  for (unsigned i = 1; i < s.length(); i++) {
    char c = s[i];
    if (c == '\\' && i + 1 < s.length()) {
      out += s[i + 1];
      i++;
      continue;
    }
    if (c == '"') {
      closed = (i + 1 == s.length());
      if (!closed) return s;
      break;
    }
    out += c;
  }
  return closed ? out : s;
}

bool parseI32(const String& s, long& out) {
  if (!s.length()) return false;
  char* end = nullptr;
  long v = strtol(s.c_str(), &end, 10);
  if (end == s.c_str() || *end != '\0') return false;
  out = v;
  return true;
}

bool split3(const String& s, String& a, String& b, String& c) {
  int c1 = s.indexOf(',');
  if (c1 < 0) return false;
  int c2 = s.indexOf(',', c1 + 1);
  if (c2 < 0) return false;
  if (s.indexOf(',', c2 + 1) >= 0) return false;
  a = s.substring(0, c1); a.trim();
  b = s.substring(c1 + 1, c2); b.trim();
  c = s.substring(c2 + 1); c.trim();
  return a.length() && b.length() && c.length();
}

void printStatus() {
  BridgeConfig cfg = copyConfig();
  String active = copyActive();
  bool connected = a2dp_source.is_connected();
  lockSerial();
  Serial.print(F("+LINK:"));
  Serial.println(connected ? F("CONNECTED") : F("IDLE"));
  Serial.print(F("+LED:"));
  Serial.print(LED_PIN);
  if (connected) Serial.println(F(",ON"));
  else if (scanActive || connectPending || connectMatched || relink ||
           a2dp_source.get_connection_state() == ESP_A2D_CONNECTION_STATE_CONNECTING) {
    Serial.println(F(",BLINK"));
  } else Serial.println(F(",OFF"));
  Serial.print(F("+ACTIVE:"));
  printQuoted(active);
  Serial.println();
  Serial.print(F("+TARGET:"));
  printQuoted(cfg.lastTarget);
  Serial.println();
  Serial.print(F("+ADDR:"));
  printQuoted(cfg.lastAddr);
  Serial.println();
  Serial.print(F("+I2S:"));
  Serial.print(cfg.bclk);
  Serial.print(',');
  Serial.print(cfg.ws);
  Serial.print(',');
  Serial.println(cfg.data);
  Serial.print(F("+AUDIO:"));
  Serial.print(cfg.rate);
  Serial.print(',');
  Serial.print(cfg.channels);
  Serial.print(',');
  Serial.println(cfg.bits);
  Serial.print(F("+PCM:"));
  Serial.println(i2sRxBytes);
  Serial.print(F("+HFP:"));
  if (!hfpReady()) Serial.println(F("OFF"));
  else if (hfpState() == 2) {
    Serial.print(F("AUDIO,"));
    Serial.println(hfpRate());
  } else if (hfpState() == 1) Serial.println(F("SLC"));
  else Serial.println(F("DOWN"));
  Serial.print(F("+MIC:"));
  Serial.println(hfpMicPeak());
  Serial.print(F("+VOICE:"));
  Serial.println(hfpVoiceOn() ? 1 : 0);
  Serial.print(F("+LOOP:"));
  Serial.println(hfpLoopOn() ? 1 : 0);
  Serial.print(F("+MOUT:"));
  Serial.print(cfg.bclk);
  Serial.print(',');
  Serial.print(cfg.ws);
  Serial.println(F(",27"));
  Serial.print(F("+VOL:"));
  Serial.println(cfg.volume);
  Serial.print(F("+MICVOL:"));
  Serial.println(cfg.micVolume);
  Serial.print(F("+AOUT:"));
  Serial.println(cfg.aout);
  Serial.print(F("+AUTOCONN:"));
  Serial.println(cfg.autoConn ? 1 : 0);
  Serial.print(F("+RELINK:"));
  Serial.println(relink ? 1 : 0);
  Serial.print(F("+BTNAME:"));
  printQuoted(cfg.btName);
  Serial.println();
  Serial.print(F("+PIN:"));
  Serial.println(cfg.pin);
  Serial.print(F("+BAUD:"));
  Serial.println(cfg.baud);
  Serial.print(F("+LOG:"));
  Serial.println(cfg.logLevel);
  Serial.print(F("+ECHO:"));
  Serial.println(cfg.echo ? 1 : 0);
  Serial.println(F("+CORES:radio=0,at=1,dac-isr=1"));
  Serial.println(F("+DAC:GPIO25=L,GPIO26=R,8-bit"));
  Serial.println(F("OK"));
  unlockSerial();
}

void printHelp() {
  lockSerial();
  Serial.println(F("+HELP:AT"));
  Serial.println(F("+HELP:ATE0 | ATE1"));
  Serial.println(F("+HELP:ATI | AT+GMR"));
  Serial.println(F("+HELP:AT+RST"));
  Serial.println(F("+HELP:AT+HELP"));
  Serial.println(F("+HELP:AT+STATUS?"));
  Serial.println(F("+HELP:AT+SCAN[=1..30]"));
  Serial.println(F("+HELP:AT+DEVS?"));
  Serial.println(F("+HELP:AT+CONN=<name|serial|address> | AT+CONN?"));
  Serial.println(F("+HELP:AT+DISC"));
  Serial.println(F("+HELP:AT+FORGET"));
  Serial.println(F("+HELP:AT+I2S=<bclk>,<ws>,<data> | AT+I2S?"));
  Serial.println(F("+HELP:AT+AUDIO=<rate>,<channels>,<bits> | AT+AUDIO?"));
  Serial.println(F("+HELP:AT+VOL=<0-100> | AT+VOL?"));
  Serial.println(F("+HELP:AT+MICVOL=<0-100> | AT+MICVOL?"));
  Serial.println(F("+HELP:AT+AOUT=<0-100> | AT+AOUT?"));
  Serial.println(F("+HELP:AT+VOICE=<0|1> | AT+VOICE?"));
  Serial.println(F("+HELP:AT+VOICE=0 clear music, AT+VOICE=1 microphone"));
  Serial.println(F("+HELP:AT+LOOP=<0|1> | AT+LOOP?"));
  Serial.println(F("+HELP:AT+AUTOCONN=<0|1> | AT+AUTOCONN?"));
  Serial.println(F("+HELP:AT+BTNAME=<name> | AT+BTNAME?"));
  Serial.println(F("+HELP:AT+PIN=<4-16 digits> | AT+PIN?"));
  Serial.println(F("+HELP:AT+BAUD=<rate> | AT+BAUD?"));
  Serial.println(F("+HELP:AT+LOG=<0-3> | AT+LOG?"));
  Serial.println(F("+HELP:AT+RESTORE"));
  Serial.println(F("OK"));
  unlockSerial();
}

void printDevLine(const FoundDev& d) {
  Serial.print(F("+DEV:"));
  Serial.print((unsigned)d.serial);
  Serial.print(',');
  printQuoted(d.name);
  Serial.print(',');
  printQuoted(addrText(d.addr));
  Serial.println();
}

void printDeviceList() {
  std::vector<FoundDev> list = snapshotDevices();
  lockSerial();
  for (size_t i = 0; i < list.size(); i++) printDevLine(list[i]);
  Serial.print(F("+DEVS:"));
  Serial.println((int)list.size());
  Serial.println(F("OK"));
  unlockSerial();
}

void finishScan(bool announce) {
  if (!scanActive) return;
  bool fromAt = scanFromAt;
  scanActive = false;
  scanFromAt = false;
  stopInquiry();
  if (!fromAt || !announce) return;
  int count = (int)snapshotDevices().size();
  lockSerial();
  Serial.print(F("+SCAN:"));
  Serial.println(count);
  Serial.println(F("OK"));
  unlockSerial();
}

void serviceScan() {
  if (!scanActive) return;
  if (scanFromAt) {
    std::vector<FoundDev> now = snapshotDevices();
    for (size_t i = 0; i < now.size(); i++) {
      bool announced = false;
      bool changed = false;
      for (size_t j = 0; j < scanSeen.size(); j++) {
        if (scanSeen[j].serial != now[i].serial) continue;
        announced = true;
        changed = scanSeen[j].name != now[i].name;
        if (changed) scanSeen[j].name = now[i].name;
        break;
      }
      if (announced && !changed) continue;
      if (!announced) {
        ScanNote note;
        note.serial = now[i].serial;
        note.name = now[i].name;
        scanSeen.push_back(note);
      }
      lockSerial();
      printDevLine(now[i]);
      unlockSerial();
    }
  }
  if ((int32_t)(millis() - scanDeadline) >= 0) finishScan(true);
}

void rememberMatchedPeer() {
  if (connectMetaSaved || !connectMatched) return;
  uint8_t addr[6];
  char name[249];
  bool has = false;
  portENTER_CRITICAL(&targetMux);
  has = targetHasAddr;
  memcpy(addr, targetAddr, 6);
  strncpy(name, targetName, sizeof(name) - 1);
  name[sizeof(name) - 1] = '\0';
  portEXIT_CRITICAL(&targetMux);
  if (!has) return;
  String addrStr = addrText(addr);
  bool changed = false;
  lockState();
  if (bridge.lastAddr != addrStr) {
    bridge.lastAddr = addrStr;
    changed = true;
  }
  if (name[0] != '\0' && bridge.lastTarget != name) {
    bridge.lastTarget = name;
    currentTarget = name;
    changed = true;
  }
  unlockState();
  if (changed) saveConfig();
  connectMetaSaved = true;
}

void serviceRadio() {
  serviceScan();
  if (!btStackUp) return;
  rememberMatchedPeer();
  esp_a2d_connection_state_t link = a2dp_source.get_connection_state();
  bool connecting = link == ESP_A2D_CONNECTION_STATE_CONNECTING;
  bool connected = link == ESP_A2D_CONNECTION_STATE_CONNECTED;
  if (connected) {
    connectPending = false;
    connectMatched = false;
    connectStartAt = 0;
    relink = false;
    relinkAttemptAt = 0;
    suppressRelink = false;
  }

  // Paging can sit in DISCONNECTED for several seconds after the name matches.
  // Give that up after 20 s so a wrong name does not hold the radio forever.
  if (connectMatched && !connected && !connecting) {
    if (connectMatchAt == 0) connectMatchAt = millis() | 1;
    if ((int32_t)(millis() - connectMatchAt) > 20000) {
      connectMatched = false;
      connectMatchAt = 0;
    }
  }
  if (connecting || connected) connectMatchAt = 0;

  if (connectPending && !connectMatched && !connecting && !connected &&
      connectStartAt != 0 && (int32_t)(millis() - connectStartAt) > 45000) {
    connectPending = false;
    connectStartAt = 0;
    stopInquiry();
    lockSerial();
    Serial.println(F("+CONN:TIMEOUT"));
    unlockSerial();
  }

  if (scanActive) {
    if (a2dp_source.is_discovery_active()) {
      scanSawInquiry = true;
      return;
    }
    if (!inquiryStalled(700)) return;
    if (!scanSawInquiry) {
      startInquiry(scanUnits, true);
      return;
    }
    // Limited inquiry (pairing) found nothing. One full general inquiry
    // covers speakers that are discoverable but not in pairing mode.
    if (!scanDidGeneral && snapshotDevices().empty()) {
      scanDidGeneral = true;
      scanSawInquiry = false;
      if (startInquiry(scanUnits, false)) {
        scanDeadline = millis() + (uint32_t)scanUnits * 1280UL + 3000UL;
      }
      return;
    }
    finishScan(true);
    return;
  }
  // Once the name matches, or the link is up, another inquiry resets the chip.
  if (connectMatched || connecting || connected) {
    if (a2dp_source.is_discovery_active()) stopInquiry();
    // A page that never finishes would block the next try. Give it up.
    if (relink && connecting && relinkAttemptAt != 0 &&
        (int32_t)(millis() - relinkAttemptAt) > 12000) {
      relinkAttemptAt = 0;
      relinkNext = millis() + 1000;
      a2dp_source.disconnect();
    }
    return;
  }
  if (connectPending) {
    if (inquiryStalled(2000)) {
      nextInquiryLimited = !nextInquiryLimited;
      startInquiry(10, nextInquiryLimited);
    }
    return;
  }
  // The earbuds dropped the link. Page the saved address directly so they
  // do not have to be in pairing mode when they power on again.
  if (relink && (int32_t)(millis() - relinkNext) >= 0) {
    uint8_t addr[6];
    if (!savedPeer(addr)) {
      relink = false;
      relinkAttemptAt = 0;
    } else {
      if (a2dp_source.is_discovery_active()) stopInquiry();
      relinkNext = millis() + 7000;
      relinkAttemptAt = millis() | 1;
      a2dp_source.notePeer(addr);
      lockSerial();
      Serial.println(F("+RELINK:PAGE"));
      unlockSerial();
      // connect_to() forces non-connectable. Turn page scan back on so the
      // earbuds can also call this module when they power on.
      a2dp_source.connect_to(addr);
      listenForRelink();
    }
    return;
  }
  // The library starts one inquiry about 10 s after the host comes up.
  // Cancel that inquiry unless a scan or a connect asked for it.
  if (a2dp_source.is_discovery_active()) stopInquiry();
}

bool postCtrl(const CtrlCmd& cmd, TickType_t wait) {
  if (!ctrlQueue) return false;
  return xQueueSend(ctrlQueue, &cmd, wait) == pdTRUE;
}

bool postAt(CtrlCmd cmd) {
  cmd.fromAt = 1;
  if (!postCtrl(cmd, 0)) {
    atErr(F("busy"));
    return false;
  }
  return true;
}

void restartSoon() {
  Serial.flush();
  delay(50);
  ESP.restart();
}

bool setI2s(int bclk, int ws, int data, int rate, int channels, int bits) {
  int pb, pw, pd, pr, pc, pbits;
  lockState();
  pb = bridge.bclk;
  pw = bridge.ws;
  pd = bridge.data;
  pr = bridge.rate;
  pc = bridge.channels;
  pbits = bridge.bits;
  bridge.bclk = bclk;
  bridge.ws = ws;
  bridge.data = data;
  bridge.rate = rate;
  bridge.channels = channels;
  bridge.bits = bits;
  unlockState();
  if (!applyI2s(bclk, ws, data, rate, channels, bits)) {
    lockState();
    bridge.bclk = pb;
    bridge.ws = pw;
    bridge.data = pd;
    bridge.rate = pr;
    bridge.channels = pc;
    bridge.bits = pbits;
    unlockState();
    applyI2s(pb, pw, pd, pr, pc, pbits);
    return false;
  }
  return true;
}

void handleAt(const char* lineIn) {
  String raw(lineIn);
  raw.trim();
  if (!raw.length()) return;
  BridgeConfig cfg = copyConfig();
  if (cfg.echo) {
    lockSerial();
    Serial.println(raw);
    unlockSerial();
  }

  String cmd = raw;
  String arg;
  bool hasArg = false;
  int eq = raw.indexOf('=');
  if (eq >= 0) {
    cmd = raw.substring(0, eq);
    arg = unquote(raw.substring(eq + 1));
    hasArg = true;
  }
  cmd.trim();
  cmd.toUpperCase();

  bool query = false;
  if (cmd.endsWith("?")) {
    query = true;
    cmd.remove(cmd.length() - 1);
  }
  if (hasArg && query) {
    atErr(F("bad syntax"));
    return;
  }

  if (cmd == "AT") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    atOk();
    return;
  }
  if (cmd == "ATI" || cmd == "AT+GMR") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    lockSerial();
    Serial.print(F("+GMR:"));
    Serial.print(FW_NAME);
    Serial.print(' ');
    Serial.println(FW_VERSION);
    Serial.println(F("OK"));
    unlockSerial();
    return;
  }
  if (cmd == "ATE0" || cmd == "ATE1") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    lockState();
    bridge.echo = (cmd == "ATE1");
    unlockState();
    if (!saveConfig()) { atErr(F("save failed")); return; }
    atOk();
    return;
  }
  if (cmd == "ATZ" || cmd == "AT+RST") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    CtrlCmd job = {};
    job.op = OP_RST;
    postAt(job);
    return;
  }
  if (cmd == "AT+HELP") {
    if (hasArg) { atErr(F("bad syntax")); return; }
    printHelp();
    return;
  }
  if (cmd == "AT+STATUS") {
    if (hasArg) { atErr(F("bad syntax")); return; }
    printStatus();
    return;
  }
  if (cmd == "AT+DEVS") {
    if (hasArg) { atErr(F("bad syntax")); return; }
    printDeviceList();
    return;
  }
  if (cmd == "AT+SCAN") {
    if (query) { atErr(F("bad syntax")); return; }
    long seconds = (long)(SCAN_MS_DEFAULT / 1000UL);
    if (hasArg) {
      if (!parseI32(arg, seconds) || seconds < 1 || seconds > 30) {
        atErr(F("bad value"));
        return;
      }
    }
    CtrlCmd job = {};
    job.op = OP_SCAN;
    job.a = (int32_t)seconds;
    postAt(job);
    return;
  }
  if (cmd == "AT+CONN") {
    if (query && !hasArg) {
      bool connected = a2dp_source.is_connected();
      lockSerial();
      Serial.print(F("+CONN:"));
      printQuoted(cfg.lastTarget);
      Serial.println();
      Serial.print(F("+ADDR:"));
      printQuoted(cfg.lastAddr);
      Serial.println();
      Serial.print(F("+LINK:"));
      Serial.println(connected ? F("CONNECTED") : F("IDLE"));
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    if (!hasArg || !textOk(arg, 1, 248)) { atErr(F("bad value")); return; }
    CtrlCmd job = {};
    job.op = OP_CONNECT;
    strncpy(job.text, arg.c_str(), sizeof(job.text) - 1);
    postAt(job);
    return;
  }
  if (cmd == "AT+DISC") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    CtrlCmd job = {};
    job.op = OP_DISCONNECT;
    postAt(job);
    return;
  }
  if (cmd == "AT+FORGET") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    CtrlCmd job = {};
    job.op = OP_FORGET;
    postAt(job);
    return;
  }
  if (cmd == "AT+I2S") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+I2S:"));
      Serial.print(cfg.bclk);
      Serial.print(',');
      Serial.print(cfg.ws);
      Serial.print(',');
      Serial.println(cfg.data);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    String a, b, c;
    long bclk, ws, data;
    if (!split3(arg, a, b, c) || !parseI32(a, bclk) || !parseI32(b, ws) || !parseI32(c, data)) {
      atErr(F("bad value"));
      return;
    }
    if (!gpioOk((int)bclk) || !gpioOk((int)ws) || !gpioOk((int)data) ||
        bclk == ws || bclk == data || ws == data) {
      atErr(F("bad gpio"));
      return;
    }
    CtrlCmd job = {};
    job.op = OP_I2S;
    job.a = (int32_t)bclk;
    job.b = (int32_t)ws;
    job.c = (int32_t)data;
    postAt(job);
    return;
  }
  if (cmd == "AT+AUDIO") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+AUDIO:"));
      Serial.print(cfg.rate);
      Serial.print(',');
      Serial.print(cfg.channels);
      Serial.print(',');
      Serial.println(cfg.bits);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    String a, b, c;
    long rate, channels, bits;
    if (!split3(arg, a, b, c) || !parseI32(a, rate) || !parseI32(b, channels) || !parseI32(c, bits)) {
      atErr(F("bad value"));
      return;
    }
    if (!rateOk((int)rate) || (channels != 1 && channels != 2) || (bits != 16 && bits != 32)) {
      atErr(F("bad value"));
      return;
    }
    CtrlCmd job = {};
    job.op = OP_AUDIO;
    job.a = (int32_t)rate;
    job.b = (int32_t)channels;
    job.c = (int32_t)bits;
    postAt(job);
    return;
  }
  if (cmd == "AT+VOICE" || cmd == "AT+CALL") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+VOICE:"));
      Serial.println(hfpVoiceOn() ? 1 : 0);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    long voice = 0;
    if (!parseI32(arg, voice) || (voice != 0 && voice != 1)) {
      atErr(F("bad value"));
      return;
    }
    CtrlCmd job = {};
    job.op = OP_VOICE;
    job.a = (int32_t)voice;
    postAt(job);
    return;
  }
  if (cmd == "AT+LOOP") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+LOOP:"));
      Serial.println(hfpLoopOn() ? 1 : 0);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    long loop = 0;
    if (!parseI32(arg, loop) || (loop != 0 && loop != 1)) {
      atErr(F("bad value"));
      return;
    }
    CtrlCmd job = {};
    job.op = OP_LOOP;
    job.a = (int32_t)loop;
    postAt(job);
    return;
  }
  if (cmd == "AT+VOL") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+VOL:"));
      Serial.println(cfg.volume);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    long vol = 0;
    if (!parseI32(arg, vol) || vol < 0 || vol > 100) { atErr(F("bad value")); return; }
    CtrlCmd job = {};
    job.op = OP_VOL;
    job.a = (int32_t)vol;
    postAt(job);
    return;
  }
  if (cmd == "AT+MICVOL") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+MICVOL:"));
      Serial.println(cfg.micVolume);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    long vol = 0;
    if (!parseI32(arg, vol) || vol < 0 || vol > 100) { atErr(F("bad value")); return; }
    CtrlCmd job = {};
    job.op = OP_MICVOL;
    job.a = (int32_t)vol;
    postAt(job);
    return;
  }
  if (cmd == "AT+AOUT") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+AOUT:"));
      Serial.println(cfg.aout);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    long gain = 0;
    if (!parseI32(arg, gain) || gain < 0 || gain > 100) { atErr(F("bad value")); return; }
    CtrlCmd job = {};
    job.op = OP_AOUT;
    job.a = (int32_t)gain;
    postAt(job);
    return;
  }
  if (cmd == "AT+AUTOCONN") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+AUTOCONN:"));
      Serial.println(cfg.autoConn ? 1 : 0);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    if (arg != "0" && arg != "1") { atErr(F("bad value")); return; }
    CtrlCmd job = {};
    job.op = OP_AUTOCONN;
    job.a = (arg == "1") ? 1 : 0;
    postAt(job);
    return;
  }
  if (cmd == "AT+BTNAME") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+BTNAME:"));
      printQuoted(cfg.btName);
      Serial.println();
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    if (!textOk(arg, 1, 32)) { atErr(F("bad value")); return; }
    CtrlCmd job = {};
    job.op = OP_BTNAME;
    strncpy(job.text, arg.c_str(), sizeof(job.text) - 1);
    postAt(job);
    return;
  }
  if (cmd == "AT+PIN") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+PIN:"));
      Serial.println(cfg.pin);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    if (!pinOk(arg)) { atErr(F("bad value")); return; }
    CtrlCmd job = {};
    job.op = OP_PIN;
    strncpy(job.text, arg.c_str(), sizeof(job.text) - 1);
    postAt(job);
    return;
  }
  if (cmd == "AT+BAUD") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+BAUD:"));
      Serial.println(cfg.baud);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    long baud = 0;
    if (!parseI32(arg, baud) || !baudOk((uint32_t)baud)) { atErr(F("bad value")); return; }
    lockState();
    uint32_t previous = bridge.baud;
    int logLevel = bridge.logLevel;
    bridge.baud = (uint32_t)baud;
    unlockState();
    if (!saveConfig()) {
      lockState();
      bridge.baud = previous;
      unlockState();
      atErr(F("save failed"));
      return;
    }
    lockSerial();
    Serial.println(F("OK"));
    Serial.flush();
    delay(20);
    Serial.end();
    delay(20);
    Serial.begin((uint32_t)baud);
    applyLogLevel(logLevel);
    unlockSerial();
    return;
  }
  if (cmd == "AT+LOG") {
    if (!hasArg) {
      lockSerial();
      Serial.print(F("+LOG:"));
      Serial.println(cfg.logLevel);
      Serial.println(F("OK"));
      unlockSerial();
      return;
    }
    long level = 0;
    if (!parseI32(arg, level) || level < 0 || level > 3) { atErr(F("bad value")); return; }
    lockState();
    bridge.logLevel = (int)level;
    unlockState();
    lockSerial();
    applyLogLevel((int)level);
    unlockSerial();
    if (!saveConfig()) { atErr(F("save failed")); return; }
    atOk();
    return;
  }
  if (cmd == "AT+RESTORE" || cmd == "AT&F") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    CtrlCmd job = {};
    job.op = OP_RESTORE;
    postAt(job);
    return;
  }

  atErr(F("unknown command"));
}

void pollAt() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (atOverflow) {
        atErr(F("line too long"));
      } else if (atLen > 0) {
        atLine[atLen] = '\0';
        handleAt(atLine);
      }
      atLen = 0;
      atOverflow = false;
      continue;
    }
    if (atLen < sizeof(atLine) - 1) atLine[atLen++] = c;
    else atOverflow = true;
  }
}

bool ledReady = false;
bool ledOn = false;

void serviceLed(esp_a2d_connection_state_t now) {
  bool on = false;
  bool busy = scanActive || connectPending || connectMatched || relink ||
              now == ESP_A2D_CONNECTION_STATE_CONNECTING;
  if (now == ESP_A2D_CONNECTION_STATE_CONNECTED) on = true;
  else if (busy) on = ((millis() / LED_BLINK_MS) & 1) == 0;
  if (ledReady && on == ledOn) return;
  if (!ledReady) {
    pinMode(LED_PIN, OUTPUT);
    ledReady = true;
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);
  ledOn = on;
}

void pollLink() {
  esp_a2d_connection_state_t now = a2dp_source.get_connection_state();
  serviceLed(now);
  if (now == linkState) return;
  esp_a2d_connection_state_t previous = linkState;
  linkState = now;
  if (now == ESP_A2D_CONNECTION_STATE_CONNECTED) {
    String name = copyActive();
    if (!name.length()) name = copyConfig().lastTarget;
    lockSerial();
    Serial.print(F("+LINK:CONNECTED,"));
    printQuoted(name);
    Serial.println();
    unlockSerial();
    uint8_t addr[6];
    memset(addr, 0, sizeof(addr));
    esp_bd_addr_t* peer = a2dp_source.get_last_peer_address();
    bool have = peer != nullptr && memcmp(*peer, addr, 6) != 0;
    if (have) memcpy(addr, *peer, 6);
    if (!have) {
      portENTER_CRITICAL(&targetMux);
      have = targetHasAddr;
      if (have) memcpy(addr, targetAddr, 6);
      portEXIT_CRITICAL(&targetMux);
    }
    if (have) hfpSetPeer(addr, true);
  } else if (now == ESP_A2D_CONNECTION_STATE_DISCONNECTED &&
             (previous == ESP_A2D_CONNECTION_STATE_CONNECTED ||
              previous == ESP_A2D_CONNECTION_STATE_DISCONNECTING)) {
    hfpSetPeer(nullptr, false);
    lockSerial();
    Serial.println(F("+LINK:IDLE"));
    unlockSerial();
    if (suppressRelink) {
      suppressRelink = false;
      relink = false;
      relinkAttemptAt = 0;
    } else {
      uint8_t addr[6];
      if (savedPeer(addr)) {
        relink = true;
        relinkAttemptAt = 0;
        relinkNext = millis() + 2000;
        listenForRelink();
        lockSerial();
        Serial.println(F("+RELINK:ON"));
        unlockSerial();
      }
    }
  }
}

// Address of the device AT+CONN stored. The live target is used first.
bool savedPeer(uint8_t out[6]) {
  portENTER_CRITICAL(&targetMux);
  bool has = targetHasAddr;
  if (has) memcpy(out, targetAddr, 6);
  portEXIT_CRITICAL(&targetMux);
  if (has) return true;
  BridgeConfig cfg = copyConfig();
  if (!parseAddr(cfg.lastAddr.c_str(), out)) return false;
  portENTER_CRITICAL(&targetMux);
  memcpy(targetAddr, out, 6);
  targetHasAddr = true;
  if (cfg.lastTarget.length()) {
    strncpy(targetName, cfg.lastTarget.c_str(), sizeof(targetName) - 1);
    targetName[sizeof(targetName) - 1] = '\0';
  }
  portEXIT_CRITICAL(&targetMux);
  return true;
}

static int32_t micPrev = 0;
static bool micHas = false;
static uint32_t micPos = 0;
static int micUpSrc = 0;

void resetMicUp() {
  micHas = false;
  micPos = 0;
  micUpSrc = 0;
}

// Ear microphone is 8000 or 16000 Hz. The shared clocks are the music rate,
// so stretch each mic sample across the 44100 Hz frames it stands for.
void writeSharedMic(const int16_t* mono, int frames, int srcRate, int dstRate) {
  if (!i2sOn || mono == nullptr || frames <= 0 || srcRate <= 0 || dstRate <= 0) return;
  if (i2sBits != 16 || i2sChannels != 2 || i2sMutex == nullptr) return;
  if (srcRate != micUpSrc) {
    resetMicUp();
    micUpSrc = srcRate;
  }
  uint32_t step = ((uint32_t)srcRate << 16) / (uint32_t)dstRate;
  if (step == 0) step = 1;
  static int16_t out[512 * 2];
  int n = 0;
  for (int i = 0; i < frames; i++) {
    int32_t cur = mono[i];
    if (!micHas) {
      micPrev = cur;
      micHas = true;
      continue;
    }
    while (micPos < (1u << 16) && n < 512) {
      int32_t sample = micPrev +
                       (int32_t)(((int64_t)(cur - micPrev) * (int32_t)micPos) >> 16);
      if (sample > 32767) sample = 32767;
      if (sample < -32768) sample = -32768;
      out[n * 2] = (int16_t)sample;
      out[n * 2 + 1] = (int16_t)sample;
      n++;
      micPos += step;
    }
    if (micPos >= (1u << 16)) micPos -= 1u << 16;
    micPrev = cur;
    if (n >= 400) {
      if (xSemaphoreTake(i2sMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        i2s.write((uint8_t*)out, (size_t)n * 4);
        xSemaphoreGive(i2sMutex);
      }
      n = 0;
    }
  }
  if (n > 0 && xSemaphoreTake(i2sMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    i2s.write((uint8_t*)out, (size_t)n * 4);
    xSemaphoreGive(i2sMutex);
  }
}

void serviceHfpAudio() {
  static int shown = 0;
  static uint32_t nextMic = 0;
  int state = hfpState();
  if (state != shown) {
    shown = state;
    lockSerial();
    if (state == 2) {
      Serial.print(F("+HFP:AUDIO,"));
      Serial.println(hfpRate());
    } else if (state == 1) {
      Serial.println(F("+HFP:SLC"));
    } else {
      Serial.println(F("+HFP:DOWN"));
    }
    unlockSerial();
  }
  hfpPoll();
  if (!hfpScoActive()) {
    resetMicUp();
    return;
  }
  if ((int32_t)(millis() - nextMic) >= 0) {
    nextMic = millis() + 1000;
    int peak = hfpMicPeak();
    hfpClearPeak();
    lockSerial();
    Serial.print(F("+MIC:"));
    Serial.println(peak);
    unlockSerial();
  }

  // 256 bytes is only 1.5 ms at 44100 Hz. The voice frame is 7.5 ms, so that
  // short read played as a chopped thump. Take about 12 ms, which the I2S
  // read blocks for, so the voice speaker stays full.
  bool musicPulling = a2dpPullMs != 0 && (int32_t)(millis() - a2dpPullMs) < 25;
  if (!musicPulling && i2sOn && i2sBits == 16 && i2sChannels == 2 && i2sMutex &&
      xSemaphoreTake(i2sMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    static uint8_t raw[2048];
    int rate = info.sample_rate > 0 ? (int)info.sample_rate : 44100;
    size_t want = (size_t)rate * 12 / 1000 * 4;
    if (want > sizeof(raw)) want = sizeof(raw);
    want &= ~((size_t)3);
    if (want < 4) want = 4;
    size_t got = i2s.readBytes(raw, want);
    size_t whole = got & ~((size_t)3);
    if (whole) i2sRxBytes += (uint32_t)whole;
    xSemaphoreGive(i2sMutex);
    if (whole) {
      dacQueuePcm(raw, whole);
      hfpFeedSpeaker(raw, whole, rate);
    }
  }

  int16_t mono[192];
  size_t got = hfpTakeMic((uint8_t*)mono, sizeof(mono));
  int frames = (int)(got / sizeof(int16_t));
  int dst = info.sample_rate > 0 ? (int)info.sample_rate : 44100;
  if (frames > 0) writeSharedMic(mono, frames, hfpRate(), dst);
}

void replyCtrl(bool fromAt, bool ok, const __FlashStringHelper* err) {
  if (!fromAt) return;
  if (ok) atOk();
  else atErr(err);
}

void runCtrl(const CtrlCmd& cmd) {
  switch (cmd.op) {
    case OP_SCAN: {
      finishScan(true);
      if (cmd.fromAt) {
        lockSerial();
        Serial.println(F("+SCAN:START"));
        unlockSerial();
      }
      uint32_t ms = (uint32_t)cmd.a * 1000UL;
      uint32_t waitMs = ms;
      if (!beginDiscovery(ms, &waitMs)) {
        replyCtrl(cmd.fromAt, false, F("bluetooth start failed"));
        break;
      }
      scanActive = true;
      scanFromAt = cmd.fromAt != 0;
      scanDeadline = millis() + waitMs;
      scanSeen.clear();
      break;
    }
    case OP_CONNECT: {
      finishScan(true);
      ConnChoice chosen;
      ConnResult result = connectToDevice(cmd.text, &chosen);
      if (result != CONN_OK) {
        const __FlashStringHelper* msg = F("save failed");
        if (result == CONN_BAD) msg = F("bad value");
        else if (result == CONN_UNKNOWN) msg = F("unknown device");
        else if (result == CONN_BT) msg = F("bluetooth start failed");
        replyCtrl(cmd.fromAt, false, msg);
        break;
      }
      if (cmd.fromAt) {
        lockSerial();
        Serial.print(F("+CONN:"));
        if (chosen.serial) {
          Serial.print((unsigned)chosen.serial);
          Serial.print(',');
        }
        printQuoted(chosen.name);
        if (chosen.hasAddr) {
          Serial.print(',');
          printQuoted(addrText(chosen.addr));
        }
        Serial.println();
        Serial.println(F("OK"));
        unlockSerial();
      }
      break;
    }
    case OP_DISCONNECT:
      finishScan(true);
      disconnectDevice();
      replyCtrl(cmd.fromAt, true, F(""));
      break;
    case OP_FORGET:
      finishScan(true);
      forgetDevices();
      replyCtrl(cmd.fromAt, true, F(""));
      break;
    case OP_I2S: {
      int rate, channels, bits;
      lockState();
      rate = bridge.rate;
      channels = bridge.channels;
      bits = bridge.bits;
      unlockState();
      if (!setI2s((int)cmd.a, (int)cmd.b, (int)cmd.c, rate, channels, bits)) {
        replyCtrl(cmd.fromAt, false, F("i2s start failed"));
        break;
      }
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    }
    case OP_AUDIO: {
      int bclk, ws, data;
      lockState();
      bclk = bridge.bclk;
      ws = bridge.ws;
      data = bridge.data;
      unlockState();
      if (!setI2s(bclk, ws, data, (int)cmd.a, (int)cmd.b, (int)cmd.c)) {
        replyCtrl(cmd.fromAt, false, F("i2s start failed"));
        break;
      }
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    }
    case OP_VOL:
      lockState();
      bridge.volume = (int)cmd.a;
      unlockState();
      hfpSetMusicVolume((int)cmd.a);
      a2dp_source.set_volume(volumeToA2dp((int)cmd.a));
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    case OP_MICVOL:
      lockState();
      bridge.micVolume = (int)cmd.a;
      unlockState();
      hfpSetMicVolume((int)cmd.a);
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    case OP_AOUT:
      lockState();
      bridge.aout = (int)cmd.a;
      unlockState();
      dacGain = (int)cmd.a;
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    case OP_AUTOCONN:
      lockState();
      bridge.autoConn = cmd.a != 0;
      unlockState();
      a2dp_source.set_auto_reconnect(false, 5);
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    case OP_BTNAME:
      if (!textOk(cmd.text, 1, 32)) {
        replyCtrl(cmd.fromAt, false, F("bad value"));
        break;
      }
      lockState();
      bridge.btName = cmd.text;
      unlockState();
      prepareA2dp();
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    case OP_PIN:
      if (!pinOk(cmd.text)) {
        replyCtrl(cmd.fromAt, false, F("bad value"));
        break;
      }
      lockState();
      bridge.pin = cmd.text;
      unlockState();
      prepareA2dp();
      replyCtrl(cmd.fromAt, saveConfig(), F("save failed"));
      break;
    case OP_RESTORE: {
      Preferences prefs;
      if (!prefs.begin(NVS_NS, false)) {
        replyCtrl(cmd.fromAt, false, F("save failed"));
        break;
      }
      prefs.clear();
      prefs.end();
      if (cmd.fromAt) atOk();
      restartSoon();
      break;
    }
    case OP_RST:
      if (cmd.fromAt) atOk();
      restartSoon();
      break;
    case OP_VOICE:
      hfpSetVoice(cmd.a != 0);
      replyCtrl(cmd.fromAt, true, nullptr);
      break;
    case OP_LOOP:
      hfpSetLoop(cmd.a != 0);
      replyCtrl(cmd.fromAt, true, nullptr);
      break;
    default:
      break;
  }
}

void radioBoot() {
  BridgeConfig cfg = copyConfig();
  // Host allocations need a contiguous internal block. I2S takes that RAM,
  // so the host comes up first and is left running.
  bootBtOk = ensureBt();
  bootI2sOk = applyI2s(cfg.bclk, cfg.ws, cfg.data, cfg.rate, cfg.channels, cfg.bits);
  serviceLed(ESP_A2D_CONNECTION_STATE_DISCONNECTED);
  if (bootBtOk && cfg.autoConn && (cfg.lastTarget.length() || cfg.lastAddr.length())) {
    String token = cfg.lastAddr.length() ? cfg.lastAddr : cfg.lastTarget;
    connectToDevice(token, nullptr);
  }
}

void ctrlTask(void*) {
  radioBoot();
  if (bootGroup) xEventGroupSetBits(bootGroup, BOOT_RADIO_DONE);
  CtrlCmd cmd;
  for (;;) {
    // While voice chat is the only I2S reader, the read itself waits for the
    // next chunk. An extra 10 ms delay here would play the tone in pieces.
    bool voiceRead = i2sOn && hfpScoActive() &&
                     (a2dpPullMs == 0 || (int32_t)(millis() - a2dpPullMs) >= 25);
    TickType_t wait = voiceRead ? 0 : pdMS_TO_TICKS(10);
    if (xQueueReceive(ctrlQueue, &cmd, wait) == pdTRUE) runCtrl(cmd);
    serviceRadio();
    pollLink();
    serviceHfpAudio();
  }
}

void atTask(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    pollAt();
  }
}

void onSerialRx() {
  if (atTaskHandle) xTaskNotifyGive(atTaskHandle);
}

bool startAppTasks() {
  BaseType_t okAt = xTaskCreatePinnedToCore(
      atTask, "at", 8192, nullptr, 3, &atTaskHandle, CORE_APP);
  if (okAt == pdPASS) return true;
  if (atTaskHandle) {
    vTaskDelete(atTaskHandle);
    atTaskHandle = nullptr;
  }
  return false;
}

void printReady(bool i2sOk, bool btOk) {
  lockSerial();
  Serial.print(F("+READY:"));
  Serial.print(FW_NAME);
  Serial.print(' ');
  Serial.println(FW_VERSION);
  Serial.print(F("+I2S:"));
  Serial.println(i2sOk ? F("OK") : F("FAIL"));
  Serial.print(F("+BT:"));
  Serial.println(btOk ? F("OK") : F("FAIL"));
  Serial.println(F("+CORES:radio=0,at=1,dac-isr=1"));
  Serial.println(F("+DAC:GPIO25=L,GPIO26=R,8-bit"));
  Serial.print(F("+AOUT:"));
  Serial.println(bridge.aout);
  Serial.println(F("OK"));
  unlockSerial();
}

// ---------- Setup ----------
void setup() {
  loadConfig();
  Serial.begin(bridge.baud);
  while (!Serial) delay(10);
  applyLogLevel(bridge.logLevel);

  devMutex = xSemaphoreCreateMutex();
  i2sMutex = xSemaphoreCreateMutex();
  stateMutex = xSemaphoreCreateMutex();
  serialMutex = xSemaphoreCreateRecursiveMutex();
  ctrlQueue = xQueueCreate(8, sizeof(CtrlCmd));
  bootGroup = xEventGroupCreate();

  // Bring Bluetooth and I2S up on core 0 before the AT port runs.
  if (xTaskCreatePinnedToCore(ctrlTask, "radio", 12288, nullptr, 2, nullptr, CORE_RADIO) == pdPASS) {
    xEventGroupWaitBits(bootGroup, BOOT_RADIO_DONE, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));
    radioOn = true;
  } else {
    radioBoot();
  }

  // Allocate the hardware DAC timer from the setup task on Core 1. The timer
  // ISR then runs independently of the Bluetooth/I2S radio task on Core 0.
  startDacOutput(bridge.rate);

  printReady(bootI2sOk, bootBtOk);

  appOn = startAppTasks();
  if (appOn) Serial.onReceive(onSerialRx);
}

void loop() {
  serviceDacOutput();
  if (!appOn) pollAt();
  if (!radioOn) {
    CtrlCmd cmd;
    if (ctrlQueue && xQueueReceive(ctrlQueue, &cmd, 0) == pdTRUE) runCtrl(cmd);
    serviceRadio();
    pollLink();
  }
  // The loop task stays idle so its watchdog can reset. The pinned tasks do the work.
  vTaskDelay(appOn ? pdMS_TO_TICKS(10) : 1);
}
