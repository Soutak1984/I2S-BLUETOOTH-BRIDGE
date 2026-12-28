#include "AudioTools.h"
#include "USBCDC.h"
#include <soc/rtc_cntl_reg.h>
#include <string.h>

// ESP32-S3 microphone echo for the classic ESP32 TWS bridge.
// Board: ESP32S3 Dev Module. USB CDC On Boot: Enabled. Monitor: 115200.
// No Bluetooth. The echo starts as soon as the board boots.
//
// BCLK and WS are the same music wires. Only the microphone data is extra.
// On the classic ESP32 send AT+VOICE=1 so the microphone samples flow.
//
//   BCLK GPIO 14 <-> classic ESP32 GPIO 14
//   WS   GPIO 15 <-> classic ESP32 GPIO 15
//   Music DATA GPIO 16 -> classic ESP32 GPIO 22
//   Mic DATA   GPIO 17 <- classic ESP32 GPIO 27
//   GND              <-> GND
//
// This board makes the 44100 Hz clocks for both directions. The bridge
// stretches the earbud microphone onto those clocks.
// AT+MIC=0..100 sets the microphone gain. AT+SPK=0..100 sets the speaker gain.
// 100 is full, the same level as before. 0 is silent. + and - step the speaker.
// A good boot prints +READY:S3-Mic-Echo 1.6 and +I2S:OK.
// +RX climbs while microphone samples are arriving. +MIC is their loudness.
// Listen with the USB cable unplugged. That is when the echo keeps running.

static const int BCLK = 14;
static const int WS = 15;
static const int MUSIC_DOUT = 16;
static const int MIC_DIN = 17;
// One copy block is one DMA buffer. 128 stereo frames is about 2.9 ms.
static const int FRAMES = 128;
// Two one-poles near 6 kHz at 44100 Hz. Q15 alpha = 1 - exp(-2*pi*6000/44100).
static const int SMOOTH = 18831;
// Two one-pole high-passes near 100 Hz. Q15 R = exp(-2*pi*100/44100).
static const int HP_R = 32305;

I2SStream i2s;
bool i2sOn = false;
volatile int micGain = 100;
volatile int spkGain = 100;
uint32_t txBytes = 0;
uint32_t rxBytes = 0;
int micPeak = 0;
uint32_t nextPrint = 0;
int32_t hpX1 = 0;
int32_t hpY1 = 0;
int32_t hpX2 = 0;
int32_t hpY2 = 0;
int32_t lp1 = 0;
int32_t lp2 = 0;
int32_t held = 0;
int32_t env = 0;
int gap = 0;
int16_t hold = 0;
// 0: samples already line up. 1: left slot is one bit late. 2: right slot is one bit early.
int alignMode = 0;

int32_t clip16(int32_t sample) {
  if (sample > 32767) return 32767;
  if (sample < -32768) return -32768;
  return sample;
}

// 100 keeps the sample. 0 silences it. The speaker top still bends, because a
// hard clip slams the earbud driver into the frame.
int32_t scale100(int32_t sample, int pct) {
  if (pct >= 100) return sample;
  if (pct <= 0) return 0;
  return (int32_t)(((int64_t)sample * pct) / 100);
}

int32_t applySpeaker(int32_t sample, int pct) {
  int32_t y = scale100(sample, pct);
  if (y > 26000) y = 26000 + (y - 26000) / 8;
  if (y < -26000) y = -26000 + (y + 26000) / 8;
  return clip16(y);
}

// Rumble and a stuck offset push the tiny driver into its frame.
int32_t highpass(int32_t x) {
  int32_t y = x - hpX1 + (int32_t)(((int64_t)HP_R * hpY1) >> 15);
  hpX1 = x;
  y = clip16(y);
  hpY1 = y;
  int32_t z = y - hpX2 + (int32_t)(((int64_t)HP_R * hpY2) >> 15);
  hpX2 = y;
  z = clip16(z);
  hpY2 = z;
  return z;
}

// The bridge writes the same sample on both slots. A one-bit clock slip
// rotates that sample and the earbud buzzes for as long as the voice lasts.
uint16_t rotl16(uint16_t v) { return (uint16_t)((v << 1) | (v >> 15)); }
uint16_t rotr16(uint16_t v) { return (uint16_t)((v >> 1) | (v << 15)); }

int32_t alignedAt(int16_t left, int16_t right, int mode) {
  if (mode == 1) return (int16_t)rotr16((uint16_t)left);
  if (mode == 2) return (int16_t)rotl16((uint16_t)right);
  return left;
}

int alignScore(const int16_t* buf, int frames, int mode) {
  int score = 0;
  int32_t prev = 0;
  for (int i = 0; i < frames; i++) {
    int32_t s = alignedAt(buf[i * 2], buf[i * 2 + 1], mode);
    if (i > 0) {
      int d = (int)(s - prev);
      if (d < 0) d = -d;
      score += d;
    }
    prev = s;
  }
  return score;
}

void chooseAlign(const int16_t* buf, int frames) {
  if (frames < 16) return;
  int base = alignScore(buf, frames, alignMode);
  int best = alignMode;
  int bestScore = base;
  for (int mode = 0; mode < 3; mode++) {
    if (mode == alignMode) continue;
    int score = alignScore(buf, frames, mode);
    if (score < bestScore && score < base - (base >> 2) - 200) {
      best = mode;
      bestScore = score;
    }
  }
  alignMode = best;
}

// A run of exact zeros while the voice was loud is a hole. Glide across it.
// A step down to zero is what knocks the driver against the frame.
int32_t declick(int32_t x) {
  int mag = x >= 0 ? x : -x;
  if (mag > env) env = mag;
  else env -= env >> 11;
  if (mag > 12) {
    held = x;
    gap = 0;
    return x;
  }
  if (env > 400 && gap < 600) {
    gap++;
    held -= held >> 7;
    return held;
  }
  held = 0;
  return x;
}

// Round the grain that rides on the stretched microphone. Two one-poles,
// so there is no resonance to ring.
int32_t smooth(int32_t sample) {
  lp1 += (int32_t)(((int64_t)(sample - lp1) * SMOOTH) >> 15);
  lp2 += (int32_t)(((int64_t)(lp1 - lp2) * SMOOTH) >> 15);
  return clip16(lp2);
}

void clearDc() {
  hpX1 = 0;
  hpY1 = 0;
  hpX2 = 0;
  hpY2 = 0;
  lp1 = 0;
  lp2 = 0;
  held = 0;
  env = 0;
  gap = 0;
  hold = 0;
  alignMode = 0;
}

bool startBus() {
  auto cfg = i2s.defaultConfig(RXTX_MODE);
  cfg.port_no = 0;
  cfg.pin_bck = BCLK;
  cfg.pin_ws = WS;
  cfg.pin_data = MUSIC_DOUT;
  cfg.pin_data_rx = MIC_DIN;
  cfg.pin_mck = -1;
  cfg.sample_rate = 44100;
  cfg.channels = 2;
  cfg.bits_per_sample = 16;
  cfg.is_master = true;
  cfg.i2s_format = I2S_STD_FORMAT;
  // The copy block and the DMA buffer are the same length. An empty moment
  // repeats the last block. A cleared buffer would be a click on each gap.
  cfg.buffer_count = 8;
  cfg.buffer_size = FRAMES;
  cfg.auto_clear = false;
  i2sOn = i2s.begin(cfg);
  if (!i2sOn) return false;
  I2SDriver* drv = static_cast<I2SDriver*>(i2s.driver());
  // A short speaker wait. The microphone read must not wait at all yet, so
  // the samples that piled up during startup can be thrown away. Writing that
  // pile back is what makes writeBytes fail.
  drv->setWaitTimeWriteMs(20);
  drv->setWaitTimeReadMs(0);
  int16_t silence[FRAMES * 2];
  memset(silence, 0, sizeof(silence));
  for (int i = 0; i < 4; i++) i2s.write((uint8_t*)silence, sizeof(silence));
  uint8_t dump[256];
  for (int i = 0; i < 40; i++) {
    if (i2s.readBytes(dump, sizeof(dump)) == 0) break;
  }
  // One block is 2.9 ms. 20 ms is long enough to collect a full block, and
  // short enough that a real gap is filled before the queued audio runs out.
  drv->setWaitTimeReadMs(20);
  clearDc();
  return true;
}

// Keep writing until the whole block is accepted. A dropped tail is a click.
void writeBlock(const uint8_t* data, size_t len) {
  size_t sent = 0;
  int stalls = 0;
  while (sent < len && stalls < 4) {
    size_t n = i2s.write(data + sent, len - sent);
    if (n == 0) {
      stalls++;
      continue;
    }
    sent += n;
    stalls = 0;
  }
  txBytes += (uint32_t)sent;
}

void echoOnce() {
  int16_t buf[FRAMES * 2];
  const size_t need = sizeof(buf);
  size_t got = i2s.readBytes((uint8_t*)buf, need);
  got &= ~((size_t)3);
  rxBytes += (uint32_t)got;
  int frames = (int)(got / 4);
  chooseAlign(buf, frames);
  int mic = micGain;
  int spk = spkGain;
  for (int i = 0; i < frames; i++) {
    int32_t mono = alignedAt(buf[i * 2], buf[i * 2 + 1], alignMode);
    mono = scale100(declick(mono), mic);
    int magIn = mono >= 0 ? (int)mono : (int)-mono;
    if (magIn > micPeak) micPeak = magIn;
    mono = applySpeaker(smooth(highpass(mono)), spk);
    hold = (int16_t)mono;
    buf[i * 2] = hold;
    buf[i * 2 + 1] = hold;
  }
  // The samples that did not arrive stay at the last good value. A run of
  // zeros in that gap is the rattle.
  for (int i = frames; i < FRAMES; i++) {
    buf[i * 2] = hold;
    buf[i * 2 + 1] = hold;
  }
  writeBlock((uint8_t*)buf, need);
}

char atLine[48];
uint8_t atLen = 0;
bool atOverflow = false;

void replyMic() {
  Serial.print(F("+MICGAIN:"));
  Serial.println(micGain);
  Serial.println(F("OK"));
}

void replySpk() {
  Serial.print(F("+SPK:"));
  Serial.println(spkGain);
  Serial.println(F("OK"));
}

void nudgeSpeaker(int step) {
  int n = spkGain + step;
  if (n > 100) n = 100;
  if (n < 0) n = 0;
  spkGain = n;
  Serial.print(F("+SPK:"));
  Serial.println(spkGain);
}

bool parse100(const char* s, int& out) {
  if (s == nullptr || *s == '\0') return false;
  int v = 0;
  for (const char* p = s; *p; p++) {
    if (*p < '0' || *p > '9') return false;
    v = v * 10 + (*p - '0');
    if (v > 100) return false;
  }
  out = v;
  return true;
}

void handleLine(char* line) {
  while (*line == ' ') line++;
  char cmd[32];
  char arg[16];
  arg[0] = '\0';
  bool hasArg = false;
  int n = 0;
  char* p = line;
  while (*p && *p != '=' && n < (int)sizeof(cmd) - 1) {
    char c = *p++;
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    cmd[n++] = c;
  }
  cmd[n] = '\0';
  if (*p == '=') {
    hasArg = true;
    p++;
    int a = 0;
    while (*p == ' ') p++;
    while (*p && a < (int)sizeof(arg) - 1) arg[a++] = *p++;
    arg[a] = '\0';
  }
  bool query = false;
  if (n > 0 && cmd[n - 1] == '?') {
    query = true;
    cmd[n - 1] = '\0';
  }
  if (hasArg && query) {
    Serial.println(F("+ERR:bad syntax"));
    return;
  }
  bool micCmd = strcmp(cmd, "AT+MIC") == 0 || strcmp(cmd, "AT+MICGAIN") == 0;
  bool spkCmd = strcmp(cmd, "AT+SPK") == 0 || strcmp(cmd, "AT+SPEAKER") == 0;
  if (strcmp(cmd, "AT") == 0) {
    if (hasArg || query) Serial.println(F("+ERR:bad syntax"));
    else Serial.println(F("OK"));
    return;
  }
  if (strcmp(cmd, "AT+HELP") == 0) {
    Serial.println(F("+HELP:AT+MIC=<0-100> | AT+MIC?"));
    Serial.println(F("+HELP:AT+SPK=<0-100> | AT+SPK?"));
    Serial.println(F("OK"));
    return;
  }
  if (micCmd) {
    if (!hasArg) {
      replyMic();
      return;
    }
    int v = 0;
    if (!parse100(arg, v)) {
      Serial.println(F("+ERR:bad value"));
      return;
    }
    micGain = v;
    replyMic();
    return;
  }
  if (spkCmd) {
    if (!hasArg) {
      replySpk();
      return;
    }
    int v = 0;
    if (!parse100(arg, v)) {
      Serial.println(F("+ERR:bad value"));
      return;
    }
    spkGain = v;
    replySpk();
    return;
  }
  Serial.println(F("+ERR:unknown command"));
}

void pollKeys() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (atOverflow) Serial.println(F("+ERR:line too long"));
      else if (atLen > 0) {
        atLine[atLen] = '\0';
        handleLine(atLine);
      }
      atLen = 0;
      atOverflow = false;
      continue;
    }
    // A lone + or - still nudges the speaker. Inside AT+MIC the + is a command.
    if (atLen == 0 && (c == '+' || c == '-')) {
      nudgeSpeaker(c == '+' ? 5 : -5);
      continue;
    }
    if (atLen < sizeof(atLine) - 1) atLine[atLen++] = c;
    else atOverflow = true;
  }
}

void echoTask(void*) {
  while (true) {
    if (i2sOn) echoOnce();
    else vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  // Closing the USB serial monitor resets the USB block. That reset also
  // drops the I2S pins, so the clocks stop and the echo dies. These two bits
  // keep the pins. The native USB port must not reboot into the bootloader
  // when the monitor sends 1200 baud as it closes.
  SET_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG,
                    RTC_CNTL_USB_RESET_DISABLE | RTC_CNTL_IO_MUX_RESET_DISABLE);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  // USBSerial exists only for USB-OTG (TinyUSB). Hardware CDC has no such object.
#if !ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  USBSerial.enableReboot(false);
#endif
  // Library write errors print a long line and then flush the USB port.
  AudioToolsLogger.begin(Serial, static_cast<AudioToolsLogLevel>(4));

  Serial.println(F("+READY:S3-Mic-Echo 1.6"));
  Serial.println(F("+USB:HOLD"));
  Serial.println(F("+I2S:14,15,16,17,44100"));
  Serial.println(startBus() ? F("+I2S:OK") : F("+I2S:FAIL"));
  Serial.println(F("+MICGAIN:100"));
  Serial.println(F("+SPK:100"));
  Serial.println(F("+AT:AT+MIC=0..100 AT+SPK=0..100"));
  Serial.println(F("+ and - step the speaker"));
  nextPrint = millis() + 1000;
  // The echo does not run in loop(). loop() is where USB printing happens,
  // and that print must not be able to stop the clocks.
  xTaskCreatePinnedToCore(echoTask, "echo", 8192, nullptr, 5, nullptr, 0);
}

void loop() {
  pollKeys();
  if ((int32_t)(millis() - nextPrint) < 0) {
    delay(20);
    return;
  }
  nextPrint = millis() + 1000;
  Serial.print(F("+RX:"));
  Serial.print(rxBytes);
  Serial.print(F(" +MIC:"));
  Serial.print(micPeak);
  Serial.print(F(" +TX:"));
  Serial.print(txBytes);
  Serial.print(F(" +AL:"));
  Serial.println(alignMode);
  micPeak = 0;
}
