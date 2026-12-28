#include "AudioTools.h"

// ESP32-S3 tone sender for the classic ESP32 TWS bridge.
// Board: ESP32S3 Dev Module. USB CDC On Boot: Enabled. Monitor: 115200.
// No Bluetooth and no AT commands. The tone starts as soon as the board boots.
//
// 440 Hz, 44100 Hz, stereo, 16-bit, I2S master. Wire:
//   BCLK GPIO 14 -> classic ESP32 GPIO 14
//   WS   GPIO 15 -> classic ESP32 GPIO 15
//   DATA GPIO 16 -> classic ESP32 GPIO 22
//   GND          -> GND
//
// A good boot prints +READY:S3-Tone, +I2S:OK, then +TX:<bytes> once a second.
// The byte count rises while the clocks and the tone are leaving this board.

static const int BCLK = 14;
static const int WS = 15;
static const int DOUT = 16;
static const int TONE_HZ = 440;

I2SStream i2s;
SineWaveGenerator<int16_t> sine(22000);
AudioInfo info(44100, 2, 16);

bool i2sOn = false;
uint32_t txBytes = 0;
uint32_t nextPrint = 0;

void setup() {
  Serial.begin(115200);
  uint32_t wait = millis();
  while (!Serial && (int32_t)(millis() - wait) < 2000) delay(10);
  AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Error);

  Serial.println(F("+READY:S3-Tone"));
  Serial.println(F("+TONE:14,15,16,440,44100,2,16"));

  auto cfg = i2s.defaultConfig(TX_MODE);
  cfg.port_no = 0;
  cfg.pin_bck = BCLK;
  cfg.pin_ws = WS;
  cfg.pin_data = DOUT;
  cfg.pin_mck = -1;
  cfg.sample_rate = 44100;
  cfg.channels = 2;
  cfg.bits_per_sample = 16;
  cfg.is_master = true;
  cfg.i2s_format = I2S_STD_FORMAT;
  i2sOn = i2s.begin(cfg);
  Serial.println(i2sOn ? F("+I2S:OK") : F("+I2S:FAIL"));
  if (!i2sOn) return;

  sine.begin(info, TONE_HZ);
  static_cast<I2SDriver*>(i2s.driver())->setWaitTimeWriteMs(20);
  nextPrint = millis() + 1000;
}

void loop() {
  if (!i2sOn) {
    delay(200);
    return;
  }

  uint8_t pcm[256];
  size_t got = sine.readBytes(pcm, sizeof(pcm));
  if (got) txBytes += i2s.write(pcm, got);

  if ((int32_t)(millis() - nextPrint) < 0) return;
  nextPrint = millis() + 1000;
  Serial.print(F("+TX:"));
  Serial.println(txBytes);
}
