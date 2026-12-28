#include "AudioTools.h"
#include <Preferences.h>

// ESP32-S3 I2S master for the classic ESP32 TWS bridge.
// This board makes the clocks. Wire BCLK, WS, DATA, and GND across.
// The ESP32-S3 has GPIO 0-21 and 26-48. GPIO 22, 23, 24, and 25 are not on this chip.
// Default pins: BCLK 14, WS 15, DATA 16, 44100 Hz, stereo, 16-bit.
// Connect S3 GPIO 16 to classic ESP32 GPIO 22. BCLK and WS use the same numbers on both boards.
//
// Open the serial monitor at 115200 8N1. End each command with Enter.
// Commands are not case-sensitive. Values are case-sensitive. Quote a value
// that contains spaces. Query with AT+CMD? and set with AT+CMD=<value>.
// Replies are OK, or +ERR:<reason> and ERROR.
//
// Commands this board accepts
//   AT                         Ping. Replies OK.
//   ATE0                       Turn command echo off. Saved.
//   ATE1                       Turn command echo on. Saved.
//   ATI                        Firmware name and version. Same as AT+GMR.
//   AT+GMR                     Firmware name and version.
//   AT+RST                     Restart this board.
//   AT+HELP                    Print every command, including the bridge list.
//   AT+STATUS?                 Pins, audio format, tone, amplitude, and whether
//                              the clocks are running.
//   AT+I2S?                    BCLK, WS, and DATA pins.
//   AT+I2S=14,15,16            Move the I2S pins and start the clocks again.
//                              GPIO 0, 3, 19, 20, 22-25, 26-32, 43-46 are rejected.
//   AT+AUDIO?                  Sample rate, channels, bits.
//   AT+AUDIO=44100,2,16        Rate, channels (1 or 2), bits (16 or 32).
//                              Rates: 8000, 11025, 16000, 22050, 32000, 44100,
//                              48000, 96000. The bridge must use the same format.
//   AT+TONE?                   Test-tone frequency in hertz.
//   AT+TONE=440                Sine frequency, 20-20000. 0 keeps the clocks and
//                              sends silence.
//   AT+AMP?                    Tone level, 0-100.
//   AT+AMP=50                  Tone level. 100 is full scale.
//   AT+START                   Start the I2S clocks and the tone.
//   AT+STOP                    Stop the I2S clocks.
//   AT+BAUD?                   Serial baud.
//   AT+BAUD=115200             Reply at the old baud, then switch.
//                              9600, 19200, 38400, 57600, 115200, 230400,
//                              460800, 921600.
//   AT+RESTORE                 Erase saved settings and restart.
//
// Commands for the classic ESP32 bridge. Send these on that board's USB
// serial, not on this one. This master only feeds I2S.
//   AT                         Ping.
//   ATE0 / ATE1                Echo off or on.
//   ATI / AT+GMR               Bridge firmware name and version.
//   AT+RST                     Restart the bridge.
//   AT+HELP                    Bridge command list.
//   AT+STATUS?                 Link, LED, target, I2S, audio, volume, baud.
//   AT+SCAN                    Pairing inquiry, then a general inquiry if no
//                              device answered. Default is about 10 seconds
//                              for each. AT+SCAN=5 asks for 5 seconds (1-30).
//   AT+DEVS?                   Last scan. Each line is +DEV:<serial>,"name","address".
//   AT+CONN=<serial>           Connect by the scan serial and save that device.
//   AT+CONN=<name>             Connect by Bluetooth name. Quotes are optional.
//   AT+CONN=<address>          Connect by aa:bb:cc:dd:ee:ff.
//   AT+CONN?                   Saved name, saved address, and the live link.
//   AT+DISC                    Disconnect. The saved device is kept.
//   AT+FORGET                  Disconnect, clear bonds, and clear the saved device.
//   AT+I2S=14,15,22            Bridge I2S pins. BCLK 14 and WS 15 match this
//                              master. Bridge DATA stays GPIO 22 and takes the
//                              wire from this board's GPIO 16.
//   AT+AUDIO=44100,2,16        Bridge audio format. Must match this master.
//   AT+VOL=80                  Playback volume, 0-100.
//   AT+VOICE=1                 Hold voice chat for the whole link. AT+VOICE=0
//                              returns the earbud speaker to the music bridge.
//                              AT+CALL is the same command.
//   AT+LOOP=1                  Play the earbud microphone back into the earbud.
//   AT+AUTOCONN=1              After a restart, page the saved earbuds again.
//   AT+AUTOCONN=0              Stay idle after a restart.
//   AT+BTNAME=ESP32-TWS-Bridge Local Bluetooth name, used on the next start.
//   AT+PIN=1234                Legacy pairing PIN, 4-16 digits.
//   AT+BAUD=115200             Bridge serial baud.
//   AT+LOG=3                   Bridge log level 0-3 (debug, info, warning, error).
//   AT+RESTORE                 Erase bridge settings and restart.
//   A connect prints +LINK:CONNECTED,"name". A drop prints +LINK:IDLE.
//   GPIO 2 on the bridge blinks during a scan or a connect, and stays lit while the link is up.

static const char* FW_NAME = "S3-I2S-Master";
static const char* FW_VERSION = "1.0.2";
static const char* NVS_NS = "s3master";

int bclk = 14;
int ws = 15;
int dataPin = 16;
int rate = 44100;
int channels = 2;
int bits = 16;
int toneHz = 440;
int ampPercent = 50;
uint32_t baud = 115200;
bool echoOn = true;
bool running = true;
bool i2sOn = false;

AudioInfo info(44100, 2, 16);
I2SStream i2s;
SineWaveGenerator<int16_t> sine16(16384);
SineWaveGenerator<int32_t> sine32(1073741824);

char atLine[160];
uint16_t atLen = 0;
bool atOverflow = false;

bool gpioOk(int pin) {
  if (pin < 0 || pin > 48) return false;
  if (pin == 0 || pin == 3 || pin == 45 || pin == 46) return false;  // strapping
  if (pin == 19 || pin == 20) return false;                          // USB
  if (pin >= 22 && pin <= 25) return false;                          // not on ESP32-S3
  if (pin >= 26 && pin <= 32) return false;                          // flash / PSRAM
  if (pin == 43 || pin == 44) return false;                          // UART0
  return true;
}

bool rateOk(int value) {
  switch (value) {
    case 8000: case 11025: case 16000: case 22050:
    case 32000: case 44100: case 48000: case 96000:
      return true;
    default:
      return false;
  }
}

bool baudOk(uint32_t value) {
  switch (value) {
    case 9600: case 19200: case 38400: case 57600:
    case 115200: case 230400: case 460800: case 921600:
      return true;
    default:
      return false;
  }
}

void atOk() {
  Serial.println(F("OK"));
}

void atErr(const __FlashStringHelper* msg) {
  Serial.print(F("+ERR:"));
  Serial.println(msg);
  Serial.println(F("ERROR"));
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

void loadConfig() {
  Preferences prefs;
  if (!prefs.begin(NVS_NS, true)) return;
  bclk = prefs.getInt("bclk", bclk);
  ws = prefs.getInt("ws", ws);
  dataPin = prefs.getInt("din", dataPin);
  rate = prefs.getInt("rate", rate);
  channels = prefs.getInt("ch", channels);
  bits = prefs.getInt("bits", bits);
  toneHz = prefs.getInt("tone", toneHz);
  ampPercent = prefs.getInt("amp", ampPercent);
  baud = prefs.getUInt("baud", baud);
  echoOn = prefs.getBool("echo", echoOn);
  prefs.end();
  if (!gpioOk(bclk) || !gpioOk(ws) || !gpioOk(dataPin) ||
      bclk == ws || bclk == dataPin || ws == dataPin) {
    bclk = 14;
    ws = 15;
    dataPin = 16;
  }
  if (!rateOk(rate)) rate = 44100;
  if (channels != 1 && channels != 2) channels = 2;
  if (bits != 16 && bits != 32) bits = 16;
  if (toneHz != 0 && (toneHz < 20 || toneHz > 20000)) toneHz = 440;
  if (ampPercent < 0 || ampPercent > 100) ampPercent = 50;
  if (!baudOk(baud)) baud = 115200;
}

bool saveConfig() {
  Preferences prefs;
  if (!prefs.begin(NVS_NS, false)) return false;
  prefs.putInt("bclk", bclk);
  prefs.putInt("ws", ws);
  prefs.putInt("din", dataPin);
  prefs.putInt("rate", rate);
  prefs.putInt("ch", channels);
  prefs.putInt("bits", bits);
  prefs.putInt("tone", toneHz);
  prefs.putInt("amp", ampPercent);
  prefs.putUInt("baud", baud);
  prefs.putBool("echo", echoOn);
  prefs.end();
  return true;
}

void applyTone() {
  float hz = toneHz > 0 ? (float)toneHz : 440.0f;
  if (bits == 32) {
    float amp = 0;
    if (toneHz > 0) amp = (float)((int64_t)ampPercent * 2147483647LL / 100);
    sine32.setFrequency(hz);
    sine32.setAmplitude(amp);
  } else {
    float amp = 0;
    if (toneHz > 0) amp = (float)(ampPercent * 32767 / 100);
    sine16.setFrequency(hz);
    sine16.setAmplitude(amp);
  }
}

bool applyI2s() {
  if (i2sOn) {
    i2s.end();
    i2sOn = false;
  }
  auto cfg = i2s.defaultConfig(TX_MODE);
  cfg.pin_bck = bclk;
  cfg.pin_ws = ws;
  cfg.pin_data = dataPin;
  cfg.sample_rate = rate;
  cfg.channels = channels;
  cfg.bits_per_sample = bits;
  cfg.is_master = true;
  cfg.i2s_format = I2S_STD_FORMAT;
  info.sample_rate = rate;
  info.channels = channels;
  info.bits_per_sample = bits;
  i2sOn = i2s.begin(cfg);
  if (!i2sOn) return false;
  if (bits == 32) sine32.begin(info, toneHz > 0 ? toneHz : 440);
  else sine16.begin(info, toneHz > 0 ? toneHz : 440);
  applyTone();
  return true;
}

void printHelp() {
  Serial.println(F("+HELP:S3-I2S-Master"));
  Serial.println(F("+HELP:AT"));
  Serial.println(F("+HELP:ATE0 | ATE1"));
  Serial.println(F("+HELP:ATI | AT+GMR"));
  Serial.println(F("+HELP:AT+RST"));
  Serial.println(F("+HELP:AT+HELP"));
  Serial.println(F("+HELP:AT+STATUS?"));
  Serial.println(F("+HELP:AT+I2S=<bclk>,<ws>,<data> | AT+I2S?"));
  Serial.println(F("+HELP:AT+AUDIO=<rate>,<channels>,<bits> | AT+AUDIO?"));
  Serial.println(F("+HELP:AT+TONE=<0|20-20000> | AT+TONE?"));
  Serial.println(F("+HELP:AT+AMP=<0-100> | AT+AMP?"));
  Serial.println(F("+HELP:AT+START"));
  Serial.println(F("+HELP:AT+STOP"));
  Serial.println(F("+HELP:AT+BAUD=<rate> | AT+BAUD?"));
  Serial.println(F("+HELP:AT+RESTORE"));
  Serial.println(F("+HELP:BRIDGE classic ESP32 serial, not this board"));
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
  Serial.println(F("+HELP:AT+VOICE=<0|1> | AT+VOICE?"));
  Serial.println(F("+HELP:AT+LOOP=<0|1> | AT+LOOP?"));
  Serial.println(F("+HELP:AT+AUTOCONN=<0|1> | AT+AUTOCONN?"));
  Serial.println(F("+HELP:AT+BTNAME=<name> | AT+BTNAME?"));
  Serial.println(F("+HELP:AT+PIN=<4-16 digits> | AT+PIN?"));
  Serial.println(F("+HELP:AT+BAUD=<rate> | AT+BAUD?"));
  Serial.println(F("+HELP:AT+LOG=<0-3> | AT+LOG?"));
  Serial.println(F("+HELP:AT+RESTORE"));
  Serial.println(F("OK"));
}

void printStatus() {
  Serial.print(F("+I2S:"));
  Serial.print(bclk);
  Serial.print(',');
  Serial.print(ws);
  Serial.print(',');
  Serial.println(dataPin);
  Serial.print(F("+AUDIO:"));
  Serial.print(rate);
  Serial.print(',');
  Serial.print(channels);
  Serial.print(',');
  Serial.println(bits);
  Serial.print(F("+TONE:"));
  Serial.println(toneHz);
  Serial.print(F("+AMP:"));
  Serial.println(ampPercent);
  Serial.print(F("+RUN:"));
  Serial.println(running && i2sOn ? 1 : 0);
  Serial.print(F("+BAUD:"));
  Serial.println(baud);
  Serial.print(F("+ECHO:"));
  Serial.println(echoOn ? 1 : 0);
  Serial.println(F("OK"));
}

void printReady() {
  Serial.print(F("+READY:"));
  Serial.print(FW_NAME);
  Serial.print(' ');
  Serial.println(FW_VERSION);
  Serial.print(F("+I2S:"));
  Serial.println(i2sOn ? F("OK") : F("FAIL"));
  printStatus();
}

void handleAt(const char* lineIn) {
  String raw(lineIn);
  raw.trim();
  if (!raw.length()) return;
  if (echoOn) Serial.println(raw);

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
    Serial.print(F("+GMR:"));
    Serial.print(FW_NAME);
    Serial.print(' ');
    Serial.println(FW_VERSION);
    Serial.println(F("OK"));
    return;
  }
  if (cmd == "ATE0" || cmd == "ATE1") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    echoOn = (cmd == "ATE1");
    if (!saveConfig()) { atErr(F("save failed")); return; }
    atOk();
    return;
  }
  if (cmd == "ATZ" || cmd == "AT+RST") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    Serial.println(F("OK"));
    Serial.flush();
    delay(50);
    ESP.restart();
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
  if (cmd == "AT+I2S") {
    if (!hasArg) {
      Serial.print(F("+I2S:"));
      Serial.print(bclk);
      Serial.print(',');
      Serial.print(ws);
      Serial.print(',');
      Serial.println(dataPin);
      Serial.println(F("OK"));
      return;
    }
    String a, b, c;
    long pb, pw, pd;
    if (!split3(arg, a, b, c) || !parseI32(a, pb) || !parseI32(b, pw) || !parseI32(c, pd)) {
      atErr(F("bad value"));
      return;
    }
    if (!gpioOk((int)pb) || !gpioOk((int)pw) || !gpioOk((int)pd) ||
        pb == pw || pb == pd || pw == pd) {
      atErr(F("bad gpio"));
      return;
    }
    int ob = bclk, ow = ws, od = dataPin;
    bclk = (int)pb;
    ws = (int)pw;
    dataPin = (int)pd;
    if (running && !applyI2s()) {
      bclk = ob;
      ws = ow;
      dataPin = od;
      applyI2s();
      atErr(F("i2s start failed"));
      return;
    }
    if (!saveConfig()) { atErr(F("save failed")); return; }
    atOk();
    return;
  }
  if (cmd == "AT+AUDIO") {
    if (!hasArg) {
      Serial.print(F("+AUDIO:"));
      Serial.print(rate);
      Serial.print(',');
      Serial.print(channels);
      Serial.print(',');
      Serial.println(bits);
      Serial.println(F("OK"));
      return;
    }
    String a, b, c;
    long pr, pc, pbits;
    if (!split3(arg, a, b, c) || !parseI32(a, pr) || !parseI32(b, pc) || !parseI32(c, pbits)) {
      atErr(F("bad value"));
      return;
    }
    if (!rateOk((int)pr) || (pc != 1 && pc != 2) || (pbits != 16 && pbits != 32)) {
      atErr(F("bad value"));
      return;
    }
    int orate = rate, och = channels, obits = bits;
    rate = (int)pr;
    channels = (int)pc;
    bits = (int)pbits;
    if (running && !applyI2s()) {
      rate = orate;
      channels = och;
      bits = obits;
      applyI2s();
      atErr(F("i2s start failed"));
      return;
    }
    if (!saveConfig()) { atErr(F("save failed")); return; }
    atOk();
    return;
  }
  if (cmd == "AT+TONE") {
    if (!hasArg) {
      Serial.print(F("+TONE:"));
      Serial.println(toneHz);
      Serial.println(F("OK"));
      return;
    }
    long hz = 0;
    if (!parseI32(arg, hz) || (hz != 0 && (hz < 20 || hz > 20000))) {
      atErr(F("bad value"));
      return;
    }
    toneHz = (int)hz;
    if (i2sOn) applyTone();
    if (!saveConfig()) { atErr(F("save failed")); return; }
    atOk();
    return;
  }
  if (cmd == "AT+AMP") {
    if (!hasArg) {
      Serial.print(F("+AMP:"));
      Serial.println(ampPercent);
      Serial.println(F("OK"));
      return;
    }
    long amp = 0;
    if (!parseI32(arg, amp) || amp < 0 || amp > 100) { atErr(F("bad value")); return; }
    ampPercent = (int)amp;
    if (i2sOn) applyTone();
    if (!saveConfig()) { atErr(F("save failed")); return; }
    atOk();
    return;
  }
  if (cmd == "AT+START") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    running = true;
    if (!applyI2s()) { atErr(F("i2s start failed")); return; }
    atOk();
    return;
  }
  if (cmd == "AT+STOP") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    running = false;
    if (i2sOn) {
      i2s.end();
      i2sOn = false;
    }
    atOk();
    return;
  }
  if (cmd == "AT+BAUD") {
    if (!hasArg) {
      Serial.print(F("+BAUD:"));
      Serial.println(baud);
      Serial.println(F("OK"));
      return;
    }
    long next = 0;
    if (!parseI32(arg, next) || !baudOk((uint32_t)next)) { atErr(F("bad value")); return; }
    baud = (uint32_t)next;
    if (!saveConfig()) { atErr(F("save failed")); return; }
    Serial.println(F("OK"));
    Serial.flush();
    delay(20);
    Serial.end();
    delay(20);
    Serial.begin(baud);
    return;
  }
  if (cmd == "AT+RESTORE" || cmd == "AT&F") {
    if (hasArg || query) { atErr(F("bad syntax")); return; }
    Preferences prefs;
    if (!prefs.begin(NVS_NS, false)) { atErr(F("save failed")); return; }
    prefs.clear();
    prefs.end();
    Serial.println(F("OK"));
    Serial.flush();
    delay(50);
    ESP.restart();
    return;
  }
  atErr(F("unknown command"));
}

void pollAt() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (atOverflow) atErr(F("line too long"));
      else if (atLen > 0) {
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

void setup() {
  loadConfig();
  Serial.begin(baud);
  uint32_t wait = millis();
  while (!Serial && (int32_t)(millis() - wait) < 2000) delay(10);
  if (running) applyI2s();
  printReady();
}

void writeTone() {
  uint8_t pcm[256];
  int frame = (bits / 8) * channels;
  if (frame <= 0) return;
  size_t n = sizeof(pcm) - (sizeof(pcm) % (size_t)frame);
  size_t got = (bits == 32) ? sine32.readBytes(pcm, n) : sine16.readBytes(pcm, n);
  if (got) i2s.write(pcm, got);
}

void loop() {
  pollAt();
  if (!running || !i2sOn) return;
  writeTone();
}
