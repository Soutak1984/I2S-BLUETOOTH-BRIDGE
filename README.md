# ESP32 TWS Bridge (Classic ESP32 + ESP32-S3)

Bluetooth A2DP source on a classic ESP32 that receives audio over I2S from an ESP32-S3 and streams it to any TWS earbuds or Bluetooth speaker. Scan, connect, and forget run from serial AT commands.

## Required Libraries (install via Library Manager)

1. Open Arduino IDE → Sketch → Include Library → Manage Libraries...
2. Search and install:
   - **ESP32-A2DP** by Phil Schatzmann
   - **Arduino Audio Tools** by Phil Schatzmann

## Hardware

| Signal | Classic ESP32 | ESP32-S3 |
|---|---|---|
| Music BCLK | GPIO 14 | GPIO 14 |
| Music WS (LRCLK) | GPIO 15 | GPIO 15 |
| Music DATA | GPIO 22, input | GPIO 16, output |
| Mic DATA | GPIO 27, output | GPIO 17, input |
| Analog left | GPIO 25, DAC output | — |
| Analog right | GPIO 26, DAC output | — |
| GND | GND | GND |
| LED | GPIO 2 | |

BCLK and WS are shared. The ESP32-S3 makes those clocks, and both the music and the microphone use them. The music data wire runs from S3 GPIO 16 to classic ESP32 GPIO 22. The microphone data wire runs from classic ESP32 GPIO 27 to S3 GPIO 17. One extra wire is required because one pin cannot carry sound in both directions. GPIO 25 is the left analog output and GPIO 26 is the right analog output. `AT+I2S` rejects both.

The ESP32-S3 has GPIO 0–21 and 26–48. GPIO 22, 23, 24, and 25 are absent.

GPIO 2 is the DevKit onboard LED. It blinks quickly during a scan and while the bridge is paging the earbuds. It stays lit while the link is up, and stays off when idle. An external LED uses that same pin: anode toward GPIO 2, cathode toward GND, with a series resistor. GPIO 2 is reserved, so `AT+I2S` will not accept it.

## Board configuration

Use the original ESP32 (ESP32-WROOM-32 or an ESP32 DevKit). This sketch needs Classic Bluetooth, two cores, and a 4 MB flash. Install the **esp32** boards package by Espressif (3.x; 3.3.11 is known to build this sketch). In Boards Manager that package is **esp32 by Espressif Systems**.

In Arduino IDE open **Tools** and set:

| Tools menu | Setting |
|------------|---------|
| Board | **ESP32 Dev Module** |
| PSRAM | **Disabled** |
| Partition Scheme | **Huge APP (3MB No OTA/1MB SPIFFS)** |
| CPU Frequency | **240MHz (WiFi/BT)** |
| Flash Mode | **DIO** |
| Flash Frequency | **80MHz** |
| Flash Size | **4MB (32Mb)** |
| Upload Speed | **921600** |
| Arduino Runs On | **Core 1** |
| Events Run On | **Core 1** |
| Core Debug Level | **None** |
| Erase All Flash Before Sketch Upload | **Disabled** |
| JTAG Adapter | **Disabled** |
| Zigbee Mode | **Disabled** |

**ESP32 Dev Module** is the entry that shows Partition Scheme. Pick the port from **Tools → Port** (CP2102 or CH340). The toolbar board dropdown can drop these menu options and compile with the 1.2 MB default. If **921600** fails to upload, switch Upload Speed to **115200**. If the module is marked 8 MB or 16 MB, set Flash Size to that size and keep **Huge APP**. If the board is an ESP32-WROVER with PSRAM and it boots with PSRAM disabled, leave PSRAM disabled. This sketch does not use PSRAM.

ESP32-A2DP plus Audio Tools needs about **1.7 MB** of program space (this sketch linked at 1,711,428 bytes). The default app slot is **1,310,720 bytes**. A good compile reports **Maximum is 3145728 bytes**.

`esp32_tws_bridge/partitions.csv` is that 3 MB layout (app slot `0x300000`, same as Huge APP). The core copies it over the Tools partition table on every build.

The IDE size check ignores `partitions.csv` and uses `upload.maximum_size` from the boards package. `board/boards.local.txt` raises that limit for ESP32 Dev Module. It is installed for esp32 **3.3.11** at:

`%LOCALAPPDATA%\Arduino15\packages\esp32\hardware\esp32\3.3.11\boards.local.txt`

Close the Arduino IDE and open it again so it reloads board data, then compile. If the log still says **Maximum is 1310720 bytes**, the IDE is still on the old board data. A newer esp32 boards package lives in a new version folder; copy `board/boards.local.txt` there too.

After the first successful build with this partition table, enable **Erase All Flash Before Sketch Upload** for one upload, then turn it off again. That erase clears saved AT settings.

## How to use

1. Open `esp32_tws_bridge.ino` in the Arduino IDE.
2. Restart the IDE once so `boards.local.txt` loads, then apply the board configuration above. The compile line must say **Maximum is 3145728 bytes**.
3. Upload.
4. Open a terminal on the USB serial port at **115200** 8N1 (or the baud saved with `AT+BAUD`). End each command with Enter.
5. Put the earbuds in pairing mode. Send `AT+SCAN`. Each device arrives as `+DEV:<serial>,"name","address"`, then `+SCAN:<count>` and `OK`.
6. Send `AT+CONN=<serial>` or `AT+CONN=<name>` to connect. The address on that line works too. `AT+FORGET` clears bonds if a device gets stuck.

Bluetooth and I2S run on **core 0**. The AT parser runs on **core 1**. A scan or a settings change does not freeze the serial port. Other commands can be sent while that scan is still running.

## AT commands

Settings are stored on the module and kept across reboot, including the I2S pins and audio format. `AT+LOG` defaults to `3` (errors only) so command replies stay easy to read. Use `AT+LOG=1` for the previous info logs.

| Command | Action |
|---------|--------|
| `AT` | Ping. Replies `OK`. |
| `ATE0` / `ATE1` | Echo off or on. |
| `ATI` or `AT+GMR` | Firmware name and version. |
| `AT+RST` | Restart. |
| `AT+HELP` | List commands. |
| `AT+STATUS?` | Link, LED, target, I2S, audio, PCM byte count, hands-free state, mic level, volume, analog gain, baud. |
| `AT+SCAN` | Background scan. A pairing inquiry, then a general inquiry if nothing answered. Default is about 10 seconds for each. `AT+SCAN=5` asks for 5 seconds (1–30). |
| `AT+DEVS?` | List the last scan. Each line is `+DEV:<serial>,"name","address"`. |
| `AT+CONN=1` or `AT+CONN=JBL Tune` | Connect by that serial or by name and save it. The address from the scan line also works. Quotes around a name are optional. A number selects the serial from the last scan. |
| `AT+CONN?` | Saved target, its Bluetooth address, and the live link state. |
| `AT+DISC` | Disconnect. The saved target is kept. |
| `AT+FORGET` | Disconnect, clear bonds, and clear the saved target. |
| `AT+I2S=14,15,22` | I2S BCLK, WS, and data GPIOs. Reconfigured immediately. |
| `AT+AUDIO=44100,2,16` | Sample rate, channels (1 or 2), bits (16 or 32). Rates: 8000, 11025, 16000, 22050, 32000, 44100, 48000, 96000. |
| `AT+VOL=80` | Music volume, 0–100. Saved. This scales the sound played into the earbuds. |
| `AT+MICVOL=80` | Microphone volume, 0–100. Saved. This scales the earbud microphone. |
| `AT+AOUT=80` | Analog output gain, 0–100. Saved. 100 is full scale on GPIO 25 and GPIO 26. 0 holds both pins at midscale silence. |
| `AT+VOICE=0` | Clear music. The earbuds play the 44100 Hz stream. This is the default. `AT+VOICE=1` opens the microphone; the earbuds then play the 16 kHz voice stream. `AT+CALL` is the same command. |
| `AT+LOOP=1` | Play the earbud microphone back through the earbud speaker. `AT+LOOP=0` plays the I2S audio on the voice speaker. |
| `AT+AUTOCONN=1` | Reconnect to the saved target after boot and after a dropped link. |
| `AT+BTNAME=ESP32-TWS-Bridge` | Local Bluetooth name used on the next start. |
| `AT+PIN=1234` | Legacy pairing PIN, 4–16 digits. |
| `AT+BAUD=115200` | Serial baud. Reply is sent at the old baud, then the port switches. |
| `AT+LOG=3` | Log level 0–3 (debug, info, warning, error). |
| `AT+RESTORE` | Erase saved settings and restart. |

A connect or disconnect also prints `+LINK:CONNECTED,"name"` or `+LINK:IDLE`. GPIO 1 and 3 stay reserved for this serial port. Pins 6–11 (flash) are rejected. GPIO 25 and GPIO 26 stay reserved for the analog outputs.

`AT+I2S` writes the data GPIO to the I2S data pin. The default is still **GPIO 22**, with BCLK **14** and WS **15**.

The bridge copies 16-bit stereo samples from that I2S input into the earbuds. `AT+VOL` scales that music. `AT+MICVOL` scales the earbud microphone. Both are saved. A short read is filled with silence so the Bluetooth stream stays up. `AT+STATUS?` prints `+PCM:<bytes>`. A rising count means samples are arriving from the ESP32-S3.

The clear sound is the 44100 Hz music stream. That is the default: `+VOICE:0`. The earbuds play one speaker path at a time, so `AT+VOICE=1` moves the speaker onto the 16 kHz voice link and turns the microphone on. `AT+VOICE=0` gives the speaker back to the music stream. The boot line `+HFP:READY` means the profile started. A good bridge banner is `+READY:A2DP-I2S-Bridge 1.2.19`. After `AT+VOICE=1`, look for `+HFP:SLC` and then `+HFP:AUDIO,16000` or `+HFP:AUDIO,8000`. `+MIC:<level>` prints about once a second while voice chat is up. Talking into the earbud makes that number jump. `AT+LOOP=1` plays the microphone back through the earbud speaker. `AT+LOOP=0` plays the ESP32-S3 audio on the voice speaker.

The microphone samples come out on GPIO 27, using the same BCLK and WS as the music. `AT+STATUS?` prints `+MOUT:14,15,27`. The wires are unchanged.

## Analog output

GPIO 25 is left and GPIO 26 is right. These are the classic ESP32 built-in 8-bit DAC pins. They play the same stereo stream that is copied into the earbuds. While voice chat is up and the earbuds are playing the I2S voice path, the analog pins follow that path too. The sample rate follows `AT+AUDIO`. `AT+AOUT` sets the gain from 0 to 100 and saves it. 100 is full scale. 0 holds both pins at midscale, which is silence. Couple each pin with a capacitor into a line input or an amplifier input. A loudspeaker needs that amplifier. The DAC pins are unbuffered. The boot line `+DAC:GPIO25=L,GPIO26=R,8-bit` confirms the pins. `AT+AOUT?` and `AT+STATUS?` print `+AOUT:<0-100>`.

## Maximum PCM bit rates

Bit rate here is sample rate × bits × channels, before Bluetooth packing. The copied music frames are 16-bit stereo. The microphone frames are 16-bit mono. The analog pins are 8-bit stereo at the `AT+AUDIO` rate.

| Path | Maximum format | Maximum PCM bit rate |
|---|---|---|
| Music | 96000 Hz, 16-bit, stereo on the I2S pins | 3,072,000 bit/s |
| Music in the earbuds | 44100 Hz, 16-bit, stereo | 1,411,200 bit/s |
| Microphone | 16000 Hz, 16-bit, mono | 256,000 bit/s |
| Analog out | 96000 Hz, 8-bit, stereo on GPIO 25 and GPIO 26 | 1,536,000 bit/s |

The usual music rate is 44100 Hz, which is 1,411,200 bit/s on the I2S pins. An 8000 Hz microphone link is 128,000 bit/s. At 44100 Hz the analog pins are 705,600 bit/s. GPIO 27 sends the microphone as 16-bit stereo at the music sample rate, so that pin runs at the music bit rate while the microphone audio itself stays at 256,000 bit/s or 128,000 bit/s.

## ESP32-S3 master

Open `esp32_s3_master/esp32_s3_master.ino`. It is the I2S master: it drives BCLK, WS, and DATA into the classic ESP32 and plays a sine tone. The file header lists every command this board accepts and every command that belongs on the classic ESP32. `AT+HELP` prints that same list. Bridge commands such as `AT+SCAN` and `AT+CONN` stay on the classic ESP32.

Needs **Arduino Audio Tools** only. In Arduino IDE set:

| Tools menu | Setting |
|------------|---------|
| Board | **ESP32S3 Dev Module** |
| USB CDC On Boot | **Enabled** |
| PSRAM | **Disabled**, or **OPI PSRAM** when the module is marked N8R8 / N16R8 |
| Flash Size | The size printed on the module |
| USB Mode | **Hardware CDC and JTAG** |
| CPU Frequency | **240MHz (WiFi/BT)** |
| Upload Speed | **921600** |

Serial monitor: **115200** 8N1. A good boot banner starts with `+READY:S3-I2S-Master 1.0.2`. `AT+TONE=440` sets the test tone. `AT+TONE=0` keeps the clocks and sends silence. `AT+STOP` stops the clocks. The audio format must match the bridge. Connect S3 BCLK, WS, and DATA to classic ESP32 GPIO 14, GPIO 15, and GPIO 22.

## ESP32-S3 tone sender

Open `esp32_s3_audio_check/esp32_s3_audio_check.ino` when the bridge shows `+PCM:0` and you want the S3 to send a tone by itself. Same board settings as the master. It plays a 440 Hz tone on GPIO 14, GPIO 15, and GPIO 16 at 44100 Hz, stereo, 16-bit. A good boot starts with `+READY:S3-Tone`, then `+I2S:OK`, then `+TX:<bytes>` once a second. A rising count means the tone is leaving the board.

## ESP32-S3 microphone echo

Open `esp32_s3_mic_echo/esp32_s3_mic_echo.ino` to hear the earbud microphone played back through the bridge. Same board settings as the master. On the classic ESP32 send `AT+VOICE=1` so the microphone samples flow. The music wires stay put. Add one wire from classic ESP32 GPIO 27 to S3 GPIO 17.

A good boot starts with `+READY:S3-Mic-Echo 1.6`, `+USB:HOLD`, and `+I2S:OK`. `AT+MIC=<0-100>` sets the microphone gain. `AT+SPK=<0-100>` sets the speaker gain. `AT+MIC?` and `AT+SPK?` read them back. 100 is full, the same level as the older echo, and 0 is silent. Both start at 100. `+` and `-` step the speaker by 5. These levels are kept until the next restart. Listen with the USB cable unplugged, which is when the echo keeps running. If the next upload does not start, hold BOOT, tap RESET, then release BOOT. `+RX:` rises while samples arrive on GPIO 17. Talking into the earbud makes `+MIC:` rise. `+AL:` is the alignment in use.
