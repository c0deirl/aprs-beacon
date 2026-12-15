
# ESP32 Transmit-Only APRS GPS Beacon

A standalone, transmit-only VHF APRS (Automatic Packet Reporting System) GPS beacon built on an **ESP32**, a **u-blox GPS receiver**, a **2N2222/2N3904 NPN transistor PTT switch**, and a **1200 baud Bell 202 AFSK** audio output using the ESP32's internal DAC (`GPIO 25`).

Includes a built-in **Wi-Fi Access Point (AP) web interface** at `http://192.168.4.1` with persistent **NVS (`Preferences`)** storage for station parameters, timing, APRS symbols, and live vs. fixed GPS coordinates.

This allows you to turn any VHF radio into an APRS location beacon, as long as you have access to the mic connector. In my example, I turned a kenwood TK-780 into an APRS Beacon for my vehicle. I typically only listen in my vehicle, and I did not want to spend a lot of money on a newer Yaesu or Icom vhf radio, just to broadcast my position on the APRS network in my area. This setup sits in a 3d printed enclosure beside the radio in the console, and with an external GPS antenna routed up onto the dash by the windshield so it has a good view of the sky. With the NEO-6 GPS module, it takes about 15-20 seconds to get a lock. Once it is locked, it starts transmitting my position every 30 seconds (configurable). So far, this has proved to be very reliable, and it all happens without me noticing. The radio is set to 144.390mhz, and with my particular radio, I can turn on scan, so if other radio traffic happens, i still hear it, and once the 30 seconds comes aroudn, it transmits on the selected channel (aprs ch), then resumes scanning after. 

You can use this as a fixed location transmitter by selecting fixed location in the settings, but since it can not recieve, it would be somewhat pointless.

> **⚠️ Legal note:** You must hold a licensed amateur radio operator's qualification to transmit on APRS frequencies, and you must transmit using your own licensed callsign. Building and experimenting with receive-only decoding is fine, but **do not transmit until you are licensed.**

---

## Table of Contents

* [Quick Start](#quick-start)
* [Features](#features)
* [How It Works](#how-it-works)
* [Board Compatibility](#board-compatibility)
* [Bill of Materials (BOM)](#bill-of-materials-bom)
* [Wiring & Pinout](#wiring--pinout)
* [Power](#power)
* [Setup & Flashing](#setup--flashing)
* [First Boot & Verification](#first-boot--verification)
* [Usage](#usage)
* [Customization](#customization)
* [Troubleshooting](#troubleshooting)
* [Operating Rules & RF Hygiene](#operating-rules--rf-hygiene)
* [References](#references)

---

## Quick Start

If you want to get on the air quickly, here is the short version — each step links to a section below with full detail:

1. **Gather the parts** → [Bill of Materials](#bill-of-materials-bom) (total cost is typically well under $25 excluding the radio)
2. **Check your ESP32 board** → it must be a *classic* ESP32 (WROOM-32 family) with a built-in DAC → [Board Compatibility](#board-compatibility)
3. **Wire it up** → [Wiring & Pinout](#wiring--pinout)
4. **Install software** → Arduino IDE + ESP32 board support + `TinyGPSPlus` library → [Setup & Flashing](#setup--flashing)
5. **Flash `aprsbeacon.ino`** and open the Serial Monitor at `115200` baud
6. **Configure your station** → join the `APRS-Beacon-Setup` Wi-Fi network and browse to `http://192.168.4.1`
7. **Calibrate your audio deviation** so you don't splatter → [Audio Deviation Calibration](#1-audio-deviation-calibration)
8. **Verify on the air** with a scanner, second radio, or SDR, then check [aprs.fi](https://aprs.fi) or [findu.com](https://www.findu.com) for your callsign

---

## Features

* **Transmit-Only AFSK Engine:** Generates 1200 Hz (Mark) and 2200 Hz (Space) sine waves via hardware timer interrupt and `DAC1` (`GPIO 25`) without external TNC ICs.
* **Native AX.25 Framing:** Handles preamble/postamble flags (`0x7E`), NRZI encoding, bit-stuffing, and CRC-16 FCS calculation.
* **Web Configuration Portal:** Connect directly to the ESP32's Wi-Fi AP (`192.168.4.1`) from a phone or laptop to configure callsign, SSID, digipeater path, beacon interval, TX delay/tail, symbol table/code, comment, and coordinate options.
* **Persistent Settings:** Saves configuration across power cycles in ESP32 non-volatile storage (`Preferences`).
* **Live GPS or Fixed Override:** Uses `TinyGPSPlus` over `Serial2` for live NMEA coordinates, course, speed, and altitude, or lets you switch to fixed coordinates with optional course/speed and altitude fields.
* **On-Demand Test Packet:** Trigger a test beacon directly from the web UI to verify keying and audio deviation.

---

## How It Works

```
 GPS module                ESP32 (this project)                        Radio
 ───────────               ─────────────────────                        ─────
 NMEA sentences ──UART2──► TinyGPSPlus parses position/course/speed/altitude
 (9600 baud)               │
                           ▼
                     Software AX.25 encoder: flags, NRZI, bit-stuffing, CRC-16
                           │
                           ▼
                     Hardware timer ISR @ 38.4 kHz ──► DAC1 (GPIO 25)
                     (32 samples per bit)                │
                                                         ▼
                                                 1200/2200 Hz AFSK audio
                                                         │
                     GPIO 4 (PTT) ─────────────────────┼──► radio mic/data input ──► VHF FM ──► on the air
```

* **AFSK modulation (Bell 202):** A binary `1` is a 1200 Hz tone ("mark"), a binary `0` is a 2200 Hz tone ("space"), sent at 1200 baud — exactly what a commercial TNC produces. The ESP32's internal DAC plus a hardware-timer-driven sine lookup table replaces the TNC chip entirely.
* **Bit timing:** The timer fires at 38,400 Hz, giving exactly 32 DAC samples per 1200-baud bit. A 32-bit fixed-point phase accumulator generates the tones without floating-point math inside the interrupt.
* **AX.25 framing:** The firmware builds a standards-compliant AX.25 frame in software (HDLC flags, NRZI encoding, bit stuffing, CRC-16 FCS), so real digipeaters and internet gateways (iGates) will accept and relay your packets.
* **Configuration:** All station settings live in NVS flash and are edited through the built-in web portal — no re-flashing needed for day-to-day changes.

---

## Board Compatibility

| Board family | Built-in DAC? | Works with this project? |
| :--- | :--- | :--- |
| **Classic ESP32** (ESP32-WROOM-32, WROVER, most "ESP32 DevKit" boards) | ✅ Yes — `GPIO 25` (DAC1) and `GPIO 26` (DAC2) | ✅ **Yes — this is the intended target** |
| ESP32-S2 / ESP32-S3 | ❌ No DAC | ❌ Not as-is (needs an external DAC, e.g. MCP492x over SPI) |
| ESP32-C3 / C6 / H2 | ❌ No DAC | ❌ Not as-is |
| ESP8266 | ❌ No DAC (different SDK entirely) | ❌ No |

ESP32-S3 and C3 boards are cheap and common today — **double-check which chip is on your board before building.** This project relies on the classic ESP32's internal DAC on `GPIO 25`. If your board lacks a DAC, the AFSK generation must be reworked (external DAC or R-2R resistor ladder on multiple GPIOs).

---

## Bill of Materials (BOM)

| Qty | Component | Notes |
| :--- | :--- | :--- |
| 1 | **ESP32-WROOM-32** dev board | Classic ESP32 with hardware DAC on `GPIO 25` |
| 1 | **u-blox NEO-6M or NEO-8M** GPS module | 3.3V logic compatible UART GPS |
| 1 | **2N2222** or **2N3904** NPN transistor | Low-side PTT switch to ground |
| 1 | **2.2kΩ** resistor | Base current-limiting resistor (`1kΩ–4.7kΩ` acceptable) |
| 1 | **10µF** capacitor | DC-blocking coupling capacitor on audio line (positive toward ESP32 `GPIO 25`) |
| 1 | **10kΩ** potentiometer | Audio level / FM deviation attenuator (or fixed `10kΩ` + `220Ω` divider) |
| 1 | VHF mobile amateur radio | Configured to **144.390 MHz** (North America APRS) |
| — | **Ferrite beads & bypass caps** | Optional Mix 31/43 ferrites and `0.01µF` / `100µF` decoupling caps for RF immunity |

**Sourcing tips:**

* Any "ESP32 DevKit" / "ESP32 dev board" listing with a WROOM-32 module works — avoid boards labeled S3/C3 (see [Board Compatibility](#board-compatibility)).
* NEO-6M "GPS modules" are ubiquitous and cheap; prefer one with the patch antenna attached and a clear sky view for best results. Some modules ship with a backup battery — a powered warm start acquires fixes much faster than a cold start.
* The transistor, resistor, capacitor, and potentiometer are generic parts available from any electronics supplier or ham fair.

---

## Wiring & Pinout

### Pin Assignments

| ESP32 Pin | Function | Connected To |
| :--- | :--- | :--- |
| `GPIO 4` | PTT Output (Active HIGH) | `2.2kΩ` resistor → Transistor Base |
| `GPIO 25` (`DAC1`) | AFSK Audio Output | `10µF` capacitor → `10kΩ` potentiometer top |
| `GPIO 16` (`RX2`) | UART RX | GPS module `TX` |
| `GPIO 17` (`TX2`) | UART TX | GPS module `RX` (optional) |
| `3.3V` | Power | GPS module `VCC` (and `100µF` + `0.1µF` decoupling to `GND`) |
| `GND` | Common Ground | ESP32 `GND`, GPS `GND`, Transistor `Emitter`, Pot bottom, Radio `GND` |

### Wiring Diagram

```
 GPS module (NEO-6M)          ESP32 Dev Kit                    Radio
 ───────────────────          ──────────────                    ─────
 GPS TX  ──────────────────►  GPIO 16 (UART2 RX)
 GPS RX  ◄──────────────────  GPIO 17 (UART2 TX)  [optional]
 GPS VCC ◄──────────────────  3.3V
 GPS GND ◄──────────────────  GND

                              GPIO 4 ──[2.2kΩ]──► Base ─┐
                                                         │  T1 = 2N2222/2N3904 (NPN)
                              GND ─────────────► Emitter ─┤
                                                         │
                              Radio PTT ◄──────── Collector ┘
                              (radio PTT pulled to GND when GPIO 4 = HIGH)

                              GPIO 25 (DAC1) ──► 10µF cap ──► 10kΩ pot (top terminal)
                              (+ side of cap toward GPIO 25)      │
                                                                 wiper ──► Radio mic/data input
                                                                 bottom ──► GND
```
<img width="843" height="614" alt="Screenshot 2026-12-15 093747" src="https://github.com/user-attachments/assets/82e72986-ac68-4dfc-84d9-1dfac15203f5" />


### Interface Connections

1. **GPS Receiver (`Serial2`)**
   * `GPS VCC` → ESP32 `3.3V`
   * `GPS GND` → ESP32 `GND`
   * `GPS TX` → ESP32 `GPIO 16`
   * `GPS RX` → ESP32 `GPIO 17` *(optional)*

2. **PTT Transistor Switch**
   * `ESP32 GPIO 4` → `2.2kΩ` resistor → **Base** of 2N2222/2N3904
   * **Emitter** → Common `GND`
   * **Collector** → Radio **PTT** line (pulls PTT to ground when `GPIO 4` goes HIGH)

   > **Transistor pinout:** For TO-92 2N2222 (PN2222) and 2N3904 with the flat face toward you and leads pointing down, pin order left-to-right is **E–B–C**. Always verify against the datasheet for your specific part/package.

3. **AFSK Audio Attenuator**
   * `ESP32 GPIO 25` → `+` side of `10µF` capacitor → `10kΩ` potentiometer **CW/Top** terminal
   * `10kΩ` potentiometer **CCW/Bottom** terminal → Common `GND`
   * `10kΩ` potentiometer **Wiper (Center)** → Radio **Data In / Packet In** or **Mic In**

> **Radio Port Tip:** Prefer a rear 6-pin Mini-DIN **DATA** port over a front microphone jack when available so voice compression, EQ, and mic bias do not distort packet audio. If using a mic jack, disable speech processing/compression in the radio menu and verify whether mic bias voltage requires DC blocking.

---

## Power

* **Bench testing:** A standard USB cable from a PC or phone charger powers everything — the dev board's `3.3V` rail supplies the GPS module.
* **Mobile use:** Feed the dev board `5V` from a `12V→5V` USB buck converter wired to the radio's accessory/power connector, or use a USB power bank.
* **Current headroom:** The ESP32 draws significant current in Wi-Fi transmit bursts (peaks around 240 mA). If the board browns out or resets during transmission, use a stiffer `5V` supply and add bulk decoupling (`100µF`+`0.1µF`) across the power rails.
* **Common ground:** All grounds (ESP32, GPS, radio, potentiometer) must share a common reference. Floating or ground-looped wiring causes garbage NMEA data and RF-induced resets.

---

## Setup & Flashing

1. **Install Arduino IDE & Board Support:** Install the ESP32 Arduino core in Arduino IDE. Open **Boards Manager**, search for `esp32`, and install **"esp32 by Espressif Systems"**. If it doesn't appear, add the Espressif board manager URL (`https://dl.espressif.com/dl/package_esp32_index.json`) under *File → Preferences → Additional Board Manager URLs* first.
2. **Install USB serial drivers (Windows):** Most ESP32 dev boards use a **CP210x** (Silicon Labs) or **CH340** USB-serial chip. Install the matching driver if no COM/serial port appears when you plug in the board.
3. **Install Required Library:** Open **Library Manager** and install **`TinyGPSPlus`** by Mikal Hart.
4. **Select Board & Port:** Choose **ESP32 Dev Module** (or your board's exact variant) and the serial port connected to the board.
5. **Flash the Sketch:** Open `aprsbeacon.ino` and click **Upload**. If the upload stalls at `Connecting........___`, hold the **BOOT** button on the board until flashing begins. Open the **Serial Monitor** at `115200` baud to watch GPS NMEA parsing, AP startup, and TX logs.

---

## First Boot & Verification

Work through this checklist the first time you power the beacon:

1. **Serial Monitor (`115200`):** You should see the boot log and a line like `AP IP: 192.168.4.1`. NMEA sentences should appear in the log as the GPS parses them.
2. **Join the setup network:** Connect a phone or laptop to Wi-Fi SSID `APRS-Beacon-Setup` (password `aprs12345`). Your phone may report "no internet connection" on this network — that's expected; stay connected to it (disable mobile data if the phone hops off the network).
3. **Open the config portal:** Browse to `http://192.168.4.1`.
4. **Enter your station data:** Callsign, SSID, digipeater path, symbol, and comment. Settings save to NVS flash immediately and persist across power cycles.
5. **Get a GPS fix:** The status line at the top of the page shows satellite count and coordinates. Outdoors with a clear sky view, a cold-start NEO-6M typically locks in under a minute; indoors it may take several minutes or fail entirely.
6. **Send a test packet:** Click **Transmit Test Packet Now** and listen on a scanner, second radio, or SDR on your local APRS frequency (144.390 MHz in North America). You should hear a burst of 1200-baud AFSK tones.
7. **Confirm it's being heard:** Once you're within range of a local digipeater or iGate, your position should appear on [aprs.fi](https://aprs.fi) or [findu.com](https://www.findu.com) within a few minutes.

---

## Usage

### 1. Audio Deviation Calibration
Before operating on the air, set the audio level carefully so you do not over-deviate and splatter across adjacent channels:

1. Turn the `10kΩ` potentiometer all the way down (minimum output toward ground).
2. Tune a second receiver or SDR to **144.390 MHz** with squelch open (or observe the waterfall).
3. Click **Transmit Test Packet Now** in the web UI.
4. Slowly raise the potentiometer until the packet burst is clean and decodable without sounding louder or wider than normal voice audio (around **±3.0 kHz to ±3.5 kHz** FM deviation).

### 2. Configuring via the Web Interface
1. Power up the ESP32 and connect a phone or laptop to the Wi-Fi access point:
   * **SSID:** `APRS-Beacon-Setup`
   * **Password:** `aprs12345` *(change in code before deploying if desired)*
2. Open a browser and navigate to **`http://192.168.4.1`**.
3. Review the live **GPS** status and **Last TX** packet readout at the top of the page.
4. Configure your settings:
   * **Station & Path:** Callsign, SSID (`0–15`), `Digi 1` / `Digi 2` and SSIDs (e.g., `WIDE1-1`, `WIDE2-1`), APRS symbol table and symbol code (e.g., `/` and `>`), and beacon comment.
   * **GPS & Beacon Timing:** Beacon interval in seconds (`10–3600`), `TX Delay` (ms), `TX Tail` (ms), **Use Fixed Coordinates instead of GPS** toggle with latitude/longitude fields, and checkboxes for **Include Course / Speed** and **Include Altitude**.
5. Click **Save Settings** to write changes to NVS and apply them immediately.

---

## Customization

Everything tunable lives in one place — `aprsbeacon.ino` is commented throughout to make this easy:

| What you want to change | Where |
| :--- | :--- |
| Callsign, path, symbol, interval, TX timing | **Web UI at runtime** — no re-flash needed |
| Setup Wi-Fi name & password | `AP_SSID` / `AP_PASS` at the top of the sketch |
| Factory-default station settings | `setDefaultConfig()` |
| GPIO pins (PTT, audio, GPS UART) | The `#define PTT_PIN / AUDIO_PIN / GPS_RX_PIN / GPS_TX_PIN` block |
| AFSK tones / sample rate | `MARK_FREQ`, `SPACE_FREQ`, `SAMPLE_RATE` — keep `SAMPLE_RATE` an exact integer multiple of 1200 |
| APRS frequency conventions | Radio configuration + your local band plan (144.390 MHz is North American; many IARU Region 1 countries use 144.800 MHz FM — check your national society's band plan) |

**Ideas for code modifications** (not implemented, but the architecture supports them):

* Wi-Fi *station* mode (join your home network instead of opening an AP) so the beacon can be configured remotely
* Deep-sleep between beacons for battery operation
* Additional digipeater path elements or third-hopping paths
* Object/beacon message variants (e.g., item status reports)

---

## Troubleshooting

| Symptom | Likely cause / fix |
| :--- | :--- |
| No COM/serial port on PC | Use a **data** USB cable (not charge-only); install CP210x or CH340 drivers |
| Upload fails at `Connecting........___` | Hold the **BOOT** button on the board; verify board selection is a classic ESP32 variant; close the Serial Monitor before uploading |
| Compile errors mentioning `dac.h` or DAC | You selected an ESP32-S2/S3/C3 board — these have no DAC. Select **ESP32 Dev Module** (classic) → see [Board Compatibility](#board-compatibility) |
| GPS never gets a fix | Needs a clear view of the sky; cold starts can take minutes indoors. Verify GPS `TX` → ESP32 `GPIO 16` crossover and that both share `GND` |
| GPS data is garbled or coordinates are wrong | Baud rate mismatch — most NEO-6M modules ship at `9600`, but some clones default higher. Check with a GPS config utility (e.g. u-center) |
| Beacons transmit but nobody decodes them | Deviation too high or too low — run [Audio Deviation Calibration](#1-audio-deviation-calibration). Also verify your digipeater path matches local convention (`WIDE1-1,WIDE2-1` is common in North America) |
| Radio doesn't key / no transmission | Check transistor pinout (**E–B–C** for TO-92, flat face toward you); confirm `GPIO 4` goes HIGH during TX; some radios require the PTT line to be pulled to ground — that's exactly what the transistor stage does |
| ESP32 resets or crashes while transmitting | RF getting into the board: add ferrite beads on audio/USB/power leads, decouple the rails (`100µF`+`0.1µF`), shorten leads, keep wiring away from the antenna, consider a metal enclosure |
| Phone keeps hopping off the setup network | The AP has no internet, so the phone auto-switches to mobile data. Disable mobile data or force the phone to stay on `APRS-Beacon-Setup` |
| Beacons are intermittently skipped | By design: a GPS fix older than 3 seconds is treated as stale and the beacon is withheld (`Waiting for valid GPS lock...` in the log). Check the GPS antenna placement |
| Want to restore factory-default settings | Settings live in NVS flash and **survive re-flashing**. To wipe them, run `esptool.py erase_flash` (or your IDE's erase-flash tool) and reboot — defaults from `setDefaultConfig()` are restored |

---

## Operating Rules & RF Hygiene

* **Amateur Radio Compliance:** Only transmit using your own licensed amateur radio callsign and follow band plans and transmission etiquette on VHF APRS frequencies.
* **RF Shielding:** Keep audio and GPS leads short, route them away from the coax/antenna feedline where practical, and add ferrite chokes and decoupling capacitors if VHF RF resets the ESP32 during transmit.
* **Listen first:** Even transmit-only beacons occupy a channel — check that your local APRS frequency isn't already busy with a QSO or net before keying up, and keep beacon intervals polite (60 s or longer is typical).

---

## References

* [aprs.fi](https://aprs.fi) — global APRS position map; use it to verify your beacon is being heard
* [findu.com](https://www.findu.com) — alternate APRS-IS position lookup
* [APRS Protocol Reference](http://www.aprs.org/aprs11.html) — the APRS beaconing specification (Bob Bruninga, WB4APR)
* [TinyGPSPlus](https://github.mikalhart.com/arduinolibs/TinyGPSPlus) — NMEA parsing library by Mikal Hart
* [ESP32 Arduino Core](https://github.com/espressif/arduino-esp32) — Espressif's Arduino platform for ESP32
