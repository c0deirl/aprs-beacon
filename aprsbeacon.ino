// =====================================================================
// ESP32 APRS BEACON — 1200-baud AFSK AX.25 position transmitter
// =====================================================================
// WHAT THIS SKETCH DOES
//   Turns an ESP32 into a standalone APRS position beacon:
//   - Reads position from a GPS module (NMEA sentences over UART2), or
//     transmits fixed coordinates entered via the web config page.
//   - Builds an AX.25 packet (own callsign + two digipeater path hops)
//     and modulates it as 1200-baud AFSK audio (Bell 202 style):
//       MARK  (1200 Hz tone) = data bit 1
//       SPACE (2200 Hz tone) = data bit 0
//   - Generates the audio with the ESP32's built-in DAC (GPIO25), driven
//     by a hardware timer interrupt running at SAMPLE_RATE Hz.
//   - Keys the radio's PTT line (GPIO4) for the duration of a transmission.
//
// HARDWARE ASSUMPTIONS (adjust the #defines below if your build differs)
//   - ESP32 board with DAC output on GPIO25 (most classic ESP32 boards).
//     Note: ESP32-S3/C3 have no internal DAC — audio would need to come
//     from an external DAC or a different modulation approach.
//   - Typical ESP32-WROOM has this DAC output, but check before purchasing. GPIO26 is also a DAC output on some ESP32 variants.
//   - GPS NMEA receiver: GPS TX -> GPIO16 (ESP32 RX), GPS RX <- GPIO17.
//   - I used the NEO-7M GPS Module from Amazon, but any NMEA-capable GPS module should work. 
//   - I like the ones with the external GPS antenna, the internal ones are not as good if the module needs to be in a console or underneath the dash.
//   - Audio: GPIO25 -> radio's data/mic input, through appropriate
//     attenuation. Speaker-level audio will overload a mic input.
//   - PTT: GPIO4 -> radio PTT input (driven HIGH to transmit).
//
//        SEE BUILD NOTES AND WIRING INSTRUCTIONS ON THE GITHUB REPOSITORY
//     ---- The audio line needs a resistor, and you need a keying circuit. ----
//
// REQUIRED LIBRARY
//   - TinyGPSPlus (install via Arduino Library Manager).
//     WiFi, WebServer and Preferences ship with the ESP32 board package.
//
// FIRST-TIME USE
//   1. Flash the sketch, open the Serial Monitor at 115200 baud to see
//      the AP's IP address.
//   2. Join the Wi-Fi network "APRS-Beacon-Setup" (password aprs12345).
//   3. Browse to http://192.168.4.1 and enter your callsign, digipeater
//      path, beacon interval, etc. Settings are saved to flash (NVS) and
//      survive power cycles.
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <TinyGPSPlus.h>
#include <driver/dac.h>
#include <math.h>

// =====================================================================
// AP & DEFAULT CONFIG
// =====================================================================
// Credentials for the setup access point the ESP32 creates on first boot.
// If you change these, you must reconnect to the new network.
const char* AP_SSID = "APRS-Beacon-Setup";
const char* AP_PASS = "aprs12345"; // At least 8 chars for WPA2

// Structure holding all user-configurable beacon settings.
// These values are loaded from / saved to flash (NVS) via the Preferences
// library, and are also editable through the built-in web config page.
struct BeaconConfig {
  char callsign[10];      // Your APRS callsign, e.g. "N0CALL" (max 9 chars + null)
  uint8_t ssid;           // SSID extension (0-15), e.g. -15 for no-SSID calling
  char digi1[10];         // First digipeater in the path, e.g. "WIDE1"
  uint8_t digi1Ssid;      // SSID for the first digipeater (usually 1)
  char digi2[10];         // Second digipeater in the path, e.g. "WIDE2"
  uint8_t digi2Ssid;      // SSID for the second digipeater (usually 1)
  char comment[48];        // Free-text comment appended to the position payload
  char symTable;           // APRS symbol table identifier ('/' for primary, '\' for overlay)
  char symCode;            // APRS symbol code within the table (e.g. '>' for car)
  uint16_t intervalSec;    // Beacon interval in seconds (10-3600 enforced by web UI)
  uint16_t txDelayMs;      // Delay after PTT goes HIGH before audio starts (lets radio key up)
  uint16_t txTailMs;       // Delay after last audio bit before PTT goes LOW (lets radio un-key cleanly)
  bool useFixedPos;         // true = transmit fixed coordinates, false = use live GPS fix
  double fixedLat;          // Fixed latitude (decimal degrees) when useFixedPos is true
  double fixedLng;          // Fixed longitude (decimal degrees) when useFixedPos is true
  bool includeCourseSpeed;  // Append course/speed extension to the position payload
  bool includeAltitude;     // Append altitude extension to the position payload
};

BeaconConfig cfg;
Preferences prefs;
WebServer server(80);

// =====================================================================
// PIN & AUDIO DEFINITIONS
// =====================================================================
// GPIO pin assignments. Change these to match your actual wiring.
#define PTT_PIN     4      // GPIO driving the radio's PTT (push-to-talk) line. HIGH = transmit.
#define AUDIO_PIN   25     // Corresponds to DAC_CHANNEL_1 (GPIO25 on classic ESP32). This is the AFSK audio output.
#define GPS_RX_PIN  16     // ESP32 UART2 RX pin — connect to the GPS module's TX output.
#define GPS_TX_PIN  17     // ESP32 UART2 TX pin — connect to the GPS module's RX input (unused unless sending NMEA commands).
#define GPS_BAUD    9600   // Default NMEA baud rate for most GPS modules. Many support 38400/57600/115200 for higher-rate fixes.

// --- AFSK / AX.25 modulation parameters ---
// These define the 1200-baud Bell 202 AFSK scheme used by APRS.
// SAMPLE_RATE must be an exact integer multiple of 1200 for clean bit timing.
#define SAMPLE_RATE 38400                  // DAC update rate (Hz). 38400 / 1200 = 32 samples per bit.
#define SAMPLES_PER_BIT (SAMPLE_RATE / 1200) // Number of DAC samples per AFSK bit (32 at default settings).
#define MARK_FREQ   1200U                    // AFSK mark tone frequency (Hz) — represents data bit 1.
#define SPACE_FREQ  2200U                      // AFSK space tone frequency (Hz) — represents data bit 0.

// --- Global state objects ---
TinyGPSPlus gps;                 // Parses NMEA sentences from the GPS module.
HardwareSerial GPSSerial(2);      // UART2 used for communication with the GPS module.

// Pre-computed one full cycle of a sine wave, scaled to the ESP32 DAC range.
// The DAC outputs 0-255; 128 is the center (quiescent) voltage.
// Amplitude of 115 keeps the signal within 13..243 to avoid clipping.
uint8_t sineTable[256];

// --- Transmit bit buffer ---
// The entire AX.25 packet is encoded into this bit buffer before transmission.
// Each element is a single NRZI-encoded data bit (0 or 1).
#define MAX_PACKET_BITS 3000
volatile uint8_t txBits[MAX_PACKET_BITS];   // Buffer holding the full encoded bitstream.
volatile uint16_t totalTxBits = 0;          // Total number of bits currently in the buffer.
volatile uint16_t currentBitIdx = 0;        // Index of the bit currently being transmitted.
volatile uint8_t sampleInBit = 0;           // Count of DAC samples output for the current bit.

// --- Phase accumulator for AFSK tone generation ---
// A 32-bit fixed-point phase accumulator is used to generate sine waves
// at precise frequencies without floating-point math in the ISR.
// The top 8 bits (phaseAcc >> 24) index into the 256-entry sineTable.
// The increment (phaseInc) determines the output frequency:
//   increment = (targetFreq << 32) / sampleRate
volatile uint32_t phaseAcc = 0;       // Current phase accumulator value.
volatile uint32_t phaseIncMark = 0;   // Phase increment for MARK frequency (1200 Hz).
volatile uint32_t phaseIncSpace = 0;  // Phase increment for SPACE frequency (2200 Hz).
volatile uint32_t currentPhaseInc = 0; // Currently active phase increment (switches per bit).
volatile bool isTransmitting = false; // Flag: true while the timer ISR is actively outputting audio.

// --- Timer and status ---
hw_timer_t *afskTimer = NULL;  // ESP32 hardware timer that drives the DAC at SAMPLE_RATE.
char lastPacketStr[160] = "None yet"; // Human-readable copy of the last transmitted packet (for the web UI).

// =====================================================================
// CONFIG LOAD / SAVE (NVS PREFERENCES)
// =====================================================================
// Sets all configuration fields to sensible factory defaults.
// Called at the start of loadConfig() so that any setting not yet
// saved to flash falls back to a known-good value.
// Adjust these defaults to match your local APRS conventions.
void setDefaultConfig() {
  strlcpy(cfg.callsign, "NOCALL", sizeof(cfg.callsign));   // Default callsign — change to your own.
  cfg.ssid = 9;                                             // Default SSID (9 is common for mobile tracking).
  strlcpy(cfg.digi1, "WIDE1", sizeof(cfg.digi1));            // First digipeater path element.
  cfg.digi1Ssid = 1;
  strlcpy(cfg.digi2, "WIDE2", sizeof(cfg.digi2));            // Second digipeater path element.
  cfg.digi2Ssid = 1;
  strlcpy(cfg.comment, "ESP32 APRS Tracker", sizeof(cfg.comment)); // Default comment text.
  cfg.symTable = '/';                                          // Primary symbol table (slash = primary).
  cfg.symCode = '>';                                              // Symbol for a vehicle (may change to suit your object).
  cfg.intervalSec = 60;                                            // Beacon every 60 seconds by default.
  cfg.txDelayMs = 350;                                              // 350 ms delay after PTT keys, before audio starts.
  cfg.txTailMs = 50;                                                     // 50 ms tail delay after last bit, before PTT un-keys.
  cfg.useFixedPos = false;                                               // Start with GPS-based positioning.
  cfg.fixedLat = 39.2583;                                                // Fallback fixed latitude (used only if useFixedPos is true).
  cfg.fixedLng = -81.6367;                                               // Fallback fixed longitude.
  cfg.includeCourseSpeed = true;                                          // Include course/speed in position payload by default.
  cfg.includeAltitude = true;                                              // Include altitude in position payload by default.
}

// Loads all settings from flash (NVS). Any key that has never been saved
// falls back to the value already in cfg (set by setDefaultConfig()).
// The "aprs_cfg" namespace groups all keys together in flash storage.
void loadConfig() {
  setDefaultConfig();  // Populate cfg with defaults first, so missing keys get sensible values.
  prefs.begin("aprs_cfg", true);  // Open NVS namespace in read-only mode.
  // Each get*() call reads one setting; the second argument is the fallback
  // value used when the key does not exist in flash yet.
  prefs.getString("call", cfg.callsign, sizeof(cfg.callsign));
  cfg.ssid = prefs.getUChar("ssid", cfg.ssid);
  prefs.getString("d1", cfg.digi1, sizeof(cfg.digi1));
  cfg.digi1Ssid = prefs.getUChar("d1s", cfg.digi1Ssid);
  prefs.getString("d2", cfg.digi2, sizeof(cfg.digi2));
  cfg.digi2Ssid = prefs.getUChar("d2s", cfg.digi2Ssid);
  prefs.getString("cmt", cfg.comment, sizeof(cfg.comment));
  cfg.symTable = (char)prefs.getUChar("st", (uint8_t)cfg.symTable);
  cfg.symCode = (char)prefs.getUChar("sc", (uint8_t)cfg.symCode);
  cfg.intervalSec = prefs.getUShort("intv", cfg.intervalSec);
  cfg.txDelayMs = prefs.getUShort("txd", cfg.txDelayMs);
  cfg.txTailMs = prefs.getUShort("txt", cfg.txTailMs);
  cfg.useFixedPos = prefs.getBool("fixp", cfg.useFixedPos);
  cfg.fixedLat = prefs.getDouble("flat", cfg.fixedLat);
  cfg.fixedLng = prefs.getDouble("flng", cfg.fixedLng);
  cfg.includeCourseSpeed = prefs.getBool("cs", cfg.includeCourseSpeed);
  cfg.includeAltitude = prefs.getBool("alt", cfg.includeAltitude);
  prefs.end();

  // AX.25 callsigns are conventionally uppercase; enforce it here so that
  // whatever the user types in the web form is normalized.
  for (size_t i = 0; cfg.callsign[i]; i++) cfg.callsign[i] = toupper(cfg.callsign[i]);
  for (size_t i = 0; cfg.digi1[i]; i++) cfg.digi1[i] = toupper(cfg.digi1[i]);
  for (size_t i = 0; cfg.digi2[i]; i++) cfg.digi2[i] = toupper(cfg.digi2[i]);
}

// Persists all current settings to flash (NVS). Called after the user saves
// via the web config page. Flash wear is negligible for normal use.
void saveConfig() {
  prefs.begin("aprs_cfg", false);  // Open NVS namespace in read/write mode.
  // Each put*() call writes one setting. Key names must match loadConfig().
  prefs.putString("call", cfg.callsign);
  prefs.putUChar("ssid", cfg.ssid);
  prefs.putString("d1", cfg.digi1);
  prefs.putUChar("d1s", cfg.digi1Ssid);
  prefs.putString("d2", cfg.digi2);
  prefs.putUChar("d2s", cfg.digi2Ssid);
  prefs.putString("cmt", cfg.comment);
  prefs.putUChar("st", (uint8_t)cfg.symTable);
  prefs.putUChar("sc", (uint8_t)cfg.symCode);
  prefs.putUShort("intv", cfg.intervalSec);
  prefs.putUShort("txd", cfg.txDelayMs);
  prefs.putUShort("txt", cfg.txTailMs);
  prefs.putBool("fixp", cfg.useFixedPos);
  prefs.putDouble("flat", cfg.fixedLat);
  prefs.putDouble("flng", cfg.fixedLng);
  prefs.putBool("cs", cfg.includeCourseSpeed);
  prefs.putBool("alt", cfg.includeAltitude);
  prefs.end();
}

// =====================================================================
// AFSK TIMER ISR & AX.25 ENCODER
// =====================================================================
// This function runs inside a hardware timer interrupt at SAMPLE_RATE Hz
// (38,400 times per second by default). It must be fast and must NOT use
// anything that could block — hence the IRAM_ATTR attribute (forces the
// function into RAM so it never waits on flash cache misses).
//
// On each invocation it:
//   1. Outputs one sine-table sample to the DAC (generating the current tone).
//   2. Advances the phase accumulator by the current increment.
//   3. Counts samples; when SAMPLES_PER_BIT samples have been output for the
//      current bit, it advances to the next bit and switches the phase
//      increment to match that bit's tone (mark or space).
//   4. When all bits have been sent, it clears isTransmitting and rests the
//      DAC at its center voltage (128).
void IRAM_ATTR onAfskTimer() {
  if (!isTransmitting) return;

  // Output the next sine sample for the currently-selected tone.
  uint8_t idx = (uint8_t)(phaseAcc >> 24);
  dac_output_voltage(DAC_CHANNEL_1, sineTable[idx]);

  // Advance the phase accumulator. Because this is unsigned 32-bit math,
  // overflow wraps naturally and produces a continuous waveform.
  phaseAcc += currentPhaseInc;

  // Track how many samples have been output for the current bit.
  sampleInBit++;
  if (sampleInBit >= SAMPLES_PER_BIT) {
    sampleInBit = 0;
    currentBitIdx++;

    if (currentBitIdx >= totalTxBits) {
      // All bits transmitted — stop and center the DAC output.
      isTransmitting = false;
      dac_output_voltage(DAC_CHANNEL_1, 128);
      return;
    }

    // Select the tone for the next bit: MARK (1200 Hz) for a 1, SPACE (2200 Hz) for a 0.
    currentPhaseInc = (txBits[currentBitIdx] == 1) ? phaseIncMark : phaseIncSpace;
  }
}

// --- AX.25 encoder state ---
// The encoder converts the human-readable APRS payload into the exact
// bit sequence required by the AX.25 protocol, applying:
//   - HDLC framing (0x7E flag bytes)
//   - NRZI encoding (data is carried as transitions, not absolute levels)
//   - Bit stuffing (a 0 is inserted after every five consecutive 1-bits)
//   - CRC-16/FCS (X.25 style, inverted at the end)
uint16_t crc16;        // Running CRC-16 checksum over all encoded data bytes.
uint8_t nrziState = 1; // Current NRZI output level (toggles on every data 0-bit).
uint8_t onesCount = 0; // Count of consecutive 1-bits, used for bit stuffing.

// Resets all encoder state so a fresh packet can be built.
void resetEncoder() {
  totalTxBits = 0;
  crc16 = 0xFFFF;   // CRC init value per X.25/HDLC convention.
  nrziState = 1;
  onesCount = 0;
}

// Appends one raw NRZI-encoded bit to the transmit buffer.
// In NRZI, a data 0 causes a level transition (toggle), a data 1 causes
// no change. The actual voltage on the wire is therefore nrziState after this call.
void pushRawBit(uint8_t bit) {
  if (totalTxBits >= MAX_PACKET_BITS) return;  // Safety guard against buffer overflow.
  if (bit == 0) nrziState ^= 1;                // NRZI: toggle on data 0.
  txBits[totalTxBits++] = nrziState;
}

// Appends one HDLC flag byte (0x7E = 01111110 LSB-first) to the buffer.
// Flags mark the start and end of an AX.25 frame. After a flag, the
// bit-stuffing counter resets so the run of ones in the flag doesn't
// combine with the run of ones in the next byte.
void pushFlag() {
  uint8_t flag = 0x7E;
  for (int i = 0; i < 8; i++) pushRawBit((flag >> i) & 0x01);
  onesCount = 0;
}

// Appends one data byte to the buffer, LSB-first, applying:
//   - CRC-16 accumulation (if updateCrc is true)
//   - Bit stuffing: after five consecutive 1-bits, a 0 is inserted.
// Set updateCrc=false only for the final FCS bytes themselves (they must
// not feed back into the CRC calculation).
void pushDataByte(uint8_t b, bool updateCrc) {
  for (int i = 0; i < 8; i++) {
    uint8_t bit = (b >> i) & 0x01;
    if (updateCrc) {
      // X.25-style CRC-16: each data bit is XORed into the low end of the
      // register, which is then shifted right; polynomial 0x8408 is applied
      // when the XORed bit is 1. (Equivalent to the reflected form of 0x1021.)
      uint8_t xorBit = (crc16 ^ bit) & 0x01;
      crc16 >>= 1;
      if (xorBit) crc16 ^= 0x8408;
    }
    pushRawBit(bit);
    // Bit stuffing: AX.25/HDLC inserts a 0 after five consecutive 1-bits
    // to prevent the data from resembling a flag pattern.
    if (bit == 1) {
      onesCount++;
      if (onesCount == 5) {
        pushRawBit(0);   // Stuffed bit — not counted toward CRC or stuffing.
        onesCount = 0;
      }
    } else {
      onesCount = 0;
    }
  }
}

// Encodes one AX.25 address field (callsign + SSID) into the bit buffer.
// AX.25 addresses are 7 bytes: 6 bytes of callsign (space-padded, shifted
// left 1 bit) plus 1 SSID byte. The SSID byte format is:
//   bit 0: C/H (Command/Hframe) bit — set to 1 for the last address.
//   bits 1-4: SSID value (0-15), shifted left 1.
//   bits 5-7: fixed 0b011 pattern (the low 3 bits of every AX.25 address).
// All callsign characters are shifted left by 1 because AX.25 transmits
// them LSB-first with the low bit reserved (always 0 in the callsign bytes).
void encodeAddress(const char* call, uint8_t ssid, bool isLast) {
  char padded[6] = {' ', ' ', ' ', ' ', ' ', ' '};
  for (int i = 0; i < 6 && call[i] != '\0'; i++) {
    padded[i] = toupper(call[i]);
  }
  for (int i = 0; i < 6; i++) {
    pushDataByte(padded[i] << 1, true);  // Shift left 1: AX.25 convention.
  }
  // SSID byte: 0x60 = 0b01100000 (fixed pattern in upper bits),
  // SSID << 1 places the 4-bit SSID value, and the C/H bit goes in bit 0.
  uint8_t ssidByte = 0x60 | ((ssid & 0x0F) << 1) | (isLast ? 0x01 : 0x00);
  pushDataByte(ssidByte, true);
}

// Builds a complete AX.25 APRS position packet and transmits it as AFSK audio.
//
// Packet structure (in order):
//   1. 45 flag bytes (0x7E) — preamble to wake up listeners and let them
//      synchronize. APRS convention uses a long preamble; 45 is a common choice.
//   2. Address fields: "APRS" (the digipeater/TCX that will relay), then the
//      station callsign, then two digipeater path entries.
//   3. Control field 0x03 (UI frame, no sequence — standard for APRS without
//      connection-oriented framing).
//   4. Protocol ID 0xF0 (no layer-3 protocol — APRS uses this for position items).
//   5. The information field: the formatted position payload (see formatAprsPosition).
//   6. CRC-16 FCS: two bytes, LSB first, inverted (~crc16). These bytes are
//      pushed with updateCrc=false so they don't feed back into the CRC itself.
//   7. Two trailing flag bytes (0x7E) to close the frame.
//
// After encoding, the function keys PTT, waits txDelayMs for the radio to
// stabilize, then lets the timer ISR play out the bitstream. It blocks
// (via yield()) until transmission is complete, then waits txTailMs before
// un-keying PTT so the radio doesn't cut off the last tone.
void buildAndSendAprsPacket(const char* payload) {
  resetEncoder();

  // Preamble: many flag bytes so receivers can lock onto the signal.
  for (int i = 0; i < 45; i++) pushFlag();

  // AX.25 address fields. The first address is always "APRS" (the relay
  // digipeater or TCX server). The remaining addresses are the station
  // callsign and the digipeater path. isLast=true marks the final address
  // by setting the C/H bit in the SSID byte.
  encodeAddress("APRS", 0, false);
  encodeAddress(cfg.callsign, cfg.ssid, false);
  encodeAddress(cfg.digi1, cfg.digi1Ssid, false);
  encodeAddress(cfg.digi2, cfg.digi2Ssid, true);

  // Control field: 0x03 = Unnumbered Information (UI) frame, no ACK expected.
  pushDataByte(0x03, true);
  // Protocol ID: 0xF0 means "no layer-3 protocol following" — standard for
  // APRS position/beacon items.
  pushDataByte(0xF0, true);

  // Information field: the human-readable APRS payload (position + comment).
  for (size_t i = 0; i < strlen(payload); i++) {
    pushDataByte((uint8_t)payload[i], true);
  }

  // Frame Check Sequence: CRC-16, inverted, sent LSB first.
  // updateCrc=false prevents these two bytes from being folded back into the CRC.
  uint16_t finalCrc = ~crc16;
  pushDataByte(finalCrc & 0xFF, false);
  pushDataByte((finalCrc >> 8) & 0xFF, false);

  // Closing flags.
  pushFlag();
  pushFlag();

  // Keep a human-readable copy of what was sent (shown on the web config page).
  snprintf(lastPacketStr, sizeof(lastPacketStr), "%s-%u>APRS,%s-%u,%s-%u:%s",
           cfg.callsign, cfg.ssid, cfg.digi1, cfg.digi1Ssid, cfg.digi2, cfg.digi2Ssid, payload);
  Serial.print("TX: ");
  Serial.println(lastPacketStr);

  // Key the radio and give it time to reach full transmit power.
  digitalWrite(PTT_PIN, HIGH);
  delay(cfg.txDelayMs);

  // Reset the playback state so the ISR starts from the beginning of the buffer.
  currentBitIdx = 0;
  sampleInBit = 0;
  phaseAcc = 0;
  currentPhaseInc = (txBits[0] == 1) ? phaseIncMark : phaseIncSpace;

  // Let the hardware timer ISR generate the audio. yield() keeps the
  // FreeRTOS/ESP32 background tasks (WiFi, etc.) running while we wait.
  isTransmitting = true;
  while (isTransmitting) {
    yield();
  }

  // Tail delay: keep PTT keyed a bit longer so the radio doesn't clip the
  // final tone, then un-key.
  delay(cfg.txTailMs);
  digitalWrite(PTT_PIN, LOW);
}

// Formats an APRS position string from geographic coordinates.
//
// APRS position format (without messaging):
//   !<DDMM.MM><N/S><symbolTable><DDMM.MM><E/W><symbolCode>[extensions] [comment]
//   where:
//     DDMM.MM = degrees and decimal minutes (the "!" prefix means "modern
//               position, no DDd.mm.mm formatting — this is the classic
//               latitude/longitude position item format).
//     N/S, E/W = hemisphere indicators.
//     symbolTable + symbolCode = the two-character APRS symbol pair.
//     extensions = optional course/speed/altitude data.
//     comment = free text appended after a space.
//
// Parameters:
//   lat, lng   — decimal-degree coordinates (sign indicates hemisphere).
//   course      — course over ground in degrees (0-360), 3 digits zero-padded.
//   speedKnots  — speed in knots, 3 digits zero-padded.
//   altFeet     — altitude in feet, 6 digits zero-padded (A= prefix).
//
// The course/speed and altitude extensions are controlled by the
// cfg.includeCourseSpeed and cfg.includeAltitude flags.
void formatAprsPosition(char* buffer, size_t bufLen, double lat, double lng, int course, int speedKnots, long altFeet) {
  // Determine hemisphere letters from the sign of the coordinates.
  char latHem = (lat >= 0) ? 'N' : 'S';
  char lngHem = (lng >= 0) ? 'E' : 'W';

  // Work with absolute values from here on; the hemisphere letters carry
  // the directional information.
  lat = fabs(lat);
  lng = fabs(lng);

  // Split decimal degrees into whole degrees + decimal minutes.
  // APRS uses the DDMM.MM format (degrees + decimal minutes), not
  // degrees-minutes-seconds.
  int latDeg = (int)lat;
  double latMin = (lat - latDeg) * 60.0;
  int lngDeg = (int)lng;
  double lngMin = (lng - lngDeg) * 60.0;

  // Build the core position part: "!DDMM.MM<N/S><symTable>DDMM.MM<E/W><symCode>"
  // The "!" prefix indicates a modern position item (no Messaging).
  char posPart[32];
  snprintf(posPart, sizeof(posPart), "!%02d%05.2f%c%c%03d%05.2f%c%c",
           latDeg, latMin, latHem, cfg.symTable,
           lngDeg, lngMin, lngHem, cfg.symCode);

  // Build the optional extensions (course/speed and/or altitude).
  // These are appended directly after the position, before the comment.
  char extraPart[48] = "";
  if (cfg.includeCourseSpeed && cfg.includeAltitude) {
    // Course/speed format: DD/MMMMM (course in degrees, speed in knots).
    // Altitude format: A=DDDDDD (feet, zero-padded to 6 digits).
    snprintf(extraPart, sizeof(extraPart), "%03d/%03d/A=%06ld", course, speedKnots, altFeet);
  } else if (cfg.includeCourseSpeed) {
    snprintf(extraPart, sizeof(extraPart), "%03d/%03d", course, speedKnots);
  } else if (cfg.includeAltitude) {
    snprintf(extraPart, sizeof(extraPart), "A=%06ld", altFeet);
  }

  // Assemble the final payload: position + extensions + (space) + comment.
  // A space separator is inserted only if there are extensions present.
  snprintf(buffer, bufLen, "%s%s%s%s",
           posPart, extraPart, (extraPart[0] ? " " : ""), cfg.comment);
}

// Sends a beacon using the current position source.
// Returns true if a packet was transmitted, false if no valid GPS fix
// was available (and fixed-position mode is disabled).
//
// Position source selection:
//   - If cfg.useFixedPos is true, the fixed lat/lng from config is used
//     (course, speed, and altitude are all zeroed in that case).
//   - Otherwise, a live GPS fix is required. The fix must be valid AND
//     less than 3000 ms old (3 seconds) to be considered fresh. If the
//     fix is stale or invalid, no packet is sent and false is returned.
bool sendCurrentBeacon() {
  if (cfg.useFixedPos) {
    // Fixed-position mode: transmit the configured coordinates with no
    // course/speed/altitude (all zeros).
    char payload[128];
    formatAprsPosition(payload, sizeof(payload), cfg.fixedLat, cfg.fixedLng, 0, 0, 0);
    buildAndSendAprsPacket(payload);
    return true;
  }

  // GPS mode: require a valid and recent fix before transmitting.
  // The 3000 ms age threshold prevents transmitting a very old position
  // after the GPS has lost lock.
  if (gps.location.isValid() && gps.location.age() < 3000) {
    char payload[128];
    formatAprsPosition(payload, sizeof(payload),
                       gps.location.lat(), gps.location.lng(),
                       (int)gps.course.deg(), (int)gps.speed.knots(), (long)gps.altitude.feet());
    buildAndSendAprsPacket(payload);
    return true;
  }
  return false;  // No valid GPS fix — caller should retry later.
}

// =====================================================================
// WEB CONFIGURATION INTERFACE
// =====================================================================
// The ESP32 runs a small built-in web server (port 80) so that any device
// on the setup Wi-Fi network can configure the beacon through a browser.
// Three routes are registered in setup():
//   GET  /      — handleRoot: renders the configuration form.
//   POST /save   — handleSave: applies submitted form values and saves to flash.
//   POST /test   — handleTest: immediately transmits one test beacon.

// Escapes HTML special characters in user-supplied strings before embedding
// them in the config page, preventing broken markup or XSS if a value contains
// characters like < > & or ".
String htmlEscape(const char* s) {
  String out = String(s);
  out.replace("&", "&amp;");
  out.replace("\"", "&quot;");
  out.replace("<", "&lt;");
  out.replace(">", "&gt;");
  return out;
}

// Serves the main configuration page (GET /).
// Builds a single self-contained HTML page (inline CSS, no external assets)
// that includes:
//   - A status card showing current GPS lock state and the last transmitted packet.
//   - A form for station identity, digipeater path, symbol, and comment.
//   - A form for beacon timing, fixed-position override, and payload options.
//   - A "Transmit Test Packet Now" button (posts to /test).
// All user-editable values are pre-filled from the current cfg and HTML-escaped.
void handleRoot() {
  // Build a human-readable GPS status line for the status card.
  String gpsStatus = gps.location.isValid()
    ? ("Lock (" + String(gps.satellites.value()) + " sats): " + String(gps.location.lat(), 5) + ", " + String(gps.location.lng(), 5))
    : "No GPS Fix";

  String page = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>ESP32 APRS Beacon</title><style>"
                "body{font-family:sans-serif;max-width:560px;margin:20px auto;padding:0 14px;background:#14171c;color:#e6edf3}"
                "input,select,button{width:100%;padding:8px;margin:5px 0 12px;border-radius:6px;border:1px solid #30363d;background:#0d1117;color:#e6edf3;box-sizing:border-box}"
                ".row{display:flex;gap:10px}.row>div{flex:1}"
                ".chk{display:flex;align-items:center;gap:8px;margin:8px 0}.chk input{width:auto;margin:0}"
                ".card{background:#1c2128;padding:14px;border-radius:8px;margin-bottom:14px;border:1px solid #30363d}"
                "button{background:#238636;border:none;font-weight:bold;cursor:pointer}"
                "button.sec{background:#30363d}"
                "code{word-break:break-all;color:#79c0ff}"
                "</style></head><body>"
                "<h2>ESP32 APRS Beacon Config</h2>"
                "<div class='card'><div><b>GPS:</b> " + gpsStatus + "</div>"
                "<div style='margin-top:6px'><b>Last TX:</b> <code>" + htmlEscape(lastPacketStr) + "</code></div></div>"
                "<form method='POST' action='/save'><div class='card'><h3>Station & Path</h3>"
                "<div class='row'><div><label>Callsign</label><input name='call' maxlength='9' value='" + htmlEscape(cfg.callsign) + "'></div>"
                "<div><label>SSID (0-15)</label><input type='number' name='ssid' min='0' max='15' value='" + String(cfg.ssid) + "'></div></div>"
                "<div class='row'><div><label>Digi 1</label><input name='d1' maxlength='9' value='" + htmlEscape(cfg.digi1) + "'></div>"
                "<div><label>Digi 1 SSID</label><input type='number' name='d1s' min='0' max='15' value='" + String(cfg.digi1Ssid) + "'></div></div>"
                "<div class='row'><div><label>Digi 2</label><input name='d2' maxlength='9' value='" + htmlEscape(cfg.digi2) + "'></div>"
                "<div><label>Digi 2 SSID</label><input type='number' name='d2s' min='0' max='15' value='" + String(cfg.digi2Ssid) + "'></div></div>"
                "<div class='row'><div><label>Symbol Table</label><input name='st' maxlength='1' value='" + String(cfg.symTable) + "'></div>"
                "<div><label>Symbol Code</label><input name='sc' maxlength='1' value='" + String(cfg.symCode) + "'></div></div>"
                "<label>Comment</label><input name='cmt' maxlength='45' value='" + htmlEscape(cfg.comment) + "'></div>"
                "<div class='card'><h3>GPS & Beacon Timing</h3>"
                "<label>Beacon Interval (sec, 10-3600)</label><input type='number' name='intv' min='10' max='3600' value='" + String(cfg.intervalSec) + "'>"
                "<div class='row'><div><label>TX Delay (ms)</label><input type='number' name='txd' min='50' max='2000' value='" + String(cfg.txDelayMs) + "'></div>"
                "<div><label>TX Tail (ms)</label><input type='number' name='txt' min='10' max='1000' value='" + String(cfg.txTailMs) + "'></div></div>"
                "<div class='chk'><input type='checkbox' name='fixp' value='1'" + String(cfg.useFixedPos ? " checked" : "") + "><span>Use Fixed Coordinates instead of GPS</span></div>"
                "<div class='row'><div><label>Fixed Lat</label><input type='number' step='any' name='flat' value='" + String(cfg.fixedLat, 6) + "'></div>"
                "<div><label>Fixed Lng</label><input type='number' step='any' name='flng' value='" + String(cfg.fixedLng, 6) + "'></div></div>"
                "<div class='chk'><input type='checkbox' name='cs' value='1'" + String(cfg.includeCourseSpeed ? " checked" : "") + "><span>Include Course / Speed</span></div>"
                "<div class='chk'><input type='checkbox' name='alt' value='1'" + String(cfg.includeAltitude ? " checked" : "") + "><span>Include Altitude</span></div></div>"
                "<button type='submit'>Save Settings</button></form>"
                "<form method='POST' action='/test'><button class='sec' type='submit'>Transmit Test Packet Now</button></form>"
                "</body></html>";

  server.send(200, "text/html", page);
}

// Handles the configuration form submission (POST /save).
// Reads each form field, clamps numeric values to safe ranges, updates the
// in-memory cfg, persists everything to flash, then redirects back to "/"
// (HTTP 303) so the browser re-renders the form with the new values.
//
// Note: checkboxes only submit when checked, so server.hasArg("fixp") etc.
// is used to detect whether a checkbox was ticked.
void handleSave() {
  // --- Station identity & path ---
  if (server.hasArg("call")) strlcpy(cfg.callsign, server.arg("call").c_str(), sizeof(cfg.callsign));
  if (server.hasArg("ssid")) cfg.ssid = constrain(server.arg("ssid").toInt(), 0, 15);
  if (server.hasArg("d1")) strlcpy(cfg.digi1, server.arg("d1").c_str(), sizeof(cfg.digi1));
  if (server.hasArg("d1s")) cfg.digi1Ssid = constrain(server.arg("d1s").toInt(), 0, 15);
  if (server.hasArg("d2")) strlcpy(cfg.digi2, server.arg("d2").c_str(), sizeof(cfg.digi2));
  if (server.hasArg("d2s")) cfg.digi2Ssid = constrain(server.arg("d2s").toInt(), 0, 15);
  if (server.hasArg("cmt")) strlcpy(cfg.comment, server.arg("cmt").c_str(), sizeof(cfg.comment));
  // Symbol table and code are single characters; grab the first byte if present.
  if (server.hasArg("st") && server.arg("st").length() > 0) cfg.symTable = server.arg("st")[0];
  if (server.hasArg("sc") && server.arg("sc").length() > 0) cfg.symCode = server.arg("sc")[0];

  // --- Beacon timing (clamped to safe ranges) ---
  if (server.hasArg("intv")) cfg.intervalSec = constrain(server.arg("intv").toInt(), 10, 3600);
  if (server.hasArg("txd")) cfg.txDelayMs = constrain(server.arg("txd").toInt(), 50, 2000);
  if (server.hasArg("txt")) cfg.txTailMs = constrain(server.arg("txt").toInt(), 10, 1000);

  // --- Position source & payload options ---
  // Checkboxes submit a value only when checked; absence means unchecked.
  cfg.useFixedPos = server.hasArg("fixp");
  if (server.hasArg("flat")) cfg.fixedLat = server.arg("flat").toDouble();
  if (server.hasArg("flng")) cfg.fixedLng = server.arg("flng").toDouble();
  cfg.includeCourseSpeed = server.hasArg("cs");
  cfg.includeAltitude = server.hasArg("alt");

  // Persist to flash and redirect back to the config page.
  saveConfig();
  server.sendHeader("Location", "/");
  server.send(303);
}

// Handles the "Transmit Test Packet Now" button (POST /test).
// Attempts to send a live beacon; if no GPS fix is available (and fixed-position
// mode is off), it falls back to transmitting the fixed coordinates so the
// user always gets audible/RF feedback that the transmitter works.
void handleTest() {
  if (!sendCurrentBeacon()) {
    // Fallback: no GPS fix, so send the fixed-coordinate position instead.
    char payload[128];
    formatAprsPosition(payload, sizeof(payload), cfg.fixedLat, cfg.fixedLng, 0, 0, 0);
    buildAndSendAprsPacket(payload);
  }
  server.sendHeader("Location", "/");
  server.send(303);
}

// =====================================================================
// SETUP & LOOP
// =====================================================================
// One-time initialization, called by the ESP32 core after boot.
void setup() {
  // --- Serial & GPS ---
  Serial.begin(115200);  // USB/serial console for debug output.
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);  // UART2 for the GPS module.

  // --- PTT ---
  pinMode(PTT_PIN, OUTPUT);
  digitalWrite(PTT_PIN, LOW);  // Ensure the radio is not keyed at boot.

  // --- Configuration ---
  loadConfig();  // Load saved settings from flash (or defaults if none exist).

  // --- DAC / AFSK tone generation ---
  // Pre-compute one full cycle of a sine wave into the lookup table.
  // 128 is the DAC center voltage; 115 is the peak amplitude (keeps output
  // within 13..243 to avoid clipping at the rails).
  for (int i = 0; i < 256; i++) {
    sineTable[i] = (uint8_t)(128.0 + 115.0 * sin((2.0 * PI * i) / 256.0));
  }
  dac_output_enable(DAC_CHANNEL_1);
  dac_output_voltage(DAC_CHANNEL_1, 128);  // Rest the DAC at center voltage.

  // Compute the phase increments that produce MARK and SPACE tones at the
  // desired frequencies. Formula: increment = (freq << 32) / sampleRate.
  // This is fixed-point arithmetic: the top 32 bits of the accumulator
  // determine the output frequency, giving exact tone generation without
  // floating-point math inside the ISR.
  phaseIncMark  = (uint32_t)(((uint64_t)MARK_FREQ  << 32) / SAMPLE_RATE);
  phaseIncSpace = (uint32_t)(((uint64_t)SPACE_FREQ << 32) / SAMPLE_RATE);
  currentPhaseInc = phaseIncMark;

  // Start the hardware timer that drives the DAC at SAMPLE_RATE Hz.
  // timerBegin(SAMPLE_RATE) configures the timer's clock so that each tick
  // is exactly 1/SAMPLE_RATE seconds; timerAlarm(..., 1, true, 0) then fires
  // the ISR once per tick (auto-reloading), giving us the sample rate.
  afskTimer = timerBegin(SAMPLE_RATE);
  timerAttachInterrupt(afskTimer, &onAfskTimer);
  timerAlarm(afskTimer, 1, true, 0);

  // --- Wi-Fi access point & web server ---
  WiFi.mode(WIFI_AP);  // Soft Access Point mode for standalone configuration.
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());  // Usually 192.168.4.1 — print so the user can connect.

  // Register web server routes.
  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/test", HTTP_POST, handleTest);
  server.begin();
}

// Timestamp (in millis) of the last successful beacon transmission.
unsigned long lastBeaconTime = 0;

// Main loop: serves web requests, feeds the GPS parser, and fires beacons
// on the configured interval.
void loop() {
  server.handleClient();  // Process any pending incoming browser requests.

  // Drain the GPS UART into the TinyGPSPlus parser. This is non-blocking
  // in the sense that it only reads available bytes; if no data is present
  // it returns immediately.
  while (GPSSerial.available() > 0) {
    gps.encode(GPSSerial.read());
  }

  // Beacon timing: check whether the configured interval has elapsed.
  unsigned long intervalMs = (unsigned long)cfg.intervalSec * 1000UL;
  if (millis() - lastBeaconTime >= intervalMs) {
    if (sendCurrentBeacon()) {
      // Successful transmission — record the time so the next beacon fires
      // a full interval from now.
      lastBeaconTime = millis();
    } else {
      // No valid GPS fix. Log the wait and adjust lastBeaconTime so that the
      // next attempt happens in ~5 seconds rather than waiting a full interval.
      // (Subtracting intervalMs - 5000 makes millis() - lastBeaconTime >= intervalMs
      //  true again after only 5 seconds.)
      Serial.println("Waiting for valid GPS lock...");
      lastBeaconTime = millis() - (intervalMs - 5000UL);
    }
  }
}
