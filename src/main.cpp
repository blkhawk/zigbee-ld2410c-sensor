/*
 * Zigbee presence sensor
 * Board:  Seeed Studio XIAO ESP32-C6 (same as ../zigbee-led-status-display)
 * Sensor: HLK-LD2410C 24 GHz radar, connected by UART only (OUT pin unused)
 * Core:   Arduino-ESP32 4.0.x
 *
 * At start-up the ESP reads the radar's parameters and, if they differ from
 * the settings below, writes them (the radar keeps them in its own flash, so
 * this normally happens once). Presence comes from the radar's report frames
 * (~10 per second): any moving or stationary target = occupied. It is
 * reported as a Zigbee occupancy sensor.
 *
 * Zigbee, joined as an END DEVICE (mains powered, receiver always on, so
 * settings written from the hub arrive at once; not a router, so no other
 * devices route through it):
 *   endpoint 10: Occupancy Sensing (server), the state is re-sent every
 *                5 minutes so a lost report does not stick
 *   endpoint 11: On/Off switch (client): sends On when presence starts and
 *                Off when it clears, to whatever is bound to it (in ZHA:
 *                Manage Zigbee device -> Bindings). Nothing is sent while
 *                nothing is bound.
 *   endpoint 12: Analog Output "Detection range" (m), set from the hub
 *   endpoint 13: Illuminance Measurement from an LDR on A0 (relative level
 *                0..1000, not calibrated lux)
 *   endpoint 14: Analog Output "Dark threshold", set from the hub
 * If the radar stops sending data, presence is reported clear (fail-safe:
 * lights go off rather than staying on forever).
 *
 * Light gating of the On/Off switch: On is only sent when presence starts
 * while it is dark (level <= dark threshold), or, with DUSK_SWITCH_ON, when it
 * gets dark while someone is present. Brightness never sends Off (the light
 * we switched on would otherwise switch itself off); Off is always sent when
 * presence clears. The occupancy sensor itself is never gated.
 *
 * BOOT button (GPIO9), or an external push button from D1 (GPIO1) to GND:
 *   short press -> print status
 *   hold > 3 s  -> leave the Zigbee network (factory reset) and reboot
 *
 * Onboard LED (GPIO15): blinks while searching for a network; once joined it
 * mirrors the reported occupancy.
 */

#include <Arduino.h>

#ifndef ZIGBEE_MODE_ED
#error "ZIGBEE_MODE_ED not defined: check build_flags in platformio.ini"
#endif

#include "Zigbee.h"
#include <Preferences.h>
#include "ld2410_proto.h"

/* ------------------------------------------------------------------ */
/* Configuration                                                      */
/* ------------------------------------------------------------------ */

// Radar settings (written to the radar if they differ).
// Range: gates 0..8 at 0.75 m each; detection ends at (gate + 1) * 0.75 m, so
// 5 = 4.5 m and 8 = the full ~6 m. The radar accepts 2..8. Moving and static
// targets use the same limit. This is only the default: the range can be
// changed from the hub ("Detection range" number in ZHA) and is then kept in
// flash.
static constexpr uint8_t DEFAULT_MAX_GATE = 5;
static constexpr uint8_t MIN_GATE = 2, MAX_GATE = 8;
static constexpr float GATE_M = 0.75f;
// Energy thresholds per gate, 0..100: a target is detected when its energy
// is above the threshold, so LOWER = MORE SENSITIVE. Set low for testing.
// Near 0 the radar reports background noise as presence all the time; the
// target log shows the energies to tune against. (Hi-Link defaults: moving
// 50 50 40 30 20 15 15 15 15, static 0 0 40 40 30 30 20 20 20.)
static constexpr uint8_t MOVING_THRESHOLD[ld2410::GATES] = {50, 50, 40, 30, 20, 15, 15, 15, 15};
// Gates 0 and 1 have no static detection; the radar ignores those values.
static constexpr uint8_t STATIC_THRESHOLD[ld2410::GATES] = {0, 0, 40, 40, 30, 30, 20, 20, 20};
// How long the radar keeps reporting a target after it was last detected,
// in seconds (Hi-Link default 5).
// This is only the default: the value can be changed from the hub (ZHA shows
// it as "Occupied to unoccupied delay" on the device page) and is then kept
// in flash.
static constexpr uint16_t DEFAULT_NO_ONE_SECONDS = 30;

// Log target data (state, distances, energies) for tuning: on every state
// change, and every TARGET_LOG_MS while someone is detected.
#define LOG_TARGET 1
static constexpr uint32_t TARGET_LOG_MS = 1000;

// Radar UART: the LD2410C's TX goes to our RX. 3.3 V levels, 256000 baud.
static constexpr int RADAR_RX_GPIO = 17;  // XIAO D7 <- radar TX
static constexpr int RADAR_TX_GPIO = 16;  // XIAO D6 -> radar RX
static constexpr uint32_t RADAR_BAUD = 256000;
static constexpr uint32_t ACK_TIMEOUT_MS = 500;
static constexpr uint32_t REPORT_TIMEOUT_MS = 3000;  // no reports -> radar lost
static constexpr uint32_t RETRY_INTERVAL_MS = 3000;  // between set-up attempts

static constexpr uint8_t OCCUPANCY_ENDPOINT = 10;
static constexpr uint8_t SWITCH_ENDPOINT = 11;
static constexpr uint8_t RANGE_ENDPOINT = 12;
static constexpr uint8_t LIGHT_ENDPOINT = 13;
static constexpr uint8_t DARK_THRESHOLD_ENDPOINT = 14;

// LDR: 3V3 -- LDR -- A0 -- 100 k -- GND (brighter = higher level).
static constexpr uint8_t LDR_PIN = A0;                 // D0 / GPIO0
static constexpr uint32_t LIGHT_SAMPLE_MS = 500;
static constexpr uint32_t LIGHT_REPORT_MIN_MS = 10000;  // at most every 10 s on change
static constexpr uint16_t LIGHT_REPORT_DELTA = 20;      // level change that triggers a report
// Dark threshold default: 1000 = always dark, i.e. no light gating until it
// is set from the hub. Kept in flash once set.
static constexpr uint16_t DEFAULT_DARK_THRESHOLD = 1000;
// Also send On when it gets dark while someone is present (after it has been
// dark for DUSK_CONFIRM_MS, so a passing shadow does not do it).
static constexpr bool DUSK_SWITCH_ON = true;
static constexpr uint32_t DUSK_CONFIRM_MS = 10000;
// Re-entry: if presence starts again within this time after we switched the
// light off, it counts as dark without asking the LDR. The LDR is still slow
// to go dark after the lamp turns off, and daylight hardly changes meanwhile.
static constexpr uint32_t RETRIGGER_WINDOW_MS = 30000;
static constexpr uint32_t RESEND_INTERVAL_MS = 5UL * 60 * 1000;  // re-send occupancy
static constexpr uint8_t BOOT_BUTTON = 9;          // BOOT_PIN on XIAO ESP32-C6
static constexpr uint8_t EXT_BUTTON = D1;          // GPIO1: external button to GND, same function
static constexpr uint8_t USER_LED = 15;            // LED_BUILTIN (orange)
static constexpr bool USER_LED_ACTIVE_LOW = true;

static const char *MANUFACTURER = "DIY";
static const char *MODEL = "ZBRadarLD2410C";

/* ------------------------------------------------------------------ */
/* State                                                              */
/* ------------------------------------------------------------------ */

// Occupancy endpoint with the standard, writable "PIR occupied to unoccupied
// delay" attribute (0x0406 / 0x0010). The hub writes it in seconds; the value
// is handed to loop(), which sets it as the radar's no-one duration (this
// callback runs in the Zigbee task, where the radar UART must not be used).
class RadarOccupancySensor : public ZigbeeOccupancySensor {
public:
  explicit RadarOccupancySensor(uint8_t endpoint) : ZigbeeOccupancySensor(endpoint) {}

  // Before Zigbee.addEndpoint(): adds the attribute with its start value.
  bool addDelayAttribute(uint16_t seconds) {
    _delay = seconds;
    return configureEpClusterAttr("addDelayAttribute", EZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING, EZB_ZCL_CLUSTER_SERVER,
                                  EZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_OCCUPIED_TO_UNOCCUPIED_DELAY_ID, &_delay,
                                  ezb_zcl_occupancy_sensing_cluster_desc_add_attr);
  }

  // True once after the hub wrote a new delay.
  bool takeNewDelay(uint16_t &seconds) {
    if (!_delayWritten) return false;
    _delayWritten = false;
    seconds = _newDelay;
    return true;
  }

protected:
  void zbAttributeSet(const ezb_zcl_set_attr_value_message_t *message) override {
    if (message->info.cluster_id == EZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING &&
        message->in.attribute.id == EZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_OCCUPIED_TO_UNOCCUPIED_DELAY_ID &&
        message->in.attribute.data.type == EZB_ZCL_ATTR_TYPE_UINT16) {
      _newDelay = *(const uint16_t *)message->in.attribute.data.value;
      _delayWritten = true;
    }
  }

private:
  uint16_t _delay = 0;
  volatile uint16_t _newDelay = 0;
  volatile bool _delayWritten = false;
};

static RadarOccupancySensor zbOccupancy(OCCUPANCY_ENDPOINT);
static Preferences prefs;
static uint16_t noOneSeconds = DEFAULT_NO_ONE_SECONDS;  // current setting
static ZigbeeSwitch zbSwitch(SWITCH_ENDPOINT);

// Detection range as a standard Analog Output (in metres), which ZHA shows as
// a number entity named after the description.
// Settings as a standard Analog Output, which ZHA shows as a number entity
// named after the description.
class NumberSetting : public ZigbeeAnalog {
public:
  NumberSetting(uint8_t endpoint, uint16_t bacnetUnits) : ZigbeeAnalog(endpoint), _units(bacnetUnits) {}

  // Before Zigbee.addEndpoint(), after addAnalogOutput().
  bool configure(float value) {
    _value = value;
    return configureEpClusterAttr("NumberSetting", EZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, EZB_ZCL_CLUSTER_SERVER,
                                  EZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, &_value,
                                  ezb_zcl_analog_output_cluster_desc_add_attr) &&
           configureEpClusterAttr("NumberSetting", EZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, EZB_ZCL_CLUSTER_SERVER,
                                  EZB_ZCL_ATTR_ANALOG_OUTPUT_ENGINEERING_UNITS_ID, &_units,
                                  ezb_zcl_analog_output_cluster_desc_add_attr);
  }

private:
  float _value = 0;
  uint16_t _units = 0;
};

static constexpr uint16_t BACNET_METRES = 31, BACNET_NO_UNITS = 95;
static NumberSetting zbRange(RANGE_ENDPOINT, BACNET_METRES);
static uint8_t maxGate = DEFAULT_MAX_GATE;  // current setting
// Range written from the hub, handed from the Zigbee task to loop().
static volatile float newRangeM = 0;
static volatile bool rangeWritten = false;

static float gateToMetres(uint8_t gate) {
  return (gate + 1) * GATE_M;
}

static uint8_t metresToGate(float m) {
  long g = lroundf(m / GATE_M) - 1;
  if (g < MIN_GATE) g = MIN_GATE;
  if (g > MAX_GATE) g = MAX_GATE;
  return (uint8_t)g;
}

static ZigbeeIlluminanceSensor zbLight(LIGHT_ENDPOINT);
static NumberSetting zbDarkThreshold(DARK_THRESHOLD_ENDPOINT, BACNET_NO_UNITS);
static uint16_t darkThreshold = DEFAULT_DARK_THRESHOLD;  // current setting
static volatile float newDarkThreshold = 0;
static volatile bool darkThresholdWritten = false;
static float lightLevel = -1;            // 0..1000, average of 8 samples; < 0 = no reading yet
static uint32_t darkSinceMs = 0;         // 0 = not dark
static uint16_t lightRaw = 0, lightMv = 0;  // last ADC reading, for the log
static bool switchOnSent = false;        // On sent for the current presence
static uint32_t offAfterOnMs = 0;        // when Off followed our On; 0 = none

static HardwareSerial &radarSerial = Serial1;
static ld2410::Parser parser;

static bool occupied = false;
static bool occupancyKnown = false;
static bool lastConnected = false;
static uint32_t lastOccupancySentMs = 0;

static bool radarReady = false;     // set up, reports arriving
static uint32_t lastReportMs = 0;
static uint32_t lastSetupAttempt = 0;
static uint32_t reportCount = 0;
static char firmware[32] = "?";

static void writeUserLed(bool on) {
  digitalWrite(USER_LED, (on != USER_LED_ACTIVE_LOW) ? HIGH : LOW);
}

static const char *stateName(uint8_t s) {
  switch (s) {
    case ld2410::NONE: return "none";
    case ld2410::MOVING: return "moving";
    case ld2410::STATIONARY: return "stationary";
    case ld2410::BOTH: return "moving+stationary";
    default: return "?";
  }
}

/* ------------------------------------------------------------------ */
/* Presence -> Zigbee                                                 */
/* ------------------------------------------------------------------ */

static void sendOccupancy() {
  zbOccupancy.setOccupancy(occupied);
  zbOccupancy.report();
  lastOccupancySentMs = millis();
}

// On/Off commands to the devices bound to the switch endpoint. Only sent on
// a change, never repeated: a light switched by hand stays that way until
// presence changes.
static void sendSwitchCommand(bool on) {
  if (!zbSwitch.bound()) return;
  Serial.printf("[switch] sending %s to bound devices\n", on ? "On" : "Off");
  if (on) {
    zbSwitch.lightOn();
  } else {
    zbSwitch.lightOff();
  }
}

static bool isDark() {
  return lightLevel < 0 || darkThreshold >= 1000 || lightLevel <= darkThreshold;
}

static void setPresence(bool present, const char *why = nullptr) {
  if (occupancyKnown && present == occupied) return;
  occupied = present;
  occupancyKnown = true;
  Serial.printf("[presence] %s%s%s\n", present ? "OCCUPIED" : "clear", why ? " - " : "", why ? why : "");
  if (Zigbee.connected()) {
    sendOccupancy();
    bool reentry = offAfterOnMs != 0 && millis() - offAfterOnMs < RETRIGGER_WINDOW_MS;
    if (!present) {
      sendSwitchCommand(false);
      offAfterOnMs = switchOnSent ? (millis() | 1) : 0;
      switchOnSent = false;
    } else if (isDark() || reentry) {
      if (reentry && !isDark()) {
        Serial.printf("[switch] re-entry %lu s after Off, counting as dark (level %.0f)\n",
                      (unsigned long)((millis() - offAfterOnMs) / 1000), lightLevel);
      }
      sendSwitchCommand(true);
      switchOnSent = true;
    } else if (zbSwitch.bound()) {
      Serial.printf("[switch] bright (level %.0f > threshold %u), not switching on\n", lightLevel, darkThreshold);
    }
    writeUserLed(present);
  }
}

/* ------------------------------------------------------------------ */
/* Light (LDR)                                                        */
/* ------------------------------------------------------------------ */

// ZCL illuminance is 10000 * log10(lux) + 1; the relative level is sent as if
// it were lux, so ZHA shows 0..1000.
static uint16_t levelToMeasuredValue(float level) {
  if (level < 1) return 0;
  return (uint16_t)lroundf(10000.0f * log10f(level) + 1);
}

static void serviceLight() {
  static uint32_t lastSample = 0, lastReport = 0;
  static float lastReported = -1000;
  if (millis() - lastSample < LIGHT_SAMPLE_MS) return;
  lastSample = millis();

  uint32_t mv = 0, raw = 0;
  for (int i = 0; i < 8; i++) {
    raw += analogRead(LDR_PIN);
    mv += analogReadMilliVolts(LDR_PIN);
  }
  lightRaw = raw / 8;
  lightMv = mv / 8;
  float level = lightMv * 1000.0f / 3300.0f;
  if (level > 1000) level = 1000;
  lightLevel = level;  // no smoothing: the dusk rule has its own 10 s confirmation

  // Dusk: dark for a while with someone present and no On sent yet.
  bool dark = isDark();
  if (!dark) {
    darkSinceMs = 0;
  } else if (darkSinceMs == 0) {
    darkSinceMs = millis() | 1;
  }
  if (DUSK_SWITCH_ON && dark && occupied && !switchOnSent && Zigbee.connected() && zbSwitch.bound() &&
      millis() - darkSinceMs >= DUSK_CONFIRM_MS) {
    Serial.printf("[switch] got dark while present (level %.0f)\n", lightLevel);
    sendSwitchCommand(true);
    switchOnSent = true;
  }

  // Report on a real change (rate limited), and every RESEND_INTERVAL_MS.
  bool changed = fabsf(lightLevel - lastReported) >= LIGHT_REPORT_DELTA && millis() - lastReport >= LIGHT_REPORT_MIN_MS;
  if (Zigbee.connected() && (changed || millis() - lastReport >= RESEND_INTERVAL_MS)) {
    zbLight.setIlluminance(levelToMeasuredValue(lightLevel));
    zbLight.report();
    lastReport = millis();
    lastReported = lightLevel;
    Serial.printf("[light] level %.0f (%s, threshold %u) - A0 %u mV, raw %u\n", lightLevel, isDark() ? "dark" : "bright",
                  darkThreshold, lightMv, lightRaw);
  }
}

/* ------------------------------------------------------------------ */
/* Radar                                                              */
/* ------------------------------------------------------------------ */

static void logTarget(const ld2410::Target &t) {
  Serial.printf("[target] %-17s moving %4u cm e=%3u | stationary %4u cm e=%3u | distance %4u cm\n",
                stateName(t.state), t.movingDistCm, t.movingEnergy, t.staticDistCm, t.staticEnergy, t.detectDistCm);
}

static void onReport() {
  const ld2410::Target &t = parser.target;
  lastReportMs = millis();
  reportCount++;
#if LOG_TARGET
  static uint8_t lastState = 0xFF;
  static uint32_t lastLog = 0;
  if (t.state != lastState || (t.state != ld2410::NONE && millis() - lastLog >= TARGET_LOG_MS)) {
    lastState = t.state;
    lastLog = millis();
    logTarget(t);
  }
#endif
  if (radarReady) setPresence(t.state != ld2410::NONE);
}

// Reads and parses whatever the radar sent. Returns true if an ACK for
// `waitFor` arrived (0 = not waiting for one).
static bool pollRadar(uint16_t waitFor = 0) {
  bool gotAck = false;
  while (radarSerial.available()) {
    switch (parser.feed((uint8_t)radarSerial.read())) {
      case ld2410::Parser::Event::Report:
        onReport();
        break;
      case ld2410::Parser::Event::Ack:
        if (waitFor && parser.ackCommand == (waitFor | 0x0100)) {
          gotAck = true;
          return true;  // leave the ACK in the parser for the caller
        }
        break;
      case ld2410::Parser::Event::None:
        break;
    }
  }
  return gotAck;
}

// Sends a command and waits for its ACK. On success the ACK payload (after
// the 2-byte status) is in parser.ackPayload + 2.
static bool command(uint16_t cmd, const uint8_t *value = nullptr, size_t valueLen = 0) {
  uint8_t frame[64];
  size_t n = ld2410::buildCommand(frame, cmd, value, valueLen);
  radarSerial.write(frame, n);
  uint32_t start = millis();
  while (millis() - start < ACK_TIMEOUT_MS) {
    if (pollRadar(cmd)) {
      if (parser.ackPayloadLen >= 2 && ld2410::le16(parser.ackPayload) == 0) return true;
      Serial.printf("[radar] command 0x%04X failed (status 0x%04X)\n", cmd,
                    parser.ackPayloadLen >= 2 ? ld2410::le16(parser.ackPayload) : 0xFFFF);
      return false;
    }
    delay(1);
  }
  Serial.printf("[radar] command 0x%04X: no answer\n", cmd);
  return false;
}

static bool paramsMatch(const ld2410::Params &p) {
  if (p.maxMovingGate != maxGate || p.maxStaticGate != maxGate) return false;
  if (p.noOneSeconds != noOneSeconds) return false;
  for (uint8_t g = 0; g < ld2410::GATES; g++) {
    if (p.moving[g] != MOVING_THRESHOLD[g]) return false;
    if (g >= 2 && p.stat[g] != STATIC_THRESHOLD[g]) return false;  // 0, 1: not settable
  }
  return true;
}

static void printParams(const char *label, const ld2410::Params &p) {
  Serial.printf("[radar] %s: max gate moving %u static %u, no-one %u s\n", label, p.maxMovingGate, p.maxStaticGate,
                p.noOneSeconds);
  Serial.print("[radar]   moving thresholds:");
  for (uint8_t g = 0; g < ld2410::GATES; g++) Serial.printf(" %3u", p.moving[g]);
  Serial.print("\n[radar]   static thresholds:");
  for (uint8_t g = 0; g < ld2410::GATES; g++) Serial.printf(" %3u", p.stat[g]);
  Serial.println();
}

static bool writeParams() {
  uint8_t v[18];
  size_t n = 0;
  n += ld2410::putWordValue(v + n, 0x0000, maxGate);
  n += ld2410::putWordValue(v + n, 0x0001, maxGate);
  n += ld2410::putWordValue(v + n, 0x0002, noOneSeconds);
  if (!command(ld2410::CMD_SET_MAX_GATES, v, n)) return false;
  for (uint8_t g = 0; g < ld2410::GATES; g++) {
    n = 0;
    n += ld2410::putWordValue(v + n, 0x0000, g);
    n += ld2410::putWordValue(v + n, 0x0001, MOVING_THRESHOLD[g]);
    n += ld2410::putWordValue(v + n, 0x0002, STATIC_THRESHOLD[g]);
    if (!command(ld2410::CMD_SET_SENSITIVITY, v, n)) {
      if (g >= 2) return false;
      // Gates 0 and 1 have no static detection; tolerate the radar refusing
      // the static value there.
      Serial.printf("[radar] gate %u: ignoring the failure (no static detection on this gate)\n", g);
    }
  }
  return true;
}

// Enters config mode, reads the firmware version and parameters, writes the
// settings if they differ, leaves config mode.
static bool setupRadar() {
  static const uint8_t enable[] = {0x01, 0x00};
  if (!command(ld2410::CMD_ENABLE_CONFIG, enable, sizeof(enable))) return false;

  bool ok = false;
  do {
    if (command(ld2410::CMD_READ_FIRMWARE) && parser.ackPayloadLen >= 2 + 8) {
      // status | type (2) | major (2) | minor (4): shown as V<major>.<minor>
      const uint8_t *f = parser.ackPayload + 2;
      snprintf(firmware, sizeof(firmware), "V%u.%02X.%02X%02X%02X%02X", f[3], f[2], f[7], f[6], f[5], f[4]);
      Serial.printf("[radar] firmware %s\n", firmware);
    }

    ld2410::Params p;
    if (!command(ld2410::CMD_READ_PARAMS) || !ld2410::parseParams(parser.ackPayload + 2, parser.ackPayloadLen - 2, p)) {
      Serial.println("[radar] could not read parameters");
      break;
    }
    printParams("current", p);
    if (paramsMatch(p)) {
      ok = true;
      break;
    }
    Serial.println("[radar] writing settings");
    if (!writeParams()) break;
    if (command(ld2410::CMD_READ_PARAMS) && ld2410::parseParams(parser.ackPayload + 2, parser.ackPayloadLen - 2, p)) {
      printParams("now", p);
    }
    ok = true;
  } while (false);

  command(ld2410::CMD_END_CONFIG);
  return ok;
}

// Sets the radar up at start-up and again if its reports stop.
static void serviceRadar() {
  pollRadar();
  if (radarReady && millis() - lastReportMs > REPORT_TIMEOUT_MS) {
    Serial.println("[radar] no reports, setting up again");
    radarReady = false;
    setPresence(false, "radar lost");
  }
  if (radarReady || millis() - lastSetupAttempt < RETRY_INTERVAL_MS) return;
  lastSetupAttempt = millis();
  if (setupRadar()) {
    radarReady = true;
    lastReportMs = millis();
    Serial.println("[radar] ready");
  } else {
    Serial.printf("[radar] set-up failed, retrying in %lu ms (check wiring: radar TX -> GPIO%d, RX -> GPIO%d, 5 V)\n",
                  (unsigned long)RETRY_INTERVAL_MS, RADAR_RX_GPIO, RADAR_TX_GPIO);
  }
}

static void printStatus() {
  Serial.printf("[status] zigbee %s, switch %s | presence %s | radar %s, firmware %s, %lu reports, %lu bad frames\n",
                Zigbee.connected() ? "joined" : "searching", zbSwitch.bound() ? "bound" : "not bound",
                occupancyKnown ? (occupied ? "occupied" : "clear") : "unknown", radarReady ? "ready" : "NOT ready",
                firmware, (unsigned long)reportCount, (unsigned long)parser.badFrames);
  Serial.printf("[status] light level %.0f (%s; A0 %u mV, raw %u), dark threshold %u, range %.2f m, delay %u s\n",
                lightLevel, isDark() ? "dark" : "bright", lightMv, lightRaw, darkThreshold, gateToMetres(maxGate),
                noOneSeconds);
  logTarget(parser.target);
}

/* ------------------------------------------------------------------ */
/* Arduino                                                            */
/* ------------------------------------------------------------------ */

static void rebootOnError(const char *msg) {
  Serial.println(msg);
  Serial.println("Rebooting...");
  delay(1000);
  ESP.restart();
}

void setup() {
  Serial.begin(115200);
  pinMode(USER_LED, OUTPUT);
  writeUserLed(false);
  pinMode(BOOT_BUTTON, INPUT_PULLUP);
  pinMode(EXT_BUTTON, INPUT_PULLUP);

  radarSerial.setRxBufferSize(1024);
  radarSerial.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_GPIO, RADAR_TX_GPIO);

  if (!Zigbee.role(ZIGBEE_END_DEVICE)) rebootOnError("Zigbee failed to init!");
  Zigbee.setRxOnWhenIdle(true);  // mains powered: never sleep, no polling delay
  zbOccupancy.setManufacturerAndModel(MANUFACTURER, MODEL);
  zbOccupancy.setPowerSource(ZB_POWER_SOURCE_MAINS);
  prefs.begin("radar", false);
  noOneSeconds = prefs.getUShort("noOne", DEFAULT_NO_ONE_SECONDS);
  Serial.printf("[settings] occupied to unoccupied delay %u s\n", noOneSeconds);
  if (!zbOccupancy.addDelayAttribute(noOneSeconds)) Serial.println("[settings] could not add the delay attribute");
  maxGate = prefs.getUChar("maxGate", DEFAULT_MAX_GATE);
  if (maxGate < MIN_GATE || maxGate > MAX_GATE) maxGate = DEFAULT_MAX_GATE;
  Serial.printf("[settings] detection range %.2f m (gate %u)\n", gateToMetres(maxGate), maxGate);
  Zigbee.addEndpoint(&zbOccupancy);
  // Bind only what is bound from the hub. Without this, the library binds the
  // switch to lights it finds on the network.
  zbSwitch.setManualBinding(true);
  Zigbee.addEndpoint(&zbSwitch);

  bool rangeOk = zbRange.addAnalogOutput() && zbRange.setAnalogOutputDescription("Detection range") &&
                 zbRange.setAnalogOutputMinMax(gateToMetres(MIN_GATE), gateToMetres(MAX_GATE)) &&
                 zbRange.setAnalogOutputResolution(GATE_M) && zbRange.configure(gateToMetres(maxGate));
  if (!rangeOk) Serial.println("[settings] could not set up the range endpoint");
  zbRange.onAnalogOutputChange([](float m) {  // runs in the Zigbee task
    newRangeM = m;
    rangeWritten = true;
  });
  Zigbee.addEndpoint(&zbRange);

  analogSetPinAttenuation(LDR_PIN, ADC_11db);
  zbLight.setMinMaxValue(1, levelToMeasuredValue(1000));
  Zigbee.addEndpoint(&zbLight);

  darkThreshold = prefs.getUShort("dark", DEFAULT_DARK_THRESHOLD);
  if (darkThreshold > 1000) darkThreshold = DEFAULT_DARK_THRESHOLD;
  Serial.printf("[settings] dark threshold %u%s\n", darkThreshold, darkThreshold >= 1000 ? " (always dark)" : "");
  bool darkOk = zbDarkThreshold.addAnalogOutput() && zbDarkThreshold.setAnalogOutputDescription("Dark threshold") &&
                zbDarkThreshold.setAnalogOutputMinMax(0, 1000) && zbDarkThreshold.setAnalogOutputResolution(1) &&
                zbDarkThreshold.configure(darkThreshold);
  if (!darkOk) Serial.println("[settings] could not set up the dark threshold endpoint");
  zbDarkThreshold.onAnalogOutputChange([](float v) {  // runs in the Zigbee task
    newDarkThreshold = v;
    darkThresholdWritten = true;
  });
  Zigbee.addEndpoint(&zbDarkThreshold);

  Serial.println("Starting Zigbee end device with occupancy and switch endpoints...");
  if (!Zigbee.begin()) rebootOnError("Zigbee failed to start!");
  Serial.println("Zigbee started, searching for a network (permit join on your hub)");
}

void loop() {
  // Network status: blink while searching, then mirror presence.
  static uint32_t lastBlink = 0;
  static bool blinkState = false;
  bool connected = Zigbee.connected();
  if (!connected) {
    if (millis() - lastBlink > 300) {
      lastBlink = millis();
      blinkState = !blinkState;
      writeUserLed(blinkState);
    }
  } else if (!lastConnected) {
    Serial.println("Joined Zigbee network");
    if (occupancyKnown) sendOccupancy();  // push the value we had before joining
    writeUserLed(occupied);
  } else if (occupancyKnown && millis() - lastOccupancySentMs >= RESEND_INTERVAL_MS) {
    sendOccupancy();  // periodic re-send in case a report was lost
  }
  lastConnected = connected;

  serviceRadar();

  // Range written from the hub: snap to a gate, store it, give it to the
  // radar, and report the snapped value back.
  if (rangeWritten) {
    rangeWritten = false;
    uint8_t gate = metresToGate(newRangeM);
    Serial.printf("[settings] detection range %.2f m requested by the hub -> %.2f m (gate %u)\n", (float)newRangeM,
                  gateToMetres(gate), gate);
    if (gateToMetres(gate) != newRangeM) {
      zbRange.setAnalogOutput(gateToMetres(gate));
      zbRange.reportAnalogOutput();
    }
    if (gate != maxGate) {
      maxGate = gate;
      prefs.putUChar("maxGate", maxGate);
      if (radarReady && !setupRadar()) radarReady = false;  // retried by serviceRadar()
    }
  }

  serviceLight();

  // Dark threshold written from the hub.
  if (darkThresholdWritten) {
    darkThresholdWritten = false;
    long v = lroundf(newDarkThreshold);
    if (v < 0) v = 0;
    if (v > 1000) v = 1000;
    if ((uint16_t)v != darkThreshold) {
      darkThreshold = (uint16_t)v;
      prefs.putUShort("dark", darkThreshold);
      Serial.printf("[settings] dark threshold set to %u by the hub%s\n", darkThreshold,
                    darkThreshold >= 1000 ? " (always dark)" : "");
    }
  }

  // Delay written from the hub: store it and give it to the radar.
  uint16_t newDelay;
  if (zbOccupancy.takeNewDelay(newDelay) && newDelay != noOneSeconds) {
    noOneSeconds = newDelay;
    prefs.putUShort("noOne", noOneSeconds);
    Serial.printf("[settings] occupied to unoccupied delay set to %u s by the hub\n", noOneSeconds);
    if (radarReady && !setupRadar()) radarReady = false;  // retried by serviceRadar()
  }

  // BOOT or external button: short press = status, hold 3 s = factory reset.
  auto pressed = [] { return digitalRead(BOOT_BUTTON) == LOW || digitalRead(EXT_BUTTON) == LOW; };
  if (pressed()) {
    delay(50);  // debounce
    uint32_t start = millis();
    while (pressed()) {
      delay(20);
      if (millis() - start > 3000) {
        Serial.println("Factory reset: leaving network and rebooting");
        writeUserLed(true);
        delay(1000);
        Zigbee.factoryReset();  // reboots
      }
    }
    if (millis() - start > 50) printStatus();
  }

  delay(5);
}
