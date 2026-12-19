// Pedal simulator with keyboard / button control
// Two MCP4725 DACs on a Teensy 4.1. Signal 2 is about 2x signal 1.
//
// CONTROLS (use a terminal program, NOT the Arduino Serial Monitor, see notes):
//   Up arrow or W    raise position by KEY_STEP (hold the key to keep raising)
//   Down arrow or S  lower position by KEY_STEP
//   Space or 0       back to idle immediately
//   1-9              jump to 10%-90%
//   Button on pin 3  (other side to GND): hold to raise like pressing a pedal,
//                    release to return to idle
//
// Wiring (DACs powered from Teensy pin 2, no level shifters):
//   DAC1: VCC -> pin 2, GND -> GND, SDA -> 18, SCL -> 19, OUT -> ECU signal 1
//   DAC2: VCC -> pin 2, GND -> GND, SDA -> 17, SCL -> 16, OUT -> ECU signal 2
//   Teensy GND -> ECU sensor ground. Do NOT connect the ECU 5 V pins.
//
// Confirmed working on hardware 2026-12-10. Bench test with the ECU disconnected after changes.

#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <Watchdog_t4.h>   // WDT_T4 by tonton81 (install the ZIP from GitHub)

// ---------- Settings you may need to change ----------
const uint8_t DAC_ADDR = 0x60;   // run the I2C scanner; Adafruit boards use 0x62
const float   VDD      = 3.30;   // MEASURE the voltage at the DAC VCC pin and enter it here

const float S1_IDLE_V = 0.54, S1_MAX_V = 1.50;
const float S2_IDLE_V = 1.08, S2_MAX_V = 3.00;

const float KEY_STEP = 0.02f;    // 2% per key press / key repeat
const float BTN_RATE = 0.005f;   // per 10 ms tick while button held (0 to full in 2 s)
// -----------------------------------------------------

const int PIN_DAC_EN = 2;        // powers both DACs
const int PIN_BTN    = 3;        // optional pedal button to GND (internal pull-up)

#define V2C(v) ((int)((v) / VDD * 4096.0f + 0.5f))
const int S1_IDLE = V2C(S1_IDLE_V), S1_MAX = V2C(S1_MAX_V);
const int S2_IDLE = V2C(S2_IDLE_V), S2_MAX = V2C(S2_MAX_V);

const uint32_t CMD_TIMEOUT_MS    = 200;    // no new position this long -> idle
const float    MAX_RISE_PER_TICK = 0.01f;  // per 10 ms tick; 0 to full takes >= 1 s
const uint8_t  MAX_I2C_FAILS     = 3;

Adafruit_MCP4725 dac1, dac2;
WDT_T4<WDT1> wdt;

float    posTarget = 0, posOut = 0;
uint32_t lastCmdMs = 0;
uint8_t  i2cFails  = 0;
bool     faulted   = false;

float    manualPos  = 0;      // 0.0 = idle, 1.0 = your capped max
uint8_t  escState   = 0;      // arrow key escape sequence parser
bool     btnWasDown = false;
float    lastPrinted = -1;
uint32_t lastPrintMs = 0;

void enterFault() {
  faulted = true;
  digitalWrite(PIN_DAC_EN, LOW);   // DAC power off, ECU sees dead sensors
  Serial.println("\nFAULT: DAC power cut. Power cycle to reset.");
}

void setPedal(float pos) {
  if (isnan(pos)) return;
  posTarget = constrain(pos, 0.0f, 1.0f);
  lastCmdMs = millis();
}

bool writePedal(float pos) {
  pos = constrain(pos, 0.0f, 1.0f);
  uint16_t v1 = S1_IDLE + pos * (S1_MAX - S1_IDLE) + 0.5f;
  uint16_t v2 = S2_IDLE + pos * (S2_MAX - S2_IDLE) + 0.5f;
  bool ok1 = dac1.setVoltage(v1, false);   // false = DAC register only, no EEPROM wear
  bool ok2 = dac2.setVoltage(v2, false);
  return ok1 && ok2;
}

void updateOutputs() {
  if (faulted) return;

  float target = (millis() - lastCmdMs > CMD_TIMEOUT_MS) ? 0.0f : posTarget;

  // Limit rise rate; release is instant
  if (target > posOut) posOut = min(target, posOut + MAX_RISE_PER_TICK);
  else                 posOut = target;

  if (writePedal(posOut)) i2cFails = 0;
  else if (++i2cFails >= MAX_I2C_FAILS) enterFault();
}

void nudge(float d) {
  manualPos = constrain(manualPos + d, 0.0f, 1.0f);
}

void readKeys() {
  while (Serial.available()) {
    char c = Serial.read();
    if (escState == 0) {
      if (c == 27)                        escState = 1;          // start of arrow sequence
      else if (c == 'w' || c == 'W')      nudge(KEY_STEP);
      else if (c == 's' || c == 'S')      nudge(-KEY_STEP);
      else if (c == ' ' || c == '0')      manualPos = 0;
      else if (c >= '1' && c <= '9')      manualPos = (c - '0') / 10.0f;
    } else if (escState == 1) {
      escState = (c == '[') ? 2 : 0;
    } else {
      if (c == 'A')      nudge(KEY_STEP);   // up arrow
      else if (c == 'B') nudge(-KEY_STEP);  // down arrow
      escState = 0;
    }
  }
}

void readButton() {
  bool down = (digitalRead(PIN_BTN) == LOW);
  if (down)               nudge(BTN_RATE);
  else if (btnWasDown)    manualPos = 0;    // released: spring back to idle
  btnWasDown = down;
}

void report() {
  if (manualPos != lastPrinted && millis() - lastPrintMs >= 100) {
    Serial.print("\rPosition: ");
    Serial.print(manualPos * 100.0f, 1);
    Serial.print("%   ");
    lastPrinted = manualPos;
    lastPrintMs = millis();
  }
}

void setup() {
  pinMode(PIN_DAC_EN, OUTPUT);
  digitalWrite(PIN_DAC_EN, LOW);   // DACs off until ready
  pinMode(PIN_BTN, INPUT_PULLUP);

  Serial.begin(115200);
  // No "while (!Serial)": it would block and the watchdog would reset the Teensy

  WDT_timings_t cfg;
  cfg.timeout = 0.5;               // seconds
  wdt.begin(cfg);

  Wire.begin();
  Wire1.begin();
  Wire.setClock(100000);
  Wire1.setClock(100000);

  digitalWrite(PIN_DAC_EN, HIGH);  // power the DACs
  delay(50);

  if (!dac1.begin(DAC_ADDR, &Wire) || !dac2.begin(DAC_ADDR, &Wire1) || !writePedal(0.0f)) {
    enterFault();
    return;
  }

  lastCmdMs = millis();
  Serial.println("Ready. Up/Down arrows or W/S to change, Space = idle, 1-9 = presets.");
}

void loop() {
  static uint32_t lastTick = 0;
  if (millis() - lastTick < 10) return;
  lastTick = millis();

  readKeys();
  readButton();
  setPedal(manualPos);   // refreshed every tick to satisfy the 200 ms timeout
  updateOutputs();
  report();
  wdt.feed();            // only fed while the loop is running
}
