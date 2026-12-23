/*
  Static thrust test stand - Raspberry Pi Pico 2 W, DUAL CONTROL + LOAD CELL
  Use with: thrust_stand_app.m
  The throttle can come from your RC controller OR from MATLAB.
  Measures current, battery voltage, RPM and THRUST either way.

  How it works: the Pico sits between the receiver and the ESC(s).
    CONTROLLER mode (default at power-up): the Pico copies the receiver's throttle
                    to the ESCs, so it works like a normal RC setup, even without MATLAB.
    MATLAB mode:    the Pico ignores the receiver and uses the throttle typed in MATLAB.

  Arduino IDE: board "Raspberry Pi Pico 2W" (Earle Philhower's RP2040/RP2350 core)
  No extra libraries needed (the HX711 is read directly by this sketch).

  ---------------- WIRING ----------------
  Receiver   CH3 (throttle) signal -> 1k resistor -> GP20 (pin 26)
                 (if your receiver's signal is 5 V: CH3 -> 10k -> GP20, plus 20k from GP20 to GND)
             receiver -  -> Pico GND (pin 28)
             receiver +  -> 5 V from ONE ESC's thin red wire (powers the receiver as usual)
  ESC 1      yellow -> GP15 (pin 20)   thin black -> GND (pin 18)
  ESC 2-4    yellow -> GP14 / GP13 / GP12 (pins 19 / 17 / 16), thin black -> GND (13 / 8 / 3)
  Current    VCC -> 3V3 OUT (pin 36)   GND -> AGND (pin 33)   OUT -> GP26 (pin 31)
  Voltage    battery+ -> 47k -> GP27 (pin 32) -> 10k -> GND (pin 28)
  RPM        GP18 (pin 24): motor phase wire via 47k/10k, or a hall/IR sensor
  HX711      VCC -> VBUS (pin 40, 5 V)    VDD -> 3V3 OUT (pin 36)    GND -> GND (pin 23)
             DAT -> GP16 (pin 21)         CLK -> GP17 (pin 22)
  Load cell  red -> RED, black -> BLK, white -> WHT, green -> GRN

  ---------------- COMMANDS FROM MATLAB ----------------
  M1 / M0    switch to MATLAB / CONTROLLER mode
  T<0-100>   throttle percent in MATLAB mode (MATLAB resends 5x per second)
  S          stop immediately
  Z          zero the current sensor (motor must be stopped)
  L          tare the load cell (motor stopped, nothing on the load cell)
  C<grams>   calibrate with a known weight on the load cell, e.g. C500 (after L)
             The calibration is saved in the Pico's flash and survives power-off.

  ---------------- DATA TO MATLAB (10 lines per second) ----------------
  D,<ms>,<mode 0/1>,<throttle %>,<current A>,<voltage V>,<power W>,<rpm>,<rx ok 0/1>,
    <thrust g>,<load cell mV>,<flags>
    flags: 1 = load cell calibrated, 2 = load cell saturated, 4 = HX711 not found
  Status messages start with '#'.

  SAFETY
  - MATLAB mode: no command for 1 s -> motor stops and the Pico returns to CONTROLLER mode.
  - CONTROLLER mode starts "disarmed": the motor stays off until the stick is at the bottom.
  - No receiver signal for 0.25 s -> motor stops.
  - Battery below 3.5 V/cell while running -> motor stops until a charged battery is connected.
    (Only works while the voltage divider is connected: readings under 5 V are ignored.)
*/

#include <Servo.h>
#include <EEPROM.h>

// ---------- pins ----------
const int NUM_ESC     = 1;                    // 1 to 4 ESCs, all get the same throttle
const int ESC_PINS[4] = {15, 14, 13, 12};     // GP15, GP14, GP13, GP12 (pins 20, 19, 17, 16)
const int RX_PIN      = 20;                   // GP20 (pin 26): receiver throttle input
const int CURRENT_PIN = 26;                   // GP26 / ADC0
const int VOLTAGE_PIN = 27;                   // GP27 / ADC1
const int RPM_PIN     = 18;                   // GP18 (pin 24)
const int HX_DOUT     = 16;                   // GP16 (pin 21): HX711 DAT
const int HX_SCK      = 17;                   // GP17 (pin 22): HX711 CLK

// ---------- throttle / safety ----------
const int MIN_US  = 1000;               // motor off
const int MAX_US  = 2000;               // full throttle
const int MAX_PCT = 100;                // lower (e.g. 50) to cap the throttle in BOTH modes
const int RAMP_US = 10;                 // MATLAB mode: max increase per 100 ms = 10% per second
const unsigned long WATCHDOG_MS = 1000; // MATLAB mode: stop if MATLAB goes quiet this long
const unsigned long RX_LOST_MS  = 250;  // controller mode: stop if no receiver pulse this long
const int RX_ARM_PCT = 5;               // controller mode: stick must be below this to arm
const int CELLS   = 4;                  // 4S LiPo

// Receiver range: pulse widths at stick bottom / top (check yours in the app, then edit)
const int RX_MIN_US = 1000;
const int RX_MAX_US = 2000;

// ---------- current / voltage calibration (bench supply, see docs/calibration.md) ----------
const float VREF      = 3.30;      // the Pico's 3V3 OUT (pin 36), measured
const float ACS_SENS  = -0.0264;   // V/A at 3.3 V. Negative because current flows Ip- -> Ip+
                                   // in this wiring. Use 0.0264 if you swap those two wires.
const float R_TOP     = 47000.0;   // divider resistor from battery +
const float R_BOT     = 10000.0;   // divider resistor to GND
float VOLT_TRIM       = 0.989;     // calibrated: 12.0 V supply read 12.13 V -> 12.0 / 12.13
float AMP_TRIM        = 3.55;      // calibrated: 0-5 A supply, 5 A reads 4.8-5.0 A

// ---------- RPM settings ----------
const bool  RPM_MODE_PHASE = true; // true = motor phase wire, false = hall/IR sensor
const int   POLE_PAIRS     = 7;    // phase mode: magnet poles / 2 (14 poles -> 7, 12 poles -> 6)
const int   PULSES_PER_REV = 1;    // sensor mode: magnets or reflective marks per turn
const float RPM_TRIM       = 1.0;  // = trusted tachometer reading / app reading
const unsigned long MIN_EDGE_US = 120;   // ignore edges closer than this (noise filter)
const int   RPM_WINDOWS    = 5;    // average over 5 x 100 ms = 0.5 s

// ---------- load cell settings ----------
const float THRUST_SIGN  = 1.0;    // set to -1.0 if thrust reads negative when the motor runs
const float EXCITATION_V = 4.30;   // HX711 RED to BLK voltage, measured (only affects the mV column)
const float LC_RATED_G   = 10000;  // load cell capacity (10 kg). Used for the overload warning.
const int   LC_AVG_SAMPLES = 10;   // samples averaged for tare / calibrate (10 = about 1 s)

// ---------- internals ----------
Servo esc[4];
bool  matlabMode   = false;     // start in CONTROLLER mode
bool  rxArmed      = false;     // controller mode waits for stick-at-bottom first
int   targetUs     = MIN_US;    // MATLAB mode target
int   outUs        = MIN_US;    // what the ESCs are getting right now
float currentZeroV = 0;
unsigned long lastCmdMs  = 0;
unsigned long lastSample = 0;
bool  lowBattLock = false;

volatile unsigned long rxRiseUs   = 0;
volatile unsigned long rxWidthUs  = 0;
volatile unsigned long rxLastMs   = 0;

volatile unsigned long pulseCount = 0;
volatile unsigned long lastEdgeUs = 0;
unsigned long rpmCounts[RPM_WINDOWS] = {0};
int rpmIndex = 0;

// load cell state
long  lcRaw      = 0;           // latest HX711 reading
long  lcOffset   = 0;           // reading with nothing on the load cell (tare)
float lcScale    = 0;           // counts per gram (0 = not calibrated)
unsigned long lastHxMs = 0;     // when the HX711 last gave a reading
int   lcTask     = 0;           // 0 = none, 1 = taring, 2 = calibrating
long long lcSum  = 0;
int   lcCount    = 0;
float calGrams   = 0;

const uint32_t CAL_MAGIC = 0x54485253;   // marks valid saved calibration
struct CalData { uint32_t magic; float scale; };

void onRxChange() {
  unsigned long now = micros();
  if (digitalRead(RX_PIN)) {
    rxRiseUs = now;
  } else {
    unsigned long w = now - rxRiseUs;
    if (w >= 800 && w <= 2200) {
      rxWidthUs = w;
      rxLastMs = millis();
    }
  }
}

void onRpmEdge() {
  unsigned long now = micros();
  if (now - lastEdgeUs >= MIN_EDGE_US) {
    pulseCount++;
    lastEdgeUs = now;
  }
}

float readVolts(int pin, int samples) {
  long total = 0;
  for (int i = 0; i < samples; i++) total += analogRead(pin);   // 0..4095
  return (total / (float)samples) * VREF / 4095.0;
}

// ---------- HX711 (read directly, without turning interrupts off, so the
//            receiver pulse timing stays accurate) ----------
bool hxReady() {
  return digitalRead(HX_DOUT) == LOW;
}

long hxRead() {
  uint32_t v = 0;
  for (int i = 0; i < 24; i++) {
    digitalWrite(HX_SCK, HIGH);
    delayMicroseconds(1);
    v = (v << 1) | (digitalRead(HX_DOUT) ? 1 : 0);
    digitalWrite(HX_SCK, LOW);
    delayMicroseconds(1);
  }
  digitalWrite(HX_SCK, HIGH);      // 25th pulse = channel A, gain 128 next time
  delayMicroseconds(1);
  digitalWrite(HX_SCK, LOW);
  delayMicroseconds(1);
  if (v & 0x800000) v |= 0xFF000000;   // sign-extend 24-bit value
  return (long)(int32_t)v;
}

void saveCalibration() {
  CalData d = {CAL_MAGIC, lcScale};
  EEPROM.put(0, d);
  EEPROM.commit();
}

void loadCalibration() {
  CalData d;
  EEPROM.get(0, d);
  if (d.magic == CAL_MAGIC && d.scale == d.scale && fabs(d.scale) > 1.0) {   // d.scale == d.scale rejects NaN
    lcScale = d.scale;
  }
}

void startLoadCellTask(int task) {
  lcTask = task;
  lcSum = 0;
  lcCount = 0;
}

void finishLoadCellTask() {
  long avg = (long)(lcSum / lcCount);
  if (lcTask == 1) {
    lcOffset = avg;
    Serial.println("# load cell tared (zeroed)");
  } else if (lcTask == 2) {
    long delta = avg - lcOffset;
    if (labs(delta) < 500) {
      Serial.println("# calibration failed: no change seen. Tare first, then put the weight on.");
    } else {
      lcScale = delta / calGrams;
      saveCalibration();
      Serial.printf("# load cell calibrated: %.2f counts per gram (saved)\n", lcScale);
    }
  }
  lcTask = 0;
}

void writeAllEsc(int us) {
  outUs = us;
  for (int i = 0; i < NUM_ESC; i++) esc[i].writeMicroseconds(us);
}

void stopMotor() {
  targetUs = MIN_US;
  writeAllEsc(MIN_US);
}

int pctToUs(float pct) {
  if (pct < 0) pct = 0;
  if (pct > MAX_PCT) pct = MAX_PCT;
  return MIN_US + (int)(pct * 10.0f);
}

// receiver pulse -> throttle %, or -1 if no signal
float rxPercent() {
  noInterrupts();
  unsigned long w = rxWidthUs;
  unsigned long last = rxLastMs;
  interrupts();
  if (millis() - last > RX_LOST_MS || w == 0) return -1;
  float pct = ((long)w - RX_MIN_US) * 100.0f / (RX_MAX_US - RX_MIN_US);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

void enterControllerMode(const char *why) {
  matlabMode = false;
  rxArmed = false;              // wait for the stick to be at the bottom
  stopMotor();
  Serial.print("# CONTROLLER mode");
  Serial.println(why);
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char c = toupper(cmd.charAt(0));
  lastCmdMs = millis();

  if (c == 'M') {
    if (cmd.substring(1).toInt() == 1) {
      matlabMode = true;
      stopMotor();
      Serial.println("# MATLAB mode - type a throttle in the app");
    } else {
      enterControllerMode(" - move the stick to the bottom to arm");
    }
  } else if (c == 'S') {
    stopMotor();
    if (!matlabMode) rxArmed = false;
    Serial.println("# STOPPED");
  } else if (c == 'T') {
    if (matlabMode) {
      int pct = constrain(cmd.substring(1).toInt(), 0, MAX_PCT);
      if (lowBattLock && pct > 0) pct = 0;
      targetUs = pctToUs(pct);
      if (targetUs < outUs) writeAllEsc(targetUs);   // slowing down is immediate
    }
  } else if (c == 'Z') {
    if (outUs == MIN_US) {
      currentZeroV = readVolts(CURRENT_PIN, 1000);
      Serial.println("# current sensor zeroed");
    } else {
      Serial.println("# stop the motor before zeroing the current");
    }
  } else if (c == 'L') {
    if (outUs != MIN_US) {
      Serial.println("# stop the motor before taring the load cell");
    } else {
      startLoadCellTask(1);
      Serial.println("# taring load cell... keep it still");
    }
  } else if (c == 'C') {
    float g = cmd.substring(1).toFloat();
    if (outUs != MIN_US) {
      Serial.println("# stop the motor before calibrating");
    } else if (g <= 0) {
      Serial.println("# type the weight in grams first (more than 0)");
    } else {
      calGrams = g;
      startLoadCellTask(2);
      Serial.printf("# calibrating with %.1f g... keep it still\n", g);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.ignoreFlowControl(true);   // send data even if the host doesn't raise DTR
  Serial.setTimeout(20);
  analogReadResolution(12);

  for (int i = 0; i < NUM_ESC; i++) {
    esc[i].attach(ESC_PINS[i], MIN_US, MAX_US);
    esc[i].writeMicroseconds(MIN_US);           // arm every ESC at zero throttle
  }

  pinMode(RX_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(RX_PIN), onRxChange, CHANGE);
  pinMode(RPM_PIN, RPM_MODE_PHASE ? INPUT : INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_PIN), onRpmEdge, RISING);

  pinMode(HX_DOUT, INPUT);
  pinMode(HX_SCK, OUTPUT);
  digitalWrite(HX_SCK, LOW);
  EEPROM.begin(256);
  loadCalibration();

  delay(1000);
  currentZeroV = readVolts(CURRENT_PIN, 1000);   // motor is stopped here
  startLoadCellTask(1);                          // tare the load cell at power-up
  lastCmdMs = millis();
  lastHxMs = millis();
  Serial.println("# ready - CONTROLLER mode (move the stick to the bottom to arm)");
  if (lcScale == 0) Serial.println("# load cell NOT calibrated yet - use Calibrate in the app");
  else              Serial.printf("# load cell calibration loaded: %.2f counts per gram\n", lcScale);
}

void loop() {
  while (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }

  // ----- load cell: grab a new reading whenever the HX711 has one (about 10 per second) -----
  if (hxReady()) {
    lcRaw = hxRead();
    lastHxMs = millis();
    if (lcTask != 0) {
      lcSum += lcRaw;
      lcCount++;
      if (lcCount >= LC_AVG_SAMPLES) finishLoadCellTask();
    }
  }

  // ----- CONTROLLER mode: copy the receiver to the ESCs as fast as pulses arrive -----
  if (!matlabMode) {
    float rx = rxPercent();
    if (rx < 0) {
      if (outUs != MIN_US) writeAllEsc(MIN_US);    // signal lost -> stop
      rxArmed = false;
    } else if (!rxArmed) {
      if (outUs != MIN_US) writeAllEsc(MIN_US);
      if (rx < RX_ARM_PCT) {
        rxArmed = true;
        Serial.println("# controller armed");
      }
    } else {
      int us = lowBattLock ? MIN_US : pctToUs(rx);
      if (us != outUs) writeAllEsc(us);
    }
  }

  // ----- MATLAB mode watchdog -----
  if (matlabMode && millis() - lastCmdMs > WATCHDOG_MS) {
    enterControllerMode(" - lost contact with MATLAB, motor stopped");
  }

  // ----- 10 times per second: MATLAB ramp + measurements -----
  if (millis() - lastSample >= 100) {
    unsigned long now = millis();
    float windowS = (now - lastSample) / 1000.0;
    lastSample = now;

    if (matlabMode && outUs < targetUs) writeAllEsc(min(outUs + RAMP_US, targetUs));

    noInterrupts();
    unsigned long count = pulseCount;
    pulseCount = 0;
    interrupts();
    rpmCounts[rpmIndex] = count;
    rpmIndex = (rpmIndex + 1) % RPM_WINDOWS;
    unsigned long total = 0;
    for (int i = 0; i < RPM_WINDOWS; i++) total += rpmCounts[i];
    float pulsesPerRev = RPM_MODE_PHASE ? (float)POLE_PAIRS : (float)PULSES_PER_REV;
    float rpm = (total / (RPM_WINDOWS * windowS)) * 60.0 / pulsesPerRev * RPM_TRIM;

    float amps  = (readVolts(CURRENT_PIN, 64) - currentZeroV) / ACS_SENS * AMP_TRIM;
    float volts = readVolts(VOLTAGE_PIN, 64) * (R_TOP + R_BOT) / R_BOT * VOLT_TRIM;
    float watts = volts * amps;
    float pct   = (outUs - MIN_US) / 10.0;
    int   rxOk  = (rxPercent() >= 0) ? 1 : 0;

    // load cell: change since tare, as millivolts and as grams
    long  lcDelta = lcRaw - lcOffset;
    float lcMv    = lcDelta * (0.5f * EXCITATION_V / 128.0f) / 8388608.0f * 1000.0f;
    float thrustG = (lcScale != 0) ? lcDelta / lcScale * THRUST_SIGN : 0;
    int   flags   = 0;
    if (lcScale != 0) flags |= 1;
    if (lcRaw >= 8388607 || lcRaw <= -8388608 ||
        (lcScale != 0 && fabs(thrustG) > LC_RATED_G)) flags |= 2;
    if (millis() - lastHxMs > 500) flags |= 4;

    if (volts > 5.0 && volts < 3.5 * CELLS && outUs > MIN_US) {
      stopMotor();
      lowBattLock = true;
      Serial.println("# LOW BATTERY - motor stopped, recharge");
    }
    if (lowBattLock && volts > 3.7 * CELLS) lowBattLock = false;

    Serial.printf("D,%lu,%d,%.1f,%.2f,%.2f,%.1f,%.0f,%d,%.1f,%.4f,%d\n",
                  now, matlabMode ? 1 : 0, pct, amps, volts, watts, rpm, rxOk,
                  thrustG, lcMv, flags);
  }
}
