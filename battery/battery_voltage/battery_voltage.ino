/*
  Battery voltage monitor - 4S LiPo through a 47k / 10k voltage divider (Arduino Uno)

  Wiring:
    Battery + (XT60 + cup) -> 47k resistor -> MIDPOINT -> 10k resistor -> Arduino GND
    MIDPOINT -> Arduino A1
    Arduino GND must also connect to battery - (XT60 - cup, or receiver - pin)

  Open Serial Monitor or Serial Plotter at 115200 baud.
  Calibrate: compare "battery_V" with a multimeter on the XT60, then set VOLT_TRIM.
*/

const int   VOLTAGE_PIN = A1;
const float R_TOP = 47000.0;     // resistor from battery +
const float R_BOT = 10000.0;     // resistor to GND
const float VREF  = 5.00;        // measure the Arduino's 5V pin with a multimeter, put it here
float VOLT_TRIM   = 1.000;       // = multimeter reading / Arduino reading

const int   CELLS = 4;           // 4S battery
const float LOW_CELL_V = 3.5;    // stop testing below this per cell (under load)

float readBatteryVolts() {
  long sum = 0;
  for (int i = 0; i < 64; i++) sum += analogRead(VOLTAGE_PIN);   // average to reduce noise
  float pinV = (sum / 64.0) * VREF / 1023.0;
  return pinV * (R_TOP + R_BOT) / R_BOT * VOLT_TRIM;
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  float battV = readBatteryVolts();
  float cellV = battV / CELLS;

  // "label:value" pairs work in both Serial Monitor and Serial Plotter
  Serial.print(F("battery_V:"));
  Serial.print(battV, 2);
  Serial.print(F(",cell_V:"));
  Serial.print(cellV, 3);

  if (battV < 1.0) {
    Serial.println(F("   (no battery detected - check the 47k tap and GND)"));
  } else if (cellV < LOW_CELL_V) {
    Serial.println(F("   LOW BATTERY - stop and recharge"));
  } else {
    Serial.println();
  }

  delay(200);   // 5 readings per second
}
