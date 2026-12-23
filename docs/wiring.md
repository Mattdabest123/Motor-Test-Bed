# Wiring

Wire everything with the battery unplugged.

## Power path

Battery **+** → current sensor → ESC **+**. Battery **−** goes straight to ESC **−**.

On this build, current flows from the sensor's Ip− to Ip+, so `ACS_SENS` is negative in the firmware. If you swap those two wires, make it positive.

## Pico 2 W connections

| Signal | From | To |
|---|---|---|
| Receiver throttle (CH3) | Signal, through 1 kΩ | GP20 (pin 26) |
| Receiver ground | − | GND (pin 28) |
| ESC throttle | Yellow | GP15 (pin 20) |
| ESC ground | Thin black | GND (pin 18) |
| Current sensor | OUT | GP26 (pin 31) |
| Current sensor power | VCC / GND | 3V3 OUT (pin 36) / AGND (pin 33) |
| Battery voltage | Divider midpoint | GP27 (pin 32) |
| RPM | Motor phase wire, through 47 kΩ / 10 kΩ | GP18 (pin 24) |
| HX711 data | DAT | GP16 (pin 21) |
| HX711 clock | CLK | GP17 (pin 22) |
| HX711 power | VCC / VDD / GND | VBUS (pin 40) / 3V3 OUT (pin 36) / GND (pin 23) |

If the receiver outputs a 5 V signal, use a 10 kΩ / 20 kΩ divider into GP20 instead of the 1 kΩ resistor. The receiver is powered from one ESC's 5 V wire. Do not connect that wire to the Pico.

Load cell to HX711: red → RED, black → BLK, white → WHT, green → GRN.

## Voltage divider

```
Battery + ── 47 kΩ ──┬── GP27 (pin 32)
                     │
                   10 kΩ
                     │
Battery − ───────────┴── Pico GND
```

This scales the battery down by 5.7, so the Pico can read up to about 18.8 V. A full 4S pack (16.8 V) puts 2.95 V on the pin. **Do not use a 5S or 6S pack with these resistors.** It would exceed the Pico's 3.3 V input limit.

Battery − and the Pico's GND must be connected, or the reading is meaningless.
