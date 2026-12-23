# Motor Test Bed

A static test stand for RC aircraft motors. It measures **thrust, current, battery voltage and RPM** live, and works out **power (W)** and **efficiency (grams of thrust per watt)** so motors and propellers can be compared fairly.

Built for the UC Davis Advanced Modeling Aeronautics Team (AMAT).

![The motor test bed clamped to a table, with a Hobbywing Skywalker motor and propeller mounted](images/stand_side.jpg)

*The stand clamped to a table, with the Skywalker 2320 motor and propeller fitted.*

![The stand from above, showing the enclosure, current sensor and power wiring](images/stand_top.jpg)

*The enclosure from above. The purple board in the power lead is the current sensor.*

![CAD of the stand, assembled and with the lid removed](images/stand_cad.png)

*The CAD assembly, shown complete and with the lid off.*

## How it works

The motor bolts to a small wheeled carriage that rolls on a shelf at the top of the enclosure, so its thrust can reach a bar load cell with little friction. A Raspberry Pi Pico 2 W reads every sensor, drives the ESC, and streams 10 readings per second over USB to a MATLAB app.

```mermaid
flowchart LR
    BAT[4S LiPo] --> CS[ACS758 current sensor] --> ESC[50 A ESC] --> MOT[Motor + prop]
    BAT --> DIV[47k / 10k divider]
    MOT -. thrust .-> LC[10 kg load cell] --> HX[HX711 amplifier]
    RX[RC receiver] --> PICO
    CS --> PICO[Pico 2 W]
    DIV --> PICO
    HX --> PICO
    PICO -- throttle --> ESC
    PICO <-- USB --> APP[MATLAB app]
```

The throttle has two modes, switched with one button:

- **Controller:** the Pico passes the RC transmitter's throttle through to the ESC.
- **MATLAB:** type a throttle percentage. The app ramps up, waits for the reading to settle, averages 2 seconds, and adds a row to the results table.

## Repository layout

| Folder | Contents |
|---|---|
| `firmware/thrust_stand_pico/` | Pico sketch: sensors, throttle control, safety cutoffs |
| `matlab/` | `thrust_stand_app.m`: live graphs, calibration buttons, results table, CSV export |
| `battery/` | Standalone battery voltage monitor (Arduino Uno sketch and MATLAB live plot) |
| `cad/` | `motor_test_bed_assembly.stl`, the printed parts in `parts/`, and an unused open-frame design in `early-concept/` |
| `data/` | Thrust test data and bench calibration measurements |
| `analysis/` | Python script that summarises and plots the thrust tests |
| `docs/` | [Wiring](docs/wiring.md) and [calibration](docs/calibration.md) |

## Hardware

| Part | Used here |
|---|---|
| Controller | Raspberry Pi Pico 2 W |
| Load cell | SparkFun TAL220, 10 kg |
| Load cell amplifier | HX711 |
| Current sensor | ACS758 module |
| Voltage sensing | 47 kΩ / 10 kΩ divider |
| ESC | Hobbywing Skywalker 50A V2 |
| Motor | Hobbywing Skywalker 2320 SL |
| Battery | 4S 2200 mAh LiPo |

## Running it

1. Wire the stand using [docs/wiring.md](docs/wiring.md). Keep the battery unplugged and the propeller off.
2. In the Arduino IDE, install the Raspberry Pi Pico/RP2040/RP2350 core by Earle Philhower and choose **Raspberry Pi Pico 2W**.
3. Upload `firmware/thrust_stand_pico/thrust_stand_pico.ino`, then quit the IDE so the USB port is free.
4. In MATLAB, open the `matlab` folder and run `thrust_stand_app` (or `thrust_stand_app("COM5")` on Windows).
5. With the motor stopped, click **Zero current** and **Tare load cell**. The first time, also [calibrate the load cell](docs/calibration.md#load-cell).
6. Plug in the battery and check that the voltage reads correctly before running the motor.

## Results

Three runs, each held at a steady current:

| Test | Hold time | Average current | Average thrust | Thrust per amp | Thrust change during hold |
|---|---|---|---|---|---|
| 20 A | 16.0 s | 22.5 A | 1150 g (11.3 N) | 51.2 g/A | +0.7% |
| 30 A | 14.5 s | 29.6 A | 1463 g (14.3 N) | 49.4 g/A | −3.0% |
| 40 A | 16.5 s | 39.0 A | 1801 g (17.7 N) | 46.2 g/A | −4.8% |

![Thrust and current over time for the three tests](images/thrust_tests.png)

- **More current gives more thrust, with diminishing returns.** Going from 22.5 A to 39.0 A is 73% more current for 57% more thrust.
- **Thrust fades during the higher-current runs**, by 4.8% over the 40 A hold. Current falls too, which would fit the battery voltage sagging, but voltage was not recorded in these tests.
- The highest reading was **1890 g**, at the start of the 40 A hold.

**Limits of this data:** without voltage, power and grams per watt can't be calculated. The current sensor was only checked up to 5 A, so these currents rely on it staying linear. Near the end of the 40 A run, the thrust reading froze at 1415 g for about half a second. That is outside the averaged section.

The raw data is in `data/thrust_tests/`. `python analysis/plot_thrust_tests.py` recreates the table and graph.

## Calibrating the current sensor

The current readings looked too low, so the sensor was checked against a bench supply from 0 to 5 A. It was linear (R² = 0.9996) but showed only **0.27 A for every real 1 A**. After correction, 5 A reads 4.8–5.0 A.

![Current sensor calibration](images/current_calibration.png)

The voltage divider read 12.13 V on a 12.0 V supply, about 1% high, and is trimmed in the firmware. Details are in [docs/calibration.md](docs/calibration.md).

## Battery monitoring

`battery/` holds the voltage monitor made to prove the divider before it joined the main stand. It plots pack and per-cell voltage live, warns below 3.5 V per cell (14.0 V for the pack), and saves `battery_data.csv`. The Pico version has the same limit built in and stops the motor when the pack gets there.

## Safety

- Clamp the stand down and stay out of the propeller's plane.
- The spacebar or **STOP** button cuts the throttle.
- The motor stops if MATLAB goes quiet for 1 second or the receiver signal is lost for 0.25 seconds.
- **The low-battery cutoff needs a working voltage reading.** The firmware ignores anything under 5 V, so a loose divider wire disables the cutoff.

## Status

- [x] Stand built and fitted with a motor (CAD included)
- [x] Thrust, current, voltage and RPM in one app
- [x] Current and voltage sensors calibrated on a bench supply
- [ ] Fix the battery + connection to the divider (reads about 0.13 V with the battery attached, though it reads correctly on a bench supply)
- [x] Thrust tests at 20, 30 and 40 A
- [ ] Repeat the tests with voltage recorded, to get grams per watt
- [ ] Compare different motors and propellers

A static stand measures thrust at zero airspeed. Thrust falls as an aircraft speeds up, so treat these numbers as the maximum rather than cruise thrust.
