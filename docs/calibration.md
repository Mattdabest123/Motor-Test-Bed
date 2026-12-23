# Calibration

## Current sensor

**Setup:** a bench supply in constant-current mode pushed a known current through the sensor, with the battery and ESC disconnected. The app's reading was noted at each step.

| Supply (A) | App before correction (A) |
|---|---|
| 0 | 0–0.08 |
| 1 | 0.33 |
| 2 | 0.58–0.60 |
| 3 | 0.86 |
| 4 | 1.10–1.12 |
| 5 | 1.40 |

A straight-line fit gives `app = 0.269 × supply + 0.05`, with R² = 0.9996. The sensor is linear, but the scale is about 3.7 times too low. The small offset is removed by **Zero current**.

The first correction, `AMP_TRIM = 3.69`, read slightly high at 5 A (5.1–5.3 A), so it was reduced to **3.55**. That reads **4.8–5.0 A at 5 A**.

The firmware assumes the 050B version of the ACS758 (40 mV/A at 5 V). A scale error this large suggests the module carries a different, higher-range chip, but the marking has not been confirmed.

**Limits:** the check only went up to 5 A, so higher currents rely on the sensor staying linear. Readings also wobble by about ±0.15 A, so use averaged points rather than single samples.

## Battery voltage

A 12.0 V supply read 12.13 V, so `VOLT_TRIM = 12.0 / 12.13 = 0.989`.

## Load cell

Do this in the app. The result is saved on the Pico and survives a power cycle.

1. Stop the motor, take any load off the cell, and click **Tare load cell**.
2. Weigh an object on a kitchen scale and type its weight in grams.
3. Rest or hang it so it pushes the **same way thrust will push**.
4. Click **Calibrate (g)**.
5. Remove the weight and check that the reading returns to about 0 g.

If thrust reads negative with the motor running, set `THRUST_SIGN` to `-1.0` in the firmware.

## Every session

With the motor stopped, click **Zero current** and **Tare load cell** before the first run.
