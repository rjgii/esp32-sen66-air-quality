# ESP32-C6 SEN66 Matter Air-Quality Sensor

Firmware for an ESP32-C6 that reads a Sensirion SEN66 air-quality sensor and
publishes its measurements to a Matter-over-Thread network.

## Hardware

- **Controller:** ESP32-C6-WROOM-1 development board (the PlatformIO
  configuration targets the Waveshare ESP32-C6-WROOM-1-N8, with 8 MB flash).
- **Sensor:** Sensirion SEN66 multi-measurement air-quality sensor.
- **Sensor breakout:** Adafruit SEN6x Breakout, Product #6331. Its 6-pin
  JST-GH connector connects to the SEN66; its STEMMA QT/header provides power
  and I²C connections to the ESP32-C6.
- **Cable:** 6-pin JST-GH, 1.25 mm pitch, 50 cm maximum as shown below.
- **Network:** A Matter controller and Thread border router are needed to
  commission and use the device.

### Wiring

The firmware uses GPIO6 for SDA and GPIO7 for SCL. The ESP32-C6 pin labels
below show the matching connections; these are the pins selected by the
firmware, not a requirement of I²C itself.

```text
+----------------------+        6-Pin JST-GH         +------------------------+
|   Sensirion SEN66    |  (1.25mm Pitch, <= 50 cm)   | Adafruit SEN6x Breakout|
|                      |=============================|     (Product #6331)    |
|  1: VDD (3.3V)   ----+---- Red --------------------+----> JST-GH Pin 1      |
|  2: GND          ----+---- Black ------------------+----> JST-GH Pin 2      |
|  3: SDA          ----+---- Green ------------------+----> JST-GH Pin 3      |
|  4: SCL          ----+---- Yellow -----------------+----> JST-GH Pin 4      |
|  5: NC (SEL->GND)----+---- (Optional/NC) ----------+----> JST-GH Pin 5      |
|  6: NC (VDD)     ----+---- (Optional/NC) ----------+----> JST-GH Pin 6      |
+----------------------+                             |                        |
                                                     |  Header / STEMMA QT    |
                                                     |  [VIN] [GND] [SCL] [SDA]|
                                                     +----+-----+-----+----+--+

                                                          |     |     |    |
         +------------------------------------------------+     |     |    |

         |        +---------------------------------------------+     |    |
         |        |        +------------------------------------------+    |
         |        |        |        +--------------------------------------+
         |        |        |        |
         v        v        v        v
      +-----+  +-----+  +------+  +------+
      | 3V3 |  | GND |  | GPIO7|  | GPIO6|
      +-----+  +-----+  +------+  +------+
      |        ESP32-C6-WROOM-1          |
      +----------------------------------+
```

| Breakout connection | ESP32-C6 connection | Purpose |
| --- | --- | --- |
| VIN | 3V3 | Powers the breakout/sensor |
| GND | GND | Common ground |
| SCL | GPIO7 | I²C clock |
| SDA | GPIO6 | I²C data |

The firmware initializes I²C at 100 kHz and uses the SEN66 I²C address
`0x6B`. Verify connector orientation, pin numbering, and any optional SEN66
pins against the documentation for your exact sensor and breakout revision
before applying power. Do not connect any pin marked NC unless the relevant
hardware documentation specifically calls for it.

### CO₂ recalibration button

Connect a normally-open momentary button between GPIO10 and GND. The firmware
uses the internal pull-up, so the button is active-low. After the sensor is
running, hold the button for three seconds to run the SEN66's forced CO₂
recalibration with a 420 ppm target. The firmware stops measurement, waits
using the SEN66 library's required stop delay, performs the recalibration,
reports the result to the serial monitor, and resumes continuous measurement.

Only trigger recalibration when the sensor is exposed to stable air with a
known CO₂ concentration of 420 ppm. Do not assume ordinary indoor or outdoor
air is exactly at the target concentration; an incorrect reference will
offset the sensor's readings. A returned `0xFFFF` is reported as a failed
calibration.

## Matter endpoints and measurements

This project does **not** implement an HTTP/REST API. It publishes readings
as Matter endpoints on a single Matter node over Thread. The Matter stack
assigns endpoint IDs when the node is created; clients should discover the
device and its endpoints rather than assume fixed endpoint numbers.

| Matter endpoint | Data published |
| --- | --- |
| Temperature Sensor | Temperature in degrees Celsius |
| Humidity Sensor | Relative humidity in percent |
| Air Quality Sensor | PM1.0, PM2.5, and PM10 particulate concentrations in µg/m³; CO₂ concentration in ppm; and SEN66-specific PM4.0, VOC index, and NOx index values |

The air-quality endpoint uses standard Matter concentration-measurement
clusters for PM1, PM2.5, PM10, and CO₂. PM1/PM2.5/PM10 are published in
µg/m³; CO₂ is published in ppm. PM4.0, VOC index, and NOx index are published
as readable floating-point attributes in a vendor-specific cluster:

| Cluster / attribute | Identifier | Value |
| --- | --- | --- |
| Vendor-specific cluster | `0xFFF1FC00` | SEN66-specific measurements |
| PM4.0 attribute | `0x0000` | PM4 concentration in µg/m³ |
| VOC index attribute | `0x0001` | Sensirion VOC index |
| NOx index attribute | `0x0002` | Sensirion NOx index |

The vendor cluster currently uses Matter Test Vendor ID `0xFFF1` as part of
its identifier. This is for development and interoperability testing; replace
it with the product owner's assigned Vendor ID before a production release.
Controllers that do not understand this custom cluster may not expose PM4.0,
VOC, or NOx values in their user interface.

## Startup and sampling

On startup the firmware begins SEN66 continuous measurement, waits 60 seconds
for sensor warm-up, then waits up to 15 seconds for an initial valid reading.
It creates the Matter endpoints using that initial reading, starts the Matter
stack, and publishes the values. The loop checks the sensor about once per
second and publishes new values when the SEN66 reports data ready. If a
measurement read fails, it attempts to restart sensor measurement after a
five-second retry interval. Readings and sensor errors are also printed to
the serial console.

## Build, flash, and monitor

Install [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html),
connect the ESP32-C6 over USB, and run these commands from the repository root:

```sh
pio run -e waveshare-esp32-c6
pio run -e waveshare-esp32-c6 -t upload
pio device monitor -b 115200
```

The first build downloads the project dependencies, including the Sensirion
I²C SEN66 library. After flashing, commission the device with a Matter
controller that supports Thread and BLE-based commissioning, and ensure the
Thread network has a working border router.
