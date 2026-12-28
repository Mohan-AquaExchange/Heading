# Heading and COG module

ESP32 firmware that reports two separate angles, both clockwise from true north:

- **Heading:** where the module points, from a BNO085 motion sensor.
- **Course over ground (COG):** where it travels, from a u-blox NEO-M9N GPS.

The difference between them is the drift angle. Results go out as JSON over USB serial, 10 times a second, and to a live web page hosted by the ESP32. Unreliable or old readings are sent as `null`.

The full specification is in [docs/requirements.md](docs/requirements.md).

## Status

| Part | State |
| --- | --- |
| BNO085 over SPI | Starts and sends data on the hardware |
| GPS link | Replies and accepts its settings on the hardware; no satellite fix tested yet |
| Angle, offset-learning, GPS message and simulator code | Unit tests pass on a PC |
| Acceptance tests T1 to T10 | Not done |
| Output log (F11), joining an existing Wi-Fi network (W9) | Not written |

## Wiring

All signals are 3.3 V, and all grounds must be connected. Pins are set in [include/pins.h](include/pins.h).

| BNO085 | ESP32 |
| --- | --- |
| SCK | GPIO18 |
| MISO (SDA/SO) | GPIO19 |
| MOSI (DI/SI) | GPIO23 |
| CS | GPIO5 |
| INT | GPIO32 |
| RST | GPIO33 |
| PS0 and PS1 | 3.3 V |

| NEO-M9N | ESP32 |
| --- | --- |
| TX | GPIO16 |
| RX | GPIO17 |

| USB serial adapter (set to 3.3 V) | ESP32 |
| --- | --- |
| TX | GPIO3 (RX0) |
| RX | GPIO1 (TX0) |

Give the ESP32 a supply rated for at least 500 mA, because Wi-Fi draws short bursts of high current. The adapter's 3.3 V pin is usually not enough.

Mount the BNO085 level, with its **Y arrow pointing forward**, away from motors, magnets, steel and high-current wires.

## Build and flash

The project uses [PlatformIO](https://platformio.org/) and has two builds:

| Build | Use |
| --- | --- |
| `esp32dev` | The real firmware (default) |
| `gps_sim` | The same firmware with a simulated GPS, for indoor tests |

1. Close any serial monitor that is using the port.
2. Hold BOOT (GPIO0 to GND), tap EN, then release BOOT.
3. In PlatformIO's **Project Tasks**, choose the build, then **General > Upload**.
4. Tap EN to start the firmware, then open the monitor at 115200 baud.

From a PlatformIO terminal, the upload command is `pio run -e esp32dev -t upload`.

## First use

1. **Set the declination** for your location, east positive. For example, type `decl -1.5` in the serial monitor.
2. **Calibrate the BNO085** away from metal, before fitting it. Hold it still in several positions, turn it slowly about each axis, then make figure-of-eight movements. Heading stays `null` while the first `cal` value is 0; aim for 2 or 3. The calibration is saved automatically once the last value has stayed at 2 or 3 for about 5 seconds.
3. **Get a GPS fix** with a clear view of the sky.
4. **Let it learn the heading offset** by driving three pairs of straight runs in opposite directions. Each run must last at least 20 seconds, at 1 m/s or faster. A change over 10° is rejected and reported.

## Web page

1. Join the Wi-Fi network `Heading-COG`. The password is `WIFI_PASSWORD` in [src/main.cpp](src/main.cpp); change the default before using the module around other people.
2. Open `http://192.168.4.1`. A "no internet" warning is normal.

The latest record is also available as JSON at `http://192.168.4.1/api/latest`.

## Serial output

Each record is one JSON line. The values below are made up:

```json
{"ms":184200,"utc":"2026-12-23T06:33:10.200Z","hdg":84.6,"cog":91.2,"drift":6.6,"sog":1.24,"lat":12.000000,"lon":77.000000,"fix":3,"sats":14,"cal":[3,3,3,3],"hoff":2.4,"hoff_ok":true}
```

| Field | Meaning |
| --- | --- |
| `ms` | Time since start-up, in ms |
| `utc` | GPS time |
| `hdg`, `cog` | True heading and COG, 0 to under 360° |
| `drift` | COG minus heading, ±180° |
| `sog` | Speed over ground, in m/s |
| `lat`, `lon` | Position, in decimal degrees |
| `fix`, `sats` | Fix type (0 none, 2 = 2D, 3 = 3D) and satellites used |
| `cal` | Accuracy of the Rotation Vector, gyroscope, accelerometer and magnetometer, 0 to 3 each |
| `hoff`, `hoff_ok` | Heading offset in use, and whether it was learned from GPS |
| `sim` | Present and `true` only in the `gps_sim` build |

Lines with an `event` field are messages, not records. Software reading the output should handle or skip them.

| Event | Meaning |
| --- | --- |
| `bno085_started`, `gps_started` | The sensor is working |
| `bno085_fault`, `gps_fault` | The sensor is not responding; the firmware keeps retrying |
| `calibration_saved`, `calibration_save_failed` | Result of saving the BNO085 calibration |
| `run_accepted`, `pair_accepted` | Progress in learning the offset |
| `offset_updated`, `offset_rejected` | Result of learning the offset |

## Serial commands

Settings are kept after power-off.

| Command | Purpose |
| --- | --- |
| `status` | Show the settings |
| `decl <degrees>` | Set declination, east positive |
| `offset <degrees>`, `offset clear` | Enter or clear the heading offset |
| `learn on`, `learn off` | Switch offset learning on or off |
| `speed <m/s>` | Set the minimum speed for COG, 0.1 to 20 (default 0.5) |
| `rate <Hz>` | Set records per second, 1 to 20 (default 10) |

## Testing without GPS reception

The `gps_sim` build replaces the GPS with a simulated one. It gets a fix after 10 seconds, then drives a route out and back. Its records are marked `"sim":true`, the web page shows a banner, and its settings are stored separately from the real ones.

| Command | Purpose |
| --- | --- |
| `sim route` | Drive out and back (default) |
| `sim go <m/s> <course>` | Travel on a fixed course |
| `sim follow <m/s> <degrees>` | Travel where the BNO085 points, plus an angle |
| `sim stop` | Stand still |
| `sim fix <0, 2 or 3>` | Set the fix type |
| `sim unplug`, `sim plug` | Disconnect or reconnect the GPS |

It cannot test satellite reception, real COG accuracy or the GPS wiring.

## Unit tests

The tests run on a PC, not through PlatformIO's **Test** button. In PowerShell, from the project folder:

```powershell
python -m venv .venv
.venv\Scripts\python -m pip install ziglang
.venv\Scripts\python -m ziglang c++ -std=c++17 test/test_logic/test_main.cpp -o .pio/logic_tests.exe
.pio\logic_tests.exe
```

The first two lines are needed only once. A successful run prints `all tests passed`.

## Troubleshooting

| Problem | What to check |
| --- | --- |
| Upload cannot open the port | Close the serial monitor |
| Upload cannot connect | Repeat the BOOT and EN steps, and check that TX and RX cross over |
| No COM port | Try another USB cable or port, with the adapter unwired |
| `bno085_fault` | Power, INT, RST, and that PS0 and PS1 are at 3.3 V. `step` shows where start-up failed |
| `hdg` is `null` but `cal` shows numbers | Calibrate the BNO085 |
| `cog` is `null` | There is no GPS fix, or speed is below the minimum |
| The ESP32 keeps restarting | Use a stronger power supply |

## Project files

| File | Contents |
| --- | --- |
| [src/main.cpp](src/main.cpp) | Firmware |
| [src/main.cpp.test](src/main.cpp.test) | Earlier wiring test, not compiled |
| [include/pins.h](include/pins.h) | Pin numbers |
| [include/heading_math.h](include/heading_math.h) | Angle calculations and offset learning |
| [include/ubx.h](include/ubx.h) | GPS messages |
| [include/gps_sim.h](include/gps_sim.h) | Simulated GPS |
| [include/web_page.h](include/web_page.h) | Web page |
| [test/test_logic/test_main.cpp](test/test_logic/test_main.cpp) | Unit tests |
