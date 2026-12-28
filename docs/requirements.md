# Heading and COG module: project requirements

Dec 23, 2026 · @Mohan Pushadapu

An ESP32 module reads a BNO085 and a NEO-M9N-00B GPS receiver and reports two separate angles while it moves: heading (where it points) and course over ground, COG (where it travels).

## Purpose and scope

The module must report both angles, because they come from different sensors and often disagree. On a vehicle pushed sideways by wind or current, heading and COG differ by the drift angle.

|  | Heading | COG |
| --- | --- | --- |
| Meaning | Direction the module’s forward axis points | Direction the module travels over the ground |
| Source | BNO085 (gyroscope, accelerometer, magnetometer) | GPS velocity |
| Works when stationary | Yes | No |
| Main error source | Magnetic interference, calibration | Low speed, poor sky view |

**In scope:** reading both sensors, converting heading to true north, correcting it from GPS on straight runs, flagging bad data, and sending the result over a serial link and a web page hosted by the ESP32, with an optional log.

**Out of scope for this version:** steering or motor control, path following, centimetre-level positioning, and a fused heading filter that blends the two sources.

## System overview

*Diagram: Two sensors give two independent angles; the ESP32 checks both (module data flow · 2 sensors, 1 controller, 2 outputs)*

+ BNO085 · Magnetic heading · Accuracy status
+ NEO-M9N-00B GPS · COG, speed, position · Fix status, UTC time
+ ESP32
  + Convert heading to true north
  + Check accuracy and fix
  + Reject COG at low speed
  + Calculate drift angle
  + Restart a failed sensor
  + Host the live web page
  + Learn heading offset from COG
+ Host · Heading, COG, drift · 10 records a second
+ Web browser · Every field, live · Phone or laptop
+ Storage · Settings · Output log
+ BNO085 → ESP32: SPI
+ NEO-M9N-00B GPS → ESP32: UART
+ ESP32 → Host: USB serial
+ ESP32 → Web browser: Wi-Fi
+ ESP32 ↔ Storage

Each sensor has its own link, so a fault in one does not stop the other.

## Hardware requirements

Connect the BNO085 over SPI, not I2C. The sensor’s non-standard I2C clock stretching [causes communication errors](https://github.com/bradcar/bno08x_i2c_spi_MicroPython). Do not use its simpler UART-RVC mode either: yaw there is [measured since reset](https://cdn.sparkfun.com/assets/b/e/e/7/4/BNO080.pdf), so it gives no compass heading.

| ID | Item | Requirement |
| --- | --- | --- |
| H1 | Controller | ESP32 board with Wi-Fi and two hardware UARTs (USB/host and GPS) and a free SPI port for the BNO085 |
| H2 | Heading sensor | BNO085 in SPI mode (PS1 and PS0 high at reset), [clock up to 3 MHz](https://cdn.sparkfun.com/assets/b/e/e/7/4/BNO080.pdf), with the interrupt and reset pins wired to the ESP32 and an external 32 kHz crystal |
| H3 | GPS | u-blox NEO-M9N-00B, set to output speed and COG at 5 Hz or faster. Raise its UART from the [38400 baud default](https://cdn.eicom.ru/media/PDF/8096688.pdf) to 115200, and enable only the UBX-NAV-PVT message |
| H4 | Power | 3.3 V for all parts, or breakout boards with their own regulators; all grounds common |
| H5 | BNO085 mounting | Rigid and level, with its forward axis along the vehicle’s forward axis, and as far as practical from motors, high-current wires, magnets and steel |
| H6 | GPS antenna | Clear view of the sky |
| H7 | Enclosure | Non-magnetic; weather or water protection still to be decided |

## Functional requirements

The firmware must never present a stale or unreliable angle as good data. “Must” items are needed for the first release; “Should” items can follow.

| ID | Requirement | Priority |
| --- | --- | --- |
| F1 | Read the Rotation Vector from the BNO085, which uses all three sensors, and convert it to a clockwise magnetic heading | Must |
| F2 | Read position, speed, COG, fix status and UTC time from the GPS | Must |
| F3 | Report heading and COG as separate fields, 0° to under 360°, increasing clockwise from true north | Must |
| F4 | Convert magnetic heading to true: true heading = magnetic heading + declination (east positive) + mounting offset, wrapped to 0–360° | Must |
| F5 | Mark COG invalid when there is no fix or ground speed is below the threshold in P4 | Must |
| F6 | Mark heading invalid when the BNO085 reports Rotation Vector accuracy 0 (unreliable) or a read fails | Must |
| F7 | Report drift angle = COG − heading, wrapped to ±180°, only when both are valid | Must |
| F8 | Save calibration to the BNO085’s own flash with its Save DCD command, once magnetometer accuracy reads 2 or 3 | Must |
| F9 | Detect a sensor that stops responding, restart it, and keep reporting the other sensor | Must |
| F10 | Let the user set declination, mounting offset, speed threshold and output rate without reflashing | Should |
| F11 | Log every output record for later comparison | Should |
| F12 | Average angles as vectors (sine and cosine), so 359° and 1° average to 0° and not 180° | Must |
| F13 | Host a web page that shows every output field live, as set out under Web dashboard | Must |
| F14 | Learn the heading offset from COG during normal driving, as set out under Heading correction from GPS | Must |

## Heading correction from GPS

The module corrects its own heading by comparing it with COG on straight runs, so the vehicle never has to be turned on the spot for calibration. The learned value becomes the mounting offset used in F4.

1. Wait for a straight run at steady speed.
2. Average the difference, COG − heading, over the run.
3. Pair that run with one in roughly the opposite direction.
4. Average the two results and add the outcome to the stored offset.

Opposite runs are needed because a steady side wind or current pushes COG one way on the outward run and the other way on the return. Averaging the pair cancels most of it.

| ID | Requirement | Priority |
| --- | --- | --- |
| C1 | Accept a run only when heading and COG are both valid, the fix is 3D, speed is at least 1 m/s, and heading changes by less than 5° for at least 20 s | Must |
| C2 | Pair runs whose headings differ by 180° ± 20°, taken within 30 minutes of each other | Must |
| C3 | Update the offset only after 3 accepted pairs, using vector averaging (F12) | Must |
| C4 | Reject any single update larger than 10° and report it, because it points to a mounting fault or strong interference | Must |
| C5 | Store the offset in ESP32 flash and reload it at start-up | Must |
| C6 | Let the user switch learning off, clear the learned offset, or enter one by hand | Must |
| C7 | Report the offset in use and whether it has been learned | Must |

The run length, angle, speed and pair limits are starting values to tune during testing.

**What it cannot correct.** One offset removes a constant error, such as a slightly twisted mount. It does not remove error that changes with direction, which metal on the vehicle causes. The BNO085 still needs one calibration by hand before it is fitted, and a mounting position away from metal and motors.

## Performance targets

These targets are proposals to confirm. P1 is tight for this sensor, as explained below the table.

| ID | Measure | Target |
| --- | --- | --- |
| P1 | Heading error, calibrated, level, away from interference | Within ±5° |
| P2 | COG error, averaged over a straight 50 m run at 1 m/s or faster | Within ±3° |
| P3 | Output rate | 10 Hz, with the GPS updating at 5 Hz or faster |
| P4 | Minimum speed for valid COG | 0.5 m/s, adjustable |
| P5 | Age of a sensor reading before it is marked invalid | Heading 200 ms, COG 1 s |
| P6 | Continuous running without a reset or lost output | 2 hours |
| P7 | Web page updates, with up to 3 browsers connected | At least 5 a second, shown within 500 ms |

**Heading.** The data sheet lists Rotation Vector error of [3.5° moving and 2.0° still](https://cdn.sparkfun.com/assets/b/e/e/7/4/BNO080.pdf), and expects about 5° in real use. P1 therefore leaves no spare margin for mounting, declination or nearby metal.

**COG.** The NEO-M9N-00B’s 0.3° figure is a [50% value at 30 m/s](https://cdn.eicom.ru/media/PDF/8096688.pdf), so it does not apply at low speed. A rough estimate uses the 0.05 m/s velocity accuracy as a sideways error: angle error = atan(0.05 / speed).

| Ground speed | Estimated COG error per reading |
| --- | --- |
| 0.5 m/s | about 6° |
| 1 m/s | about 3° |
| 2 m/s | about 1.5° |

Individual readings can be worse than this, which is why P2 uses an average.

## Output data

The module sends one JSON line per record over USB serial at 115200 baud. An invalid angle is sent as `null`, never as 0 or the last good value.

| Field | Meaning | Unit |
| --- | --- | --- |
| `ms` | Time since start-up | ms |
| `utc` | GPS time, `null` before the first fix | ISO 8601 |
| `hdg` | True heading | degrees, 0 to under 360 |
| `cog` | Course over ground, true | degrees, 0 to under 360 |
| `drift` | COG − heading | degrees, ±180 |
| `sog` | Speed over ground | m/s |
| `lat`, `lon` | Position | decimal degrees |
| `fix`, `sats` | Fix type (0 none, 2 = 2D, 3 = 3D) and satellites used | none |
| `cal` | BNO085 accuracy status: Rotation Vector, gyroscope, accelerometer, magnetometer (0 unreliable, 3 high) | 0–3 each |
| `hoff` | Heading offset in use, already included in the heading | degrees, ±180 |
| `hoff_ok` | Whether the offset has been learned from GPS | true or false |

Sample record with made-up values:

```json
{"ms":184200,"utc":"2026-12-23T06:33:10.200Z","hdg":84.6,"cog":91.2,"drift":6.6,"sog":1.24,"lat":12.000000,"lon":77.000000,"fix":3,"sats":14,"cal":[3,3,3,3],"hoff":2.4,"hoff_ok":true}
```

## Web dashboard

The ESP32 hosts a web page that shows every field in the JSON record live, on any phone or laptop connected to it over Wi-Fi. The page shows the same values as the serial output and is read-only in this version.

| ID | Requirement | Priority |
| --- | --- | --- |
| W1 | Run the web server on the ESP32, with the page stored in its flash; no internet or cloud service needed | Must |
| W2 | Create a password-protected Wi-Fi network by default, with the page at a fixed address | Must |
| W3 | Show every field in the Output data table, with its unit | Must |
| W4 | Update values without a page reload, by pushing each new record over a WebSocket | Must |
| W5 | Show an invalid value as “—” with a short reason, never as 0 or the last good value | Must |
| W6 | Show a clear “Disconnected” message when records stop for 2 s, and reconnect automatically | Must |
| W7 | Keep sensor reading and serial output at full rate whether or not a browser is connected | Must |
| W8 | Provide the latest record as JSON at `/api/latest` for other software | Should |
| W9 | Join an existing Wi-Fi network instead of creating one | Should |

Page layout, most important first:

| Panel | Fields | Display |
| --- | --- | --- |
| Direction | `hdg`, `cog`, `drift` | One compass dial with separate heading and COG needles, plus all three as numbers |
| Motion | `sog` | Number in m/s |
| GPS | `fix`, `sats`, `lat`, `lon`, `utc` | Fix type in words, satellite count, coordinates and UTC time |
| Calibration | `cal` | Four values from 0 to 3, labelled by name; 3 means high accuracy |
| Heading correction | `hoff`, `hoff_ok` | Offset in degrees, marked “Learned” or “Not learned yet” |
| System | `ms` | Time since start-up as hours, minutes and seconds |

## Acceptance tests

The module is accepted when all ten tests pass on the final mounting, with calibration complete.

| ID | Test | Pass condition | Covers |
| --- | --- | --- | --- |
| T1 | Point the module at 8 known directions, 45° apart | Every heading within ±5° of the reference | F1, F3, F4, P1 |
| T2 | Travel a straight 50 m line of known bearing at 1 m/s or faster, both ways | Average COG within ±3° of the line | F2, F3, P2 |
| T3 | Stand still outdoors for 5 minutes with a fix | Heading stays valid; COG is `null` whenever speed is below the threshold | F5, P4 |
| T4 | Switch offset learning off, then travel the same line with the module turned 90° clockwise | Drift averages −90°, within ±8° | F7 |
| T5 | Turn slowly through north in both directions | No jump or false value between 359° and 0° | F3, F12 |
| T6 | Unplug each sensor in turn, then reconnect it | Its angle becomes `null` within the P5 limit, the other keeps reporting, and it recovers without a reset | F6, F9, P5 |
| T7 | Run for 2 hours, then power-cycle | 10 Hz output with no gaps over 1 s; saved calibration survives the power cycle | F8, P3, P6 |
| T8 | Open the page on 3 devices with no internet access and compare it with the serial output for 10 minutes | Every field is shown and matches; page meets P7; serial output stays at 10 Hz | F13, W1–W4, W7, P7 |
| T9 | Unplug the GPS, reconnect it, then move a device out of Wi-Fi range and back | COG shows “—” with a reason; “Disconnected” appears after 2 s; the page recovers without a reload | W5, W6 |
| T10 | Note the correct offset, enter one that is 8° wrong, then drive 3 pairs of opposite straight runs at 1 m/s or faster and power-cycle. Repeat with an offset 20° wrong | 8° case: offset returns to within ±3° of the correct value and survives the power cycle. 20° case: update is rejected and reported | F14, C1–C7 |

The reference for T1 and T2 can be a dual-antenna GPS, or two marked points whose bearing is measured from surveyed coordinates. A phone compass is not accurate enough. F10, F11, W8 and W9 are checked by demonstration.

## Risks and open questions

Magnetic interference is the largest risk, because it can bend heading by far more than the ±5° target while the sensor still reports itself as calibrated.

| Risk | Response |
| --- | --- |
| Motors or wiring distort the magnetometer | Repeat T1 with motors running at several power levels; move the sensor if heading shifts |
| Calibrating near metal or electronics [builds that interference into the saved calibration](https://www.mouser.com/pdfDocs/BNO080-BNO085-Sesnor-Calibration-Procedure.pdf) | Calibrate the sensor by hand before fitting it, away from metal and electronics, then save (F8). After any mounting change, clear the offset and learn it again (C6) |
| The vehicle often travels below 0.5 m/s | Rely on heading at low speed; COG cannot replace it |
| The vehicle moves out of Wi-Fi range, so the web page stops updating | Serial output and the log continue; the page reconnects when back in range (W6) |
| Wind or current changes between paired runs, so the learned offset is wrong | Learn on a calm day, then switch learning off (C6) and check heading against a known direction |
| The usual route has no opposite straight runs, so no offset is learned | Drive one out-and-back line three times after fitting the module |

To decide before design starts:

- [ ] Which vehicle will carry the module, and what is its normal speed?
- [x] Which GPS receiver will be used?
- [ ] Are ±5° heading and ±3° COG tight enough for the job?
- [ ] What reads the output: a PC, a flight controller or another board? This sets the link and message format.
- [ ] Does the module need its own battery and a waterproof enclosure?
- [ ] How far away will people view the web page, and is there an existing Wi-Fi network to join?

## Sources

- [BNO080 data sheet, 1000-3927, October 2017](https://cdn.sparkfun.com/assets/b/e/e/7/4/BNO080.pdf): earlier part in the same family as the BNO085; confirm figures against the current BNO085 edition
- [CEVA BNO08X sensor calibration procedure, 1000-4044](https://www.mouser.com/pdfDocs/BNO080-BNO085-Sesnor-Calibration-Procedure.pdf)
- [u-blox NEO-M9N-00B data sheet, UBX-19014285 (hosted copy)](https://cdn.eicom.ru/media/PDF/8096688.pdf)
- [BNO08x driver notes on I2C clock stretching](https://github.com/bradcar/bno08x_i2c_spi_MicroPython)
