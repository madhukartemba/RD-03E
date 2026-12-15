# RD-03E

[![Arduino Library Manager](https://img.shields.io/badge/Arduino-Library%20Manager-00979D?logo=arduino&logoColor=white)](https://docs.arduino.cc/libraries/rd-03e-radar-sensor/)
[![PlatformIO](https://img.shields.io/badge/PlatformIO-compatible-F5822A?logo=platformio&logoColor=white)](https://github.com/madhukartemba/RD-03E)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

Arduino / PlatformIO driver for the **Ai-Thinker [RD-03E](https://docs.ai-thinker.com/en/Rd-03E/index.html)**
24 GHz mmWave radar (ranging firmware). It reads presence and distance, filters out
small movements in software, and sets the module's detection sensitivity over UART.

## Features

- **Presence and distance.** Absent / moving / stationary status and target distance, with a robust frame parser (no dropped frames, always uses the newest report).
- **Reduced-motion / night mode.** A distance-based filter that ignores small movements, such as turning over in bed, and reports only *significant motion*, such as getting up and walking away.
- **Hardware sensitivity.** Sets the radar's detection thresholds with a single percentage, or reads back all module parameters.
- **Non-intrusive.** No dynamic allocation and no background tasks; call `run()` from your loop.

## Installation

**PlatformIO** (`platformio.ini`):

```ini
lib_deps = https://github.com/madhukartemba/RD-03E.git
```

**Arduino IDE**: open the Library Manager (*Tools → Manage Libraries…*), search for
**RD-03E Radar Sensor** and click *Install*.

## Wiring

| RD-03E | ESP32 (example) |
| --- | --- |
| TX | RX pin, e.g. GPIO 18 |
| RX | TX pin, e.g. GPIO 19 |
| 5V / GND | 5V / GND |

The module talks at **256000 baud** (8N1).

## Quick start

```cpp
#include <RD_03E.h>

RD_03E radar(Serial1);

void setup() {
  Serial.begin(115200);
  radar.begin(18, 19);  // RX, TX
}

void loop() {
  radar.run();          // parse all pending frames; call often

  if (radar.isHumanPresent()) {
    Serial.printf("someone at %.2f m\n", radar.getDistance());
  }
}
```

## Night mode (reduced motion)

The RD-03E reports *any* movement, so someone turning over in bed counts as presence.
The motion filter tracks where the target has been resting and reports **significant
motion** only when the target moves at least `minDisplacement` metres away from that
position and stays there for at least `minDuration` ms. Small or brief movements are
absorbed, and the resting position slowly follows them.

```cpp
radar.setMotionFilter(0.5, 1000);   // 0.5 m for 1 s (default); larger = less sensitive

if (radar.isSignificantMotion()) {
  // someone got up
}
```

A displacement only counts if the module also reports **moving** while it happens (or up to
`minDuration` before). The distance reported for someone lying still can jump by a metre or more
while the status stays *stationary*; such jumps just move the resting position. Turn this off with
`setRequireMovingStatus(false)`.

The module only measures distance, not direction, so walking *across* its view barely changes
the distance. For that case there is a second trigger: **sustained motion**. Walking somewhere is
several seconds of motion, turning over in bed a short burst.

```cpp
radar.setMotionTimeFilter(2000, 4000);  // "moving" for 2 s within the last 4 s also counts
Serial.println(radar.getMovingTime());   // ms of motion in the window, handy for tuning
```

Use `getDisplacement()` to see how far the target currently is from its resting
position. It's handy for tuning (see [`examples/NightMode`](examples/NightMode)).

## Hardware sensitivity

```cpp
radar.setSensitivity(50);            // thresholds x2 → half as sensitive
radar.setSensitivity(100);           // factory thresholds
radar.setSensitivityLevels(50, 100); // moving targets half as sensitive, stationary unchanged
radar.setThresholds(60, 9, 80, 18);  // motion near/far, stationary near/far

RD_03E::Parameters p;
if (radar.readParameters(p)) {
  Serial.printf("motion threshold near %.1f far %.1f, range %u-%u cm\n",
                p.motionNearThreshold, p.motionFarThreshold, p.motionRangeMin, p.motionRangeMax);
}
```

Configuration calls briefly put the module in config mode (no reports during that time).
They block for about 1.2 s plus the wait for each ACK (300 ms timeout per command by default),
and return `false` if the module doesn't respond.

> [!NOTE]
> After entering config mode the module needs a pause before the next command. A command
> sent right after the ACK can go unanswered and leave the module hung (no reports, no
> replies) until it is power-cycled. The library waits `RD_03E_CONFIG_SETTLE_MS` (1000 ms)
> before continuing (override with a build flag, e.g. `-D RD_03E_CONFIG_SETTLE_MS=1500`).

## API

### Presence

| Method | Description |
| --- | --- |
| `begin(rx, tx)` / `begin(baud, rx, tx)` | start the UART (256000 baud by default) |
| `run()` | parse pending report frames; call every loop |
| `isHumanPresent()` | `true` while the module reports moving or stationary |
| `getStatus()` | `RD_03E_STATUS_ABSENT` (0), `RD_03E_STATUS_MOVING` (1) or `RD_03E_STATUS_STATIONARY` (2) |
| `getDistance()` | target distance in metres |
| `getLastSucessfulRead()` | `millis()` of the last valid frame (0 = none yet) |

### Motion filter

| Method | Description |
| --- | --- |
| `setMotionFilter(metres, ms)` | minimum displacement and how long it must last |
| `setRequireMovingStatus(bool)` | only count displacements the module also reports as moving (default `true`) |
| `setMotionTimeFilter(ms, windowMs)` | also count `ms` of reported motion within the last `windowMs` (max 10 s; `0` = off, default) |
| `getMovingTime(windowMs = 0)` | ms the module reported moving within the window (`0` = configured window) |
| `isSignificantMotion(withinMs = 1000)` | significant motion within the last `withinMs` |
| `getLastSignificantMotion()` | `millis()` of the last significant motion (0 = none) |
| `getDisplacement()` | current distance from the resting position, in metres |
| `getRestDistance()` | resting position the filter compares against |
| `setRestTimeConstant(ms)` | how quickly the resting position follows small drifts (default 3000) |
| `resetMotionFilter()` | forget the resting position |

### Module configuration

| Method | Description |
| --- | --- |
| `setSensitivity(percent)` | 100 = factory thresholds, 50 = half as sensitive, 200 = twice as sensitive (10–400) |
| `setSensitivityLevels(motion, still)` | separate percentages for moving and stationary targets |
| `setThresholds(mNear, mFar, sNear, sFar)` | set detection thresholds directly (higher = less sensitive) |
| `readParameters(Parameters&)` | read ranges, thresholds, filters and calibration from the module |

## Protocol notes

Report frames (≈20 Hz):

```
AA AA | status | distance cm (u16 LE) | 55 55
```

Configuration (not officially documented; reverse-engineered from Ai-Thinker's ranging
PC tool `xenp102rm01_tool` and the command dispatcher in firmware `XenP102RM01`):

```
command  FD FC FB FA | length u16 | command u16 | data | 04 03 02 01
ACK      FD FC FB FA | length u16 | command|0x0100 | status u16 (0 = OK) | data | 04 03 02 01
```

| Command | Data | Meaning |
| --- | --- | --- |
| `0x00FF` | `u16` protocol version (`0x0001`) | enter config mode (wait ~1 s before the next command) |
| `0x00FE` | none | exit config mode |
| `0x0067` | 5 × (`u16` id, `int32`) | motion max/min, stationary max/min (cm), off time |
| `0x0068` | 4 × (`u16` id, `float`) | thresholds: motion near/far, stationary near/far (factory 40 / 6 / 40 / 9) |
| `0x0069` | 2 × (`u16` id, `int32`) | motion / stationary IIR |
| `0x0070` | 2 × (`u16` id, `int32`) | motion / stationary window |
| `0x0071` | 4 × (`u16` id, `float`) | Kalman filter coefficients |
| `0x0072` | 1 × (`u16` id, `int32`) | distance calibration |
| `0x0073` | none | read all parameters (50-byte reply) |

## Examples

- [`DistanceAndState`](examples/DistanceAndState): print distance and status
- [`NightMode`](examples/NightMode): tune the reduced-motion filter

## Credits

Frame format first described in this [video](https://youtu.be/AeF3XvX2t1Q?si=3PBxxAQGchgNPIiH) by
[Electronic Clinic](https://www.youtube.com/@ElectroniClinic).

## License

[MIT](LICENSE) © 2025-2026 Madhukar Temba
