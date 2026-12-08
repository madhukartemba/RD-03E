# RD-03E
An arduino library for the RD-03E mmWave Radar Sensor by [ai-thinker](https://docs.ai-thinker.com/en/rd-03)


This library is made with the help of this [YouTube video](https://youtu.be/AeF3XvX2t1Q?si=3PBxxAQGchgNPIiH) by [Electronic Clinic](https://www.youtube.com/@ElectroniClinic)

## Usage

```cpp
#include <RD_03E.h>

RD_03E radar(Serial1);

void setup() {
  radar.begin(18, 19);  // RX, TX (ESP32); 256000 baud by default
}

void loop() {
  radar.run();  // call often, parses all pending frames
  if (radar.isHumanPresent()) { /* ... */ }
}
```

| Method | Description |
| --- | --- |
| `getStatus()` | `RD_03E_STATUS_ABSENT` (0), `RD_03E_STATUS_MOVING` (1) or `RD_03E_STATUS_STATIONARY` (2) |
| `getDistance()` | distance to the target in metres |
| `isHumanPresent()` | `true` while the sensor reports moving or stationary |
| `getLastSucessfulRead()` | `millis()` of the last valid frame (0 = none yet) |

## Reduced-motion (night) mode

The RD-03E reports any movement, so turning over in bed counts as presence. The
motion filter adds a software sensitivity based on the measured distance: it
tracks where the target is resting and reports **significant motion** only when
the target moves at least `minDisplacement` metres away from that position and
stays there for at least `minDuration` ms, e.g. getting up and walking away.
Small or brief movements are ignored, and the resting position slowly follows
them.

```cpp
radar.setMotionFilter(0.5, 1000);   // 0.5 m for 1 s (defaults); larger = less sensitive

if (radar.isSignificantMotion()) { /* someone got up */ }
```

| Method | Description |
| --- | --- |
| `setMotionFilter(metres, ms)` | minimum displacement and how long it must last |
| `isSignificantMotion(withinMs = 1000)` | significant motion detected in the last `withinMs` |
| `getLastSignificantMotion()` | `millis()` of the last significant motion (0 = none) |
| `getDisplacement()` | current distance from the resting position (useful for tuning) |
| `getRestDistance()` | resting position the filter compares against |
| `resetMotionFilter()` | forget the resting position |

See `examples/NightMode` for a tuning sketch that prints the displacement.
