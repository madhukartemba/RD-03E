#include <Arduino.h>
#include <RD_03E.h>

// Reduced-motion ("night") mode: ignore someone turning over in bed,
// but react when they get up and walk away.

RD_03E radar(Serial1);

void setup() {
  Serial.begin(115200);
  radar.begin(18, 19);  // RX, TX (pins are used on ESP32; other boards use Serial1's pins)

  // Only report motion when the target moves at least 0.5 m away from where it
  // was resting and stays there for 1 s. Raise either value to make it less sensitive.
  radar.setMotionFilter(0.5, 1000);

  // Optionally make the radar itself half as sensitive to movement,
  // while keeping full sensitivity for someone lying still.
  radar.setSensitivityLevels(50, 100);
}

void loop() {
  radar.run();

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print("distance ");
    Serial.print(radar.getDistance());
    Serial.print(" m  resting ");
    Serial.print(radar.getRestDistance());
    Serial.print(" m  displacement ");
    Serial.print(radar.getDisplacement());
    Serial.print(" m  present ");
    Serial.print(radar.isHumanPresent());
    Serial.print("  significant ");
    Serial.println(radar.isSignificantMotion());
  }
}
