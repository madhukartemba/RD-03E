#include <Arduino.h>
#include <RD_03E.h>

// Reduced-motion ("night") mode: ignore someone turning over in bed,
// but react when they get up and walk away.

RD_03E radar(Serial1);

void setup() {
  Serial.begin(115200);
  radar.begin(18, 19);  // RX, TX

  // Only report motion when the target moves at least 0.5 m away from where it
  // was resting and stays there for 1 s. Raise either value to make it less sensitive.
  radar.setMotionFilter(0.5, 1000);
}

void loop() {
  radar.run();

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.printf("distance %.2f m  resting %.2f m  displacement %.2f m  present %d  significant %d\n",
                  radar.getDistance(), radar.getRestDistance(), radar.getDisplacement(),
                  radar.isHumanPresent(), radar.isSignificantMotion());
  }
}
