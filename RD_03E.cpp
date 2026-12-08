#include "Arduino.h"
#include "HardwareSerial.h"
#include "RD_03E.h"
#include <math.h>
#include <string.h>

RD_03E::RD_03E(HardwareSerial& serial)
  : hardwareSerial(serial) {
}

void RD_03E::begin() {
  hardwareSerial.begin(RD_03E_BAUD_RATE);
}

void RD_03E::begin(unsigned long baudRate) {
  hardwareSerial.begin(baudRate);
}

void RD_03E::begin(int rxPin, int txPin) {
  RD_03E::begin(RD_03E_BAUD_RATE, rxPin, txPin);
}

void RD_03E::begin(unsigned long baudRate, int rxPin, int txPin) {
#if defined(ESP32)
  hardwareSerial.begin(baudRate, SERIAL_8N1, rxPin, txPin);
#else
  (void)rxPin;
  (void)txPin;
  RD_03E::begin(baudRate);
#endif
}

void RD_03E::run() {
  int dataCount = hardwareSerial.available();

  while (dataCount-- > 0) {
    int rxByte = hardwareSerial.read();
    if (rxByte < 0) {
      break;
    }

    // keep a sliding window of the last 7 bytes
    if (frameFill < frameSize) {
      frame[frameFill++] = static_cast<uint8_t>(rxByte);
    } else {
      memmove(frame, frame + 1, frameSize - 1);
      frame[frameSize - 1] = static_cast<uint8_t>(rxByte);
    }

    if (frameFill == frameSize && frame[0] == 0xAA && frame[1] == 0xAA && frame[5] == 0x55 && frame[6] == 0x55) {
      uint16_t range = (static_cast<uint16_t>(frame[4]) << 8) | frame[3];
      handleFrame(frame[2], range);
      frameFill = 0;
    }
  }
}

void RD_03E::handleFrame(uint8_t frameStatus, uint16_t rangeCm) {
  unsigned long now = millis();
  if (now == 0) {
    now = 1;  // 0 means "never"
  }
  unsigned long dt = lastSucessfulRead ? now - lastSucessfulRead : 0;

  status = frameStatus;
  distance = static_cast<float>(rangeCm) / 100;
  lastSucessfulRead = now;

  updateMotionFilter(now, dt);
}

void RD_03E::updateMotionFilter(unsigned long now, unsigned long dt) {
  if (status == RD_03E_STATUS_ABSENT) {
    // nobody there: forget the resting position
    restValid = false;
    displacedSince = 0;
    return;
  }

  if (!restValid) {
    // a target appeared: take its position as the resting position.
    // Appearing alone is not significant; moving away from here is.
    restDistance = distance;
    restValid = true;
    displacedSince = 0;
    return;
  }

  float displacement = fabsf(distance - restDistance);
  if (displacement >= minDisplacement) {
    if (displacedSince == 0) {
      displacedSince = now;
    }
    if (now - displacedSince >= minMotionDuration) {
      lastSignificantMotion = now;
      // follow the target: further movement has to exceed the threshold again
      restDistance = distance;
      displacedSince = 0;
    }
  } else {
    displacedSince = 0;
    // small movement: let the resting position drift towards the target
    if (dt > 0) {
      float alpha = static_cast<float>(dt) / static_cast<float>(restTimeConstant + dt);
      restDistance += (distance - restDistance) * alpha;
    }
  }
}

float RD_03E::getDistance() {
  return distance;
}

int RD_03E::getStatus() {
  return status;
}

unsigned long RD_03E::getLastSucessfulRead() {
  return lastSucessfulRead;
}

bool RD_03E::isHumanPresent() {
  return status >= 1;
}

void RD_03E::setMotionFilter(float minDisplacementMeters, unsigned long minDurationMs) {
  minDisplacement = minDisplacementMeters > 0 ? minDisplacementMeters : 0;
  minMotionDuration = minDurationMs;
}

void RD_03E::setRestTimeConstant(unsigned long ms) {
  restTimeConstant = ms;
}

float RD_03E::getMinDisplacement() {
  return minDisplacement;
}

unsigned long RD_03E::getMinMotionDuration() {
  return minMotionDuration;
}

bool RD_03E::isSignificantMotion(unsigned long withinMs) {
  return lastSignificantMotion != 0 && millis() - lastSignificantMotion <= withinMs;
}

unsigned long RD_03E::getLastSignificantMotion() {
  return lastSignificantMotion;
}

float RD_03E::getDisplacement() {
  return restValid ? fabsf(distance - restDistance) : 0;
}

float RD_03E::getRestDistance() {
  return restValid ? restDistance : 0;
}

void RD_03E::resetMotionFilter() {
  restValid = false;
  displacedSince = 0;
  lastSignificantMotion = 0;
}
