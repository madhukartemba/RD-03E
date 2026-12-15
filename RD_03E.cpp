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
    feedReportByte(static_cast<uint8_t>(rxByte));
  }
}

void RD_03E::feedReportByte(uint8_t b) {
  // keep a sliding window of the last 7 bytes
  if (frameFill < frameSize) {
    frame[frameFill++] = b;
  } else {
    memmove(frame, frame + 1, frameSize - 1);
    frame[frameSize - 1] = b;
  }

  if (frameFill == frameSize && frame[0] == 0xAA && frame[1] == 0xAA && frame[5] == 0x55 && frame[6] == 0x55) {
    uint16_t range = (static_cast<uint16_t>(frame[4]) << 8) | frame[3];
    handleFrame(frame[2], range);
    frameFill = 0;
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

  if (status == RD_03E_STATUS_MOVING) {
    lastMovingFrame = now;
    recordMoving(now, dt);
    if (minMovingTime > 0 && getMovingTime(movingWindow) >= minMovingTime) {
      lastSignificantMotion = now;  // sustained motion, whatever the direction
    }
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
      // real movement is also reported as "moving" by the module; a jump in
      // the distance of a stationary target is a measurement artefact
      bool moved = lastMovingFrame != 0 && lastMovingFrame + minMotionDuration >= displacedSince;
      if (moved || !requireMoving) {
        lastSignificantMotion = now;
      }
      // either way, measure further movement from the new position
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

// Add the time since the previous frame to the current 100 ms bucket.
void RD_03E::recordMoving(unsigned long now, unsigned long dt) {
  if (dt == 0) {
    return;  // first frame: no interval to attribute yet
  }
  if (dt > 200) {
    dt = 200;  // frames come every ~50 ms; don't count a gap as motion
  }
  unsigned long bucket = now / MOTION_BUCKET_MS;
  if (bucket != lastBucket) {
    // clear the buckets skipped since the last moving frame
    unsigned long gap = bucket - lastBucket;
    if (gap > static_cast<unsigned long>(MOTION_BUCKETS)) {
      gap = MOTION_BUCKETS;
    }
    for (unsigned long i = 1; i <= gap; i++) {
      movingBuckets[(lastBucket + i) % MOTION_BUCKETS] = 0;
    }
    lastBucket = bucket;
  }
  uint8_t& b = movingBuckets[bucket % MOTION_BUCKETS];
  b = (b + dt > MOTION_BUCKET_MS) ? MOTION_BUCKET_MS : b + dt;
}

void RD_03E::setMotionTimeFilter(unsigned long minMovingMs, unsigned long windowMs) {
  if (windowMs > MOTION_HISTORY_MS) {
    windowMs = MOTION_HISTORY_MS;
  }
  if (windowMs < MOTION_BUCKET_MS) {
    windowMs = MOTION_BUCKET_MS;
  }
  movingWindow = windowMs;
  minMovingTime = minMovingMs > windowMs ? windowMs : minMovingMs;
}

unsigned long RD_03E::getMinMovingTime() {
  return minMovingTime;
}

unsigned long RD_03E::getMovingWindow() {
  return movingWindow;
}

unsigned long RD_03E::getMovingTime(unsigned long windowMs) {
  if (windowMs == 0) {
    windowMs = movingWindow;
  }
  unsigned long n = (windowMs + MOTION_BUCKET_MS - 1) / MOTION_BUCKET_MS;
  if (n > static_cast<unsigned long>(MOTION_BUCKETS)) {
    n = MOTION_BUCKETS;
  }
  unsigned long nowBucket = millis() / MOTION_BUCKET_MS;
  unsigned long total = 0;
  // buckets newer than lastBucket hold no motion; older ones are in the ring
  for (unsigned long i = 0; i < n && i <= nowBucket; i++) {
    unsigned long b = nowBucket - i;
    if (b > lastBucket || lastBucket - b >= static_cast<unsigned long>(MOTION_BUCKETS)) {
      continue;
    }
    total += movingBuckets[b % MOTION_BUCKETS];
  }
  return total;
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

void RD_03E::setRequireMovingStatus(bool require) {
  requireMoving = require;
}

bool RD_03E::getRequireMovingStatus() {
  return requireMoving;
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
  lastMovingFrame = 0;
  memset(movingBuckets, 0, sizeof movingBuckets);
}

// -----------------------------------------------------------------------------
// Module configuration
// -----------------------------------------------------------------------------

// The module needs a pause after entering config mode: a command sent right
// after the ACK (~20 ms) can go unanswered and leave the module hung, silent
// until it is power-cycled. Observed on a real RD-03E; 4 s gaps always worked.
#ifndef RD_03E_CONFIG_SETTLE_MS
#define RD_03E_CONFIG_SETTLE_MS 1000
#endif
// gap between later commands of a config session
#ifndef RD_03E_COMMAND_GAP_MS
#define RD_03E_COMMAND_GAP_MS 100
#endif

static const uint8_t CMD_HEADER[4] = { 0xFD, 0xFC, 0xFB, 0xFA };
static const uint8_t CMD_TAIL[4] = { 0x04, 0x03, 0x02, 0x01 };

static void putU16(uint8_t* p, uint16_t v) {
  p[0] = v & 0xFF;
  p[1] = v >> 8;
}

static uint16_t getU16(const uint8_t* p) {
  return p[0] | (static_cast<uint16_t>(p[1]) << 8);
}

static float getF32(const uint8_t* p) {
  float f;
  memcpy(&f, p, sizeof f);  // little-endian IEEE-754 on both sides
  return f;
}

bool RD_03E::sendCommand(uint16_t cmd, const uint8_t* data, uint16_t dataLen,
                         uint8_t* reply, uint16_t replyMax, uint16_t* replyLen, unsigned long timeoutMs) {
  uint8_t head[8];
  memcpy(head, CMD_HEADER, 4);
  putU16(head + 4, dataLen + 2);
  putU16(head + 6, cmd);
  hardwareSerial.write(head, sizeof head);
  if (dataLen) {
    hardwareSerial.write(data, dataLen);
  }
  hardwareSerial.write(CMD_TAIL, sizeof CMD_TAIL);

  // wait for: FD FC FB FA | len | (cmd | 0x0100) | status | data | 04 03 02 01
  uint8_t payload[64];
  uint16_t len = 0, pos = 0;
  int state = 0;  // 0-3 header, 4-5 length, 6 payload, 7-10 tail
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    int c = hardwareSerial.read();
    if (c < 0) {
      delay(1);
      continue;
    }
    uint8_t b = static_cast<uint8_t>(c);

    if (state < 4) {
      if (b == CMD_HEADER[state]) {
        state++;
      } else {
        state = (b == CMD_HEADER[0]) ? 1 : 0;
        feedReportByte(b);  // still parse report frames that arrive meanwhile
      }
    } else if (state == 4) {
      len = b;
      state = 5;
    } else if (state == 5) {
      len |= static_cast<uint16_t>(b) << 8;
      pos = 0;
      state = (len >= 4 && len <= sizeof payload) ? 6 : 0;
    } else if (state == 6) {
      payload[pos++] = b;
      if (pos == len) {
        state = 7;
      }
    } else {
      if (b != CMD_TAIL[state - 7]) {
        state = 0;
        continue;
      }
      if (++state < 11) {
        continue;
      }
      state = 0;
      if (getU16(payload) != (cmd | 0x0100)) {
        continue;  // ACK for something else
      }
      if (getU16(payload + 2) != 0) {
        return false;  // module rejected the command
      }
      if (reply) {
        uint16_t n = len - 4;
        if (n > replyMax) {
          n = replyMax;
        }
        memcpy(reply, payload + 4, n);
        if (replyLen) {
          *replyLen = n;
        }
      }
      return true;
    }
  }
  return false;
}

// wait without sending, still parsing any report frames that arrive
void RD_03E::pause(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    int c = hardwareSerial.read();
    if (c < 0) {
      delay(1);
      continue;
    }
    feedReportByte(static_cast<uint8_t>(c));
  }
}

bool RD_03E::enterConfigMode(unsigned long timeoutMs) {
  run();  // drain pending report frames first
  const uint8_t version[2] = { 0x01, 0x00 };
  bool ok = sendCommand(0x00FF, version, sizeof version, nullptr, 0, nullptr, timeoutMs);
  if (!ok) {
    // it may have entered config mode and the ACK got lost: let it settle first
    pause(RD_03E_CONFIG_SETTLE_MS);
    // older protocol: enable without a version word
    ok = sendCommand(0x00FF, nullptr, 0, nullptr, 0, nullptr, timeoutMs);
  }
  pause(RD_03E_CONFIG_SETTLE_MS);
  return ok;
}

bool RD_03E::exitConfigMode(unsigned long timeoutMs) {
  bool ok = sendCommand(0x00FE, nullptr, 0, nullptr, 0, nullptr, timeoutMs);
  pause(RD_03E_COMMAND_GAP_MS);
  return ok;
}

bool RD_03E::setThresholds(float motionNear, float motionFar, float stillNear, float stillFar,
                           unsigned long timeoutMs) {
  const float values[4] = { motionNear, motionFar, stillNear, stillFar };
  uint8_t data[4 * 6];
  for (uint16_t i = 0; i < 4; i++) {
    putU16(data + i * 6, i);  // parameter id
    memcpy(data + i * 6 + 2, &values[i], 4);
  }

  if (!enterConfigMode(timeoutMs)) {
    exitConfigMode(timeoutMs);  // in case it entered but the ACK was lost
    return false;
  }
  bool ok = sendCommand(0x0068, data, sizeof data, nullptr, 0, nullptr, timeoutMs);
  pause(RD_03E_COMMAND_GAP_MS);
  ok &= exitConfigMode(timeoutMs);
  return ok;
}

static float sensitivityScale(uint16_t percent) {
  if (percent < 10) {
    percent = 10;
  } else if (percent > 400) {
    percent = 400;
  }
  return 100.0f / percent;
}

bool RD_03E::setSensitivity(uint16_t percent, unsigned long timeoutMs) {
  return setSensitivityLevels(percent, percent, timeoutMs);
}

bool RD_03E::setSensitivityLevels(uint16_t motionPercent, uint16_t stillPercent, unsigned long timeoutMs) {
  float motion = sensitivityScale(motionPercent);
  float still = sensitivityScale(stillPercent);
  return setThresholds(DEFAULT_MOTION_NEAR_THRESHOLD * motion, DEFAULT_MOTION_FAR_THRESHOLD * motion,
                       DEFAULT_STILL_NEAR_THRESHOLD * still, DEFAULT_STILL_FAR_THRESHOLD * still, timeoutMs);
}

bool RD_03E::readParameters(Parameters& out, unsigned long timeoutMs) {
  if (!enterConfigMode(timeoutMs)) {
    exitConfigMode(timeoutMs);
    return false;
  }
  uint8_t r[50];
  uint16_t n = 0;
  bool ok = sendCommand(0x0073, nullptr, 0, r, sizeof r, &n, timeoutMs) && n == sizeof r;
  pause(RD_03E_COMMAND_GAP_MS);
  exitConfigMode(timeoutMs);
  if (!ok) {
    return false;
  }

  out.motionRangeMax = getU16(r + 0);
  out.motionRangeMin = getU16(r + 2);
  out.stillRangeMax = getU16(r + 4);
  out.stillRangeMin = getU16(r + 6);
  out.offTime = getU16(r + 8);
  out.motionNearThreshold = getF32(r + 10);
  out.motionFarThreshold = getF32(r + 14);
  out.stillNearThreshold = getF32(r + 18);
  out.stillFarThreshold = getF32(r + 22);
  out.motionIIR = r[26];
  out.stillIIR = r[27];
  out.motionWindow = r[28];
  out.stillWindow = r[29];
  for (int i = 0; i < 4; i++) {
    out.kalman[i] = getF32(r + 30 + i * 4);
  }
  int32_t cal;
  memcpy(&cal, r + 46, 4);
  out.distanceCalibration = cal;
  return true;
}
