#pragma once
#include "HardwareSerial.h"

#define RD_03E_BAUD_RATE 256000

// Values reported by getStatus()
#define RD_03E_STATUS_ABSENT 0
#define RD_03E_STATUS_MOVING 1
#define RD_03E_STATUS_STATIONARY 2

class RD_03E {
private:
  HardwareSerial& hardwareSerial;
  float distance = 0;
  unsigned long lastSucessfulRead = 0;
  int status = 0;

  // Report frame: AA AA <status> <range lo> <range hi> 55 55 (range in cm)
  static constexpr int frameSize = 7;
  uint8_t frame[frameSize] = { 0 };
  int frameFill = 0;

  // Large-motion filter (software sensitivity, see setMotionFilter)
  float minDisplacement = 0.5f;            // metres away from the resting position
  unsigned long minMotionDuration = 1000;  // ms the displacement must last
  unsigned long restTimeConstant = 3000;   // ms, how fast the resting position follows small drifts
  bool restValid = false;
  float restDistance = 0;
  unsigned long displacedSince = 0;
  unsigned long lastSignificantMotion = 0;

  void handleFrame(uint8_t frameStatus, uint16_t rangeCm);
  void updateMotionFilter(unsigned long now, unsigned long dt);

public:
  RD_03E(HardwareSerial& serial);

  void begin();
  void begin(unsigned long baudRate);
  void begin(int rxPin, int txPin);
  void begin(unsigned long baudRate, int rxPin, int txPin);

  // Call often (every loop). Parses all pending report frames.
  void run();

  float getDistance();

  int getStatus();

  unsigned long getLastSucessfulRead();

  bool isHumanPresent();

  // ---------------------------------------------------------------------------
  // Large-motion filter ("reduced motion" / night mode)
  //
  // The RD-03E reports any movement, so someone turning over in bed shows up as
  // "moving". The filter tracks where the target has been resting and only
  // reports *significant motion* when the measured distance moves at least
  // `minDisplacementMeters` away from that resting position and stays there for
  // at least `minDurationMs` (e.g. getting up and walking away). Small, brief
  // movements are absorbed and the resting position slowly follows them.
  //
  // Larger displacement / longer duration = less sensitive.
  // The filter always runs; use isSignificantMotion() instead of
  // isHumanPresent() when you want the reduced sensitivity.
  // ---------------------------------------------------------------------------
  void setMotionFilter(float minDisplacementMeters, unsigned long minDurationMs);
  void setRestTimeConstant(unsigned long ms);
  float getMinDisplacement();
  unsigned long getMinMotionDuration();

  // true if a significant motion was detected within the last `withinMs`
  bool isSignificantMotion(unsigned long withinMs = 1000);
  // millis() of the last significant motion, 0 if none yet
  unsigned long getLastSignificantMotion();
  // current distance (m) between the target and its resting position, 0 if no target
  float getDisplacement();
  // resting position (m) the filter is measuring against, 0 if no target
  float getRestDistance();
  // forget the resting position (e.g. when switching modes)
  void resetMotionFilter();
};
