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
  bool requireMoving = true;          // count only displacements the module also reports as motion
  unsigned long lastMovingFrame = 0;  // millis() of the last "moving" report

  // Sustained-motion detector: how long the module reported "moving" recently,
  // in 100 ms buckets (up to MOTION_HISTORY_MS of history)
  static constexpr unsigned long MOTION_BUCKET_MS = 100;
  static constexpr int MOTION_BUCKETS = 100;
  static constexpr unsigned long MOTION_HISTORY_MS = MOTION_BUCKET_MS * MOTION_BUCKETS;
  uint8_t movingBuckets[MOTION_BUCKETS] = { 0 };  // ms of "moving" in each bucket (0..100)
  unsigned long lastBucket = 0;                    // absolute index (millis / 100) of the newest bucket
  unsigned long minMovingTime = 0;                 // 0 = time rule off
  unsigned long movingWindow = 4000;

  void recordMoving(unsigned long now, unsigned long dt);

  void handleFrame(uint8_t frameStatus, uint16_t rangeCm);
  void updateMotionFilter(unsigned long now, unsigned long dt);
  void feedReportByte(uint8_t b);

  bool sendCommand(uint16_t cmd, const uint8_t* data, uint16_t dataLen,
                   uint8_t* reply, uint16_t replyMax, uint16_t* replyLen, unsigned long timeoutMs);
  void pause(unsigned long ms);
  bool enterConfigMode(unsigned long timeoutMs);
  bool exitConfigMode(unsigned long timeoutMs);

public:
  // Module parameters (ranging firmware). Read with readParameters().
  struct Parameters {
    uint16_t motionRangeMax;  // cm
    uint16_t motionRangeMin;  // cm
    uint16_t stillRangeMax;   // cm (micro-motion / stationary presence)
    uint16_t stillRangeMin;   // cm
    uint16_t offTime;         // module's own "no one" hold time
    float motionNearThreshold;  // detection threshold close to the sensor
    float motionFarThreshold;   // detection threshold at max range
    float stillNearThreshold;
    float stillFarThreshold;
    uint8_t motionIIR;
    uint8_t stillIIR;
    uint8_t motionWindow;
    uint8_t stillWindow;
    float kalman[4];
    int32_t distanceCalibration;
  };

  // Factory thresholds (Ai-Thinker's tool defaults). Higher = less sensitive.
  static constexpr float DEFAULT_MOTION_NEAR_THRESHOLD = 40.0f;
  static constexpr float DEFAULT_MOTION_FAR_THRESHOLD = 6.0f;
  static constexpr float DEFAULT_STILL_NEAR_THRESHOLD = 40.0f;
  static constexpr float DEFAULT_STILL_FAR_THRESHOLD = 9.0f;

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
  //
  // The distance reported for someone lying still can jump by a metre or more
  // (seen on a real module: 2.0 <-> 3.3 m while asleep, status "stationary"
  // throughout). By default a displacement therefore only counts if the module
  // also reported "moving" while it happened (or up to `minDurationMs` before);
  // a jump without motion just moves the resting position.
  // ---------------------------------------------------------------------------
  void setMotionFilter(float minDisplacementMeters, unsigned long minDurationMs);
  void setRequireMovingStatus(bool require);
  bool getRequireMovingStatus();

  // Second trigger for significant motion that doesn't depend on direction:
  // the module reported "moving" for at least `minMovingMs` within the last
  // `windowMs` (max 10 s). Walking somewhere is several seconds of motion,
  // turning over in bed a short burst. minMovingMs = 0 turns it off (default).
  void setMotionTimeFilter(unsigned long minMovingMs, unsigned long windowMs);
  unsigned long getMinMovingTime();
  unsigned long getMovingWindow();
  // ms the module reported "moving" within the last `windowMs` (0 = configured window)
  unsigned long getMovingTime(unsigned long windowMs = 0);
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

  // ---------------------------------------------------------------------------
  // Module configuration (hardware sensitivity)
  //
  // The protocol was reverse-engineered from Ai-Thinker's ranging PC tool
  // (XenP102RM01) and the ranging firmware's command dispatcher:
  //   frame  FD FC FB FA | len u16 | cmd u16 | data | 04 03 02 01
  //   ACK    same framing, cmd | 0x0100, then u16 status (0 = OK)
  //   0x00FF enter config, 0x00FE exit config, 0x0068 detection thresholds,
  //   0x0073 read all parameters.
  // These calls block for about 1.2 s (the module needs a pause after entering
  // config mode, see RD_03E_CONFIG_SETTLE_MS) plus up to `timeoutMs` per command
  // while waiting for ACKs; the module sends no reports while in config mode.
  // ---------------------------------------------------------------------------

  // Set the four detection thresholds (higher = less sensitive).
  bool setThresholds(float motionNear, float motionFar, float stillNear, float stillFar,
                     unsigned long timeoutMs = 300);
  // Convenience: 100 = factory thresholds, 50 = thresholds doubled (half as
  // sensitive), 200 = thresholds halved (twice as sensitive). Range 10..400.
  bool setSensitivity(uint16_t percent, unsigned long timeoutMs = 300);
  // Separate sensitivity for moving and stationary (micro-motion) targets, e.g.
  // lower motion sensitivity at night while still detecting someone asleep.
  bool setSensitivityLevels(uint16_t motionPercent, uint16_t stillPercent, unsigned long timeoutMs = 300);
  // Read the module's current parameters.
  bool readParameters(Parameters& out, unsigned long timeoutMs = 300);
};
