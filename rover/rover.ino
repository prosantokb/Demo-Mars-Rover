// =====================================================
// RESCUE ROVER — Polished Firmware
// ESP32-S3 · WiFi WebServer (WiFiManager captive portal) · Single PCA9685 6-DOF Arm
// 2x BTS7960 Motor Drivers (skid-steer) · HuskyLens 2 (UART)
// 4x HC-SR04 (NewPing) · Dust sensor · DHT22 (simulated)
// 2x 20x4 I2C LCD  (0x26 = sensors, 0x27 = rover/arm status)
//
// ── Wiring ────────────────────────────────────────
//   Driver 1 : RPWM=42  LPWM=41
//   Driver 2 : RPWM=1   LPWM=2
//   I2C bus  : SDA=10  SCL=9
//                - LCD 20x4 @ 0x26 : live sensor readout
//                - LCD 20x4 @ 0x27 : mode / safety / arm angles / status
//                - PCA9685 @ 0x40  : gripper=ch0 rotate=ch2 wrist=ch4
//                                    elbow=ch6 shoulder=ch8 base=ch10
//   HuskyLens: RX_ESP=13 TX_ESP=14 (UART1, 115200)
//   Ultrasonic (trig,echo): front=15,16  right=6,7  left=11,12
//                           rear=21,47
//   Dust sensor: LED=4 (active-LOW)  Analog=5
//
// ── Working flow ────────────────────────────────────
//   1. WiFi: on boot, tries the last saved network. If none is saved or it
//      can't connect, the rover opens its own setup hotspot ("MarsRover-Setup").
//      Connecting to that hotspot auto-opens a page to pick your WiFi
//      network and enter its password — no hardcoded credentials.
//   2. Dashboard: enter the local HuskyLens stream URL and tap "VIEW LIVE".
//   3. Boot into MANUAL — D-pad drives the rover directly. Pressing any
//      arrow while in another mode switches back to MANUAL first.
//   4. Other modes: LINE (HuskyLens line tracking, START/STOP gated),
//      GESTURE (hand-recognition ID1/2/3), POSE (pose-recognition ID1-5).
//      A gesture/pose ID must be held steady for `holdDurationMs`
//      before it's confirmed and driven (debounce).
//   5. SAFETY MODE (independent of rover mode, all 4 modes respected):
//      - ON by default. If a sensor is misbehaving, disable it from the
//        dashboard.
//      - Obstacle slider (front/right/left/rear, shared threshold):
//        blocks driving ONLY in the blocked direction — e.g. a close
//        front reading blocks forward but not turning or reversing.
//   6. Arm: named poses (HOME/UP/CAMERA/PICK/DROP) + manual sliders,
//      smooth easing motion, non-blocking PICK/DROP sequences, and a
//      HuskyLens pan/tilt Object Tracking mode (base=L/R, elbow=U/D).
//   7. Emergency Stop / Resume are fixed on-screen on both dashboard
//      pages so they're always reachable without scrolling.
// =====================================================

#include <WiFi.h>
#include <WiFiManager.h>       // https://github.com/tzapu/WiFiManager — install via Library Manager
#include <WebServer.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_PWMServoDriver.h>
#include <DFRobot_HuskylensV2.h>
#include <NewPing.h>
#include <stdarg.h>    // va_list/va_start/va_end, used by setStatus()
#include <Preferences.h>  // NVS flash storage, so dashboard-tuned values survive a reboot

// Arduino auto-generates a forward declaration (prototype) for every
// function in the sketch and inserts them all near the very top of the
// file, before any of your own global variables or types. If a function
// takes a custom enum/struct as a parameter, and that type isn't declared
// yet at the point the auto-generated prototype lands, you get a
// "'X' was not declared in this scope" error at the function's real
// definition further down - even though the code itself is in a perfectly
// valid order. Forward-declaring the custom types here, before anything
// else, guarantees they're always visible no matter where Arduino's
// auto-generated prototype block ends up.
enum RoverMode : uint8_t;
struct HoldState;
struct ServoData;
struct Pose;

// =====================================================
// ================  GLOBAL CONFIG  ====================
// (all globals live here, before any function bodies —
//  required so functions further down can reference them)
// =====================================================

// ---- WiFi (WiFiManager: saved network first, setup hotspot as fallback) ----
// If no saved network connects, the rover opens this AP. Joining it
// auto-opens a page (captive portal) to pick a nearby WiFi network and
// enter its password — that gets saved on the ESP32 for future boots.
const char* setupApSsid = "MarsRover-Setup";
#include "rover_secrets.h"
constexpr char setupApPassword[] = ROVER_SETUP_PASSWORD;
static_assert(sizeof(setupApPassword) >= 9 && sizeof(setupApPassword) <= 64,
              "Set an 8-63 character hotspot password in rover_secrets.h");
const unsigned long WIFI_CONFIG_PORTAL_TIMEOUT_S = 180;  // give up waiting for setup and reboot after this long
const unsigned long WIFI_CONNECT_TIMEOUT_S = 8;          // give up on the saved network and open the hotspot after this long
WiFiManager wm;  // global so /wifi/forget can call wm.resetSettings()
WebServer server(80);

// ---- Settings persistence (NVS flash) ----
// Dashboard-tuned values (arm speed, safety thresholds, Follow calibration,
// etc.) are saved here so they survive a reboot instead of resetting to
// hardcoded defaults every power-cycle. Writes are debounced: dragging a
// slider fires many HTTP requests per second, and NVS flash has a finite
// erase-cycle lifetime, so a change just marks things "dirty" and the
// actual flash write happens once, a few seconds after the last change.
Preferences prefs;
bool settingsDirty = false;
unsigned long lastSettingsChange = 0;
const unsigned long SETTINGS_SAVE_DEBOUNCE_MS = 3000;
void markSettingsDirty() { settingsDirty = true; lastSettingsChange = millis(); }


// ---- I2C / displays / arm driver ----
#define SDA_PIN 10
#define SCL_PIN 9
LiquidCrystal_I2C lcdSensors(0x26, 20, 4);  // sensor readout
LiquidCrystal_I2C lcdStatus(0x27, 20, 4);   // mode / safety / arm angles
Adafruit_PWMServoDriver pwm(0x40);

// ---- HuskyLens (UART1) ----
#define HUSKY_RX_PIN 13
#define HUSKY_TX_PIN 14
#define HUSKY_BAUD 115200
HuskylensV2 huskylens;
HardwareSerial HuskySerial(1);
bool huskyConnected = false;
unsigned long lastHuskyRecheck = 0;
const unsigned long HUSKY_RECHECK_INTERVAL_MS = 3000;

// ---- Arm poses (base, shoulder, elbow, wrist, rotate, gripper) ----
struct Pose { int base, shoulder, elbow, wrist, rotate, gripper; };
Pose homePose   = { 0, 140, 137, 43, 65, 12 };
Pose upPose     = { 0, 76, 45, 28, 65, 12 };
Pose cameraPose = { 0, 140, 140, 88, 65, 60 };
Pose pickPose   = { 0, -15, 35, 68, 65, -20 };
Pose dropPose   = { 140, 76, 45, 28, 65, 105 };


enum ArmSeq : uint8_t {
  SEQ_NONE, SEQ_PICK_TO_UP, SEQ_PICK_TO_DOWN,
  SEQ_DROP_CLOSE, SEQ_DROP_TO_UP, SEQ_DROP_ROTATE, SEQ_DROP_ELBOW_DOWN,
  SEQ_DROP_OPEN, SEQ_DROP_ELBOW_RESTORE, SEQ_DROP_TO_UP2
};
ArmSeq armSeq = SEQ_NONE;
unsigned long seqDwellStart = 0;
const unsigned long GRIPPER_DWELL_MS = 350;
const int DROP_ELBOW_LOWER = 65;

struct ServoData { float current; int target; int minAngle; int maxAngle; };
ServoData baseServo     = { 0, 0, -20, 180 };
ServoData shoulderServo = { 140, 140, -20, 140 };
ServoData elbowServo    = { 137, 137, -20, 140 };
ServoData wristServo    = { 43, 43, 10, 140 };
ServoData rotateServo   = { 65, 65, 0, 180 };
ServoData gripperServo  = { 12, 12, -20, 105 };
bool armEmergencyStop = false;
unsigned long lastServoUpdate = 0;
const unsigned long SERVO_UPDATE_MS = 15;
const float MAX_SERVO_EASE = 0.0625;  // ease factor at 100% speed
const float MAX_BASE_EASE = 0.025;    // base ease factor at 100% speed
float armSpeedPercent = 25.0;         // master slider value, range 5-80 (see handleArmSpeed)
const float SERVO_ARRIVE_EPS = 0.6;

// Depth still only switches the on-device algorithm so the HuskyLens shows
// its depth view - there's no driving logic reading depth data over UART.
#define ALGORITHM_DEPTH_DETECTION ALGORITHM_DEPTH_CAMERA

// ---- Rover modes ----
enum RoverMode : uint8_t { MODE_MANUAL, MODE_LINE, MODE_GESTURE, MODE_POSE, MODE_SEMI_AUTO, MODE_DEPTH, MODE_FOLLOW };
RoverMode currentMode = MODE_MANUAL;

// Single source of truth for the mode's display name - used by the HTTP
// status endpoint, the JSON status endpoint, the status LCD, and the serial
// debug line. Previously this was a duplicated ternary chain in all 4
// places; adding a mode meant remembering to update every copy.
const char* modeName(RoverMode m) {
  switch (m) {
    case MODE_LINE:      return "LINE";
    case MODE_GESTURE:   return "GESTURE";
    case MODE_POSE:      return "POSE";
    case MODE_SEMI_AUTO: return "SEMIAUTO";
    case MODE_DEPTH:     return "DEPTH";
    case MODE_FOLLOW:    return "FOLLOW";
    default:             return "MANUAL";
  }
}
RoverMode prevHuskyMode = MODE_MANUAL;
String lineStateText = "MANUAL";

// Builds lineStateText via one snprintf into a fixed buffer instead of
// chained String "+" concatenation. The run*() mode functions update this
// every loop tick (every ~10-25ms), and each "+" on a String allocates and
// frees heap - fine occasionally, but a real fragmentation risk over many
// hours of continuous uptime. This does the formatting in one pass and
// assigns lineStateText exactly once.
void setStatus(const char* fmt, ...) {
  char buf[80];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  lineStateText = buf;
}
bool lineRunning = false;

// ---- Gesture / Pose confirm-hold ----
struct HoldState { int pendingID = -1; unsigned long pendingSince = 0; int activeID = -1; };

HoldState gestureHold;
HoldState poseHold;
const unsigned long HOLD_DURATION_DEFAULT_MS = 2500;
unsigned long holdDurationMs = HOLD_DURATION_DEFAULT_MS;  // Pose mode's hold-to-confirm time (Gesture has its own, below)

// Gesture mode gets its own dedicated speed and hold-time, independent of
// the main Speed slider (used by every other mode) and Pose's hold time.
int gestureSpeed = 65;                          // dashboard-tunable, same 60-255 range as the main Speed slider
unsigned long gestureHoldDurationMs = 1000;      // dashboard-tunable, 500-2000ms

const int LINE_ANGLE_DEADZONE = 35;

// ---- Frame geometry (HuskyLens 2 default resolution) — used by Follow
// mode's steering math now that the IK block (its old source) is gone. ----
const int HUSKY_FRAME_WIDTH = 320;
const int HUSKY_FRAME_CENTER_X = HUSKY_FRAME_WIDTH / 2;

// =====================================================
// ================  SEMI-AUTONOMOUS MODE  =============
const float SEMI_FRONT_CLEAR_CM = 100.0f;
const float SEMI_SIDE_CLEAR_CM = 60.0f;
enum SemiSteering { SEMI_STRAIGHT, SEMI_WAIT, SEMI_LEFT, SEMI_RIGHT };
SemiSteering semiSteering = SEMI_STRAIGHT;
uint8_t semiClearFrontPings = 0;

// Follow-mode obstacle avoidance settings and state.
const unsigned long FOLLOW_TURN_REEVAL_MS = 4000;
int followObstacleTurnDir = 0;              // 0 = not currently turning, -1 = left, +1 = right
unsigned long followObstacleTurnStart = 0;

const float FOLLOW_TURN_MIN_CM = 50.0;      // below this - not even room to turn, back up instead
const float FOLLOW_FORWARD_MIN_CM = 120.0;  // need at least this much front clearance to drive straight
const unsigned long FOLLOW_BACKUP_DURATION_MS = 800;  // short reverse pulse, then re-evaluate
bool followBackingUp = false;
unsigned long followBackupStart = 0;


// =====================================================
// ================  FOLLOW-A-MAN MODE  =================
// Identity anchor: an AprilTag/Tag Recognition marker worn on the person's
// BACK (visible from the following position, unlike a face). Steering comes
// from the tag's X-offset each frame; speed comes from the tag's apparent
// pixel WIDTH, used as a stand-in for distance since a fixed-size tag looks
// bigger the closer it gets. Front clearance takes priority over tag tracking. No search
// behavior: if the trained tag isn't visible this frame, the rover simply
// stops - it does not turn or coast trying to reacquire it.
//
// Calibrating the two width thresholds below (now dashboard sliders, see
// FOLLOW card): put the person at the FARTHEST distance you still want full
// speed, watch the live "width" number in the FOLLOW status text, set FAR
// to that. Then put them at the CLOSEST distance you want the rover to
// stop, read the width again, set STOP to that. Anything in between is
// scaled speed automatically.
// =====================================================
const int FOLLOW_TARGET_ID = 1;  // trained Tag Recognition ID for the back-worn marker - set this to match what you actually trained

int followTagWidthStop = 120;  // tag this wide (or wider) in px -> too close, stop advancing (dashboard-tunable)
int followTagWidthFar  = 40;   // tag this wide (or narrower) in px -> far, drive at full pace (dashboard-tunable)

// Speed-vs-distance curve: stays near full speed for most of the approach
// and only falls off sharply right at the end, instead of a linear ramp
// down the whole way (which feels sluggish well before the stop point).
// speedPct = 100 * (1 - t^POWER), t = 0 at FAR .. 1 at STOP. Higher POWER
// = stays fast longer / sharper final braking.
const float FOLLOW_SPEED_CURVE_POWER = 3.0;

int followLastWidth = 0;  // last known tag width, shown live for calibration

// ---- Object tracking (pan/tilt follow) — base=left/right, elbow=up/down.
// Shoulder is damaged/disabled: held fixed at the home-like pose below and
// never actively driven by tracking. ----
bool trackingActive = false;
int trackTargetX = 160;      // pixel X to center the object on (tune on dashboard)
int trackTargetY = 160;      // pixel Y to center the object on (tune on dashboard)
int trackDeadzonePx = 20;    // ignore drift smaller than this (pixels)
int trackStepDeg = 2;        // degrees nudged per correction tick
const int TRACK_ELBOW_MIN = 80;   // don't move elbow past this even if object is higher (safety floor)
const int TRACK_ELBOW_MAX = 140;  // elbow hardware max ("lower" position)
const unsigned long TRACK_STEP_INTERVAL_MS = 150;
unsigned long lastTrackStep = 0;
int trackObjX = -1, trackObjY = -1;
bool trackObjFound = false;
String trackStatusText = "OFF";

// ---- Motors ----
#define DRIVER1_RPWM 42
#define DRIVER1_LPWM 41
#define DRIVER2_RPWM 1
#define DRIVER2_LPWM 2
int motorSpeed = 120;
bool roverEmergencyStop = false;

// ---- Safety mode ----
bool safetyModeOn = true;
int safetyObstacleCM = 50;  // guards front/right/left/rear
String lastBlockReason = "";

// ---- Ultrasonic sensors (HC-SR04 via NewPing) ----
#define US_FRONT_TRIG 15
#define US_FRONT_ECHO 16
#define US_RIGHT_TRIG 6
#define US_RIGHT_ECHO 7
#define US_LEFT_TRIG  11
#define US_LEFT_ECHO  12
#define US_REAR_TRIG  21
#define US_REAR_ECHO  47
#define US_MAX_DISTANCE_CM 300
NewPing sonarFront(US_FRONT_TRIG, US_FRONT_ECHO, US_MAX_DISTANCE_CM);
NewPing sonarRight(US_RIGHT_TRIG, US_RIGHT_ECHO, US_MAX_DISTANCE_CM);
NewPing sonarLeft (US_LEFT_TRIG,  US_LEFT_ECHO,  US_MAX_DISTANCE_CM);
NewPing sonarRear (US_REAR_TRIG,  US_REAR_ECHO,  US_MAX_DISTANCE_CM);

// ---- Dust sensor ----
#define DUST_LED_PIN 4
#define DUST_ANALOG_PIN 5

// ---- DHT22 (currently disconnected — simulated) ----
const bool DHT_SIMULATION_ACTIVE = true;
const float SIM_TEMP_CENTER = 24.0, SIM_TEMP_RANGE = 3.0;
const float SIM_HUMIDITY_CENTER = 55.0, SIM_HUMIDITY_RANGE = 10.0;
const float SIM_STEP_MAX = 0.15;

// ---- Sensor data ----
struct SensorData {
  float front, right, left, rear;
  float temperature, humidity;
  int dust;
  bool objectDetected;
};
SensorData sensorData;

// ---- Non-blocking schedule intervals ----
const unsigned long ULTRASONIC_INTERVAL_MS = 25;  // 1 sensor/tick -> full 4-sensor sweep every 100ms
const unsigned long DHT_INTERVAL_MS = 2000;
const unsigned long DUST_INTERVAL_MS = 500;
const unsigned long LCD_SENSORS_INTERVAL_MS = 250;
const unsigned long LCD_STATUS_INTERVAL_MS = 300;
const unsigned long SERIAL_INTERVAL_MS = 1000;
unsigned long lastUltrasonicUpdate = 0, lastDHTUpdate = 0, lastDustUpdate = 0;
unsigned long lastLcdSensorsUpdate = 0, lastLcdStatusUpdate = 0, lastSerialUpdate = 0;

// =====================================================
// ==================  MOTORS  ==========================
// =====================================================
void driver1(int rpwm, int lpwm) { ledcWrite(DRIVER1_RPWM, rpwm); ledcWrite(DRIVER1_LPWM, lpwm); }
void driver2(int rpwm, int lpwm) { ledcWrite(DRIVER2_RPWM, rpwm); ledcWrite(DRIVER2_LPWM, lpwm); }
void stopMotors() { driver1(0, 0); driver2(0, 0); }
void forward()  { driver1(motorSpeed, 0); driver2(0, motorSpeed); }
void backward() { driver1(0, motorSpeed); driver2(motorSpeed, 0); }
void goLeft()   { driver1(motorSpeed, 0); driver2(motorSpeed, 0); }
void goRight()  { driver1(0, motorSpeed); driver2(0, motorSpeed); }

// Follow mode scales forward speed while steering toward the tag.
void forwardBiasedScaled(float bias, int speedPct) {
  speedPct = constrain(speedPct, 0, 100);
  int baseSpeed = (int)(motorSpeed * (speedPct / 100.0f));
  bias = constrain(bias, -1.0f, 1.0f);
  int leftSpeed = baseSpeed;
  int rightSpeed = baseSpeed;
  if (bias > 0)      rightSpeed = (int)(baseSpeed * (1.0f - bias));
  else if (bias < 0) leftSpeed  = (int)(baseSpeed * (1.0f + bias));
  driver1(leftSpeed, 0);
  driver2(0, rightSpeed);
}

// =====================================================
// ================  SAFETY MODE  ======================
// Direction-specific gating: a close reading only blocks the
// direction it protects. Invalid readings (<=0) never block —
// disable Safety Mode manually if a sensor is misbehaving.
// =====================================================
bool obstacleBlocks(float d) { return d > 0 && d < safetyObstacleCM; }

bool driveForward() {
  if (safetyModeOn && obstacleBlocks(sensorData.front)) {
    stopMotors();
    lastBlockReason = "FRONT OBSTACLE";
    return false;
  }
  forward();
  return true;
}
bool driveBackward() {
  if (safetyModeOn && obstacleBlocks(sensorData.rear)) {
    stopMotors();
    lastBlockReason = "REAR OBSTACLE";
    return false;
  }
  backward();
  return true;
}
bool driveLeft() {
  if (safetyModeOn && obstacleBlocks(sensorData.left)) {
    stopMotors();
    lastBlockReason = "LEFT OBSTACLE";
    return false;
  }
  goLeft();
  return true;
}
bool driveRight() {
  if (safetyModeOn && obstacleBlocks(sensorData.right)) {
    stopMotors();
    lastBlockReason = "RIGHT OBSTACLE";
    return false;
  }
  goRight();
  return true;
}

// =====================================================
// ===============  ROVER MODE SWITCHING  ===============
// =====================================================
void ensureAlgorithm(RoverMode m) {
  if (!huskyConnected) return;
  if (m == prevHuskyMode) return;
  if (m == MODE_LINE)    { huskylens.switchAlgorithm(ALGORITHM_LINE_TRACKING);   Serial.println("HuskyLens -> LINE_TRACKING"); }
  else if (m == MODE_GESTURE) { huskylens.switchAlgorithm(ALGORITHM_HAND_RECOGNITION); Serial.println("HuskyLens -> HAND_RECOGNITION"); }
  else if (m == MODE_POSE)    { huskylens.switchAlgorithm(ALGORITHM_POSE_RECOGNITION); Serial.println("HuskyLens -> POSE_RECOGNITION"); }
  else if (m == MODE_DEPTH)     { huskylens.switchAlgorithm(ALGORITHM_DEPTH_DETECTION);     Serial.println("HuskyLens -> DEPTH_DETECTION"); }
  else if (m == MODE_FOLLOW)    { huskylens.switchAlgorithm(ALGORITHM_TAG_RECOGNITION);     Serial.println("HuskyLens -> TAG_RECOGNITION (follow)"); }
  prevHuskyMode = m;
  delay(300);
}

void applyPoseSmooth(const Pose& p);  // fwd decl (defined in ARM section)

void setRoverMode(RoverMode m) {
  // Manual and semi-auto can run without the HuskyLens.
  if (m != MODE_MANUAL && m != MODE_SEMI_AUTO && !huskyConnected) {
    currentMode = MODE_MANUAL;
    stopMotors();
    lineRunning = false;
    prevHuskyMode = MODE_MANUAL;
    lineStateText = "MANUAL (HuskyLens not connected)";
    return;
  }
  currentMode = m;
  stopMotors();
  lineRunning = false;
  if (m == MODE_MANUAL) {
    prevHuskyMode = MODE_MANUAL;
    lineStateText = "MANUAL";
  } else if (m == MODE_LINE) {
    ensureAlgorithm(MODE_LINE);
    armSeq = SEQ_NONE;
    applyPoseSmooth(homePose);
    lineStateText = "READY - press START";
  } else if (m == MODE_GESTURE) {
    ensureAlgorithm(MODE_GESTURE);
    gestureHold = HoldState();
    lineStateText = "GESTURE: none seen";
  } else if (m == MODE_POSE) {
    ensureAlgorithm(MODE_POSE);
    poseHold = HoldState();
    lineStateText = "POSE: none seen";
  } else if (m == MODE_SEMI_AUTO) {
    semiSteering = SEMI_STRAIGHT;
    followObstacleTurnDir = 0;
    followBackingUp = false;
    lineStateText = "SEMI-AUTO: driving";
  } else if (m == MODE_DEPTH) {
    ensureAlgorithm(MODE_DEPTH);
    stopMotors();  // just switches the HuskyLens into its depth view - no driving logic
    lineStateText = "DEPTH: mode selected on HuskyLens";
  } else if (m == MODE_FOLLOW) {
    ensureAlgorithm(MODE_FOLLOW);
    followLastWidth = 0;
    stopMotors();
    lineStateText = "FOLLOW: acquiring target";
  }
}

// ── Line follow (junction-aware) ────────────────────
float smoothedLineAngle = 0;
const float LINE_ANGLE_SMOOTHING = 0.4;  // 0-1: lower = smoother/slower to react, higher = snappier

void runLineFollow() {
  if (roverEmergencyStop) { stopMotors(); lineStateText = "E-STOP"; return; }
  if (!huskyConnected) { stopMotors(); lineStateText = "HuskyLens not connected"; return; }
  if (!lineRunning) { stopMotors(); lineStateText = "READY - press START"; return; }

  huskylens.getResult(ALGORITHM_LINE_TRACKING);

  if (huskylens.available(ALGORITHM_LINE_TRACKING)) {
    int branchCount = huskylens.getUpcomingBranchCount(ALGORITHM_LINE_TRACKING);
    int rawAngle;
    if (branchCount > 0) {
      int bestIdx = 0;
      int bestAngle = (int)RET_ITEM_NUM(huskylens.getBranch(ALGORITHM_LINE_TRACKING, 0), Result, angle);
      int bestAbs = abs(bestAngle);
      for (int i = 1; i < branchCount; i++) {
        int ba = (int)RET_ITEM_NUM(huskylens.getBranch(ALGORITHM_LINE_TRACKING, i), Result, angle);
        int a = abs(ba);
        if (a < bestAbs) { bestAbs = a; bestAngle = ba; bestIdx = i; }
      }
      rawAngle = bestAngle;
      Serial.printf("JUNCTION: %d branches, chose #%d angle=%d\n", branchCount, bestIdx, rawAngle);
    } else {
      rawAngle = (int)RET_ITEM_NUM(huskylens.getCurrentBranch(ALGORITHM_LINE_TRACKING), Result, angle);
    }

    // Smooth the reading so a single noisy frame near center can't flip
    // the decision — the rover commits to a direction instead of flapping.
    smoothedLineAngle += (rawAngle - smoothedLineAngle) * LINE_ANGLE_SMOOTHING;
    int angle = (int)round(smoothedLineAngle);

    String suffix = (branchCount > 0) ? (" [junction x" + String(branchCount) + "]") : "";
    bool ok;
    // negative angle -> line is left of center -> turn LEFT; positive -> turn RIGHT.
    // (goLeft/goRight were fixed at the motor-function level, so this natural
    // mapping is now correct without needing a compensating flip here.)
    if (angle <= -LINE_ANGLE_DEADZONE)      { ok = driveLeft();  lineStateText = ok ? ("TURN LEFT (" + String(angle) + ")" + suffix) : ("BLOCKED: " + lastBlockReason); }
    else if (angle >= LINE_ANGLE_DEADZONE)  { ok = driveRight(); lineStateText = ok ? ("TURN RIGHT (" + String(angle) + ")" + suffix) : ("BLOCKED: " + lastBlockReason); }
    else                                    { ok = driveForward(); lineStateText = ok ? ("FORWARD (" + String(angle) + ")" + suffix) : ("BLOCKED: " + lastBlockReason); }
  } else {
    stopMotors();
    lineStateText = "NO LINE";
  }
}

// Returns the CONFIRMED action ID (>=1) once held long enough, else -1.
int processHold(HoldState &hs, int seenID, unsigned long holdMs) {
  if (seenID <= 0) { hs.pendingID = -1; hs.activeID = -1; return -1; }
  if (seenID != hs.activeID) {
    if (seenID != hs.pendingID) { hs.pendingID = seenID; hs.pendingSince = millis(); hs.activeID = -1; return -1; }
    if (millis() - hs.pendingSince >= holdMs) { hs.activeID = seenID; return hs.activeID; }
    return -1;
  }
  return hs.activeID;
}

// ── Gesture mode: ID1=forward ID2=backward ID3=stop ──
void runGestureControl() {
  if (roverEmergencyStop) { stopMotors(); lineStateText = "E-STOP"; return; }
  if (!huskyConnected) { stopMotors(); lineStateText = "HuskyLens not connected"; return; }
  huskylens.getResult(ALGORITHM_HAND_RECOGNITION);
  int seenID = -1;
  if (huskylens.available(ALGORITHM_HAND_RECOGNITION))
    seenID = (int)RET_ITEM_NUM(huskylens.getCachedCenterResult(ALGORITHM_HAND_RECOGNITION), Result, ID);

  int action = processHold(gestureHold, seenID, gestureHoldDurationMs);
  bool ok = true;
  // Gesture drives at its own dedicated speed, independent of the main
  // Speed slider - swapped in only for this tick's motor calls.
  int savedSpeed = motorSpeed;
  motorSpeed = gestureSpeed;
  switch (action) {
    case 1: ok = driveForward();  lineStateText = ok ? "GESTURE: FORWARD (ID1)"  : "BLOCKED: " + lastBlockReason; break;
    case 2: ok = driveBackward(); lineStateText = ok ? "GESTURE: BACKWARD (ID2)" : "BLOCKED: " + lastBlockReason; break;
    case 3: stopMotors(); lineStateText = "GESTURE: STOP (ID3)"; break;
    default:
      stopMotors();
      lineStateText = (seenID <= 0) ? "GESTURE: none seen" : ("GESTURE: confirming ID" + String(seenID) + "...");
  }
  motorSpeed = savedSpeed;
}

// ── Pose mode: ID1=forward ID2=backward ID3=left ID4=right ID5=stop ──
void runPoseControl() {
  if (roverEmergencyStop) { stopMotors(); lineStateText = "E-STOP"; return; }
  if (!huskyConnected) { stopMotors(); lineStateText = "HuskyLens not connected"; return; }
  huskylens.getResult(ALGORITHM_POSE_RECOGNITION);
  int seenID = -1;
  if (huskylens.available(ALGORITHM_POSE_RECOGNITION))
    seenID = (int)RET_ITEM_NUM(huskylens.getCachedCenterResult(ALGORITHM_POSE_RECOGNITION), Result, ID);

  int action = processHold(poseHold, seenID, holdDurationMs);
  bool ok = true;
  switch (action) {
    case 1: ok = driveForward();  lineStateText = ok ? "POSE: FORWARD (ID1)"  : "BLOCKED: " + lastBlockReason; break;
    case 2: ok = driveBackward(); lineStateText = ok ? "POSE: BACKWARD (ID2)" : "BLOCKED: " + lastBlockReason; break;
    case 3: ok = driveLeft();     lineStateText = ok ? "POSE: LEFT (ID3)"     : "BLOCKED: " + lastBlockReason; break;
    case 4: ok = driveRight();    lineStateText = ok ? "POSE: RIGHT (ID4)"    : "BLOCKED: " + lastBlockReason; break;
    case 5: stopMotors(); lineStateText = "POSE: STOP (ID5)"; break;
    default:
      stopMotors();
      lineStateText = (seenID <= 0) ? "POSE: none seen" : ("POSE: confirming ID" + String(seenID) + "...");
  }
}

// Follow mode handles tight spaces before applying tag-based steering.
bool applyFrontSafetyTiers() {
  float front = sensorData.front;
  bool frontValid = front > 0;

  // --- Continuing an in-progress backup pulse ---
  if (followBackingUp) {
    if (millis() - followBackupStart >= FOLLOW_BACKUP_DURATION_MS) {
      stopMotors();
      followBackingUp = false;
      lineStateText = "too tight - re-evaluating after backup";
      // fall through to a fresh evaluation below, same loop tick
    } else {
      backward();
      lineStateText = "too tight to turn - backing up";
      return true;
    }
  }

  // If the front is too tight, try an open side before backing up.
  if (frontValid && front < FOLLOW_TURN_MIN_CM) {
    // -1 (no echo) reads as wide-open on every side; only a valid reading
    // tighter than the turn-clearance threshold counts as "blocked".
    bool leftOpen  = !(sensorData.left  > 0 && sensorData.left  < FOLLOW_TURN_MIN_CM);
    bool rightOpen = !(sensorData.right > 0 && sensorData.right < FOLLOW_TURN_MIN_CM);
    bool rearOpen  = !(sensorData.rear  > 0 && sensorData.rear  < FOLLOW_TURN_MIN_CM);

    if (leftOpen || rightOpen) {
      if (leftOpen && rightOpen) {
        // Both sides clear - turn toward whichever has more room (invalid/-1 treated as widest).
        float leftRoom  = (sensorData.left  > 0) ? sensorData.left  : (float)US_MAX_DISTANCE_CM;
        float rightRoom = (sensorData.right > 0) ? sensorData.right : (float)US_MAX_DISTANCE_CM;
        followObstacleTurnDir = (rightRoom >= leftRoom) ? 1 : -1;
      } else {
        followObstacleTurnDir = rightOpen ? 1 : -1;  // exactly one side open - go that way immediately
      }
      followObstacleTurnStart = millis();
      followBackingUp = false;
      if (followObstacleTurnDir > 0) { goRight(); lineStateText = "front too tight - turning right"; }
      else                          { goLeft();  lineStateText = "front too tight - turning left"; }
      return true;
    }

    // Neither side has room to pivot into either - back up, but only if the
    // rear is actually clear.
    if (rearOpen) {
      followObstacleTurnDir = 0;
      followBackingUp = true;
      followBackupStart = millis();
      lineStateText = "too tight to turn - backing up";
      backward();
      return true;
    }

    // Boxed in on all four sides - stop and wait rather than risk a collision
    // in any direction. Re-evaluated fresh every loop, so it recovers on its
    // own the moment any side opens up.
    stopMotors();
    followObstacleTurnDir = 0;
    lineStateText = "boxed in - stopped, waiting";
    return true;
  }

  // --- Enough front clearance to drive straight ---
  if (!frontValid || front >= FOLLOW_FORWARD_MIN_CM) {
    followObstacleTurnDir = 0;  // release any locked hard-turn direction
    return false;  // Front clear: resume tag tracking.
  }

  // --- Middle zone: not enough to go straight, but enough to turn - locked direction.
  // Invalid/-1 side readings count as wide-open (US_MAX_DISTANCE_CM), never as "no room". ---
  float left  = (sensorData.left  > 0) ? sensorData.left  : (float)US_MAX_DISTANCE_CM;
  float right = (sensorData.right > 0) ? sensorData.right : (float)US_MAX_DISTANCE_CM;

  bool needNewDirection = (followObstacleTurnDir == 0) ||
                           (millis() - followObstacleTurnStart >= FOLLOW_TURN_REEVAL_MS);
  if (needNewDirection) {
    followObstacleTurnDir = (right > left) ? 1 : -1;  // tie -> left, matches default rule
    followObstacleTurnStart = millis();
  }

  if (followObstacleTurnDir > 0) {
    goRight();
    setStatus("obstacle - turning right (%dcm vs %dcm)", (int)right, (int)left);
  } else {
    goLeft();
    setStatus("obstacle - turning left (%dcm vs %dcm)", (int)left, (int)right);
  }
  return true;
}

bool semiFrontClear(float cm) {
  return cm == -1 || cm > SEMI_FRONT_CLEAR_CM;
}

// A measured opening ranks above a side with no echo. Zero means blocked.
float semiSideRoom(float cm) {
  if (cm == -1) return 1;
  return cm >= SEMI_SIDE_CLEAR_CM ? cm : 0;
}

void runSemiAuto() {
  if (roverEmergencyStop) {
    stopMotors();
    semiSteering = SEMI_STRAIGHT;
    lineStateText = "E-STOP";
    return;
  }
  if (sensorData.front == 0 || sensorData.left == 0 || sensorData.right == 0) {
    stopMotors();
    lineStateText = "Waiting for sonar";
    return;
  }

  float leftRoom = semiSideRoom(sensorData.left);
  float rightRoom = semiSideRoom(sensorData.right);
  if (semiFrontClear(sensorData.front)) {
    // Stop pivoting on the first clear ping. Start forward on confirmation.
    if (semiSteering != SEMI_STRAIGHT && semiClearFrontPings < 2) {
      stopMotors();
      lineStateText = "Checking front";
      return;
    }
    semiSteering = SEMI_STRAIGHT;
    if ((leftRoom == 0) != (rightRoom == 0)) {
      // Ease away from a single close wall. Match the direction of
      // goRight()/goLeft() by slowing the inside drive while both go forward.
      bool steerRight = leftRoom == 0;
      float nearCM = steerRight ? sensorData.left : sensorData.right;
      int inner = motorSpeed * (1.0f - 0.5f * (1.0f - nearCM / SEMI_SIDE_CLEAR_CM));
      driver1(steerRight ? inner : motorSpeed, 0);
      driver2(0, steerRight ? motorSpeed : inner);
      lineStateText = steerRight ? "Forward: steer right" : "Forward: steer left";
    } else {
      forward();
      lineStateText = "SEMI-AUTO: forward";
    }
    return;
  }

  if (leftRoom == 0 && rightRoom == 0) {
    stopMotors();
    semiSteering = SEMI_WAIT;
    lineStateText = "SEMI-AUTO: blocked";
    return;
  }
  // Keep the current pivot while that side is open, even if readings trade places.
  if (!((semiSteering == SEMI_LEFT && leftRoom > 0) ||
        (semiSteering == SEMI_RIGHT && rightRoom > 0))) {
    semiSteering = leftRoom >= rightRoom ? SEMI_LEFT : SEMI_RIGHT;
  }
  if (semiSteering == SEMI_LEFT) {
    goLeft();
    lineStateText = "SEMI-AUTO: turn left";
  } else {
    goRight();
    lineStateText = "SEMI-AUTO: turn right";
  }
}

void runFollow() {
  if (roverEmergencyStop) { stopMotors(); lineStateText = "E-STOP"; return; }
  if (!huskyConnected) { stopMotors(); lineStateText = "FOLLOW: HuskyLens not connected"; return; }

  if (applyFrontSafetyTiers()) return;

  // Look for the target tag this frame.
  bool seen = false;
  int tagX = 0, tagWidth = 0;
  huskylens.getResult(ALGORITHM_TAG_RECOGNITION);
  if (huskylens.available(ALGORITHM_TAG_RECOGNITION)) {
    // Grabs the frame-center-most result - fine for a single target tag. If you ever train
    // other tags too, this would need to search specifically for FOLLOW_TARGET_ID among all results.
    int seenID = (int)RET_ITEM_NUM(huskylens.getCachedCenterResult(ALGORITHM_TAG_RECOGNITION), Result, ID);
    if (seenID == FOLLOW_TARGET_ID) {
      seen = true;
      tagX = (int)RET_ITEM_NUM(huskylens.getCachedCenterResult(ALGORITHM_TAG_RECOGNITION), Result, xCenter);
      tagWidth = (int)RET_ITEM_NUM(huskylens.getCachedCenterResult(ALGORITHM_TAG_RECOGNITION), Result, width);
    }
  }

  // Tag not visible this frame: stop immediately. No coasting, no searching -
  // it drives by the tag's position when visible and holds still otherwise.
  if (!seen) {
    stopMotors();
    setStatus("FOLLOW: no tag (ID%d) seen - stopped", FOLLOW_TARGET_ID);
    return;
  }

  followLastWidth = tagWidth;
  float bias = constrain((float)(tagX - HUSKY_FRAME_CENTER_X) / HUSKY_FRAME_CENTER_X, -1.0f, 1.0f);

  // Speed curve: t=0 at FAR (full speed) .. t=1 at STOP (zero speed), eased
  // with FOLLOW_SPEED_CURVE_POWER so it stays near full speed for most of
  // the approach and only brakes hard right at the end.
  float t = 0.0f;
  if (followTagWidthStop != followTagWidthFar) {
    t = (float)(tagWidth - followTagWidthFar) / (float)(followTagWidthStop - followTagWidthFar);
  }
  t = constrain(t, 0.0f, 1.0f);
  int speedPct = (int)round(100.0f * (1.0f - pow(t, FOLLOW_SPEED_CURVE_POWER)));

  if (speedPct <= 0) {
    stopMotors();
    setStatus("FOLLOW: at target distance, holding (width:%dpx)", tagWidth);
  } else {
    forwardBiasedScaled(bias, speedPct);
    setStatus("FOLLOW: tracking (speed %d%%, width:%dpx)", speedPct, tagWidth);
  }
}

// ── Object tracking: base pans left/right, elbow tilts up/down, to keep
// the object centered in the HuskyLens frame. Shoulder/wrist/rotate/gripper
// are fixed at a home-like pose and never touched by this loop. ──
void runObjectTracking() {
  stopMotors();
  if (!huskyConnected) { trackStatusText = "HuskyLens not connected"; trackObjFound = false; return; }

  huskylens.getResult(ALGORITHM_OBJECT_TRACKING);
  if (huskylens.available(ALGORITHM_OBJECT_TRACKING)) {
    trackObjX = (int)RET_ITEM_NUM(huskylens.getCachedCenterResult(ALGORITHM_OBJECT_TRACKING), Result, xCenter);
    trackObjY = (int)RET_ITEM_NUM(huskylens.getCachedCenterResult(ALGORITHM_OBJECT_TRACKING), Result, yCenter);
    trackObjFound = true;
  } else {
    trackObjFound = false;
    trackStatusText = "no object seen";
    return;
  }

  if (millis() - lastTrackStep < TRACK_STEP_INTERVAL_MS) return;
  lastTrackStep = millis();

  int dx = trackObjX - trackTargetX;
  int dy = trackObjY - trackTargetY;
  bool movedBase = false, movedElbow = false;

  // Base: object right of target (dx>0) -> turn right -> DECREASE base
  // (increasing base rotates CCW/left, per confirmed convention).
  if (dx > trackDeadzonePx) {
    baseServo.target = constrain(baseServo.target - trackStepDeg, baseServo.minAngle, baseServo.maxAngle);
    movedBase = true;
  } else if (dx < -trackDeadzonePx) {
    baseServo.target = constrain(baseServo.target + trackStepDeg, baseServo.minAngle, baseServo.maxAngle);
    movedBase = true;
  }

  // Elbow: object below target (dy>0) -> move camera down -> INCREASE elbow.
  // Object above target (dy<0) -> move camera up -> DECREASE elbow, floored
  // at TRACK_ELBOW_MIN so it never drives past the safe range.
  if (dy > trackDeadzonePx) {
    elbowServo.target = constrain(elbowServo.target + trackStepDeg, TRACK_ELBOW_MIN, TRACK_ELBOW_MAX);
    movedElbow = true;
  } else if (dy < -trackDeadzonePx) {
    elbowServo.target = constrain(elbowServo.target - trackStepDeg, TRACK_ELBOW_MIN, TRACK_ELBOW_MAX);
    movedElbow = true;
  }

  trackStatusText = (movedBase || movedElbow) ? "tracking..." : "centered";
}


// =====================================================
// ===================  ARM SECTION  ====================
// =====================================================
uint16_t angleToPulse(int angle) { return map(angle, 0, 180, 150, 600); }
uint16_t gripperPulse(int angle) { return map(angle, 0, 190, 200, 340); }

void applyServos() {
  pwm.setPWM(0, 0, gripperPulse((int)round(gripperServo.current)));
  pwm.setPWM(2, 0, angleToPulse((int)round(rotateServo.current)));
  pwm.setPWM(4, 0, angleToPulse((int)round(wristServo.current)));
  pwm.setPWM(6, 0, angleToPulse((int)round(elbowServo.current)));
  pwm.setPWM(8, 0, angleToPulse((int)round(shoulderServo.current)));
  pwm.setPWM(10, 0, angleToPulse((int)round(baseServo.current)));
}

void moveOneStep(ServoData& s, float ease) {
  float diff = (float)s.target - s.current;
  if (fabs(diff) <= SERVO_ARRIVE_EPS) { s.current = s.target; return; }
  s.current += diff * ease;
}
bool servoArrived(const ServoData& s) { return fabs((float)s.target - s.current) <= SERVO_ARRIVE_EPS; }
bool armArrived() {
  return servoArrived(baseServo) && servoArrived(shoulderServo) && servoArrived(elbowServo) &&
         servoArrived(wristServo) && servoArrived(rotateServo) && servoArrived(gripperServo);
}

void updateServos() {
  if (armEmergencyStop) return;
  if (millis() - lastServoUpdate < SERVO_UPDATE_MS) return;
  lastServoUpdate = millis();
  float ease = MAX_SERVO_EASE * (armSpeedPercent / 100.0);
  float baseEase = MAX_BASE_EASE * (armSpeedPercent / 100.0);
  moveOneStep(baseServo, baseEase);
  moveOneStep(shoulderServo, ease);
  moveOneStep(elbowServo, ease);
  moveOneStep(wristServo, ease);
  moveOneStep(rotateServo, ease);
  moveOneStep(gripperServo, ease);
  applyServos();
}

void setTargets(int base, int shoulder, int elbow, int wrist, int rotate, int gripper) {
  baseServo.target = constrain(base, baseServo.minAngle, baseServo.maxAngle);
  shoulderServo.target = constrain(shoulder, shoulderServo.minAngle, shoulderServo.maxAngle);
  elbowServo.target = constrain(elbow, elbowServo.minAngle, elbowServo.maxAngle);
  wristServo.target = constrain(wrist, wristServo.minAngle, wristServo.maxAngle);
  rotateServo.target = constrain(rotate, rotateServo.minAngle, rotateServo.maxAngle);
  gripperServo.target = constrain(gripper, gripperServo.minAngle, gripperServo.maxAngle);
}
void applyPoseSmooth(const Pose& p) { setTargets(p.base, p.shoulder, p.elbow, p.wrist, p.rotate, p.gripper); }
void applyPoseInstant(const Pose& p) {
  applyPoseSmooth(p);
  baseServo.current = baseServo.target;
  shoulderServo.current = shoulderServo.target;
  elbowServo.current = elbowServo.target;
  wristServo.current = wristServo.target;
  rotateServo.current = rotateServo.target;
  gripperServo.current = gripperServo.target;
  applyServos();
}

void startPickSequence() {
  armSeq = SEQ_PICK_TO_UP;
  setTargets(upPose.base, upPose.shoulder, upPose.elbow, upPose.wrist, upPose.rotate, gripperServo.minAngle);
}
void startDropSequence() {
  armSeq = SEQ_DROP_CLOSE;
  gripperServo.target = gripperServo.maxAngle;
  seqDwellStart = 0;
}
void updateArmSequence() {
  if (armEmergencyStop || armSeq == SEQ_NONE) return;
  if (!armArrived()) return;

  bool needsDwell = (armSeq == SEQ_DROP_CLOSE || armSeq == SEQ_DROP_OPEN);
  if (needsDwell) {
    if (seqDwellStart == 0) seqDwellStart = millis();
    if (millis() - seqDwellStart < GRIPPER_DWELL_MS) return;
    seqDwellStart = 0;
  }

  switch (armSeq) {
    case SEQ_PICK_TO_UP:
      armSeq = SEQ_PICK_TO_DOWN;
      setTargets(pickPose.base, pickPose.shoulder, pickPose.elbow, pickPose.wrist, pickPose.rotate, gripperServo.target);
      break;
    case SEQ_PICK_TO_DOWN:
      armSeq = SEQ_NONE;
      break;
    case SEQ_DROP_CLOSE:
      armSeq = SEQ_DROP_TO_UP;
      setTargets(upPose.base, upPose.shoulder, upPose.elbow, upPose.wrist, upPose.rotate, gripperServo.target);
      break;
    case SEQ_DROP_TO_UP:
      armSeq = SEQ_DROP_ROTATE;
      baseServo.target = dropPose.base;
      break;
    case SEQ_DROP_ROTATE:
      armSeq = SEQ_DROP_ELBOW_DOWN;
      elbowServo.target = DROP_ELBOW_LOWER;
      break;
    case SEQ_DROP_ELBOW_DOWN:
      armSeq = SEQ_DROP_OPEN;
      gripperServo.target = gripperServo.minAngle;
      break;
    case SEQ_DROP_OPEN:
      armSeq = SEQ_DROP_ELBOW_RESTORE;
      elbowServo.target = dropPose.elbow;
      break;
    case SEQ_DROP_ELBOW_RESTORE:
      armSeq = SEQ_DROP_TO_UP2;
      setTargets(upPose.base, upPose.shoulder, upPose.elbow, upPose.wrist, upPose.rotate, gripperServo.target);
      break;
    case SEQ_DROP_TO_UP2:
      armSeq = SEQ_NONE;
      break;
    default:
      armSeq = SEQ_NONE;
      break;
  }
}

// =====================================================
// ===================  SENSORS  ========================
// =====================================================
float readOnePing(NewPing &sonar) {
  unsigned int cm = sonar.ping_cm();
  return (cm == 0) ? -1.0 : (float)cm;  // -1 = timeout / out of range
}

// Reads ONE sensor per call (round-robin) instead of all 4 back-to-back —
// no delay() needed, so this never blocks server.handleClient()/updateServos().
int usSensorIndex = 0;
void readUltrasonicStep() {
  switch (usSensorIndex) {
    case 0:
      sensorData.front = readOnePing(sonarFront);
      if (!semiFrontClear(sensorData.front)) semiClearFrontPings = 0;
      else if (semiClearFrontPings < 2) ++semiClearFrontPings;
      break;
    case 1: sensorData.rear  = readOnePing(sonarRear);  break;
    case 2: sensorData.left  = readOnePing(sonarLeft);  break;
    case 3:
      sensorData.right = readOnePing(sonarRight);
      updateStatus();
      break;
  }
  usSensorIndex = (usSensorIndex + 1) % 4;
}

// Front obstacle indication uses the dashboard safety threshold.
void updateStatus() {
  sensorData.objectDetected = obstacleBlocks(sensorData.front);
}

// DHT22 is currently disconnected — this random-walks a plausible
// value so the display isn't frozen. Set DHT_SIMULATION_ACTIVE=false
// and add real dht.readTemperature()/readHumidity() once reconnected.
void readDHT() {
  if (!DHT_SIMULATION_ACTIVE) return;
  float tempStep = ((float)random(-1000, 1001) / 1000.0) * SIM_STEP_MAX;
  float humStep  = ((float)random(-1000, 1001) / 1000.0) * SIM_STEP_MAX;
  float newTemp = constrain(sensorData.temperature + tempStep, SIM_TEMP_CENTER - SIM_TEMP_RANGE, SIM_TEMP_CENTER + SIM_TEMP_RANGE);
  float newHum  = constrain(sensorData.humidity + humStep, SIM_HUMIDITY_CENTER - SIM_HUMIDITY_RANGE, SIM_HUMIDITY_CENTER + SIM_HUMIDITY_RANGE);
  sensorData.temperature = newTemp;
  sensorData.humidity = newHum;
}

void readDust() {
  digitalWrite(DUST_LED_PIN, LOW);       // active-LOW LED on
  delayMicroseconds(280);
  int rawValue = analogRead(DUST_ANALOG_PIN);
  delayMicroseconds(40);
  digitalWrite(DUST_LED_PIN, HIGH);      // LED off
  delayMicroseconds(9680);
  sensorData.dust = max(0, (int)map(rawValue, 0, 4095, 0, 500));
}

// =====================================================
// ==============  HTTP HANDLERS: ROVER  ================
// =====================================================
// Any D-pad press switches the rover into MANUAL first, so the driver
// never has to tap a mode button before an arrow will respond.
void ensureManualMode() { if (currentMode != MODE_MANUAL) setRoverMode(MODE_MANUAL); }

void handleForward()  { ensureManualMode(); if (!roverEmergencyStop) driveForward();  server.send(200,"text/plain","OK"); }
void handleBackward() { ensureManualMode(); if (!roverEmergencyStop) driveBackward(); server.send(200,"text/plain","OK"); }
void handleLeft()     { ensureManualMode(); if (!roverEmergencyStop) driveLeft();     server.send(200,"text/plain","OK"); }
void handleRight()    { ensureManualMode(); if (!roverEmergencyStop) driveRight();    server.send(200,"text/plain","OK"); }
void handleMStop()    { if (currentMode != MODE_MANUAL) { server.send(200,"text/plain","IGNORED"); return; } stopMotors(); server.send(200,"text/plain","OK"); }

void handleRoverStop()   { roverEmergencyStop = true; setRoverMode(MODE_MANUAL); server.send(200,"text/plain","OK"); }
void handleRoverResume() { roverEmergencyStop = false; server.send(200,"text/plain","OK"); }
// Erases the saved WiFi credentials and reboots straight into the setup
// hotspot, so a new network can be picked (weak signal, moved router, etc).
void handleWifiForget() {
  server.send(200, "text/plain", "OK - forgetting WiFi and restarting...");
  delay(200);
  wm.resetSettings();
  ESP.restart();
}
void handleSpeed()       { motorSpeed = constrain(server.arg("v").toInt(), 60, 255); markSettingsDirty(); server.send(200,"text/plain","OK"); }

void handleModeManual()  { setRoverMode(MODE_MANUAL);  server.send(200,"text/plain","OK"); }
void handleModeLine()    { setRoverMode(MODE_LINE);    server.send(200,"text/plain","OK"); }
void handleModeGesture() { setRoverMode(MODE_GESTURE); server.send(200,"text/plain","OK"); }
void handleModePose()    { setRoverMode(MODE_POSE);    server.send(200,"text/plain","OK"); }
void handleModeSemiAuto(){ setRoverMode(MODE_SEMI_AUTO); server.send(200,"text/plain","OK"); }
void handleModeDepth()   { setRoverMode(MODE_DEPTH);     server.send(200,"text/plain","OK"); }
void handleModeFollow()  { setRoverMode(MODE_FOLLOW);    server.send(200,"text/plain","OK"); }
// Follow-mode tag-width calibration - watch the live width readout in the
// FOLLOW status text while the person walks toward/away from the rover,
// then dial these in without reflashing.
void handleFollowWidthStop() { followTagWidthStop = constrain(server.arg("v").toInt(), 20, 300); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleFollowWidthFar()  { followTagWidthFar  = constrain(server.arg("v").toInt(), 10, 300); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleHoldTime()    { holdDurationMs = constrain(server.arg("v").toInt(), 500, 8000); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleGestureSpeed()   { gestureSpeed = constrain(server.arg("v").toInt(), 60, 255); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleGestureHoldTime(){ gestureHoldDurationMs = constrain(server.arg("v").toInt(), 500, 2000); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleModeStatus() {
  const char* m = modeName(currentMode);
  server.send(200, "text/plain", m);
}
void handleLineStart() { if (currentMode != MODE_LINE) { server.send(200,"text/plain","IGNORED"); return; } lineRunning = true; server.send(200,"text/plain","OK"); }
void handleLineStop()  { lineRunning = false; stopMotors(); lineStateText = "STOPPED"; server.send(200,"text/plain","OK"); }

// ---- Object tracking (pan/tilt follow) handlers ----
void handleTrackStart() {
  if (!huskyConnected) { server.send(200, "text/plain", "NO HUSKY"); return; }
  trackingActive = true;
  stopMotors();
  armSeq = SEQ_NONE;
  // Fixed home-like pose for the passive joints; base/elbow left where they
  // currently are and get nudged live by the tracking loop.
  shoulderServo.target = 140;
  wristServo.target = 43;
  rotateServo.target = 65;
  gripperServo.target = 12;
  huskylens.switchAlgorithm(ALGORITHM_OBJECT_TRACKING);
  delay(300);
  prevHuskyMode = (RoverMode)99;  // force ensureAlgorithm() to re-sync when a rover mode is next selected
  trackStatusText = "tracking...";
  server.send(200, "text/plain", "OK");
}
void handleTrackStop() {
  trackingActive = false;
  trackObjFound = false;
  trackStatusText = "OFF";
  server.send(200, "text/plain", "OK");
}
void handleTrackStatus() {
  String json = "{\"active\":" + String(trackingActive ? "true" : "false") +
                ",\"found\":" + String(trackObjFound ? "true" : "false") +
                ",\"x\":" + String(trackObjX) + ",\"y\":" + String(trackObjY) +
                ",\"state\":\"" + trackStatusText + "\",";
  json += "\"base\":" + String((int)round(baseServo.current)) + ",";
  json += "\"elbow\":" + String((int)round(elbowServo.current));
  json += "}";
  server.send(200, "application/json", json);
}
void handleTrackTargetX()  { trackTargetX = constrain(server.arg("v").toInt(), 0, 640); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleTrackTargetY()  { trackTargetY = constrain(server.arg("v").toInt(), 0, 480); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleTrackDeadzone() { trackDeadzonePx = constrain(server.arg("v").toInt(), 2, 100); markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleTrackStep()     { trackStepDeg = constrain(server.arg("v").toInt(), 1, 10); markSettingsDirty(); server.send(200,"text/plain","OK"); }

// ---- Safety mode handlers ----
void handleSafetyOn()       { safetyModeOn = true;  markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleSafetyOff()      { safetyModeOn = false; markSettingsDirty(); server.send(200,"text/plain","OK"); }
void handleSafetyStatus()   { server.send(200,"text/plain", safetyModeOn ? "ON" : "OFF"); }
void handleSafetyObstacle() { safetyObstacleCM = constrain(server.arg("v").toInt(), 5, 100); markSettingsDirty(); server.send(200,"text/plain","OK"); }

void handleSensorsJson() {
  String json = "{";
  json += "\"front\":" + String(sensorData.front, 0) + ",";
  json += "\"right\":" + String(sensorData.right, 0) + ",";
  json += "\"left\":" + String(sensorData.left, 0) + ",";
  json += "\"rear\":" + String(sensorData.rear, 0) + ",";
  json += "\"temp\":" + String(sensorData.temperature, 1) + ",";
  json += "\"hum\":" + String((int)sensorData.humidity) + ",";
  json += "\"dust\":" + String(sensorData.dust) + ",";
  json += "\"object\":" + String(sensorData.objectDetected ? "true" : "false") + ",";
  json += "\"safety\":\"" + String(safetyModeOn ? "ON" : "OFF") + "\",";
  json += "\"obstacleCM\":" + String(safetyObstacleCM) + ",";
  json += "\"blockReason\":\"" + lastBlockReason + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

// Single combined endpoint — replaces separate /mode/status, /line/status,
// /sensors, /angles polling to cut ESP32 WebServer request load way down.
void handleStatusJson() {
  const char* m = modeName(currentMode);
  String json = "{";
  json += "\"mode\":\"" + String(m) + "\",";
  json += "\"lineState\":\"" + lineStateText + "\",";
  json += "\"safety\":\"" + String(safetyModeOn ? "ON" : "OFF") + "\",";
  json += "\"blockReason\":\"" + lastBlockReason + "\",";
  json += "\"front\":" + String(sensorData.front, 0) + ",";
  json += "\"right\":" + String(sensorData.right, 0) + ",";
  json += "\"left\":" + String(sensorData.left, 0) + ",";
  json += "\"rear\":" + String(sensorData.rear, 0) + ",";
  json += "\"dust\":" + String(sensorData.dust) + ",";
  json += "\"base\":" + String((int)round(baseServo.current)) + ",";
  json += "\"shoulder\":" + String((int)round(shoulderServo.current)) + ",";
  json += "\"elbow\":" + String((int)round(elbowServo.current)) + ",";
  json += "\"wrist\":" + String((int)round(wristServo.current)) + ",";
  json += "\"rotate\":" + String((int)round(rotateServo.current)) + ",";
  json += "\"gripper\":" + String((int)round(gripperServo.current));
  json += "}";
  server.send(200, "application/json", json);
}

// =====================================================
// ===============  HTTP HANDLERS: ARM  =================
// =====================================================
void handlePoseHome()   { armSeq = SEQ_NONE; applyPoseSmooth(homePose);   server.send(200,"text/plain","OK"); }
void handlePoseUp()     { armSeq = SEQ_NONE; applyPoseSmooth(upPose);     server.send(200,"text/plain","OK"); }
void handlePoseCamera() { armSeq = SEQ_NONE; applyPoseSmooth(cameraPose); server.send(200,"text/plain","OK"); }
void handlePosePick()   { startPickSequence(); server.send(200,"text/plain","OK"); }
void handlePoseDrop()   { startDropSequence(); server.send(200,"text/plain","OK"); }

void handleServo() {
  armSeq = SEQ_NONE;
  String name = server.arg("name");
  int value = server.arg("value").toInt();
  if (name == "base") baseServo.target = constrain(value, baseServo.minAngle, baseServo.maxAngle);
  else if (name == "shoulder") shoulderServo.target = constrain(value, shoulderServo.minAngle, shoulderServo.maxAngle);
  else if (name == "elbow") elbowServo.target = constrain(value, elbowServo.minAngle, elbowServo.maxAngle);
  else if (name == "wrist") wristServo.target = constrain(value, wristServo.minAngle, wristServo.maxAngle);
  else if (name == "rotate") rotateServo.target = constrain(value, rotateServo.minAngle, rotateServo.maxAngle);
  else if (name == "gripper") gripperServo.target = constrain(value, gripperServo.minAngle, gripperServo.maxAngle);
  server.send(200, "text/plain", "OK");
}
void handleAngles() {
  String json = "{";
  json += "\"base\":" + String((int)round(baseServo.current)) + ",";
  json += "\"shoulder\":" + String((int)round(shoulderServo.current)) + ",";
  json += "\"elbow\":" + String((int)round(elbowServo.current)) + ",";
  json += "\"wrist\":" + String((int)round(wristServo.current)) + ",";
  json += "\"rotate\":" + String((int)round(rotateServo.current)) + ",";
  json += "\"gripper\":" + String((int)round(gripperServo.current));
  json += "}";
  server.send(200, "application/json", json);
}
void handleArmStop()   { armEmergencyStop = true;  server.send(200,"text/plain","OK"); }
void handleArmResume() { armEmergencyStop = false; server.send(200,"text/plain","OK"); }
void handleArmSpeed()  { armSpeedPercent = constrain(server.arg("v").toInt(), 5, 80); markSettingsDirty(); server.send(200,"text/plain","OK"); }

// =====================================================
// ====================  DISPLAYS  ======================
// =====================================================
// Row-level dirty-check: only send an I2C write if a row's text actually
// changed since last time. Cuts LCD blocking time drastically since most
// rows don't change every 250-300ms tick.
String lastSensorRow[4];
String lastStatusRow[4];

void writeRowIfChanged(LiquidCrystal_I2C &lcd, String rows[4], int rowIdx, const String &text) {
  if (rows[rowIdx] == text) return;
  rows[rowIdx] = text;
  lcd.setCursor(0, rowIdx);
  lcd.print(text);
}

String padded3(float value) {
  int v = (int)value;
  if (v < 0) v = 999;
  if (v > 999) v = 999;
  char buf[4];
  snprintf(buf, sizeof(buf), "%03d", v);
  return String(buf);
}

// LCD @ 0x26 — live sensor readout
void updateLcdSensors() {
  String r0 = "F:" + padded3(sensorData.front) + " OBJ:" + (sensorData.objectDetected ? "YES" : "NO ") +
              " W:" + (WiFi.status() == WL_CONNECTED ? "OK" : "X ");
  String r2 = "R:" + padded3(sensorData.right) + " L:" + padded3(sensorData.left) + " B:" + padded3(sensorData.rear);
  char r3buf[21];
  snprintf(r3buf, sizeof(r3buf), "T:%.1f H:%d D:%d    ", sensorData.temperature, (int)sensorData.humidity, sensorData.dust);

  writeRowIfChanged(lcdSensors, lastSensorRow, 0, r0);
  writeRowIfChanged(lcdSensors, lastSensorRow, 2, r2);
  writeRowIfChanged(lcdSensors, lastSensorRow, 3, String(r3buf));
}

// LCD @ 0x27 — mode / safety / arm angles / status text
void updateLcdStatus() {
  char buf[21];
  String ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "WiFi offline";
  snprintf(buf, sizeof(buf), "%-15s S:%c ", ip.c_str(), safetyModeOn ? 'Y' : 'N');
  writeRowIfChanged(lcdStatus, lastStatusRow, 0, String(buf));

  snprintf(buf, sizeof(buf), "B:%3d S:%3d E:%3d",
           (int)round(baseServo.current), (int)round(shoulderServo.current), (int)round(elbowServo.current));
  writeRowIfChanged(lcdStatus, lastStatusRow, 1, String(buf));

  snprintf(buf, sizeof(buf), "W:%3d R:%3d G:%3d",
           (int)round(wristServo.current), (int)round(rotateServo.current), (int)round(gripperServo.current));
  writeRowIfChanged(lcdStatus, lastStatusRow, 2, String(buf));

  String s = lineStateText;
  while (s.length() < 20) s += " ";
  writeRowIfChanged(lcdStatus, lastStatusRow, 3, s.substring(0, 20));
}

void printSerialDebug() {
  Serial.printf("[%s] Safety:%s F:%.0f R:%.0f L:%.0f B:%.0f | %s\n",
                modeName(currentMode),
                safetyModeOn ? "ON" : "OFF",
                sensorData.front, sensorData.right, sensorData.left, sensorData.rear,
                lineStateText.c_str());
}

// =====================================================
// ==================  WEB PAGE  ========================
// =====================================================
void handleRoot() {
  String page = R"=====(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
*{box-sizing:border-box;margin:0;padding:0;}
body{font-family:Arial,sans-serif;background:#111;color:#fff;padding:14px;padding-top:82px;text-align:center;}
h1{font-size:20px;margin-bottom:14px;}
.estop-bar{position:fixed;top:0;left:0;right:0;z-index:1000;display:flex;gap:8px;padding:10px 14px;background:#111;box-shadow:0 3px 10px rgba(0,0,0,.6);}
.tabbar{display:flex;gap:8px;justify-content:center;margin-bottom:14px;max-width:360px;margin-left:auto;margin-right:auto;}
.tabbtn{flex:1;height:46px;font-size:15px;font-weight:bold;border:2px solid #555;border-radius:8px;background:#2a2a2a;color:#aaa;cursor:pointer;}
.tabbtn.active{border-color:#4cf;color:#fff;background:#1a3a4a;}
.page{display:none;} .page.active{display:block;}
.video-card{background:#000;border-radius:12px;padding:8px;margin:0 auto 14px;max-width:420px;box-shadow:0 0 0 1px #262a33;}
.video-frame-wrap{width:100%;aspect-ratio:16/9;background:#000;border-radius:8px;overflow:hidden;}
.video-frame-wrap iframe{width:100%;height:100%;border:none;display:block;}
.video-controls{display:flex;gap:6px;margin-top:8px;align-items:center;}
.video-controls input[type=text]{flex:1;background:#1a1d24;border:1px solid #2f333c;color:#e6e6e6;padding:6px 8px;border-radius:6px;font-size:12px;}
.video-controls button{background:#2563eb;color:#fff;border:none;padding:6px 12px;border-radius:6px;cursor:pointer;font-size:12px;font-weight:bold;}
.video-status{font-size:11px;text-align:center;margin-top:6px;}
.video-status.ok{color:#4ade80;} .video-status.bad{color:#f87171;} .video-status.wait{color:#fbbf24;}
.modebar{display:flex;gap:8px;flex-wrap:wrap;}
.modebtn{flex:1;min-width:70px;height:40px;font-size:12px;font-weight:bold;border:2px solid #555;border-radius:8px;background:#2a2a2a;color:#aaa;cursor:pointer;}
.modebtn.active{border-color:#81c784;color:#fff;background:#1a3a1a;}
.modestatus{font-size:12px;color:#888;text-align:center;margin-top:8px;}
.card{background:#1e1e1e;border-radius:12px;padding:14px;margin:0 auto 12px;max-width:360px;}
.card-title{font-size:12px;font-weight:bold;letter-spacing:1px;color:#888;text-align:center;margin-bottom:10px;}
.estop{flex:2;height:50px;font-size:15px;font-weight:bold;background:#cc0000;color:#fff;border:none;border-radius:10px;cursor:pointer;letter-spacing:.5px;}
.estop:active{background:#990000;}
.resume{flex:1;height:50px;font-size:13px;font-weight:bold;background:#2e7d32;color:#fff;border:none;border-radius:10px;cursor:pointer;letter-spacing:.5px;}
.resume:active{background:#1b5e20;}
.dpad{display:grid;grid-template-columns:repeat(3,80px);grid-template-rows:repeat(3,52px);gap:7px;justify-content:center;}
.dpad button{font-size:20px;border:none;border-radius:8px;background:#383838;color:#fff;cursor:pointer;touch-action:none;user-select:none;}
.dpad button:active{opacity:.6;} .dpad .empty{background:transparent;pointer-events:none;}
.h-slider-wrap{display:flex;align-items:center;gap:8px;}
.h-label{font-size:11px;color:#666;white-space:nowrap;width:70px;text-align:center;}
input[type=range].hslider{flex:1;height:6px;accent-color:#4fc3f7;cursor:pointer;margin-top:0;}
.step-row{display:flex;justify-content:center;gap:6px;margin-top:8px;}
.sbtn{width:46px;height:34px;font-size:13px;font-weight:bold;background:#2a2a2a;color:#ccc;border:1px solid #444;border-radius:6px;cursor:pointer;}
.sbtn:active{background:#3a3a3a;}
.angle-badge{background:#2a2a2a;border-radius:6px;padding:3px 10px;font-size:13px;font-weight:bold;color:#4fc3f7;text-align:center;margin:8px auto 0 auto;display:block;width:fit-content;min-width:54px;}
.angle-badge.green{color:#81c784;}
.v-row{display:flex;justify-content:space-around;gap:6px;}
.v-col{display:flex;flex-direction:column;align-items:center;flex:1;}
.v-col-title{font-size:11px;font-weight:bold;letter-spacing:1px;color:#aaa;margin-bottom:4px;}
.v-label{font-size:10px;color:#555;margin:3px 0;}
input[type=range].vslider{writing-mode:vertical-lr;direction:rtl;width:6px;height:170px;accent-color:#81c784;cursor:pointer;margin-top:0;}
.v-step-row{display:flex;gap:4px;margin-top:6px;}
.vsbtn{width:36px;height:30px;font-size:12px;font-weight:bold;background:#2a2a2a;color:#ccc;border:1px solid #444;border-radius:6px;cursor:pointer;}
.vsbtn:active{background:#3a3a3a;}
input[type=range]{width:100%;margin-top:6px;}
.sensor-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;font-size:12px;margin-top:8px;}
.sensor-item{background:#2a2a2a;border-radius:6px;padding:6px;}
.sensor-item b{color:#4fc3f7;}
.safety-status{font-size:13px;font-weight:bold;text-align:center;margin-top:8px;padding:6px;border-radius:6px;background:#2a2a2a;}
.safety-status.on{color:#81c784;} .safety-status.off{color:#e57373;}
</style>
</head>
<body>

<h1>&#129302; RESCUE ROVER</h1>

<div class="video-card">
  <div class="video-frame-wrap"><iframe id="huskyFrame" src="about:blank"></iframe></div>
  <div class="video-controls">
    <button onclick="viewLive()" style="flex:1;">&#9654; VIEW LIVE</button>
  </div>
  <div style="font-size:11px;color:#888;margin-top:4px;">Your phone/browser and the rover must be connected to the same WiFi network for this to work.</div>
  <div class="video-controls" style="margin-top:6px;">
    <input id="huskyUrl" type="text" placeholder="Enter camera URL (http or https)">
    <button onclick="connectHusky(document.getElementById('huskyUrl').value.trim())">Connect</button>
  </div>
  <div id="huskyStatus" class="video-status wait">Not connected</div>
  <div class="video-controls" style="margin-top:6px;">
    <button onclick="forgetWifi()" style="flex:1;background:#b71c1c;">&#128683; FORGET WIFI</button>
  </div>
</div>

<div class="tabbar">
  <button id="tabRoverBtn" class="tabbtn active" onclick="showPage('rover')">&#128663; Rover</button>
  <button id="tabArmBtn"   class="tabbtn"        onclick="showPage('arm')">&#129470; Arm</button>
</div>

<!-- ===== ROVER PAGE ===== -->
<div id="page-rover" class="page active">

  <div class="estop-bar">
    <button class="estop" onclick="roverStop()">&#9940; E-STOP</button>
    <button class="resume" onclick="roverResume()">&#9989; RESUME</button>
  </div>

  <div class="card">
    <div class="card-title">MODE</div>
    <div class="modebar">
      <button class="modebtn active" id="modeManualBtn" onclick="setMode('manual')">MANUAL</button>
      <button class="modebtn" id="modeLineBtn" onclick="setMode('line')">LINE</button>
      <button class="modebtn" id="modeGestureBtn" onclick="setMode('gesture')">GESTURE</button>
      <button class="modebtn" id="modePoseBtn" onclick="setMode('pose')">POSE</button>
      <button class="modebtn" id="modeSemiautoBtn" onclick="setMode('semiauto')">SEMI-AUTO</button>
      <button class="modebtn" id="modeDepthBtn" onclick="setMode('depth')">DEPTH</button>
      <button class="modebtn" id="modeFollowBtn" onclick="setMode('follow')">FOLLOW</button>
    </div>
    <div class="modebar" style="margin-top:8px;">
      <button class="modebtn" style="border-color:#66bb6a;" onclick="lineStart()">&#9654; START</button>
      <button class="modebtn" style="border-color:#e57373;" onclick="lineStop()">&#9632; STOP</button>
    </div>
    <div class="modestatus" id="modeStatusText">MANUAL</div>
    <div class="h-slider-wrap" style="margin-top:10px;">
      <div class="h-label">POSE HOLD TIME</div>
      <input type="range" class="hslider" min="500" max="8000" step="100" value="2500" oninput="setHoldTime(this.value)">
      <span class="angle-badge" id="holdVal">2.5s</span>
    </div>
  </div>

  <div class="card">
    <div class="card-title">GESTURE SETTINGS</div>
    <div class="h-slider-wrap">
      <div class="h-label">SPEED</div>
      <input type="range" class="hslider" min="60" max="255" value="65" oninput="setGestureSpeed(this.value)">
      <span class="angle-badge" id="gestureSpeedVal">65</span>
    </div>
    <div class="h-slider-wrap" style="margin-top:8px;">
      <div class="h-label">HOLD TIME</div>
      <input type="range" class="hslider" min="500" max="2000" step="100" value="1000" oninput="setGestureHoldTime(this.value)">
      <span class="angle-badge" id="gestureHoldVal">1.0s</span>
    </div>
  </div>

  <div class="card">
    <div class="card-title">FOLLOW-A-MAN CALIBRATION</div>
    <div class="modestatus" style="margin-bottom:6px;">Walk the tag toward/away from the rover and watch the FOLLOW status line above for the live width (px), then set these two.</div>
    <div class="h-slider-wrap">
      <div class="h-label">FAR (full speed)</div>
      <input type="range" class="hslider" min="10" max="300" value="40" oninput="setFollowWidthFar(this.value)">
      <span class="angle-badge" id="followFarVal">40px</span>
    </div>
    <div class="h-slider-wrap" style="margin-top:8px;">
      <div class="h-label">STOP (too close)</div>
      <input type="range" class="hslider" min="20" max="300" value="120" oninput="setFollowWidthStop(this.value)">
      <span class="angle-badge" id="followStopVal">120px</span>
    </div>
  </div>

  <div class="card">
    <div style="font-size:14px;">Speed: <strong id="speedVal">120</strong></div>
    <input type="range" min="60" max="255" value="120" oninput="setSpeed(this.value)">
  </div>

  <div class="card">
    <div class="dpad">
      <div class="empty"></div>
      <button onpointerdown="mv('forward')" onpointerup="mv('mstop')" onpointercancel="mv('mstop')">&#9650;</button>
      <div class="empty"></div>
      <button onpointerdown="mv('left')" onpointerup="mv('mstop')" onpointercancel="mv('mstop')">&#9664;</button>
      <div class="empty"></div>
      <button onpointerdown="mv('right')" onpointerup="mv('mstop')" onpointercancel="mv('mstop')">&#9654;</button>
      <div class="empty"></div>
      <button onpointerdown="mv('backward')" onpointerup="mv('mstop')" onpointercancel="mv('mstop')">&#9660;</button>
      <div class="empty"></div>
    </div>
  </div>

  <div class="card">
    <div class="card-title">SAFETY MODE</div>
    <div class="modebar">
      <button class="modebtn" style="border-color:#66bb6a;" onclick="safetyToggle(true)">ENABLE</button>
      <button class="modebtn" style="border-color:#e57373;" onclick="safetyToggle(false)">DISABLE</button>
    </div>
    <div class="safety-status on" id="safetyStatus">SAFETY: ON</div>

    <div class="h-slider-wrap" style="margin-top:10px;">
      <div class="h-label">OBSTACLE</div>
      <input type="range" class="hslider" min="5" max="100" value="50" oninput="setSafetyObstacle(this.value)">
      <span class="angle-badge" id="safObsVal">50cm</span>
    </div>

    <div class="sensor-grid">
      <div class="sensor-item">F: <b id="sF">-</b></div>
      <div class="sensor-item">R: <b id="sR">-</b></div>
      <div class="sensor-item">L: <b id="sL">-</b></div>
      <div class="sensor-item">B: <b id="sB">-</b></div>
      <div class="sensor-item">Dust: <b id="sDust">-</b></div>
    </div>
  </div>

</div>

<!-- ===== ARM PAGE ===== -->
<div id="page-arm" class="page">

  <div class="estop-bar">
    <button class="estop" onclick="armStop()">&#9940; E-STOP</button>
    <button class="resume" onclick="armResume()">&#9989; RESUME</button>
  </div>

  <div class="card">
    <div class="card-title">ARM SPEED</div>
    <div class="h-slider-wrap">
      <div class="h-label">SLOW</div>
      <input type="range" class="hslider" id="armSpeed" min="5" max="80" value="10" oninput="setArmSpeed(this.value)">
      <div class="h-label">FAST</div>
    </div>
    <span class="angle-badge" id="armSpeedVal" style="margin-top:6px;">10%</span>
  </div>

  <div class="card">
    <div class="card-title">PRESETS</div>
    <div class="modebar">
      <button class="modebtn" onclick="fetch('/pose/home')">HOME</button>
      <button class="modebtn" onclick="fetch('/pose/up')">UP</button>
      <button class="modebtn" onclick="fetch('/pose/camera')">CAMERA</button>
    </div>
    <div class="modebar" style="margin-top:8px;">
      <button class="modebtn" style="border-color:#66bb6a;" onclick="fetch('/pose/pick')">PICK</button>
      <button class="modebtn" style="border-color:#e57373;" onclick="fetch('/pose/drop')">DROP</button>
    </div>
  </div>

  <div class="card">
    <div class="card-title">OBJECT TRACKING (base=L/R, elbow=U/D)</div>
    <div class="modebar">
      <button class="modebtn" style="border-color:#66bb6a;" onclick="trackToggle(true)">START</button>
      <button class="modebtn" style="border-color:#e57373;" onclick="trackToggle(false)">STOP</button>
    </div>
    <div class="modestatus" id="trackStatusText">Tracking: OFF</div>

    <div class="h-slider-wrap" style="margin-top:10px;">
      <div class="h-label">TARGET X</div>
      <input type="range" class="hslider" min="0" max="320" value="160" oninput="setTrackTargetX(this.value)">
      <span class="angle-badge" id="trackTargetXVal">160</span>
    </div>
    <div class="h-slider-wrap" style="margin-top:6px;">
      <div class="h-label">TARGET Y</div>
      <input type="range" class="hslider" min="0" max="480" value="160" oninput="setTrackTargetY(this.value)">
      <span class="angle-badge" id="trackTargetYVal">160</span>
    </div>
    <div class="h-slider-wrap" style="margin-top:6px;">
      <div class="h-label">DEADZONE</div>
      <input type="range" class="hslider" min="2" max="100" value="20" oninput="setTrackDeadzone(this.value)">
      <span class="angle-badge" id="trackDeadzoneVal">20px</span>
    </div>
    <div class="h-slider-wrap" style="margin-top:6px;">
      <div class="h-label">STEP SIZE</div>
      <input type="range" class="hslider" min="1" max="10" value="2" oninput="setTrackStep(this.value)">
      <span class="angle-badge" id="trackStepVal">2&deg;</span>
    </div>
  </div>

  <div class="card">
    <div class="card-title">GRIPPER</div>
    <div class="h-slider-wrap">
      <div class="h-label">&#9664; OPEN</div>
      <input type="range" class="hslider" id="gripper" min="-20" max="105" value="12" oninput="onSliderInput('gripper', this.value)">
      <div class="h-label">CLOSE &#9654;</div>
    </div>
    <div class="step-row">
      <button class="sbtn" onclick="stepH('gripper',-5)">-5</button>
      <button class="sbtn" onclick="stepH('gripper',-1)">-1</button>
      <span class="angle-badge" id="gripperVal">12&deg;</span>
      <button class="sbtn" onclick="stepH('gripper', 1)">+1</button>
      <button class="sbtn" onclick="stepH('gripper', 5)">+5</button>
    </div>
  </div>

  <div class="card">
    <div class="card-title">ROTATE</div>
    <div class="h-slider-wrap">
      <div class="h-label">&#9664; LEFT</div>
      <input type="range" class="hslider" id="rotate" min="0" max="180" value="65" oninput="onSliderInput('rotate', this.value)">
      <div class="h-label">RIGHT &#9654;</div>
    </div>
    <div class="step-row">
      <button class="sbtn" onclick="stepH('rotate',-5)">-5</button>
      <button class="sbtn" onclick="stepH('rotate',-1)">-1</button>
      <span class="angle-badge" id="rotateVal">65&deg;</span>
      <button class="sbtn" onclick="stepH('rotate', 1)">+1</button>
      <button class="sbtn" onclick="stepH('rotate', 5)">+5</button>
    </div>
  </div>

  <div class="card">
    <div class="card-title">SHOULDER &nbsp;|&nbsp; ELBOW &nbsp;|&nbsp; WRIST</div>
    <div class="v-row">
      <div class="v-col">
        <div class="v-col-title">SHOULDER</div>
        <div class="v-label">&#9660; BACKWARD</div>
        <input type="range" class="vslider" id="shoulder" min="-20" max="140" value="140" oninput="onSliderInput('shoulder', this.value)">
        <div class="v-label">&#9650; FORWARD</div>
        <div class="v-step-row">
          <button class="vsbtn" onclick="stepV('shoulder',-5)">-5</button>
          <button class="vsbtn" onclick="stepV('shoulder', 5)">+5</button>
        </div>
        <span class="angle-badge green" id="shoulderVal">140&deg;</span>
      </div>
      <div class="v-col">
        <div class="v-col-title">ELBOW</div>
        <div class="v-label">&#9660; FORWARD</div>
        <input type="range" class="vslider" id="elbow" min="-20" max="140" value="137" oninput="onSliderInput('elbow', this.value)">
        <div class="v-label">&#9650; BACKWARD</div>
        <div class="v-step-row">
          <button class="vsbtn" onclick="stepV('elbow',-5)">-5</button>
          <button class="vsbtn" onclick="stepV('elbow', 5)">+5</button>
        </div>
        <span class="angle-badge green" id="elbowVal">137&deg;</span>
      </div>
      <div class="v-col">
        <div class="v-col-title">WRIST</div>
        <div class="v-label">&#9660; BACKWARD</div>
        <input type="range" class="vslider" id="wrist" min="10" max="140" value="43" oninput="onSliderInput('wrist', this.value)">
        <div class="v-label">&#9650; FORWARD</div>
        <div class="v-step-row">
          <button class="vsbtn" onclick="stepV('wrist',-5)">-5</button>
          <button class="vsbtn" onclick="stepV('wrist', 5)">+5</button>
        </div>
        <span class="angle-badge green" id="wristVal">43&deg;</span>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="card-title">BASE</div>
    <div class="h-slider-wrap">
      <div class="h-label">&#9664; RIGHT</div>
      <input type="range" class="hslider" id="base" min="-20" max="180" value="0" oninput="onSliderInput('base', this.value)">
      <div class="h-label">LEFT &#9654;</div>
    </div>
    <div class="step-row">
      <button class="sbtn" onclick="stepH('base',-5)">-5</button>
      <button class="sbtn" onclick="stepH('base',-1)">-1</button>
      <span class="angle-badge" id="baseVal">0&deg;</span>
      <button class="sbtn" onclick="stepH('base', 1)">+1</button>
      <button class="sbtn" onclick="stepH('base', 5)">+5</button>
    </div>
  </div>

</div>

<script>
function showPage(p) {
  document.getElementById('page-rover').classList.toggle('active', p==='rover');
  document.getElementById('page-arm').classList.toggle('active', p==='arm');
  document.getElementById('tabRoverBtn').classList.toggle('active', p==='rover');
  document.getElementById('tabArmBtn').classList.toggle('active', p==='arm');
}

/* ===== live video ===== */


function setHuskyStatus(text, cls) {
  var el = document.getElementById('huskyStatus');
  el.textContent = text; el.className = 'video-status ' + cls;
}

function viewLive() {
  connectHusky(document.getElementById('huskyUrl').value.trim());
}

function connectHusky(url) {
  try {
    var address = new URL(url);
    if (address.protocol !== 'http:' && address.protocol !== 'https:') throw new Error();
  } catch (_) {
    setHuskyStatus('Enter the full HTTP or HTTPS camera address', 'bad');
    return;
  }
  var frame = document.getElementById('huskyFrame');
  frame.onload = function() { setHuskyStatus('Camera frame loaded', 'ok'); };
  frame.onerror = function() { setHuskyStatus('Could not load camera stream', 'bad'); };
  setHuskyStatus('Opening camera stream...', 'wait');
  frame.src = address.href;
}

function forgetWifi() {
  if (!confirm('Forget the saved WiFi network and restart into setup mode? The rover will drop off this network.')) return;
  fetch('/wifi/forget');
  setHuskyStatus('WiFi forgotten - rover is restarting into setup mode', 'wait');
}

/* ===== rover ===== */
function mv(dir) { fetch('/' + dir); }
function roverStop() { fetch('/stop'); }
function roverResume() { fetch('/resume'); }
function setSpeed(v) { document.getElementById('speedVal').textContent = v; fetch('/speed?v=' + v); }
function setMode(m) {
  fetch('/mode/' + m);
  ['manual','line','gesture','pose','semiauto','depth','follow'].forEach(function(x) {
    document.getElementById('mode' + x.charAt(0).toUpperCase() + x.slice(1) + 'Btn').classList.toggle('active', m === x);
  });
}
function setHoldTime(ms) { document.getElementById('holdVal').textContent = (ms/1000).toFixed(1) + 's'; fetch('/holdtime?v=' + ms); }
function setGestureSpeed(v)    { document.getElementById('gestureSpeedVal').textContent = v; fetch('/gesturespeed?v=' + v); }
function setGestureHoldTime(ms){ document.getElementById('gestureHoldVal').textContent = (ms/1000).toFixed(1) + 's'; fetch('/gestureholdtime?v=' + ms); }
function setFollowWidthFar(v)  { document.getElementById('followFarVal').textContent = v + 'px';  fetch('/follow/widthfar?v=' + v); }
function setFollowWidthStop(v) { document.getElementById('followStopVal').textContent = v + 'px'; fetch('/follow/widthstop?v=' + v); }
function lineStart() { fetch('/line/start'); }
function lineStop() { fetch('/line/stop'); }
/* ===== combined status poll (replaces mode/line/sensors/angles polling) ===== */
function refreshStatus() {
  fetch('/status').then(r => r.json()).then(d => {
    document.getElementById('modeStatusText').textContent = d.lineState;
    var mm = d.mode.toLowerCase();
    ['manual','line','gesture','pose','semiauto','depth','follow'].forEach(function(x) {
      document.getElementById('mode' + x.charAt(0).toUpperCase() + x.slice(1) + 'Btn').classList.toggle('active', mm === x);
    });

    document.getElementById('sF').textContent = d.front;
    document.getElementById('sR').textContent = d.right;
    document.getElementById('sL').textContent = d.left;
    document.getElementById('sB').textContent = d.rear;
    document.getElementById('sDust').textContent = d.dust;
    var el = document.getElementById('safetyStatus');
    var text = 'SAFETY: ' + d.safety;
    if (d.safety === 'ON' && d.blockReason) text += ' - ' + d.blockReason;
    el.textContent = text;
    el.className = 'safety-status ' + (d.safety === 'ON' ? 'on' : 'off');

    ['base','shoulder','elbow','wrist','rotate','gripper'].forEach(function(n) {
      if (document.activeElement.id !== n) {
        document.getElementById(n).value = d[n];
        document.getElementById(n + 'Val').innerHTML = d[n] + '&deg;';
      }
    });
  });
}
setInterval(refreshStatus, 500);

/* ===== safety ===== */
function safetyToggle(on) { fetch(on ? '/safety/on' : '/safety/off'); }
function setSafetyObstacle(v) { document.getElementById('safObsVal').textContent = v + 'cm'; fetch('/safety/obstacle?v=' + v); }

/* ===== arm ===== */
var debounceTimers = {};
function onSliderInput(name, value) {
  document.getElementById(name + 'Val').innerHTML = value + '&deg;';
  clearTimeout(debounceTimers[name]);
  debounceTimers[name] = setTimeout(function() { sendServo(name, value); }, 60);
}
function sendServo(name, value) { fetch('/servo?name=' + name + '&value=' + parseInt(value)); }
function stepH(name, step) {
  var el = document.getElementById(name);
  var val = Math.max(parseInt(el.min), Math.min(parseInt(el.max), parseInt(el.value) + step));
  el.value = val;
  document.getElementById(name + 'Val').innerHTML = val + '&deg;';
  sendServo(name, val);
}
function stepV(name, step) { stepH(name, step); }
function armStop() { fetch('/arm/stop'); }
function armResume() { fetch('/arm/resume'); }
function setArmSpeed(v) { document.getElementById('armSpeedVal').textContent = v + '%'; fetch('/armspeed?v=' + v); }

/* ===== object tracking (pan/tilt follow) ===== */
function trackToggle(on) { fetch(on ? '/track/start' : '/track/stop'); }
function setTrackTargetX(v) { document.getElementById('trackTargetXVal').textContent = v; fetch('/track/targetx?v=' + v); }
function setTrackTargetY(v) { document.getElementById('trackTargetYVal').textContent = v; fetch('/track/targety?v=' + v); }
function setTrackDeadzone(v) { document.getElementById('trackDeadzoneVal').textContent = v + 'px'; fetch('/track/deadzone?v=' + v); }
function setTrackStep(v) { document.getElementById('trackStepVal').innerHTML = v + '&deg;'; fetch('/track/step?v=' + v); }
function refreshTrack() {
  fetch('/track/status').then(r => r.json()).then(d => {
    var el = document.getElementById('trackStatusText');
    if (!d.active) { el.textContent = 'Tracking: OFF'; return; }
    el.textContent = d.found ? ('Tracking: ' + d.state + ' (X=' + d.x + ' Y=' + d.y + ')') : 'Tracking: no object seen';
  });
}
setInterval(refreshTrack, 400);
</script>
</body>
</html>
)=====";
  server.send(200, "text/html", page);
}

// =====================================================
// ===============  SETTINGS PERSISTENCE  ================
// =====================================================
void loadSettings() {
  prefs.begin("rover", true);  // read-only
  armSpeedPercent    = prefs.getFloat("armSpeed", armSpeedPercent);
  holdDurationMs     = prefs.getULong("holdMs", holdDurationMs);
  gestureSpeed       = prefs.getInt("gestSpeed", gestureSpeed);
  gestureHoldDurationMs = prefs.getULong("gestHoldMs", gestureHoldDurationMs);
  followTagWidthStop = prefs.getInt("followStop", followTagWidthStop);
  followTagWidthFar  = prefs.getInt("followFar", followTagWidthFar);
  trackTargetX       = prefs.getInt("trackX", trackTargetX);
  trackTargetY       = prefs.getInt("trackY", trackTargetY);
  trackDeadzonePx    = prefs.getInt("trackDead", trackDeadzonePx);
  trackStepDeg       = prefs.getInt("trackStep", trackStepDeg);
  motorSpeed         = prefs.getInt("motorSpeed", motorSpeed);
  safetyModeOn       = prefs.getBool("safetyOn", safetyModeOn);
  safetyObstacleCM   = prefs.getInt("safeObsCM", safetyObstacleCM);
  prefs.end();
  Serial.println("Settings loaded from flash.");
}

void saveSettings() {
  prefs.begin("rover", false);  // read-write
  prefs.putFloat("armSpeed", armSpeedPercent);
  prefs.putULong("holdMs", holdDurationMs);
  prefs.putInt("gestSpeed", gestureSpeed);
  prefs.putULong("gestHoldMs", gestureHoldDurationMs);
  prefs.putInt("followStop", followTagWidthStop);
  prefs.putInt("followFar", followTagWidthFar);
  prefs.putInt("trackX", trackTargetX);
  prefs.putInt("trackY", trackTargetY);
  prefs.putInt("trackDead", trackDeadzonePx);
  prefs.putInt("trackStep", trackStepDeg);
  prefs.putInt("motorSpeed", motorSpeed);
  prefs.putBool("safetyOn", safetyModeOn);
  prefs.putInt("safeObsCM", safetyObstacleCM);
  prefs.end();
  Serial.println("Settings saved to flash.");
}

// =====================================================
// =====================  SETUP  ========================
// =====================================================
void setup() {
  Serial.begin(115200);
  loadSettings();  // restore dashboard-tuned values before anything uses them

  // Motors
  ledcAttach(DRIVER1_RPWM, 1000, 8);
  ledcAttach(DRIVER1_LPWM, 1000, 8);
  ledcAttach(DRIVER2_RPWM, 1000, 8);
  ledcAttach(DRIVER2_LPWM, 1000, 8);
  stopMotors();

  // Dust sensor pins
  pinMode(DUST_LED_PIN, OUTPUT);
  pinMode(DUST_ANALOG_PIN, INPUT);
  digitalWrite(DUST_LED_PIN, HIGH);  // active-LOW, off by default

  // I2C + displays + arm PWM
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  lcdSensors.init(); lcdSensors.backlight(); lcdSensors.clear();
  lcdStatus.init();  lcdStatus.backlight();  lcdStatus.clear();
  lcdStatus.print("Booting...");

  pwm.begin();
  pwm.setPWMFreq(50);
  delay(100);
  applyPoseInstant(homePose);

  // Sensor defaults
  sensorData.front = sensorData.right = sensorData.left = sensorData.rear = 0;
  sensorData.temperature = SIM_TEMP_CENTER;
  sensorData.humidity = SIM_HUMIDITY_CENTER;
  sensorData.dust = 0;
  sensorData.objectDetected = false;

  // WiFi: try the last saved network. If that fails, open the "MarsRover-Setup"
  // setup hotspot — joining it auto-opens a page (captive portal) to pick
  // a nearby network and enter its password, which WiFiManager then saves
  // on the ESP32 for every future boot. No credentials are hardcoded.
  Serial.println("WiFi: connecting to saved network...");
  lcdStatus.setCursor(0, 1); lcdStatus.print("WiFi: connecting");
  wm.setConnectTimeout(WIFI_CONNECT_TIMEOUT_S);        // give up on the saved network quickly...
  wm.setConfigPortalTimeout(WIFI_CONFIG_PORTAL_TIMEOUT_S);  // ...then wait this long in the setup hotspot
  bool wifiOk = wm.autoConnect(setupApSsid, setupApPassword);

  if (wifiOk) {
    Serial.print("Connected. Rover IP: "); Serial.println(WiFi.localIP());
    lcdStatus.setCursor(0, 1); lcdStatus.print(WiFi.localIP().toString() + "        ");
  } else {
    // Config portal timed out with nobody completing setup — reboot and
    // try again rather than sitting with no network at all.
    Serial.println("WiFi setup timed out - rebooting to retry.");
    lcdStatus.setCursor(0, 1); lcdStatus.print("WiFi setup timeout");
    delay(2000);
    ESP.restart();
  }

  // HuskyLens — non-blocking: try briefly, then move on regardless so
  // WiFi/server/manual-drive/arm/sensors all work even if it's absent.
  // loop() periodically rechecks and connects automatically once available.
  HuskySerial.begin(HUSKY_BAUD, SERIAL_8N1, HUSKY_RX_PIN, HUSKY_TX_PIN);
  huskyConnected = false;
  for (int i = 0; i < 10 && !huskyConnected; i++) {
    huskyConnected = huskylens.begin(HuskySerial);
    if (!huskyConnected) { Serial.println("HuskyLens not detected, retrying..."); delay(150); }
  }
  Serial.println(huskyConnected ? "HuskyLens connected." : "HuskyLens not found - continuing without it.");
  setRoverMode(MODE_MANUAL);

  // Routes: page
  server.on("/", handleRoot);

  // Routes: rover
  server.on("/forward", handleForward);
  server.on("/backward", handleBackward);
  server.on("/left", handleLeft);
  server.on("/right", handleRight);
  server.on("/mstop", handleMStop);
  server.on("/stop", handleRoverStop);
  server.on("/resume", handleRoverResume);
  server.on("/wifi/forget", handleWifiForget);
  server.on("/speed", handleSpeed);
  server.on("/mode/manual", handleModeManual);
  server.on("/mode/line", handleModeLine);
  server.on("/mode/gesture", handleModeGesture);
  server.on("/mode/pose", handleModePose);
  server.on("/mode/semiauto", handleModeSemiAuto);
  server.on("/mode/depth", handleModeDepth);
  server.on("/mode/follow", handleModeFollow);
  server.on("/follow/widthstop", handleFollowWidthStop);
  server.on("/follow/widthfar", handleFollowWidthFar);
  server.on("/holdtime", handleHoldTime);
  server.on("/gesturespeed", handleGestureSpeed);
  server.on("/gestureholdtime", handleGestureHoldTime);
  server.on("/mode/status", handleModeStatus);
  server.on("/line/start", handleLineStart);
  server.on("/line/stop", handleLineStop);
  server.on("/line/status", []() { server.send(200, "text/plain", lineStateText); });
  server.on("/track/start", handleTrackStart);
  server.on("/track/stop", handleTrackStop);
  server.on("/track/status", handleTrackStatus);
  server.on("/track/targetx", handleTrackTargetX);
  server.on("/track/targety", handleTrackTargetY);
  server.on("/track/deadzone", handleTrackDeadzone);
  server.on("/track/step", handleTrackStep);

  // Routes: safety + sensors
  server.on("/safety/on", handleSafetyOn);
  server.on("/safety/off", handleSafetyOff);
  server.on("/safety/status", handleSafetyStatus);
  server.on("/safety/obstacle", handleSafetyObstacle);
  server.on("/sensors", handleSensorsJson);
  server.on("/status", handleStatusJson);

  // Routes: arm
  server.on("/servo", handleServo);
  server.on("/angles", handleAngles);
  server.on("/arm/stop", handleArmStop);
  server.on("/arm/resume", handleArmResume);
  server.on("/armspeed", handleArmSpeed);
  server.on("/pose/home", handlePoseHome);
  server.on("/pose/up", handlePoseUp);
  server.on("/pose/camera", handlePoseCamera);
  server.on("/pose/pick", handlePosePick);
  server.on("/pose/drop", handlePoseDrop);

  server.begin();
  lcdStatus.clear();
  lcdSensors.clear();
  Serial.println("Server started.");
}

// =====================================================
// ======================  LOOP  ========================
// =====================================================
void loop() {
  server.handleClient();
  updateServos();
  updateArmSequence();

  unsigned long now = millis();

  if (now - lastUltrasonicUpdate >= ULTRASONIC_INTERVAL_MS) {
    lastUltrasonicUpdate = now;
    readUltrasonicStep();
  }
  if (now - lastDHTUpdate >= DHT_INTERVAL_MS) { lastDHTUpdate = now; readDHT(); }
  if (now - lastDustUpdate >= DUST_INTERVAL_MS) { lastDustUpdate = now; readDust(); }
  if (now - lastLcdSensorsUpdate >= LCD_SENSORS_INTERVAL_MS) { lastLcdSensorsUpdate = now; updateLcdSensors(); }
  if (now - lastLcdStatusUpdate >= LCD_STATUS_INTERVAL_MS) { lastLcdStatusUpdate = now; updateLcdStatus(); }
  if (now - lastSerialUpdate >= SERIAL_INTERVAL_MS) { lastSerialUpdate = now; printSerialDebug(); }

  if (!huskyConnected && now - lastHuskyRecheck >= HUSKY_RECHECK_INTERVAL_MS) {
    lastHuskyRecheck = now;
    if (huskylens.begin(HuskySerial)) {
      huskyConnected = true;
      prevHuskyMode = MODE_MANUAL;  // force ensureAlgorithm to re-sync next mode switch
      Serial.println("HuskyLens connected.");
    }
  }

  if (trackingActive) runObjectTracking();

  if (settingsDirty && now - lastSettingsChange >= SETTINGS_SAVE_DEBOUNCE_MS) {
    saveSettings();
    settingsDirty = false;
  }

  if (currentMode == MODE_LINE) runLineFollow();
  else if (currentMode == MODE_GESTURE) runGestureControl();
  else if (currentMode == MODE_POSE) runPoseControl();
  else if (currentMode == MODE_SEMI_AUTO) runSemiAuto();
  else if (currentMode == MODE_DEPTH) stopMotors();  // viewing-only mode, stay parked
  else if (currentMode == MODE_FOLLOW) runFollow();
}
