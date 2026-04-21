#include <AccelStepper.h>
#include <Servo.h>

// =====================================================
// UART
// Serial  = debug USB
// Serial1 = giao tiep voi CoppeliaSim
// Mega: TX1=18, RX1=19
// =====================================================
#define CTRL_SERIAL  Serial1
#define DEBUG_SERIAL Serial

// =====================================================
// STEP PINS
// =====================================================
#define J1_STEP 8
#define J1_DIR  10
#define J1_EN   9

#define J2_STEP 4
#define J2_DIR  5
#define J2_EN   3

// =====================================================
// SERVO PINS
// Doi lai neu ban dang cam pin khac
// =====================================================
#define J3_SERVO_PIN 17
#define J4_SERVO_PIN 14

// =====================================================
// OBJECTS
// =====================================================
AccelStepper stepper1(AccelStepper::DRIVER, J1_STEP, J1_DIR);
AccelStepper stepper2(AccelStepper::DRIVER, J2_STEP, J2_DIR);
Servo servo3;
Servo servo4;

// =====================================================
// STEPPER CONFIG
// Chinh theo thuc te cua ban
// =====================================================
const float STEPS_PER_DEG_J1 = 62.222222f;
const float STEPS_PER_DEG_J2 = 93.333334f;

int J1_SIGN = 1;
int J2_SIGN = 1;

const float J1_MIN_DEG = -180.0f;
const float J1_MAX_DEG =  180.0f;
const float J2_MIN_DEG =  -90.0f;
const float J2_MAX_DEG =   90.0f;

float J1_MAX_SPEED = 5000.0f;
float J1_ACCEL     = 2500.0f;
float J2_MAX_SPEED = 5000.0f;
float J2_ACCEL     = 2500.0f;
float TARGET_ALPHA = 0.50f;

const unsigned long SIGNAL_TIMEOUT_MS = 300;
const unsigned long IDLE_HOLD_OFF_MS  = 1200;

// =====================================================
// SERVO CONFIG
// J3: home = 180, lam viec theo chieu giam tu 180 xuong
// J4: tam thoi cho phep goc thong thuong, ban co the siet lai sau
// =====================================================
const float J3_HOME_DEG = 180.0f;
const float J3_MIN_DEG  = 0.0f;   // DOI THEO CO KHI THUC TE
const float J3_MAX_DEG  = 180.0f;

const float J4_HOME_DEG = 80.0f;
const float J4_MIN_DEG  = 80.0f;
const float J4_MAX_DEG  = 180.0f;

const unsigned long SERVO_UPDATE_MS = 20; // 50Hz logic update
const float SERVO_DEADBAND_DEG = 0.6f;
const float SERVO_KP = 0.22f;             // goc sai so lon -> nhich nhanh hon
const float SERVO_MIN_STEP_DEG = 0.6f;
const float SERVO_MAX_STEP_DEG = 3.0f;

// =====================================================
// STATE
// =====================================================
String rxBuffer = "";
const size_t RX_MAX_LEN = 128;

bool trackingActive = false;
bool driversEnabled = true;
unsigned long lastTrackMs = 0;
unsigned long lastMotionMs = 0;
unsigned long lastServoUpdateMs = 0;

float targetDegJ1 = 0.0f;
float targetDegJ2 = 0.0f;
float filteredDegJ1 = 0.0f;
float filteredDegJ2 = 0.0f;
long targetStepJ1 = 0;
long targetStepJ2 = 0;

bool servoStreamingActive = false;
float targetServo3Deg = J3_HOME_DEG;
float targetServo4Deg = J4_HOME_DEG;
float currentServo3Deg = J3_HOME_DEG;
float currentServo4Deg = J4_HOME_DEG;
float lastWrittenServo3Deg = J3_HOME_DEG;
float lastWrittenServo4Deg = J4_HOME_DEG;

// =====================================================
// HELPERS
// =====================================================
float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

long degToStepsJ1(float deg) { return lround(deg * STEPS_PER_DEG_J1); }
long degToStepsJ2(float deg) { return lround(deg * STEPS_PER_DEG_J2); }

void dbg(const String& s) { DEBUG_SERIAL.println(s); }
void ctrl(const String& s) { CTRL_SERIAL.println(s); }

void setDrivers(bool en) {
  driversEnabled = en;
  digitalWrite(J1_EN, en ? LOW : HIGH);
  digitalWrite(J2_EN, en ? LOW : HIGH);
}

void sendReady()    { ctrl("READY");    dbg("[CTRL] READY"); }
void sendTracking() { ctrl("TRACKING"); dbg("[CTRL] TRACKING"); }
void sendServoTracking() { ctrl("SERVOING"); dbg("[CTRL] SERVOING"); }
void sendStopped()  { ctrl("STOPPED");  dbg("[CTRL] STOPPED"); }

void applyTargetsToSteppers() {
  stepper1.moveTo(targetStepJ1);
  stepper2.moveTo(targetStepJ2);
}

void updateFilteredTarget(float j1Deg, float j2Deg) {
  if (!trackingActive) {
    filteredDegJ1 = j1Deg;
    filteredDegJ2 = j2Deg;
  } else {
    filteredDegJ1 = filteredDegJ1 + TARGET_ALPHA * (j1Deg - filteredDegJ1);
    filteredDegJ2 = filteredDegJ2 + TARGET_ALPHA * (j2Deg - filteredDegJ2);
  }

  targetStepJ1 = J1_SIGN * degToStepsJ1(filteredDegJ1);
  targetStepJ2 = J2_SIGN * degToStepsJ2(filteredDegJ2);
  applyTargetsToSteppers();
}

void stopTracking(bool notify = true) {
  trackingActive = false;
  servoStreamingActive = false;

  long cur1 = stepper1.currentPosition();
  long cur2 = stepper2.currentPosition();
  stepper1.moveTo(cur1);
  stepper2.moveTo(cur2);
  targetStepJ1 = cur1;
  targetStepJ2 = cur2;

  targetServo3Deg = currentServo3Deg;
  targetServo4Deg = currentServo4Deg;

  if (notify) sendStopped();
  sendReady();
}

bool parseTrackPacket(const String& s, float& j1, float& j2) {
  if (!s.startsWith("<TRACK,") || !s.endsWith(">")) return false;
  String body = s.substring(1, s.length() - 1);
  int p1 = body.indexOf(',');
  int p2 = body.indexOf(',', p1 + 1);
  if (p1 < 0 || p2 < 0) return false;
  if (body.substring(0, p1) != "TRACK") return false;
  j1 = body.substring(p1 + 1, p2).toFloat();
  j2 = body.substring(p2 + 1).toFloat();
  return true;
}

bool parseServoPacket(const String& s, float& j3, float& j4) {
  if (!s.startsWith("<SERVO,") || !s.endsWith(">")) return false;
  String body = s.substring(1, s.length() - 1);
  int p1 = body.indexOf(',');
  int p2 = body.indexOf(',', p1 + 1);
  if (p1 < 0 || p2 < 0) return false;
  if (body.substring(0, p1) != "SERVO") return false;
  j3 = body.substring(p1 + 1, p2).toFloat();
  j4 = body.substring(p2 + 1).toFloat();
  return true;
}

float servoStepFromError(float errAbs) {
  float step = errAbs * SERVO_KP;
  step = clampf(step, SERVO_MIN_STEP_DEG, SERVO_MAX_STEP_DEG);
  return step;
}

void writeServoIfChanged(Servo& sv, float deg, float& lastWritten) {
  float d = clampf(deg, 0.0f, 180.0f);
  if (fabs(d - lastWritten) >= 0.25f) {
    sv.write((int)lround(d));
    lastWritten = d;
  }
}

void serviceServos() {
  unsigned long now = millis();
  if (now - lastServoUpdateMs < SERVO_UPDATE_MS) return;
  lastServoUpdateMs = now;

  // -------- J3 --------
  targetServo3Deg = clampf(targetServo3Deg, J3_MIN_DEG, J3_MAX_DEG);
  float err3 = targetServo3Deg - currentServo3Deg;
  if (fabs(err3) <= SERVO_DEADBAND_DEG) {
    currentServo3Deg = targetServo3Deg;
  } else {
    float step3 = servoStepFromError(fabs(err3));
    if (err3 > 0) currentServo3Deg += step3;
    else          currentServo3Deg -= step3;
    currentServo3Deg = clampf(currentServo3Deg, J3_MIN_DEG, J3_MAX_DEG);
  }

  // -------- J4 --------
  targetServo4Deg = clampf(targetServo4Deg, J4_MIN_DEG, J4_MAX_DEG);
  float err4 = targetServo4Deg - currentServo4Deg;
  if (fabs(err4) <= SERVO_DEADBAND_DEG) {
    currentServo4Deg = targetServo4Deg;
  } else {
    float step4 = servoStepFromError(fabs(err4));
    if (err4 > 0) currentServo4Deg += step4;
    else          currentServo4Deg -= step4;
    currentServo4Deg = clampf(currentServo4Deg, J4_MIN_DEG, J4_MAX_DEG);
  }

  writeServoIfChanged(servo3, currentServo3Deg, lastWrittenServo3Deg);
  writeServoIfChanged(servo4, currentServo4Deg, lastWrittenServo4Deg);
}

void handleCommand(String s) {
  s.trim();
  if (s.length() == 0) return;

  dbg("[RX] " + s);

  if (s == "<HELLO>") {
    sendReady();
    return;
  }
  if (s == "<STOP>") {
    stopTracking(true);
    return;
  }

  float j1, j2;
  if (parseTrackPacket(s, j1, j2)) {
    j1 = clampf(j1, J1_MIN_DEG, J1_MAX_DEG);
    j2 = clampf(j2, J2_MIN_DEG, J2_MAX_DEG);

    if (!driversEnabled) setDrivers(true);

    targetDegJ1 = j1;
    targetDegJ2 = j2;
    updateFilteredTarget(targetDegJ1, targetDegJ2);

    lastTrackMs = millis();
    lastMotionMs = millis();

    if (!trackingActive) {
      trackingActive = true;
      sendTracking();
    }
    return;
  }

  float j3, j4;
  if (parseServoPacket(s, j3, j4)) {
    // J3 bi rang buoc co khi: home = 180 va mien lam viec chi nam trong [J3_MIN, 180]
    targetServo3Deg = clampf(j3, J3_MIN_DEG, J3_MAX_DEG);
    targetServo4Deg = clampf(j4, J4_MIN_DEG, J4_MAX_DEG);
    servoStreamingActive = true;
    sendServoTracking();
    return;
  }

  dbg("[ERR] Unknown cmd");
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  DEBUG_SERIAL.begin(115200);
  CTRL_SERIAL.begin(115200);

  pinMode(J1_EN, OUTPUT);
  pinMode(J2_EN, OUTPUT);
  setDrivers(true);

  stepper1.setMaxSpeed(J1_MAX_SPEED);
  stepper1.setAcceleration(J1_ACCEL);
  stepper2.setMaxSpeed(J2_MAX_SPEED);
  stepper2.setAcceleration(J2_ACCEL);

  filteredDegJ1 = 0.0f;
  filteredDegJ2 = 0.0f;
  targetStepJ1 = 0;
  targetStepJ2 = 0;
  stepper1.setCurrentPosition(0);
  stepper2.setCurrentPosition(0);
  applyTargetsToSteppers();

  servo3.attach(J3_SERVO_PIN);
  servo4.attach(J4_SERVO_PIN);
  servo3.write((int)lround(J3_HOME_DEG));
  servo4.write((int)lround(J4_HOME_DEG));

  currentServo3Deg = targetServo3Deg = lastWrittenServo3Deg = J3_HOME_DEG;
  currentServo4Deg = targetServo4Deg = lastWrittenServo4Deg = J4_HOME_DEG;

  dbg("[BOOT] TRACK + SERVO Arduino ready");
  dbg("[BOOT] J3 home=180, work range only downward from 180");
  sendReady();
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  while (CTRL_SERIAL.available()) {
    char c = (char)CTRL_SERIAL.read();
    if (c == '\n' || c == '\r') {
      if (rxBuffer.length() > 0) {
        handleCommand(rxBuffer);
        rxBuffer = "";
      }
    } else {
      rxBuffer += c;
      if (rxBuffer.length() > RX_MAX_LEN) {
        dbg("[ERR] RX overflow");
        rxBuffer = "";
      }
    }
  }

  stepper1.run();
  stepper2.run();
  serviceServos();

  unsigned long now = millis();
  if (trackingActive && (now - lastTrackMs > SIGNAL_TIMEOUT_MS)) {
    trackingActive = false;
    sendReady();
  }

  bool movingNow = (stepper1.distanceToGo() != 0 || stepper2.distanceToGo() != 0);
  if (movingNow) lastMotionMs = now;

  if (driversEnabled && !movingNow && (now - lastMotionMs > IDLE_HOLD_OFF_MS)) {
    setDrivers(false);
  }
}
