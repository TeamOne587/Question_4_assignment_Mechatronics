#include <Servo.h>
#include <LiquidCrystal.h>

// =======================
// Pin Definitions
// =======================
#define RS     2
#define E      3
#define D4     4
#define D5     5
#define D6     6
#define D7     7
// RW is tied to GND physically (no pin define)

#define SERVO  11

#define TRIG2  10
#define ECHO2  9

#define TRIG1  13
#define ECHO1  12

#define POT    A0

// Parallel 16x2 LCD (4-bit, RW->GND)
LiquidCrystal lcd(RS, E, D4, D5, D6, D7);

// =======================
// Behavior Parameters
// =======================
// Servo travel
const int SERVO_MIN_DEG = 0;
const int SERVO_MAX_DEG = 120;

// Faster stepping (feel free to tweak)
const int SERVO_STEP_DEG = 4;              // degrees per step (try 4–6 if you want even faster)
const unsigned long SERVO_STEP_MS = 8;     // ms between steps (try 5–10)

// Keep "Open"/"Closed" status on LCD for 2 seconds
const unsigned long STATUS_HOLD_MS = 2000;

// Pot maps to a distance threshold (cm)
const int THRESH_MIN_CM = 5;
const int THRESH_MAX_CM = 200;
const int HYST_CM = 4; // hysteresis to reduce chatter near threshold

// "Past the distance" interpretation:
// true  => trigger when object is CLOSER than/equal to threshold
// false => trigger when object is FARTHER than/equal to threshold
const bool TRIGGER_WHEN_CLOSER = true;

// Sensor sampling cadence (throttled to keep servo smooth)
const unsigned long SENSE_PERIOD_IDLE   = 60;   // ms (when CLOSED or OPEN)
const unsigned long SENSE_PERIOD_MOVING = 100;  // ms (when OPENING/CLOSING)

// Cross-talk spacing between the two sensors when polled together
const unsigned long CROSSTALK_GAP_MS = 12;

// =======================
// Globals
// =======================
Servo gateServo;

enum GateState { CLOSED, OPENING, OPEN, CLOSING };
GateState state = CLOSED;

int servoAngle = SERVO_MIN_DEG;
unsigned long lastStepMillis = 0;
unsigned long statusSinceMillis = 0;

unsigned long lastSenseMs = 0;
long gD1 = -1;  // cached distance for sensor 1 (TRIG1/ECHO1)
long gD2 = -1;  // cached distance for sensor 2 (TRIG2/ECHO2)

// ---------- Helpers ----------
long singlePulseToCM(int trigPin, int echoPin) {
  // Send 10us pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Echo with ~30ms timeout (~5m)
  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);
  if (duration == 0) return -1;  // timeout/no echo

  // Convert to cm (~58 us per cm round-trip)
  return (long)(duration / 58);
}

long readDistanceCM_median(int trigPin, int echoPin) {
  // Median-of-3 for robustness (used when idle)
  long a = singlePulseToCM(trigPin, echoPin);
  delay(5);
  long b = singlePulseToCM(trigPin, echoPin);
  delay(5);
  long c = singlePulseToCM(trigPin, echoPin);

  const long BIG = 1000000000L; // treat invalid as very large
  if (a < 0) a = BIG;
  if (b < 0) b = BIG;
  if (c < 0) c = BIG;

  if (a > b) { long t=a; a=b; b=t; }
  if (b > c) { long t=b; b=c; c=t; }
  if (a > b) { long t=a; a=b; b=t; }

  if (b == BIG) return -1;  // all invalid
  return b;
}

inline long readDistanceCM_single(int trigPin, int echoPin) {
  // Single read (faster, used while moving)
  return singlePulseToCM(trigPin, echoPin);
}

bool isTriggered(long distCm, int thresholdCm, bool closerLogic) {
  if (distCm < 0) return false; // invalid reading doesn't trigger
  if (closerLogic) {
    int edge = thresholdCm - HYST_CM;
    if (edge < 0) edge = 0;
    return distCm <= edge; // closer than/equal threshold (with hysteresis)
  } else {
    return distCm >= (thresholdCm + HYST_CM); // farther than/equal threshold
  }
}

// Returns true when target reached
bool stepServoTowards(int targetDeg) {
  unsigned long now = millis();
  if (now - lastStepMillis < SERVO_STEP_MS) return false;
  lastStepMillis = now;

  if (servoAngle < targetDeg) {
    int next = servoAngle + SERVO_STEP_DEG;
    if (next > targetDeg) next = targetDeg;
    servoAngle = next;
    gateServo.write(servoAngle);
  } else if (servoAngle > targetDeg) {
    int next = servoAngle - SERVO_STEP_DEG;
    if (next < targetDeg) next = targetDeg;
    servoAngle = next;
    gateServo.write(servoAngle);
  }
  return (servoAngle == targetDeg);
}

int numDigits(long v) {
  if (v < 0) return 2; // "--"
  int d = 1;
  while (v >= 10) { v /= 10; d++; }
  return d;
}

void padToEndOfRow(int usedChars) {
  for (int i = usedChars; i < 16; ++i) lcd.print(' ');
}

void setup() {
  pinMode(TRIG1, OUTPUT); digitalWrite(TRIG1, LOW);
  pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT); digitalWrite(TRIG2, LOW);
  pinMode(ECHO2, INPUT);

  gateServo.attach(SERVO);
  gateServo.write(SERVO_MIN_DEG); // start closed

  lcd.begin(16, 2);
  lcd.clear();
  lcd.setCursor(0,0); lcd.print("Gate Ctrl Init");
  lcd.setCursor(0,1); lcd.print("Ready");
  delay(400);

  state = CLOSED;
  servoAngle = SERVO_MIN_DEG;
  statusSinceMillis = millis();
  lastSenseMs = 0; // force first read immediately
}

void loop() {
  unsigned long now = millis();

  // 1) Threshold from potentiometer
  int potRaw = analogRead(POT); // 0..1023
  int thresholdCm = map(potRaw, 0, 1023, THRESH_MIN_CM, THRESH_MAX_CM);

  // 2) Read sensors (throttled; single vs median depending on motion)
  bool moving = (state == OPENING) || (state == CLOSING);
  unsigned long sensePeriod = moving ? SENSE_PERIOD_MOVING : SENSE_PERIOD_IDLE;

  if (now - lastSenseMs >= sensePeriod) {
    if (moving) {
      gD1 = readDistanceCM_single(TRIG1, ECHO1);
      delay(CROSSTALK_GAP_MS);
      gD2 = readDistanceCM_single(TRIG2, ECHO2);
    } else {
      gD1 = readDistanceCM_median(TRIG1, ECHO1);
      delay(CROSSTALK_GAP_MS);
      gD2 = readDistanceCM_median(TRIG2, ECHO2);
    }
    lastSenseMs = now;
  }

  // 3) Evaluate triggers
  bool trigOpen  = isTriggered(gD1, thresholdCm, TRIGGER_WHEN_CLOSER);
  bool trigClose = isTriggered(gD2, thresholdCm, TRIGGER_WHEN_CLOSER);

  // 4) State machine
  switch (state) {
    case CLOSED:
      // After showing "Closed" for 2s, allow opening
      if (trigOpen && (now - statusSinceMillis >= STATUS_HOLD_MS)) {
        state = OPENING;
      }
      break;

    case OPENING:
      if (stepServoTowards(SERVO_MAX_DEG)) {
        state = OPEN;
        statusSinceMillis = now; // start 2s open hold
      }
      break;

    case OPEN:
      // After 2s "Open" hold, allow closing
      if (trigClose && (now - statusSinceMillis >= STATUS_HOLD_MS)) {
        state = CLOSING;
      }
      break;

    case CLOSING:
      if (stepServoTowards(SERVO_MIN_DEG)) {
        state = CLOSED;
        statusSinceMillis = now; // start 2s closed hold
      }
      break;
  }

  // Keep stepping during motion (non-blocking)
  if (state == OPENING) stepServoTowards(SERVO_MAX_DEG);
  if (state == CLOSING) stepServoTowards(SERVO_MIN_DEG);

  // 5) LCD update (16x2 compact view)
  // Row 0: Threshold & D1
  lcd.setCursor(0,0);
  lcd.print("T:");
  lcd.print(thresholdCm);
  lcd.print(" D1:");
  if (gD1 < 0) lcd.print("--");
  else {
    long v = (gD1 > 999) ? 999 : gD1;
    lcd.print(v);
  }
  {
    int used = 2 + numDigits(thresholdCm) + 4 + ((gD1 < 0) ? 2 : numDigits(gD1 > 999 ? 999 : gD1));
    padToEndOfRow(used);
  }

  // Row 1: D2 & Status
  lcd.setCursor(0,1);
  lcd.print("D2:");
  if (gD2 < 0) lcd.print("--");
  else {
    long v = (gD2 > 999) ? 999 : gD2;
    lcd.print(v);
  }
  lcd.print(' ');

  const char* statusTxt = "";
  switch (state) {
    case CLOSED:  statusTxt = "Closed";  break;
    case OPENING: statusTxt = "Opening"; break;
    case OPEN:    statusTxt = "Open";    break;
    case CLOSING: statusTxt = "Closing"; break;
  }
  // Print status and pad to end of line
  int statusLen = 0; while (statusTxt[statusLen] != '\0') statusLen++;
  lcd.print(statusTxt);
  {
    int used = 3 + ((gD2 < 0) ? 2 : numDigits(gD2 > 999 ? 999 : gD2)) + 1 + statusLen;
    padToEndOfRow(used);
  }

  // No blocking delay at loop end — keeps stepping fast
}