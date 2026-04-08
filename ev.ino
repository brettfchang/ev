// Combined Teensy Robot Tour Sketch
// Merges reference.txt wiring/API with robot_working's cascaded PID control
// Teensy + BNO085 (Adafruit) + TB6612FNG motor driver
//
// Control: Cascaded PID (position -> velocity -> adaptive feedforward)
// API: f(mm), b(mm), l(deg), r(deg), w(), a(), wa(), pickup(), drop(), wr(deg), wl(deg)

#include <Adafruit_BNO08x.h>
#include <SPI.h>

// ============== PIN DEFINITIONS (reference.txt wiring) ==============

// BNO085 SPI
#define BNO085_CS  10  // (ORANGE)
#define BNO085_INT 15  // (GRAY)
#define BNO085_RST 16  // (ORANGE)
#define BNO085_PS0 17  // (PURPLE)
#define BNO085_PS1 18  // (GRAY)
// SDA/MISO=12(WHITE), DI/MOSI=11(GREEN), SCK=13(YELLOW)
// BNO085 header: VIN(ORANGE), GND(RED), SCL(YELLOW), SDA(WHITE), INT(GRAY)

// Encoders
#define REA 7   // Right encoder A (GRAY)
#define REB 6   // Right encoder B (ORANGE)
#define LEA 9   // Left encoder A (WHITE)
#define LEB 8   // Left encoder B (BROWN)

// Right Motor
#define IN1  1  // AI2 (YELLOW)
#define IN2  2  // AI1 (ORANGE)
#define PWMR 0  // PWMA (BROWN)

// Left Motor
#define IN3  4  // BI2 (YELLOW)
#define IN4  3  // BI1 (YELLOW)
#define PWML 5  // PWMB (PURPLE)

// Extra
#define STBY 14 // Standby (PURPLE)
#define BTN  22 // Button (BLUE)

// ============== PHYSICAL CONSTANTS (reference.txt robot) ==============

const float WHEEL_DIAMETER_MM = 98.425;
const int   ENCODER_CPR = 1440;          // Measured counts per wheel revolution
const float WHEEL_BASE_MM = 167.68;      // Distance between wheels
const float MM_PER_COUNT = (PI * WHEEL_DIAMETER_MM) / (float)ENCODER_CPR;

// ============== CONTROL CONSTANTS (from robot_working, adapted) ==============

// ============== CURVE PATH PARAMETERS ==============
// The path is a smooth trapezoid: flat → arc → diagonal → arc → flat top → arc → diagonal → arc → flat
// Parameter t is arc length — constant speed means uniform t progression

const float CURVE_TOTAL_DIST = 7000.0;   // Total horizontal extent (mm) — 7 m
const float CURVE_TOTAL_TIME = 10.0;      // Target traverse time (seconds)
const float CURVE_C = 609.6;              // Flat top length (mm) — 2 ft
const float CURVE_R = 304.8;              // Corner radius (mm) — 1 ft
const float CURVE_D = 800.0;              // Bump height (mm) — 0.8 m
const float CURVE_K = PI / 6.0;           // Diagonal angle (30°)

// Cross-track correction
const float CROSS_TRACK_KP = 0.05;        // Heading correction degrees per mm of cross-track error

// Derived curve values (computed in setup by computeCurveParams)
float curveSinK, curveCosK;
float curveA, curveB;
float curveT1, curveT2, curveT3, curveT4, curveT5, curveT6, curveT7, curveT8, curveT9;
float curveP, curveQ, curveH, curveX5;
float curveTargetSpeed;  // mm/s

// Bottle scaling (turns only)
const float BOTTLE_TURN_SCALE = 0.9;

// Cascaded control: Position PID -> Adaptive Feedforward Velocity 

// Outer loop: Position PID (outputs target velocity in mm/s)
const float POS_Kp = 2.0;
const float POS_Ki = 0.15;
const float POS_Kd = 0.75;
const float POS_INTEGRAL_MAX = 1000.0;
const float MAX_PWM_FOR_VEL = 230.0;     // PWM cap used to derive max velocity

// Inner loop: Adaptive feedforward velocity control
const float INITIAL_KFF = 0.41;
const float ADAPT_RATE = 0.02;
const float VEL_Kp = 0.375;

const int SAMPLE_INTERVAL_MS = 10;

// Heading control
const float HEADING_Kp = -0.012;        // Negated vs other robot (different motor/gyro wiring)
const float HEADING_Kd = -0.005;        // Derivative damping for path-following heading
const float TURN_Kp = 8.5;
const float TURN_Kd = 0.5;           // Derivative damping for turns
const float TURN_VELOCITY = 230.0;

// Acceleration limit
const float MAX_ACCEL = 500.0;           // mm/s^2

// Deceleration profile: caps velocity based on remaining distance
const float DECEL_RATE = 400.0;          // mm/s^2 — lower = slower approach

// Tolerances
const float HEADING_TOLERANCE = 2.0;     // degrees
const float DISTANCE_TOLERANCE = 5.0;    // mm
const int   MIN_PWM = 40;               // From reference.txt
const int   MAX_PWM = 255;

// Button abort during run (press to stop, press again to resume)
const bool ENABLE_BUTTON_ABORT = true;

// Gyro timeout
#define GYRO_TIMEOUT_MS 100

// Wait time between movements
#define WAIT_TIME_MS 25

// Position logging interval (ms) — prints POS,x,y,heading for graphing
#define LOG_INTERVAL_MS 50

// ============== GLOBAL STATE ==============

// BNO085
Adafruit_BNO08x bno08x(BNO085_RST);
sh2_SensorValue_t sensorValue;
unsigned long lastGyroUpdate = 0;
unsigned long gyroTimeoutCount = 0;

// Encoders (quadrature lookup table)
const int8_t encoderLookup[16] = {
  0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0
};
volatile long encRight = 0;
volatile long encLeft = 0;
volatile byte prevStateR = 0;
volatile byte prevStateL = 0;

// Heading
float currentHeading = 0;
float headingOffset = 0;
float absHeading = 0;          // Absolute target heading (accumulates turns)

// Adaptive feedforward (single shared gain)
float kff = INITIAL_KFF;

// Bottle state
bool hasBottle = false;

// Position tracking (mm)
float expectedX = 0, expectedY = 0;
float actualX = 0, actualY = 0;
float xPosError = 0, yPosError = 0;

// Sequence timing
unsigned long sequenceStartTime = 0;

// Abort flag
volatile bool abortRun = false;

// Logging
unsigned long lastLogTime = 0;


void logPosition() {
  logPositionCurve(-1, -1, -1, -1);
}

// Extended log: includes curve target position, arc-length t, and cross-track error
// Pass -1 for fields not available (e.g. from non-curve code paths)
void logPositionCurve(float t, float curveX, float curveY, float crossTrack) {
  unsigned long now = millis();
  if (now - lastLogTime >= LOG_INTERVAL_MS) {
    lastLogTime = now;
    // Guard against Serial TX buffer full causing blocking
    if (Serial.availableForWrite() < 64) return;
    // Format: POS,time_ms,actualX,actualY,heading,curveX,curveY,targetHdg,t,crossTrack
    Serial.print("POS,");
    Serial.print(now - sequenceStartTime);
    Serial.print(",");
    Serial.print(actualX, 1);
    Serial.print(",");
    Serial.print(actualY, 1);
    Serial.print(",");
    Serial.print(currentHeading, 1);
    Serial.print(",");
    Serial.print(curveX, 1);
    Serial.print(",");
    Serial.print(curveY, 1);
    Serial.print(",");
    Serial.print(absHeading, 1);
    Serial.print(",");
    Serial.print(t, 1);
    Serial.print(",");
    Serial.println(crossTrack, 1);
  }
}


// ============== WIRE DIAGNOSTICS ==============

void checkBNOWires() {
  // Test pins with known pull-ups/pull-downs on the breakout
  // Drive to opposite state, release, check if breakout pulls it back

  // RST (pin 16) — breakout has pull-up, should read HIGH
  pinMode(BNO085_RST, OUTPUT);
  digitalWrite(BNO085_RST, LOW);
  delayMicroseconds(10);
  pinMode(BNO085_RST, INPUT);
  delayMicroseconds(50);
  bool rstOk = digitalRead(BNO085_RST) == HIGH;

  // Hold sensor in reset so it stops driving INT
  pinMode(BNO085_RST, OUTPUT);
  digitalWrite(BNO085_RST, LOW);
  delay(10);

  // INT (pin 15) — breakout has pull-up, should read HIGH
  // With sensor in reset, it won't actively drive INT LOW
  pinMode(BNO085_INT, OUTPUT);
  digitalWrite(BNO085_INT, LOW);
  delayMicroseconds(10);
  pinMode(BNO085_INT, INPUT);
  delayMicroseconds(50);
  bool intOk = digitalRead(BNO085_INT) == HIGH;

  // Release reset
  digitalWrite(BNO085_RST, HIGH);

  // Power check: if INT and RST both fail, likely VIN/GND issue
  bool powerOk = intOk || rstOk;

  Serial.println("--- Wire Check ---");
  if (!powerOk)       Serial.println("!! VIN/GND likely loose (no pull-ups detected)");
  if (!intOk)         Serial.println("!! INT (pin 15, GRAY) loose");
  if (!rstOk)         Serial.println("!! RST (pin 16, ORANGE) loose");
  if (powerOk && intOk && rstOk)
    Serial.println("All testable wires OK — check SPI wires (MOSI/MISO/SCK/CS)");
  Serial.println("------------------");

  // Restore pin states
  pinMode(BNO085_INT, INPUT_PULLUP);
  pinMode(BNO085_RST, OUTPUT);
  pinMode(BNO085_PS0, OUTPUT);
  pinMode(BNO085_PS1, OUTPUT);
  digitalWrite(BNO085_PS0, HIGH);
  digitalWrite(BNO085_PS1, HIGH);
}

// ============== SETUP ==============

void setup() {
  Serial.begin(115200);

  // Set PS0/PS1 HIGH for SPI mode
  pinMode(BNO085_PS0, OUTPUT);
  pinMode(BNO085_PS1, OUTPUT);
  digitalWrite(BNO085_PS0, HIGH);
  digitalWrite(BNO085_PS1, HIGH);

  // Initialize BNO085 via SPI
  Serial.println("Initializing BNO085 (SPI)...");
  while (!bno08x.begin_SPI(BNO085_CS, BNO085_INT)) {
    Serial.println("BNO085 init failed. Running wire check...");
    checkBNOWires();
    delay(2000);
  }
  Serial.println("BNO085 Found!");

  if (!bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000)) {
    Serial.println("Could not enable rotation vector");
  }

  // Encoder pins
  pinMode(REA, INPUT);
  pinMode(REB, INPUT);
  pinMode(LEA, INPUT);
  pinMode(LEB, INPUT);

  attachInterrupt(digitalPinToInterrupt(REA), readEncoderR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(REB), readEncoderR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEA), readEncoderL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEB), readEncoderL, CHANGE);

  // Motor pins
  pinMode(PWMR, OUTPUT);
  pinMode(PWML, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Button
  pinMode(BTN, INPUT_PULLUP);

  // Initialize encoder previous states
  prevStateR = (digitalRead(REA) << 1) | digitalRead(REB);
  prevStateL = (digitalRead(LEA) << 1) | digitalRead(LEB);

  // Compute curve path parameters
  computeCurveParams();

  Serial.println("Ready. Press button to run.");
}

// ============== LOOP ==============

void loop() {
  updateGyro();

  if (digitalRead(BTN) == LOW) {
    delay(50);  // Debounce
    while (digitalRead(BTN) == LOW) { delay(10); }  // Wait for release
    delay(200);  // Extra settle time
    Serial.println("RESET");
    Serial.println("--- RUNNING Curve ---");
    run();

    // After run completes (normal or abort), wait for button release
    // so held button doesn't immediately start another run
    while (digitalRead(BTN) == LOW) { delay(10); }
    delay(200);
  }
}

// ============== CURVE PATH FUNCTIONS ==============

void computeCurveParams() {
  curveSinK = sin(CURVE_K);
  curveCosK = cos(CURVE_K);

  curveB = (CURVE_D - 2.0 * CURVE_R * (1.0 - curveCosK)) / curveSinK;
  curveA = (CURVE_TOTAL_DIST - (4.0 * CURVE_R * curveSinK + 2.0 * curveB * curveCosK + CURVE_C)) / 2.0;

  curveT1 = curveA;
  curveT2 = curveT1 + CURVE_R * CURVE_K;
  curveT3 = curveT2 + curveB;
  curveT4 = curveT3 + CURVE_R * CURVE_K;
  curveT5 = curveT4 + CURVE_C;
  curveT6 = curveT5 + CURVE_R * CURVE_K;
  curveT7 = curveT6 + curveB;
  curveT8 = curveT7 + CURVE_R * CURVE_K;
  curveT9 = curveT8 + curveA;

  curveP = CURVE_R * curveSinK + curveB * curveCosK;
  curveQ = CURVE_R * (1.0 - curveCosK) + curveB * curveSinK;
  curveH = CURVE_D;
  curveX5 = curveP + CURVE_R * curveSinK + CURVE_C;

  curveTargetSpeed = curveT9 / CURVE_TOTAL_TIME;

  Serial.print("Curve: a="); Serial.print(curveA, 1);
  Serial.print(" b="); Serial.print(curveB, 1);
  Serial.print(" T9="); Serial.print(curveT9, 1);
  Serial.print(" speed="); Serial.print(curveTargetSpeed, 1);
  Serial.println(" mm/s");
}

// Returns target heading in degrees at arc-length t
float curveHeading(float t) {
  if (t <= curveT1) return 0.0;
  if (t <= curveT2) {
    float u = (t - curveT1) / CURVE_R;
    return u * 180.0 / PI;
  }
  if (t <= curveT3) return CURVE_K * 180.0 / PI;
  if (t <= curveT4) {
    float u = (t - curveT3) / CURVE_R;
    return (CURVE_K - u) * 180.0 / PI;
  }
  if (t <= curveT5) return 0.0;
  if (t <= curveT6) {
    float u = (t - curveT5) / CURVE_R;
    return -u * 180.0 / PI;
  }
  if (t <= curveT7) return -CURVE_K * 180.0 / PI;
  if (t <= curveT8) {
    float u = (t - curveT7) / CURVE_R;
    return (-CURVE_K + u) * 180.0 / PI;
  }
  return 0.0;
}

// Returns curve (x, y) position at arc-length t
void curvePosition(float t, float &x, float &y) {
  if (t <= 0) { x = 0; y = 0; return; }

  if (t <= curveT1) {
    x = t; y = 0; return;
  }
  if (t <= curveT2) {
    float u = (t - curveT1) / CURVE_R;
    x = curveA + CURVE_R * sin(u);
    y = CURVE_R * (1.0 - cos(u));
    return;
  }
  if (t <= curveT3) {
    float s = t - curveT2;
    x = curveA + CURVE_R * curveSinK + curveCosK * s;
    y = CURVE_R * (1.0 - curveCosK) + curveSinK * s;
    return;
  }
  if (t <= curveT4) {
    float u = (t - curveT3) / CURVE_R;
    x = curveA + curveP + CURVE_R * curveSinK - CURVE_R * sin(CURVE_K - u);
    y = curveQ + CURVE_R * (cos(CURVE_K - u) - curveCosK);
    return;
  }
  if (t <= curveT5) {
    x = curveA + curveP + CURVE_R * curveSinK + (t - curveT4);
    y = curveH;
    return;
  }
  if (t <= curveT6) {
    float u = (t - curveT5) / CURVE_R;
    x = curveA + curveX5 + CURVE_R * sin(u);
    y = curveH - CURVE_R * (1.0 - cos(u));
    return;
  }
  if (t <= curveT7) {
    float s = t - curveT6;
    x = curveA + curveX5 + CURVE_R * curveSinK + curveCosK * s;
    y = curveH - CURVE_R * (1.0 - curveCosK) - curveSinK * s;
    return;
  }
  if (t <= curveT8) {
    float u = (t - curveT7) / CURVE_R;
    x = curveA + curveX5 + curveP + CURVE_R * curveSinK - CURVE_R * sin(CURVE_K - u);
    y = CURVE_R * (1.0 - cos(CURVE_K - u));
    return;
  }
  // t > T8: final flat
  x = curveA + curveX5 + curveP + CURVE_R * curveSinK + (t - curveT8);
  y = 0;
}

// Main curve-following controller
void followCurve() {
  // Reset state
  updateGyro();
  headingOffset = headingOffset + currentHeading;
  currentHeading = 0;
  absHeading = 0;
  kff = INITIAL_KFF;
  hasBottle = false;
  expectedX = 0; expectedY = 0;
  actualX = 0; actualY = 0;
  xPosError = 0; yPosError = 0;
  sequenceStartTime = millis();
  abortRun = false;

  Serial.println("Following curve path...");
  Serial.print("Target speed: "); Serial.print(curveTargetSpeed, 1); Serial.println(" mm/s");
  Serial.print("Total arc length: "); Serial.print(curveT9, 1); Serial.println(" mm");

  noInterrupts();
  long startLeft = encLeft;
  long startRight = encRight;
  long lastLeft = startLeft;
  long lastRight = startRight;
  interrupts();

  float prevTargetVel = 0;
  unsigned long lastTime = millis();
  float lastDistForOdometry = 0;
  float distTraveled = 0;
  float prevHdgError = 0;

  // Timeout: 2x expected time
  unsigned long moveTimeoutMs = (unsigned long)(CURVE_TOTAL_TIME * 2000.0);

  while (true) {
    updateGyro();

    // Button abort
    if (ENABLE_BUTTON_ABORT && digitalRead(BTN) == LOW) {
      stopMotorsImmediate();
      abortRun = true;
      Serial.println("ABORTED.");
      return;
    }

    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0;
    if (dt < 0.001) dt = 0.001;
    lastTime = now;

    // Hard stop at target time
    if (now - sequenceStartTime >= (unsigned long)(CURVE_TOTAL_TIME * 1000.0)) {
      stopMotorsImmediate();
      Serial.println("TIME REACHED - STOP");
      Serial.print("Final pos: ("); Serial.print(actualX, 0);
      Serial.print(", "); Serial.print(actualY, 0); Serial.println(")");
      Serial.print("Dist traveled: "); Serial.println(distTraveled, 0);
      return;
    }

    // Read encoders
    noInterrupts();
    long left = encLeft;
    long right = encRight;
    interrupts();

    // Distance traveled = arc-length parameter t
    float distLeft = (left - startLeft) * MM_PER_COUNT;
    float distRight = (right - startRight) * MM_PER_COUNT;
    distTraveled = (distLeft + distRight) / 2.0;

    // Odometry integration for actual position
    float deltaDist = distTraveled - lastDistForOdometry;
    if (abs(deltaDist) > 0.01) {
      float hdgRad = currentHeading * PI / 180.0;
      actualX += deltaDist * cos(hdgRad);
      actualY += deltaDist * sin(hdgRad);
    }
    lastDistForOdometry = distTraveled;

    // Velocities
    float velLeft = (left - lastLeft) * MM_PER_COUNT / dt;
    float velRight = (right - lastRight) * MM_PER_COUNT / dt;
    lastLeft = left;
    lastRight = right;

    // Done?
    float remaining = curveT9 - distTraveled;
    if (remaining < DISTANCE_TOLERANCE) {
      stopMotorsImmediate();
      Serial.println("Curve complete!");
      Serial.print("Final pos: ("); Serial.print(actualX, 0);
      Serial.print(", "); Serial.print(actualY, 0); Serial.println(")");
      float elapsed = (millis() - sequenceStartTime) / 1000.0;
      Serial.print("Time: "); Serial.print(elapsed, 1); Serial.println("s");
      return;
    }

    // === PURSUIT TARGET with lookahead ===
    float elapsedSec = (now - sequenceStartTime) / 1000.0;
    float scheduledT = elapsedSec * curveTargetSpeed;
    if (scheduledT > curveT9) scheduledT = curveT9;

    // Lookahead = steady-state P lag, so robot settles at exactly scheduledT
    float lookahead = curveTargetSpeed / POS_Kp;
    float lookaheadT = scheduledT + lookahead;
    if (lookaheadT > curveT9) lookaheadT = curveT9;

    // Steer toward lookahead point
    float lookX, lookY;
    curvePosition(lookaheadT, lookX, lookY);
    float dx = lookX - actualX;
    float dy = lookY - actualY;
    float distToTarget = sqrt(dx * dx + dy * dy);
    float correctedHdg = atan2(dy, dx) * 180.0 / PI;

    // Log the scheduled point (green dot) for vis
    float curveX, curveY;
    curvePosition(scheduledT, curveX, curveY);
    float crossTrack = sqrt((curveX - actualX) * (curveX - actualX) + (curveY - actualY) * (curveY - actualY));

    // === TARGET VELOCITY: P on distance to lookahead point ===
    // At steady state: dist = lookahead, vel = POS_Kp * lookahead = curveTargetSpeed
    float targetVel = POS_Kp * distToTarget;
    float maxVel = MAX_PWM_FOR_VEL / kff;
    if (targetVel > maxVel) targetVel = maxVel;

    // Deceleration near end
    float maxVelForDist = sqrt(2.0 * DECEL_RATE * remaining);
    if (targetVel > maxVelForDist) targetVel = maxVelForDist;

    // Acceleration ramp at start
    float maxDeltaVel = MAX_ACCEL * dt;
    if (targetVel - prevTargetVel > maxDeltaVel)  targetVel = prevTargetVel + maxDeltaVel;
    if (targetVel - prevTargetVel < -maxDeltaVel) targetVel = prevTargetVel - maxDeltaVel;
    prevTargetVel = targetVel;

    // Heading correction: steer toward correctedHdg (PD)
    float hdgError = normalizeAngle(correctedHdg - currentHeading);
    float hdgErrorRate = (hdgError - prevHdgError) / dt;
    float hdgPct = hdgError * HEADING_Kp + hdgErrorRate * HEADING_Kd;
    prevHdgError = hdgError;
    float targetVelL = targetVel * (1.0 - hdgPct);
    float targetVelR = targetVel * (1.0 + hdgPct);

    // === INNER LOOP: Adaptive feedforward + P correction ===
    float pwmL = kff * targetVelL;
    float pwmR = kff * targetVelR;

    float velErrorL = targetVelL - velLeft;
    float velErrorR = targetVelR - velRight;
    pwmL += VEL_Kp * velErrorL;
    pwmR += VEL_Kp * velErrorR;

    pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);
    pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

    drive((int)pwmL, (int)pwmR);

    // Update adaptive feedforward
    const float MIN_VEL_ADAPT = 20.0;
    float ratioSum = 0;
    float weightSum = 0;
    if (abs(pwmL) > MIN_PWM && abs(velLeft) > 0.1) {
      float w = min(abs(velLeft) / MIN_VEL_ADAPT, 1.0f);
      ratioSum += w * abs(pwmL) / abs(velLeft);
      weightSum += w;
    }
    if (abs(pwmR) > MIN_PWM && abs(velRight) > 0.1) {
      float w = min(abs(velRight) / MIN_VEL_ADAPT, 1.0f);
      ratioSum += w * abs(pwmR) / abs(velRight);
      weightSum += w;
    }
    if (weightSum > 0) {
      float avgRatio = ratioSum / weightSum;
      kff += ADAPT_RATE * (avgRatio - kff);
      kff = constrain(kff, 0.3, 2.0);
    }

    logPositionCurve(distTraveled, curveX, curveY, crossTrack);
    delay(SAMPLE_INTERVAL_MS);
  }
}

void run() {
  followCurve();
}

// ============== GYRO FUNCTIONS ==============


void updateGyro() {
  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      float qw = sensorValue.un.rotationVector.real;
      float qx = sensorValue.un.rotationVector.i;
      float qy = sensorValue.un.rotationVector.j;
      float qz = sensorValue.un.rotationVector.k;

      float yaw = atan2(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz));
      float rawHeading = yaw * 180.0 / PI;

      currentHeading = normalizeAngle(rawHeading - headingOffset);

      lastGyroUpdate = millis();
      gyroTimeoutCount = 0;
    }
  } else {
    if (millis() - lastGyroUpdate > GYRO_TIMEOUT_MS) {
      gyroTimeoutCount++;
      Serial.println("!!! GYRO TIMEOUT !!!");

      if (gyroTimeoutCount > 3) {
        Serial.println("Attempting gyro reinit...");
        reinitializeGyro();
        gyroTimeoutCount = 0;
      }
    }
  }
}

void reinitializeGyro() {
  if (!bno08x.begin_SPI(BNO085_CS, BNO085_INT)) {
    Serial.println("Gyro reinit failed!");
    return;
  }
  if (!bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000)) {
    Serial.println("Could not re-enable rotation vector");
    return;
  }
  Serial.println("Gyro reinitialized OK");
  lastGyroUpdate = millis();
}

float normalizeAngle(float angle) {
  while (angle > 180) angle -= 360;
  while (angle < -180) angle += 360;
  return angle;
}

float getHeadingError(float target) {
  return normalizeAngle(target - currentHeading);
}

// ============== MOTOR FUNCTIONS ==============

void setMotor(int dir, int pwmVal, int pwmPin, int in1, int in2) {
  analogWrite(pwmPin, pwmVal);
  if (dir == 1) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (dir == -1) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

void drive(int pwmL, int pwmR) {
  pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);
  pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

  // Left motor direction
  int dirL, dirR;
  if (pwmL >= 0) {
    dirL = 1;
  } else {
    dirL = -1;
  }
  if (pwmR >= 0) {
    dirR = 1;
  } else {
    dirR = -1;
  }

  // Apply deadband
  int absL = abs(pwmL);
  int absR = abs(pwmR);
  if (absL > 0 && absL < MIN_PWM) absL = MIN_PWM;
  if (absR > 0 && absR < MIN_PWM) absR = MIN_PWM;

  setMotor(dirR, absR, PWMR, IN1, IN2);
  setMotor(dirL, absL, PWML, IN3, IN4);
}

void stopMotorsImmediate() {
  // Short brake: both pins HIGH shorts the motor leads via TB6612FNG
  analogWrite(PWMR, MAX_PWM);
  analogWrite(PWML, MAX_PWM);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
}

void stopMotorsRamp() {
  // Read current encoder velocities to estimate current PWM
  noInterrupts();
  long snapL = encLeft;
  long snapR = encRight;
  interrupts();

  delay(10);

  noInterrupts();
  long snapL2 = encLeft;
  long snapR2 = encRight;
  interrupts();

  float velL = (snapL2 - snapL) * MM_PER_COUNT / 0.01;
  float velR = (snapR2 - snapR) * MM_PER_COUNT / 0.01;

  float startPwmL = kff * velL;
  float startPwmR = kff * velR;

  int rampSteps = 60;
  int delayPerStep = 10;

  for (int i = rampSteps; i >= 0; i--) {
    float factor = (float)i / rampSteps;
    int pwmL = (int)(startPwmL * factor);
    int pwmR = (int)(startPwmR * factor);
    drive(pwmL, pwmR);
    delay(delayPerStep);
  }

  stopMotorsImmediate();
}

// ============== POSITION TRACKING ==============

// Generalized position correction using dot-product projection
// Works with any heading angle, not just cardinal directions
float getPositionCorrection() {
  float hdgRad = absHeading * PI / 180.0;
  return xPosError * cos(hdgRad) + yPosError * sin(hdgRad);
}

void updateExpectedPosition(float expectedDist) {
  float hdgRad = absHeading * PI / 180.0;
  expectedX += expectedDist * cos(hdgRad);
  expectedY += expectedDist * sin(hdgRad);

  xPosError = expectedX - actualX;
  yPosError = expectedY - actualY;
}

void updatePositionAfterTurn(float dist, float avgHeading) {
  float avgHdgRad = avgHeading * PI / 180.0;
  actualX += dist * cos(avgHdgRad);
  actualY += dist * sin(avgHdgRad);

  xPosError = expectedX - actualX;
  yPosError = expectedY - actualY;
}

// ============== MOVEMENT FUNCTIONS (all blocking) ==============

void f(float distanceMm) {
  Serial.print("Forward ");
  Serial.print(distanceMm);
  Serial.print(" mm @ heading ");
  Serial.println(absHeading);

  // Apply position correction (always full speed, no bottle scaling)
  float correction = getPositionCorrection();
  float adjustedDistance = distanceMm + correction;
  if (adjustedDistance < 0) adjustedDistance = 0;

  if (abs(correction) > 0.1) {
    Serial.print("  corr: ");
    Serial.print(correction, 1);
    Serial.print(" adj: ");
    Serial.println(adjustedDistance, 1);
  }

  noInterrupts();
  long startLeft = encLeft;
  long startRight = encRight;
  long lastLeft = startLeft;
  long lastRight = startRight;
  interrupts();

  float posIntegral = 0;
  float posLastError = adjustedDistance;
  unsigned long lastTime = millis();
  unsigned long moveStartTime = millis();
  unsigned long moveTimeoutMs = (unsigned long)(adjustedDistance / 500.0 * 2000.0);
  if (moveTimeoutMs < 1000) moveTimeoutMs = 1000;
  float lastDistForOdometry = 0;
  float distTraveled = 0;
  float prevTargetVel = 0;

  while (true) {
    updateGyro();

    // Button abort
    if (ENABLE_BUTTON_ABORT && digitalRead(BTN) == LOW) {
      stopMotorsImmediate();
      abortRun = true;
      updateExpectedPosition(distanceMm);
      return;
    }

    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0;
    if (dt < 0.001) dt = 0.001;
    lastTime = now;

    // Timeout: 2s per 500mm
    if (now - moveStartTime > moveTimeoutMs) {
      stopMotorsImmediate();
      Serial.println("MOVE TIMEOUT!");
      updateExpectedPosition(distanceMm);
      return;
    }

    noInterrupts();
    long left = encLeft;
    long right = encRight;
    interrupts();

    // Distance traveled
    float distLeft = (left - startLeft) * MM_PER_COUNT;
    float distRight = (right - startRight) * MM_PER_COUNT;
    distTraveled = (distLeft + distRight) / 2.0;

    // Odometry integration
    float deltaDist = distTraveled - lastDistForOdometry;
    if (abs(deltaDist) > 0.01) {
      float hdgRad = currentHeading * PI / 180.0;
      actualX += deltaDist * cos(hdgRad);
      actualY += deltaDist * sin(hdgRad);
    }
    lastDistForOdometry = distTraveled;

    // Velocities
    float velLeft = (left - lastLeft) * MM_PER_COUNT / dt;
    float velRight = (right - lastRight) * MM_PER_COUNT / dt;
    lastLeft = left;
    lastRight = right;

    // Position error
    float posError = adjustedDistance - distTraveled;

    // Done?
    if (posError < DISTANCE_TOLERANCE) {
      stopMotorsImmediate();
      updateExpectedPosition(distanceMm);
      Serial.print("Done. xErr:");
      Serial.print(xPosError, 1);
      Serial.print(" yErr:");
      Serial.print(yPosError, 1);
      Serial.print(" pos:(");
      Serial.print(actualX, 0);
      Serial.print(",");
      Serial.print(actualY, 0);
      Serial.println(")");
      return;
    }

    // === OUTER LOOP: Position PID -> target velocity ===
    posIntegral += posError * dt;
    posIntegral = constrain(posIntegral, -POS_INTEGRAL_MAX, POS_INTEGRAL_MAX);
    float posDerivative = (posError - posLastError) / dt;
    posLastError = posError;

    float targetVel = POS_Kp * posError + POS_Ki * posIntegral + POS_Kd * posDerivative;
    float maxVel = MAX_PWM_FOR_VEL / kff;
    targetVel = constrain(targetVel, -maxVel, maxVel);

    // Deceleration profile: cap velocity so we can stop in time
    if (posError > 0) {
      float maxVelForDist = sqrt(2.0 * DECEL_RATE * posError);
      if (targetVel > maxVelForDist) targetVel = maxVelForDist;
    }

    // Acceleration slew rate limit
    float maxDeltaVel = MAX_ACCEL * dt;
    if (targetVel - prevTargetVel > maxDeltaVel)  targetVel = prevTargetVel + maxDeltaVel;
    if (targetVel - prevTargetVel < -maxDeltaVel) targetVel = prevTargetVel - maxDeltaVel;
    prevTargetVel = targetVel;

    // Heading correction as % of target velocity
    float hdgPct = getHeadingError(absHeading) * HEADING_Kp;
    float targetVelL = targetVel * (1.0 - hdgPct);
    float targetVelR = targetVel * (1.0 + hdgPct);

    // === INNER LOOP: Adaptive feedforward + P correction ===
    float pwmL = kff * targetVelL;
    float pwmR = kff * targetVelR;

    float velErrorL = targetVelL - velLeft;
    float velErrorR = targetVelR - velRight;
    pwmL += VEL_Kp * velErrorL;
    pwmR += VEL_Kp * velErrorR;

    pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);
    pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

    drive((int)pwmL, (int)pwmR);

    // Update adaptive feedforward
    // Adaptive feedforward: average both wheels
    const float MIN_VEL_ADAPT = 20.0;
    float ratioSum = 0;
    float weightSum = 0;
    if (abs(pwmL) > MIN_PWM && abs(velLeft) > 0.1) {
      float w = min(abs(velLeft) / MIN_VEL_ADAPT, 1.0f);
      ratioSum += w * abs(pwmL) / abs(velLeft);
      weightSum += w;
    }
    if (abs(pwmR) > MIN_PWM && abs(velRight) > 0.1) {
      float w = min(abs(velRight) / MIN_VEL_ADAPT, 1.0f);
      ratioSum += w * abs(pwmR) / abs(velRight);
      weightSum += w;
    }
    if (weightSum > 0) {
      float avgRatio = ratioSum / weightSum;
      kff += ADAPT_RATE * (avgRatio - kff);
      kff = constrain(kff, 0.3, 2.0);
    }

    logPosition();
    delay(SAMPLE_INTERVAL_MS);
  }
}

void b(float distanceMm) {
  Serial.print("Backward ");
  Serial.print(distanceMm);
  Serial.println(" mm");

  // Position correction (inverted for backward)
  float correction = -getPositionCorrection();
  float adjustedDistance = distanceMm + correction;
  if (adjustedDistance < 0) adjustedDistance = 0;

  if (abs(correction) > 0.1) {
    Serial.print("  corr: ");
    Serial.print(correction, 1);
    Serial.print(" adj: ");
    Serial.println(adjustedDistance, 1);
  }

  noInterrupts();
  long startLeft = encLeft;
  long startRight = encRight;
  long lastLeft = startLeft;
  long lastRight = startRight;
  interrupts();

  float posIntegral = 0;
  float posLastError = adjustedDistance;
  unsigned long lastTime = millis();
  unsigned long moveStartTime = millis();
  unsigned long moveTimeoutMs = (unsigned long)(adjustedDistance / 500.0 * 2000.0);
  if (moveTimeoutMs < 1000) moveTimeoutMs = 1000;
  float lastDistForOdometry = 0;
  float distTraveled = 0;
  float prevTargetVel = 0;

  while (true) {
    updateGyro();

    if (ENABLE_BUTTON_ABORT && digitalRead(BTN) == LOW) {
      stopMotorsImmediate();
      abortRun = true;
      updateExpectedPosition(-distanceMm);
      return;
    }

    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0;
    if (dt < 0.001) dt = 0.001;
    lastTime = now;

    // Timeout: 2s per 500mm
    if (now - moveStartTime > moveTimeoutMs) {
      stopMotorsImmediate();
      Serial.println("MOVE TIMEOUT!");
      updateExpectedPosition(-distanceMm);
      return;
    }

    noInterrupts();
    long left = encLeft;
    long right = encRight;
    interrupts();

    // Distance traveled (backward)
    float distLeft = (startLeft - left) * MM_PER_COUNT;
    float distRight = (startRight - right) * MM_PER_COUNT;
    distTraveled = (distLeft + distRight) / 2.0;

    // Odometry integration (backward)
    float deltaDist = distTraveled - lastDistForOdometry;
    if (abs(deltaDist) > 0.01) {
      float hdgRad = currentHeading * PI / 180.0;
      actualX -= deltaDist * cos(hdgRad);
      actualY -= deltaDist * sin(hdgRad);
    }
    lastDistForOdometry = distTraveled;

    float velLeft = (left - lastLeft) * MM_PER_COUNT / dt;
    float velRight = (right - lastRight) * MM_PER_COUNT / dt;
    lastLeft = left;
    lastRight = right;

    float posError = adjustedDistance - distTraveled;

    if (posError < DISTANCE_TOLERANCE) {
      stopMotorsImmediate();
      updateExpectedPosition(-distanceMm);
      Serial.print("Done. xErr:");
      Serial.print(xPosError, 1);
      Serial.print(" yErr:");
      Serial.print(yPosError, 1);
      Serial.print(" pos:(");
      Serial.print(actualX, 0);
      Serial.print(",");
      Serial.print(actualY, 0);
      Serial.println(")");
      return;
    }

    // === OUTER LOOP: Position PID -> target velocity (negated for backward) ===
    posIntegral += posError * dt;
    posIntegral = constrain(posIntegral, -POS_INTEGRAL_MAX, POS_INTEGRAL_MAX);
    float posDerivative = (posError - posLastError) / dt;
    posLastError = posError;

    float targetVel = POS_Kp * posError + POS_Ki * posIntegral + POS_Kd * posDerivative;
    float maxVel = MAX_PWM_FOR_VEL / kff;
    targetVel = constrain(targetVel, -maxVel, maxVel);

    // Deceleration profile: cap velocity so we can stop in time
    if (posError > 0) {
      float maxVelForDist = sqrt(2.0 * DECEL_RATE * posError);
      if (targetVel > maxVelForDist) targetVel = maxVelForDist;
    }

    targetVel = -targetVel;  // Negate for backward

    // Acceleration slew rate limit
    float maxDeltaVel = MAX_ACCEL * dt;
    if (targetVel - prevTargetVel > maxDeltaVel)  targetVel = prevTargetVel + maxDeltaVel;
    if (targetVel - prevTargetVel < -maxDeltaVel) targetVel = prevTargetVel - maxDeltaVel;
    prevTargetVel = targetVel;

    // Heading correction as % of speed (signs flipped for backward)
    float hdgPct = getHeadingError(absHeading) * HEADING_Kp;
    float correction = abs(targetVel) * hdgPct;
    float targetVelL = targetVel - correction;
    float targetVelR = targetVel + correction;

    // === INNER LOOP ===
    float pwmL = kff * targetVelL;
    float pwmR = kff * targetVelR;

    float velErrorL = targetVelL - velLeft;
    float velErrorR = targetVelR - velRight;
    pwmL += VEL_Kp * velErrorL;
    pwmR += VEL_Kp * velErrorR;

    pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);
    pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

    drive((int)pwmL, (int)pwmR);

    // Adaptive feedforward
    // Adaptive feedforward: average both wheels
    const float MIN_VEL_ADAPT = 20.0;
    float ratioSum = 0;
    float weightSum = 0;
    if (abs(pwmL) > MIN_PWM && abs(velLeft) > 0.1) {
      float w = min(abs(velLeft) / MIN_VEL_ADAPT, 1.0f);
      ratioSum += w * abs(pwmL) / abs(velLeft);
      weightSum += w;
    }
    if (abs(pwmR) > MIN_PWM && abs(velRight) > 0.1) {
      float w = min(abs(velRight) / MIN_VEL_ADAPT, 1.0f);
      ratioSum += w * abs(pwmR) / abs(velRight);
      weightSum += w;
    }
    if (weightSum > 0) {
      float avgRatio = ratioSum / weightSum;
      kff += ADAPT_RATE * (avgRatio - kff);
      kff = constrain(kff, 0.3, 2.0);
    }

    logPosition();
    delay(SAMPLE_INTERVAL_MS);
  }
}

// Turn implementation shared by l(), r(), wl(), wr(), a(), wa()
void executeTurn(float targetHdg, bool bottleMode) {
  float speedScale = bottleMode ? BOTTLE_TURN_SCALE : 1.0;
  float maxTurnVel = TURN_VELOCITY * speedScale;

  noInterrupts();
  long lastLeft = encLeft;
  long lastRight = encRight;
  interrupts();
  float lastHeading = currentHeading;

  unsigned long lastTime = millis();
  unsigned long startTime = millis();
  const unsigned long TURN_TIMEOUT_MS = 2000;
  int stableCount = 0;
  float lastError = getHeadingError(targetHdg);

  while (true) {
    updateGyro();

    // Incremental odometry during turn
    noInterrupts();
    long left = encLeft;
    long right = encRight;
    interrupts();
    float deltaL = (left - lastLeft) * MM_PER_COUNT;
    float deltaR = (right - lastRight) * MM_PER_COUNT;
    float deltaDist = (deltaL + deltaR) / 2.0;
    if (abs(deltaDist) > 0.01) {
      float avgHdg = (lastHeading + currentHeading) / 2.0;
      float hdgRad = avgHdg * PI / 180.0;
      actualX += deltaDist * cos(hdgRad);
      actualY += deltaDist * sin(hdgRad);
    }
    lastLeft = left;
    lastRight = right;
    lastHeading = currentHeading;

    xPosError = expectedX - actualX;
    yPosError = expectedY - actualY;

    if (ENABLE_BUTTON_ABORT && digitalRead(BTN) == LOW) {
      stopMotorsImmediate();
      abortRun = true;
      return;
    }

    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0;
    if (dt < 0.001) dt = 0.001;
    lastTime = now;

    // Timeout
    if (now - startTime > TURN_TIMEOUT_MS) {
      stopMotorsImmediate();
      Serial.println("TURN TIMEOUT!");
      return;
    }


    float error = getHeadingError(targetHdg);

    // Check if settled
    if (abs(error) < HEADING_TOLERANCE) {
      stopMotorsImmediate();
      delay(50);
      updateGyro();
      error = getHeadingError(targetHdg);
      if (abs(error) < HEADING_TOLERANCE) {
        stableCount++;
        if (stableCount >= 3) {
          Serial.print("Turn done. xErr:");
          Serial.print(xPosError, 1);
          Serial.print(" yErr:");
          Serial.println(yPosError, 1);
          return;
        }
      } else {
        stableCount = 0;
      }
      continue;
    } else {
      stableCount = 0;
    }

    // Target turn velocity: PD control
    float errorDerivative = (error - lastError) / dt;
    lastError = error;
    float targetTurnVel = error * TURN_Kp + errorDerivative * TURN_Kd;
    targetTurnVel = constrain(targetTurnVel, -maxTurnVel, maxTurnVel);

    // Feedforward: positive targetTurnVel = turn left (left backward, right forward)
    float pwmL = kff * (-targetTurnVel);
    float pwmR = kff * (targetTurnVel);

    pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);
    pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

    drive((int)pwmL, (int)pwmR);

    logPosition();
    delay(SAMPLE_INTERVAL_MS);
  }
}

void l(float degrees) {
  float target = normalizeAngle(absHeading + degrees);
  absHeading = normalizeAngle(absHeading + degrees);
  Serial.print("Left ");
  Serial.print(degrees);
  Serial.print(" deg -> ");
  Serial.println(target);
  executeTurn(target, hasBottle);
}

void r(float degrees) {
  float target = normalizeAngle(absHeading - degrees);
  absHeading = normalizeAngle(absHeading - degrees);
  Serial.print("Right ");
  Serial.print(degrees);
  Serial.print(" deg -> ");
  Serial.println(target);
  executeTurn(target, hasBottle);
}

void wl(float degrees) {
  float target = normalizeAngle(absHeading + degrees);
  absHeading = normalizeAngle(absHeading + degrees);
  Serial.print("Left(bottle) ");
  Serial.print(degrees);
  Serial.print(" deg -> ");
  Serial.println(target);
  executeTurn(target, true);  // Force bottle mode
}

void wr(float degrees) {
  float target = normalizeAngle(absHeading - degrees);
  absHeading = normalizeAngle(absHeading - degrees);
  Serial.print("Right(bottle) ");
  Serial.print(degrees);
  Serial.print(" deg -> ");
  Serial.println(target);
  executeTurn(target, true);  // Force bottle mode
}

void a() {
  updateGyro();
  float error = abs(getHeadingError(absHeading));
  if (error >= 1.0) {
    Serial.print("Angle fix: err=");
    Serial.print(error);
    Serial.print(" -> ");
    Serial.println(absHeading);
    executeTurn(absHeading, false);
  } else {
    Serial.print("Angle error too small (");
    Serial.print(error);
    Serial.println("), skipping.");
  }
}

void wa() {
  updateGyro();
  float error = abs(getHeadingError(absHeading));
  if (error >= 0.5) {
    Serial.print("Angle fix(bottle): err=");
    Serial.print(error);
    Serial.print(" -> ");
    Serial.println(absHeading);
    executeTurn(absHeading, true);
  } else {
    Serial.print("Angle error too small (");
    Serial.print(error);
    Serial.println("), skipping.");
  }
}

void w() {
  delay(WAIT_TIME_MS);
}

void pickup() {
  hasBottle = true;
  Serial.println("Pickup - bottle mode ON");
}

void drop() {
  hasBottle = false;
  Serial.println("Drop - bottle mode OFF");
}

// ============== ENCODER ISRs ==============

void readEncoderR() {
  byte currentState = (digitalRead(REA) << 1) | digitalRead(REB);
  byte transition = (prevStateR << 2) | currentState;
  encRight -= encoderLookup[transition];
  prevStateR = currentState;
}

void readEncoderL() {
  byte currentState = (digitalRead(LEA) << 1) | digitalRead(LEB);
  byte transition = (prevStateL << 2) | currentState;
  encLeft += encoderLookup[transition];
  prevStateL = currentState;
}
