// Push the robot a known distance (e.g. 1 meter) and read the encoder counts.
// Use the result to calibrate MM_PER_COUNT.

#define REA 7
#define REB 6
#define LEA 9
#define LEB 8
#define BTN 22

const int8_t encoderLookup[16] = {
  0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0
};
volatile long encRight = 0;
volatile long encLeft = 0;
volatile byte prevStateR = 0;
volatile byte prevStateL = 0;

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

void setup() {
  Serial.begin(115200);

  pinMode(REA, INPUT);
  pinMode(REB, INPUT);
  pinMode(LEA, INPUT);
  pinMode(LEB, INPUT);
  pinMode(BTN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(REA), readEncoderR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(REB), readEncoderR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEA), readEncoderL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEB), readEncoderL, CHANGE);

  prevStateR = (digitalRead(REA) << 1) | digitalRead(REB);
  prevStateL = (digitalRead(LEA) << 1) | digitalRead(LEB);

  Serial.println("=== Encoder Test ===");
  Serial.println("Push the robot forward a known distance (e.g. 1 meter).");
  Serial.println("Press button to reset counts to zero.");
  Serial.println("Counts print every 500ms.");
  Serial.println();
}

void loop() {
  if (digitalRead(BTN) == LOW) {
    delay(50);
    while (digitalRead(BTN) == LOW) { delay(10); }
    delay(100);
    noInterrupts();
    encLeft = 0;
    encRight = 0;
    interrupts();
    Serial.println("--- RESET ---");
  }

  noInterrupts();
  long l = encLeft;
  long r = encRight;
  interrupts();

  Serial.print("L: ");
  Serial.print(l);
  Serial.print("  R: ");
  Serial.print(r);
  Serial.print("  avg: ");
  Serial.println((l + r) / 2);

  delay(500);
}
