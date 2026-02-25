// =========================
// PIN SETUP
// =========================
int LMotorspin1 = 3;
int LMotorspin2 = 2;
int ENApin = 9;

int RMotorspin1 = 4;
int RMotorspin2 = 5;
int ENBpin = 10;

int irL = 11;
int irC = 12;
int irR = 13;

// =========================
// PID GAINS
// =========================
float Kp = -340.549531;
float Ki = -219.182160;
float Kd = -22.472400;

<<<<<<< Updated upstream

int baseSpeed = 110;
=======
// =========================
// CONTROL PARAMETERS
// =========================
int baseSpeed = 70;
>>>>>>> Stashed changes
float integral = 0;
float lastError = 0;
unsigned long lastTime = 0;

int biasLeft  = 0;
int biasRight = 0;

// =========================
// SENSOR ERROR
// =========================
#define SENSOR_METHOD 1

float readErrorWeighted() {
  int L = digitalRead(irL);
  int C = digitalRead(irC);
  int R = digitalRead(irR);

  float sum = 0.0;
  float weight = 0.0;

  if (L == 0) { sum += -1.0; weight += 1.0; }
  if (C == 0) { sum +=  0.0; weight += 1.0; }
  if (R == 0) { sum += +1.0; weight += 1.0; }

  if (weight > 0) {
    lastError = sum / weight;
    return lastError;
  }

  // Line lost → keep last direction
  return lastError * 0.6;
}

float readErrorComplete() {
  int L = digitalRead(irL);
  int C = digitalRead(irC);
  int R = digitalRead(irR);

  int state = (L << 2) | (C << 1) | R;

  switch (state) {
    case 0b000: return 0.0;
    case 0b001: return -0.4;
    case 0b010: return 0.0;
    case 0b011: return -1.0;
    case 0b100: return +0.4;
    case 0b101: return 0.0;
    case 0b110: return +1.0;
    case 0b111: return lastError * 0.6;  // line lost
  }
  return 0.0;
}

float readError() {
#if SENSOR_METHOD == 1
  return readErrorWeighted();
#else
  return readErrorComplete();
#endif
}

// =========================
// MOTOR CONTROL
// =========================
void setMotors(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM, 0, 255);
  rightPWM = constrain(rightPWM, 0, 255);
  analogWrite(ENApin, leftPWM);
  analogWrite(ENBpin, rightPWM);
}

// =========================
// SETUP
// =========================
void setup() {
  Serial.begin(9600);

  pinMode(LMotorspin1, OUTPUT);
  pinMode(LMotorspin2, OUTPUT);
  pinMode(RMotorspin1, OUTPUT);
  pinMode(RMotorspin2, OUTPUT);
  pinMode(ENApin, OUTPUT);
  pinMode(ENBpin, OUTPUT);

  pinMode(irL, INPUT);
  pinMode(irC, INPUT);
  pinMode(irR, INPUT);

  // Forward direction
  digitalWrite(LMotorspin1, HIGH);
  digitalWrite(LMotorspin2, LOW);
  digitalWrite(RMotorspin1, HIGH);
  digitalWrite(RMotorspin2, LOW);

  lastTime = millis();
  Serial.println("=== PID Line Follower Running ===");
}

// =========================
// LOOP — PURE PID
// =========================
void loop() {

  // ---------- SERIAL COMMANDS ----------
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();

    if (command == "TEST") {
      Serial.println("ARDUINO_READY");
    }
    else if (command.startsWith("PID")) {
      int s1 = command.indexOf(' ', 4);
      int s2 = command.indexOf(' ', s1 + 1);

      Kp = command.substring(4, s1).toFloat();
      Ki = command.substring(s1 + 1, s2).toFloat();
      Kd = command.substring(s2 + 1).toFloat();

      integral = 0;
      Serial.println("PID_UPDATED");
    }
    else if (command.startsWith("SPEED")) {
      baseSpeed = command.substring(6).toInt();
      Serial.print("SPEED_SET:");
      Serial.println(baseSpeed);
    }
    else if (command == "STOP") {
      setMotors(0, 0);
      Serial.println("STOPPED");
    }
  }

  // ---------- PID CONTROL ----------
  float error = readError();

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt <= 0) dt = 0.02;

  integral += error * dt;
  float derivative = (error - lastError) / dt;

  float u = Kp * error + Ki * integral + Kd * derivative;
  u = constrain(u, -60, 60);

  lastError = error;
  lastTime = now;

  int leftPWM  = baseSpeed - u + biasLeft;
  int rightPWM = baseSpeed + u + biasRight;

  setMotors(leftPWM, rightPWM);

  // ---------- DEBUG ----------
  Serial.print("error="); Serial.print(error, 3);
  Serial.print(" u="); Serial.print(u, 3);
  Serial.print(" L="); Serial.print(leftPWM);
  Serial.print(" R="); Serial.println(rightPWM);

  delay(20); // 50 Hz
}
