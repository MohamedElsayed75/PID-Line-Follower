int L1 = 3, L2 = 2, ENA = 9;
int R1 = 4, R2 = 5, ENB = 10;
int irL = 11, irC = 12, irR = 13;


// EXPERIMENT PARAMETERS
int baseSpeed = 90;
int delta = 30;
unsigned long warmupMs = 800;
unsigned long flipPeriod = 2000;
unsigned long samplePeriod = 20;
unsigned long durationMs = 6000;

int biasLeft = 0;
int biasRight = 0;


float getError(int L, int C, int R) {
    
    if (L == 0 && C == 1 && R == 1) return -1.0;   // Far LEFT
    if (L == 0 && C == 0 && R == 1) return -0.5;   // Slight LEFT
    if (L == 1 && C == 0 && R == 1) return  0.0;   // Centered
    if (L == 1 && C == 0 && R == 0) return  0.5;   // Slight RIGHT
    if (L == 1 && C == 1 && R == 0) return  1.0;   // Far RIGHT

    // If nothing matches (lost line), return last error
    static float lastErr = 0;
    return lastErr;
}


void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void setup() {
  Serial.begin(9600);

  pinMode(L1, OUTPUT); pinMode(L2, OUTPUT);
  pinMode(R1, OUTPUT); pinMode(R2, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(irL, INPUT); pinMode(irC, INPUT); pinMode(irR, INPUT);

  digitalWrite(L1, HIGH); digitalWrite(L2, LOW);
  digitalWrite(R1, HIGH); digitalWrite(R2, LOW);

  Serial.println("time_ms,u,y");
  delay(3000);
}

void loop() {
  static bool done = false;
  static bool started = false;
  static unsigned long t0, lastFlip, lastSample;
  static int sign = 1;

  if (done) return;

  if (!started) {
    started = true;
    t0 = millis();
    lastFlip = t0;
    lastSample = t0;
  }

  unsigned long now = millis();
  unsigned long t = now - t0;

  if (t >= durationMs) {
    stopMotors();
    Serial.println("END_EXPERIMENT");
    done = true;
    return;
  }

  int L = digitalRead(irL);
  int C = digitalRead(irC);
  int R = digitalRead(irR);

  float error = getError(L, C, R);


  // WARMUP 
  if (t < warmupMs) {
    analogWrite(ENA, baseSpeed + biasLeft);
    analogWrite(ENB, baseSpeed + biasRight);

    if (now - lastSample >= samplePeriod) {
      lastSample = now;
      Serial.print(t); Serial.print(",0,");
      Serial.println(error, 3);
    }
    return;
  }

  // STEERING FLIP
  if (now - lastFlip >= flipPeriod) {
    sign = -sign;
    lastFlip = now;
  }

  int u = sign * delta;

  int leftPWM  = constrain(baseSpeed + u + biasLeft,  0, 255);
  int rightPWM = constrain(baseSpeed - u + biasRight, 0, 255);

  analogWrite(ENA, leftPWM);
  analogWrite(ENB, rightPWM);

  // SAMPLE 
  if (now - lastSample >= samplePeriod) {
    lastSample = now;

    Serial.print(t);
    Serial.print(",");
    Serial.print(u);
    Serial.print(",");
    Serial.println(error, 3);
  }
}
