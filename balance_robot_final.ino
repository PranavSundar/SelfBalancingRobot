/*
  STEP 2: SELF-BALANCING SKETCH
  Uno R3 + MPU6050 (GY-521) + L298N + 2x 12V encoder gear motors

  Based on the ideas in the Hackster project (PID on the tilt angle, a minimum
  motor speed, per-motor speed factors), but rewritten for YOUR wiring:
    - No extra libraries to install (only Wire.h, which is built in).
    - Your MPU INT pin isn't wired, so instead of the DMP interrupt this reads
      the raw accelerometer + gyro and blends them (complementary filter).
    - D2/D3 are used for the wheel encoders.

  BEFORE UPLOADING: fill in the "Setup from the motor test" section below.

  LIVE TUNING: open Serial Monitor at 115200 baud, set the line ending
  dropdown to "Newline", then type a command and press Enter:
     ?        show current settings
     v        turn the live angle printout on/off
     z        "zero here": hold the robot at its balance point, then type z
     p40      set Kp to 40        i150   set Ki to 150      d1.5   set Kd to 1.5
     o-2.5    set the angle offset by hand
     s0.05    set the speed (encoder) loop gain, 0 = off
  Settings typed this way are lost when the Arduino restarts, so once you
  find good numbers, write them into the code below and upload again.
*/

#include <Wire.h>

// =================== Pins (matches your wiring) ===================
const int ENA = 5,  IN1 = 7,  IN2 = 8;    // left motor  (OUT1/OUT2)
const int ENB = 6,  IN3 = 9,  IN4 = 10;   // right motor (OUT3/OUT4)
const int ENC_L_A = 2, ENC_L_B = 4;       // left encoder
const int ENC_R_A = 3, ENC_R_B = 11;      // right encoder
const int MPU_ADDR = 0x68;

// =================== Setup from the motor test ===================
// Wheel spun the WRONG way on "FORWARD"?  Change 1 to -1.
const int LEFT_MOTOR_DIR  = 1;
const int RIGHT_MOTOR_DIR = -1;
// Encoder count was NEGATIVE on "FORWARD"?  Change 1 to -1.
const int LEFT_ENC_DIR  = 1;
const int RIGHT_ENC_DIR = -1;
// Which tilt number changed when you tipped the robot toward its front?
//   tiltX -> true      tiltY -> false
const bool USE_TILT_X = true;
// Did that number go DOWN (negative) when tipping toward the front? Change 1 to -1.
const int ANGLE_SIGN = -1;

// =================== Tuning ===================
float Kp = 60.0;     // how hard it pushes back per degree of lean
float Ki = 80.0;     // fixes slow leaning drift (add later, try 50-250)
float Kd = 1.5;      // damping, stops the wobble/overshoot
float angleOffset = 0.0;  // tilt reading when the robot is perfectly balanced (use "z")
float Ks = 0.0;      // speed loop: stops it slowly rolling away (add last, try 0.02-0.1)

const int   MIN_PWM = 30;          // like MIN_ABS_SPEED in the Hackster code
const int   MAX_PWM = 230;         // MOTOR SPEED LIMIT (0-255). Lower = slower, higher = faster
const float LEFT_FACTOR  = 1.0;    // if one motor is stronger, lower its factor a bit
const float RIGHT_FACTOR = 1.0;    // (Hackster used 0.6 / 0.5)
const float FALL_ANGLE   = 40.0;   // motors cut out past this lean
const float RESTART_ANGLE = 3.0;   // stand it up within this many degrees to restart
const float FILTER_GYRO  = 0.98;   // complementary filter: 98% gyro, 2% accelerometer
const unsigned long LOOP_US = 5000;  // 200 times per second

// =================== Internals ===================
volatile long countL = 0, countR = 0;
float angle = 0, gyroOffset = 0, integral = 0, speedFilt = 0, targetAngle = 0;
long lastL = 0, lastR = 0;
bool running = false, verbose = false;
unsigned long lastLoop = 0, lastPrint = 0;
int loopCount = 0, lastOutput = 0;
char cmdBuf[16]; byte cmdLen = 0;

void isrLeft()  { if (digitalRead(ENC_L_A) == digitalRead(ENC_L_B)) countL++; else countL--; }
void isrRight() { if (digitalRead(ENC_R_A) == digitalRead(ENC_R_B)) countR++; else countR--; }

// ---------- Motors ----------
void setMotor(int en, int inA, int inB, int speed) {
  if (speed >= 0) { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
  else            { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); speed = -speed; }
  analogWrite(en, constrain(speed, 0, 255));
}

// out: -255..255, positive = drive toward the robot's front
void drive(float out) {
  int pwm = 0;
  if (abs(out) > 1) pwm = constrain((int)abs(out) + MIN_PWM, 0, MAX_PWM);
  if (out < 0) pwm = -pwm;
  setMotor(ENA, IN1, IN2, (int)(pwm * LEFT_FACTOR)  * LEFT_MOTOR_DIR);
  setMotor(ENB, IN3, IN4, (int)(pwm * RIGHT_FACTOR) * RIGHT_MOTOR_DIR);
}

// ---------- MPU6050 ----------
void mpuWrite(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

int16_t read16() { int16_t hi = Wire.read(); int16_t lo = Wire.read(); return (hi << 8) | lo; }

// Returns false if the sensor didn't answer
bool readMPU(float &accAngle, float &gyroRate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;
  int16_t ax = read16(), ay = read16(), az = read16();
  read16();  // temperature, unused
  int16_t gx = read16(), gy = read16(); read16();
  if (USE_TILT_X) {
    accAngle = atan2((float)ay, (float)az) * 57.2958;
    gyroRate = gx / 131.0;   // degrees per second
  } else {
    accAngle = atan2((float)-ax, (float)az) * 57.2958;
    gyroRate = gy / 131.0;
  }
  accAngle *= ANGLE_SIGN;
  gyroRate *= ANGLE_SIGN;
  return true;
}

void calibrateGyro() {
  Serial.println(F("Calibrating gyro, keep the robot STILL (it can be lying down)..."));
  float sum = 0, a, g; int n = 0;
  for (int i = 0; i < 500; i++) {
    if (readMPU(a, g)) { sum += g; n++; }
    delay(3);
  }
  gyroOffset = n ? sum / n : 0;
  readMPU(a, g);
  angle = a;   // start the filter from the accelerometer reading
  Serial.println(F("Done."));
}

// ---------- Serial tuning ----------
void printSettings() {
  Serial.print(F("Kp=")); Serial.print(Kp);
  Serial.print(F(" Ki=")); Serial.print(Ki);
  Serial.print(F(" Kd=")); Serial.print(Kd);
  Serial.print(F(" offset=")); Serial.print(angleOffset);
  Serial.print(F(" Ks=")); Serial.println(Ks, 3);
}

void handleCommand() {
  cmdBuf[cmdLen] = 0;
  char c = cmdBuf[0];
  float val = atof(cmdBuf + 1);
  switch (c) {
    case 'p': Kp = val; break;
    case 'i': Ki = val; integral = 0; break;
    case 'd': Kd = val; break;
    case 'o': angleOffset = val; break;
    case 's': Ks = val; break;
    case 'z': angleOffset = angle; Serial.println(F("Balance point saved.")); break;
    case 'v': verbose = !verbose; break;
    case '?': break;
    default: Serial.println(F("Unknown command. Try ? p i d o s z v")); return;
  }
  printSettings();
}

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen > 0) handleCommand();
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = ch;
    }
  }
}

// =================== Setup ===================
void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  drive(0);

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  Serial.begin(115200);
  delay(300);
  Serial.println(F("=== Self-balancing robot ==="));

  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("MPU6050 not found! Check wiring, then press the Arduino reset button."));
    while (true) {}
  }
  mpuWrite(0x6B, 0x00);   // wake up
  mpuWrite(0x1A, 0x03);   // low-pass filter ~44 Hz, smooths motor vibration
  mpuWrite(0x1B, 0x00);   // gyro +/-250 deg/s
  mpuWrite(0x1C, 0x00);   // accel +/-2 g
  delay(100);

  calibrateGyro();
  printSettings();
  Serial.println(F("Stand the robot upright and let go gently when the motors kick in."));
  lastLoop = micros();
}

// =================== Main loop ===================
void loop() {
  readSerial();

  unsigned long now = micros();
  if (now - lastLoop < LOOP_US) return;
  float dt = (now - lastLoop) / 1000000.0;
  lastLoop = now;

  float accAngle, gyroRate;
  if (!readMPU(accAngle, gyroRate)) { drive(0); return; }
  gyroRate -= gyroOffset;

  // Blend: gyro is smooth but drifts, accelerometer is noisy but doesn't drift
  angle = FILTER_GYRO * (angle + gyroRate * dt) + (1.0 - FILTER_GYRO) * accAngle;

  // Speed loop (every 50 ms): lean slightly against the rolling direction
  if (++loopCount >= 10) {
    loopCount = 0;
    noInterrupts(); long l = countL * LEFT_ENC_DIR; long r = countR * RIGHT_ENC_DIR; interrupts();
    float speed = ((l - lastL) + (r - lastR)) / 2.0;
    lastL = l; lastR = r;
    speedFilt = 0.7 * speedFilt + 0.3 * speed;
    targetAngle = running ? constrain(-Ks * speedFilt, -6.0, 6.0) : 0;
  }

  float lean = angle - angleOffset;

  if (running && abs(lean) > FALL_ANGLE) {
    running = false;
    Serial.println(F("Fell over, motors off. Stand it back up to restart."));
  } else if (!running && abs(lean) < RESTART_ANGLE) {
    running = true;
    integral = 0; speedFilt = 0;
    Serial.println(F("Upright, balancing!"));
  }

  if (running) {
    float error = lean - targetAngle;
    integral += error * dt;
    if (Ki > 0) integral = constrain(integral, -150.0 / Ki, 150.0 / Ki);
    float out = Kp * error + Ki * integral + Kd * gyroRate;
    out = constrain(out, -255, 255);
    lastOutput = (int)out;
    drive(out);
  } else {
    lastOutput = 0;
    drive(0);
  }

  if (verbose && millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print(F("angle: ")); Serial.print(lean, 2);
    Serial.print(F("\tmotor: ")); Serial.println(lastOutput);
  }
}
