/*
  FireLine Bot - PID line follower + flame detection + water suppression
  Arduino Uno, 5-channel digital IR array, 2x N20 motors on an L298N mini
  (MX1508) driver, 3x IR flame sensors (digital DO), SG90 servo nozzle,
  mini pump switched by an IRFZ44N MOSFET (low side, flyback diode).

  COG LORDS - Swagoto Utsab Singha Roy (23101124) - Code
  Wiring
  ------
  IR array   S1..S5 (left -> right, seen from behind the robot) -> A0..A4
             VCC -> 5V, GND -> GND
  Driver     IN1 -> D3, IN2 -> D11   (left motor,  Timer2, ~490 Hz PWM)
             IN3 -> D6, IN4 -> D5    (right motor, Timer0, ~980 Hz PWM)
             The mini driver has no EN pins, so PWM goes straight to the IN pins.
             The two sides run at different PWM frequencies; the PID corrects
             the small speed difference this causes. D9/D10 (Timer1) stay free.
  Flame      DO of left / centre / right flame sensor -> D2 / D4 / D7
             (DO goes LOW when a flame is seen; threshold = blue trimpot)
  Servo      SG90 signal -> D12 (Servo.h on Timer1), power from the buck rail
  Pump       D8 -> 200 ohm -> IRFZ44N gate (low side), diode across the pump.
             HIGH = pump on.
  Power      Battery (3S, 11.1-12.6 V) -> switch -> Uno VIN
             Battery -> LM2596 -> driver "+" (set to the motor voltage, e.g. 6 V)
             The L298N mini is rated 10 V max: never feed it the battery directly.
             All grounds joined (battery, buck, driver, Uno).

  Servo.h takes over Timer1 on the Uno. That is safe here because no motor
  uses D9/D10, so the servo runs in the background with no blocking code.

  Serial commands (115200 baud, any line ending)
  ----------------------------------------------
  p40  i0  d120   set Kp / Ki / Kd
  s120            set base speed (0-255)
  m220            set max speed (0-255)
  g / x           go / stop
  t               toggle telemetry (sensors, flame, error, motor outputs)
  l / r           spin left / right motor forward for 1 s (wiring check)
  w               run the pump for 1 s (MOSFET / tube check)
  ?               print current settings
*/

#include <Servo.h>

// ---------- Pins ----------
const uint8_t SENSOR_PINS[5] = {A0, A1, A2, A3, A4};  // left -> right
const uint8_t LEFT_IN1 = 3, LEFT_IN2 = 11;
const uint8_t RIGHT_IN1 = 6, RIGHT_IN2 = 5;
const uint8_t FLAME_PINS[3] = {2, 4, 7};  // left, centre, right
const uint8_t SERVO_PIN = 12;
const uint8_t PUMP_PIN = 8;

// ---------- Hardware configuration ----------
// Level the sensor outputs when it sees the line. Check with the 't' command:
// the sensor over the line must show 1. If it shows 0, change this to LOW.
const uint8_t LINE_LEVEL = LOW;
// Flip these if a motor runs backwards on the 'l' / 'r' test.
const bool LEFT_INVERT = true;
const bool RIGHT_INVERT = true;
// Flame module DO level when it sees a flame (most modules: LOW).
const uint8_t FLAME_LEVEL = LOW;
// The pump is switched by a low-side MOSFET: gate HIGH = pump on.
const bool PUMP_ACTIVE_LOW = false;
// Nozzle angle for a flame on the left / centre / right sensor.
// Swap LEFT and RIGHT if the nozzle turns the wrong way.
const int ANGLE_LEFT = 120, ANGLE_CENTRE = 90, ANGLE_RIGHT = 60;

// ---------- Tuning (also adjustable over serial) ----------
float Kp = 40.0;
float Ki = 0.0;
float Kd = 80.0;
int baseSpeed = 50;  // PWM on a straight
int maxSpeed = 100;   // PWM ceiling for the outer wheel
const int MIN_SPEED = -80;  // inner wheel may reverse this much in tight turns

const unsigned long SAMPLE_MS = 5;        // PID period; gains are per sample
const float D_FILTER = 0.3;               // 0..1, lower = smoother derivative
const float I_LIMIT = 50.0;               // anti-windup clamp on the integral sum
const float LOST_ERROR = 3.0;             // error used while the line is off the array
const unsigned long LOST_TIMEOUT_MS = 800;    // no line this long -> stop
const unsigned long ALL_ON_TIMEOUT_MS = 400;  // all 5 on this long (lifted / end box) -> stop
const unsigned long START_DELAY_MS = 3000;

// ---------- Fire suppression tuning ----------
const uint8_t FIRE_CONFIRM_SAMPLES = 4;       // flame seen 4 samples in a row (20 ms) = real
const unsigned long AIM_MS = 300;             // let the servo reach the flame before spraying
const unsigned long CLEAR_MS = 1000;          // no flame this long while spraying = fire out
const unsigned long MAX_SPRAY_MS = 6000;      // one spray attempt never runs longer than this
const unsigned long RETRY_PAUSE_MS = 1000;    // pump off, look again before the next attempt
const uint8_t MAX_ATTEMPTS = 3;               // then give up and move on
const unsigned long FIRE_IGNORE_MS = 2000;    // after resuming, ignore flames while driving off
const int SWEEP_DEG = 15;                     // nozzle sweeps +/- this around the aim angle
const unsigned long SWEEP_PERIOD_MS = 1000;   // one full sweep left-right-left
const unsigned long SERVO_FRAME_MS = 20;      // update the nozzle angle at 50 Hz

// ---------- State ----------
bool running = false;    // enabled by 'g' or the start-up countdown
bool tracking = false;   // a line is currently being followed
bool telemetry = false;
float error = 0, prevError = 0, integral = 0, dFiltered = 0;
int leftOut = 0, rightOut = 0;
uint8_t sensorBits = 0;  // bit 4 = leftmost sensor
unsigned long lastSampleMs = 0, lastLineMs = 0, allOnSinceMs = 0, lastPrintMs = 0;

enum Mode : uint8_t { FOLLOW, AIM, SPRAY, PAUSE };
Mode mode = FOLLOW;
Servo nozzle;
uint8_t flameBits = 0;         // bit 2 = left, bit 1 = centre, bit 0 = right
uint8_t flameStreak = 0;       // consecutive samples with a flame
uint8_t attempts = 0;
int aimAngle = ANGLE_CENTRE;
unsigned long modeSinceMs = 0, lastFlameMs = 0, lastServoMs = 0, ignoreFireUntil = 0;

void setMotor(uint8_t in1, uint8_t in2, int speed) {
  if (speed >= 0) {
    analogWrite(in2, 0);
    analogWrite(in1, speed);
  } else {
    analogWrite(in1, 0);
    analogWrite(in2, -speed);
  }
}

void drive(int left, int right) {
  leftOut = left;
  rightOut = right;
  setMotor(LEFT_IN1, LEFT_IN2, LEFT_INVERT ? -left : left);
  setMotor(RIGHT_IN1, RIGHT_IN2, RIGHT_INVERT ? -right : right);
}

void brake() {
  leftOut = rightOut = 0;
  digitalWrite(LEFT_IN1, HIGH);
  digitalWrite(LEFT_IN2, HIGH);
  digitalWrite(RIGHT_IN1, HIGH);
  digitalWrite(RIGHT_IN2, HIGH);
}

void resetPid() {
  error = prevError = integral = dFiltered = 0;
}

void stopTracking() {
  tracking = false;
  resetPid();
  brake();
}

uint8_t readSensors() {
  uint8_t bits = 0;
  for (uint8_t i = 0; i < 5; i++) {
    bits = (bits << 1) | (digitalRead(SENSOR_PINS[i]) == LINE_LEVEL);
  }
  return bits;
}

// Updates `error` (-2 = line far left ... +2 = line far right) and `tracking`.
void updateError(unsigned long now) {
  static const int8_t WEIGHT[5] = {-2, -1, 0, 1, 2};
  int sum = 0;
  uint8_t count = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (sensorBits & (0x10 >> i)) {
      sum += WEIGHT[i];
      count++;
    }
  }

  if (count == 0) {
    // Line left the array: keep turning toward the side it was last seen on.
    if (tracking && now - lastLineMs > LOST_TIMEOUT_MS) {
      stopTracking();
    } else if (tracking) {
      if (error > 0) error = LOST_ERROR;
      else if (error < 0) error = -LOST_ERROR;
    }
    allOnSinceMs = 0;
  } else if (count == 5) {
    // Crossing: go straight. If it lasts, the robot is lifted or on an end box.
    if (allOnSinceMs == 0) allOnSinceMs = now;
    if (tracking && now - allOnSinceMs > ALL_ON_TIMEOUT_MS) {
      stopTracking();
    } else if (tracking) {
      error = 0;
      lastLineMs = now;
    }
  } else {
    error = (float)sum / count;
    tracking = true;
    lastLineMs = now;
    allOnSinceMs = 0;
  }
}

void pidStep() {
  integral = constrain(integral + error, -I_LIMIT, I_LIMIT);
  dFiltered += D_FILTER * ((error - prevError) - dFiltered);
  prevError = error;

  float correction = Kp * error + Ki * integral + Kd * dFiltered;
  // Positive error = line is to the right, so speed up the left wheel.
  drive(constrain((int)(baseSpeed + correction), MIN_SPEED, maxSpeed),
        constrain((int)(baseSpeed - correction), MIN_SPEED, maxSpeed));
}

// ---------- Fire suppression ----------

void pump(bool on) {
  digitalWrite(PUMP_PIN, (on != PUMP_ACTIVE_LOW) ? HIGH : LOW);
}

uint8_t readFlames() {
  uint8_t bits = 0;
  for (uint8_t i = 0; i < 3; i++) {
    bits = (bits << 1) | (digitalRead(FLAME_PINS[i]) == FLAME_LEVEL);
  }
  return bits;
}

// Average of the angles of the sensors that see the flame.
int angleFor(uint8_t bits) {
  static const int ANGLE[3] = {ANGLE_LEFT, ANGLE_CENTRE, ANGLE_RIGHT};
  int sum = 0, n = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (bits & (0x04 >> i)) {
      sum += ANGLE[i];
      n++;
    }
  }
  return n ? sum / n : ANGLE_CENTRE;
}

void enterMode(Mode m, unsigned long now) {
  mode = m;
  modeSinceMs = now;
}

void startExtinguish(unsigned long now) {
  brake();
  attempts = 0;
  aimAngle = angleFor(flameBits);
  lastFlameMs = now;
  Serial.println(F("FIRE detected - stopping"));
  enterMode(AIM, now);
}

void resumeFollowing(unsigned long now, bool out) {
  pump(false);
  Serial.println(out ? F("Fire out - resuming") : F("Fire NOT out - resuming"));
  // Robot stood still for seconds: refresh timers + PID, or it would
  // stop (lost-line timer) or lurch (old derivative) when it restarts.
  resetPid();
  lastLineMs = now;
  allOnSinceMs = 0;
  flameStreak = 0;
  ignoreFireUntil = now + FIRE_IGNORE_MS;
  aimAngle = ANGLE_CENTRE;
  nozzle.write(ANGLE_CENTRE);
  enterMode(FOLLOW, now);
}

// Servo: hold the aim angle, and sweep +/- SWEEP_DEG around it while spraying.
void updateNozzle(unsigned long now) {
  if (mode == FOLLOW || now - lastServoMs < SERVO_FRAME_MS) return;
  lastServoMs = now;
  int angle = aimAngle;
  if (mode == SPRAY) {
    long phase = (long)((now - modeSinceMs) % SWEEP_PERIOD_MS);  // 0..period
    long tri = phase < (long)SWEEP_PERIOD_MS / 2 ? phase : (long)SWEEP_PERIOD_MS - phase;
    angle += (int)map(tri, 0, SWEEP_PERIOD_MS / 2, -SWEEP_DEG, SWEEP_DEG);
  }
  nozzle.write(constrain(angle, 0, 180));
}

// Decision: is this a real fire? Flame on any sensor 4 samples in a row
// (20 ms), and not inside the 2 s window after the robot resumed.
bool fireConfirmed(unsigned long now) {
  if (flameBits) { if (flameStreak < 255) flameStreak++; }
  else flameStreak = 0;
  return flameStreak >= FIRE_CONFIRM_SAMPLES && (long)(now - ignoreFireUntil) >= 0;
}

// Decision: is the fire out? Runs every sample while the robot is at a fire.
void extinguishStep(unsigned long now) {
  if (flameBits) {
    lastFlameMs = now;
    aimAngle = angleFor(flameBits);   // follow the flame to another sensor
  }
  unsigned long inMode = now - modeSinceMs;

  switch (mode) {
    case AIM:    // nozzle turns to the flame before any water comes out
      if (inMode >= AIM_MS) { attempts++; pump(true); enterMode(SPRAY, now); }
      break;
    case SPRAY:
      if (now - lastFlameMs >= CLEAR_MS) resumeFollowing(now, true);    // out
      else if (inMode >= MAX_SPRAY_MS) { pump(false); enterMode(PAUSE, now); }
      break;
    case PAUSE:  // pump off: water/steam can fool the sensor, look again
      if (inMode >= RETRY_PAUSE_MS) {
        if (now - lastFlameMs >= RETRY_PAUSE_MS) resumeFollowing(now, true);
        else if (attempts >= MAX_ATTEMPTS) resumeFollowing(now, false);
        else enterMode(AIM, now);                                       // retry
      }
      break;
    default:
      break;
  }
  updateNozzle(now);
}

// ---------- Serial / telemetry ----------

void printSettings() {
  Serial.print(F("Kp="));
  Serial.print(Kp);
  Serial.print(F(" Ki="));
  Serial.print(Ki);
  Serial.print(F(" Kd="));
  Serial.print(Kd);
  Serial.print(F(" base="));
  Serial.print(baseSpeed);
  Serial.print(F(" max="));
  Serial.print(maxSpeed);
  Serial.println(running ? F(" RUN") : F(" STOP"));
}

void printTelemetry() {
  for (uint8_t i = 0; i < 5; i++) {
    Serial.print((sensorBits & (0x10 >> i)) ? '1' : '0');
  }
  Serial.print(F(" fire="));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print((flameBits & (0x04 >> i)) ? '1' : '0');
  }
  Serial.print(F(" err="));
  Serial.print(error);
  Serial.print(F(" L="));
  Serial.print(leftOut);
  Serial.print(F(" R="));
  Serial.print(rightOut);
  if (mode != FOLLOW) Serial.println(F(" FIRE"));
  else Serial.println(!running ? F(" stop") : tracking ? F(" track") : F(" wait"));
}

// Leave fire mode without spraying (used by the stop and test commands).
void abortFire() {
  if (mode != FOLLOW) {
    pump(false);
    flameStreak = 0;
    nozzle.write(ANGLE_CENTRE);
    enterMode(FOLLOW, millis());
  }
}

void motorTest(bool left) {
  abortFire();
  running = false;
  stopTracking();
  Serial.println(left ? F("Left motor forward") : F("Right motor forward"));
  drive(left ? 150 : 0, left ? 0 : 150);
  delay(1000);
  brake();
}

void pumpTest() {
  abortFire();
  running = false;
  stopTracking();
  Serial.println(F("Pump on for 1 s"));
  pump(true);
  delay(1000);
  pump(false);
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'p': Kp = Serial.parseFloat(); printSettings(); break;
      case 'i': Ki = Serial.parseFloat(); integral = 0; printSettings(); break;
      case 'd': Kd = Serial.parseFloat(); printSettings(); break;
      case 's': baseSpeed = constrain(Serial.parseInt(), 0, 255); printSettings(); break;
      case 'm': maxSpeed = constrain(Serial.parseInt(), 0, 255); printSettings(); break;
      case 'g': running = true; printSettings(); break;
      case 'x':
        abortFire();
        running = false;
        stopTracking();
        printSettings();
        break;
      case 't': telemetry = !telemetry; break;
      case 'l': motorTest(true); break;
      case 'r': motorTest(false); break;
      case 'w': pumpTest(); break;
      case '?': printSettings(); break;
      default: break;  // ignore line endings and unknown characters
    }
  }
}

void setup() {
  // Set the pump OFF before the pin becomes an output, so the pump
  // never gives a squirt at power-up.
  pump(false);
  pinMode(PUMP_PIN, OUTPUT);

  // Pull-ups keep unconnected inputs steady, so a missing sensor can't look like a line.
  for (uint8_t i = 0; i < 5; i++) pinMode(SENSOR_PINS[i], INPUT_PULLUP);
  // Same idea for the flame sensors: an unplugged sensor reads HIGH = "no fire".
  for (uint8_t i = 0; i < 3; i++) pinMode(FLAME_PINS[i], INPUT_PULLUP);
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  brake();

  nozzle.attach(SERVO_PIN);  // Servo.h: 50 Hz pulses in the background (Timer1)
  nozzle.write(ANGLE_CENTRE);

  Serial.begin(115200);
  Serial.setTimeout(50);
  Serial.println(F("FireLine Bot - send ? for settings"));
}

void loop() {
  unsigned long now = millis();
  handleSerial();

  // Start-up countdown: blink, then enable. 'g' / 'x' during it take over.
  static bool countdownDone = false;
  if (!countdownDone) {
    if (running || now >= START_DELAY_MS) {
      countdownDone = true;
      running = true;
    } else {
      digitalWrite(LED_BUILTIN, (now / 250) % 2);
    }
  }

  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    sensorBits = readSensors();
    flameBits = readFlames();

    if (running) {
      if (mode == FOLLOW) {
        // Fire has priority over the line.
        if (fireConfirmed(now)) {
          startExtinguish(now);
        } else {
          updateError(now);
          if (tracking) pidStep();
          else brake();
        }
      } else {
        extinguishStep(now);
      }
    }

    if (countdownDone) {
      // LED: steady = tracking, fast blink = fighting a fire.
      digitalWrite(LED_BUILTIN, mode != FOLLOW ? (now / 100) % 2 : tracking);
    }
  }

  if (telemetry && now - lastPrintMs >= 100) {
    lastPrintMs = now;
    printTelemetry();
  }
}
