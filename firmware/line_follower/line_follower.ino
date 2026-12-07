/*
 * Line follower firmware  (Round 2, Deliverable 3)
 * Board : Arduino Nano (ATmega328P)
 * Driver: TB6612FNG      Sensors: Pololu QTR-MD-05A (5 analog, 8 mm pitch)
 *
 * What it does
 *   1. setup(): driver asleep -> 4 s calibration (rMin / rMax per sensor)
 *               -> check the calibration worked -> driver on
 *   2. loop() : every 5 ms (micros(), no delay) read line -> speed -> PID -> motors
 *   3. Safety : line lost for LINE_LOST_MS -> motors and driver off (latched)
 *
 * How to use
 *   - Calibration (4 s, LED on): slide the robot side to side across the line,
 *     at least 50 mm each way, so EVERY sensor (A0 and A4 too) sees floor and line.
 *     LED off = done. Put the robot on the line; it starts 1 s later.
 *   - LED blinks N times, pauses, repeats: sensor N (1 = A0, the leftmost) saw too
 *     little change and the robot will not drive. Press reset and sweep again.
 *   - First time on a new robot: upload the sensor_check sketch and open the Serial
 *     Monitor (115200 baud). The floor should read LOW numbers and the line HIGH ones.
 *     If it is the other way round, set INVERT_READINGS to true.
 *   - Tune at a fixed speed first, then switch adaptive speed on. For a constant speed
 *     set FAST_SPEED and MIN_SPEED both to 88 (0.5 m/s).
 *
 * Where the numbers come from
 *   - PWM_MAX 180      : 255 x 6 V / 8.4 V, keeps the 6 V motors near 6 V on a full battery
 *   - 176.5 PWM per m/s: 180 PWM = 1.02 m/s (300 RPM, 65 mm wheel, no load)
 *   - FAST_SPEED 106   : 0.6 m/s on a straight. MIN_SPEED 62 = 0.35 m/s in a sharp curve.
 *                        speed = FAST_SPEED - SPEED_DROP x |position|, never below MIN_SPEED.
 *                        In my simulator the lap goes from 4.2 s (fixed 0.5 m/s) to 3.7 s.
 *   - KP 53, KD 1.76   : simulator re-run with the real 8 mm sensor pitch,
 *                        Kp 0.30 m/s per unit and Kd 2.0 per step, converted to PWM
 *   - LINE_LOST_MS 260 : one body length (130 mm) at 0.5 m/s, the middle of 0.35 to 0.6 m/s
 *   ALL GAINS MUST BE RETUNED ON THE REAL ROBOT (real sensors are noisy).
 *
 * Assumptions and known limits
 *   - Black line on a white floor, and black reads HIGHER on the QTR analog output
 *     (check with the sensor_check sketch, see above).
 *   - A0 is the LEFTMOST sensor when the robot faces forward.
 *   - If a wheel spins backwards, swap that motor's two wires.
 *   - Switch the robot OFF when the USB cable is plugged in.
 *   - Speed is not regulated: as the battery drains from 8.4 V to 7.4 V the same PWM
 *     gives about 12 % less voltage and the robot slows down. Fixing it needs a voltage
 *     divider on a free analog pin (a BOM change, so not done here).
 *   - A faint stray mark next to the line can still pull the position a little.
 *   - When the line is lost the robot steers hard for up to 260 ms and the inner wheel can
 *     be braked at 0 PWM (TB6612 short brake). In the simulator, limiting the steering
 *     while lost made recovery worse, so there is no limit. If the real robot spins too
 *     hard, add one.
 *   - Everything is tuned in the simulator only, not yet on the real robot. If it wobbles
 *     on straights, lower FAST_SPEED first.
 */

// ---------- OPTIONS ----------
const bool INVERT_READINGS = false;   // true if the line reads LOWER than the floor
const bool SETTLE_READ     = true;    // read each sensor twice, keep the 2nd (see readSensor)

// ---------- PINS ----------
const uint8_t SENSOR_PINS[5] = {A0, A1, A2, A3, A4};  // left to right
const int8_t  WEIGHTS[5]     = {-2, -1, 0, 1, 2};     // position of each sensor

const uint8_t PIN_PWMA = 9;    // left motor speed  (hardware PWM, Timer1)
const uint8_t PIN_PWMB = 10;   // right motor speed (hardware PWM, Timer1)
const uint8_t PIN_AIN1 = 2;    // left motor direction
const uint8_t PIN_AIN2 = 4;
const uint8_t PIN_BIN1 = 7;    // right motor direction
const uint8_t PIN_BIN2 = 8;
const uint8_t PIN_STBY = 12;   // HIGH = driver on

// ---------- SETTINGS ----------
const int16_t  PWM_MAX      = 180;    // never send more than this to a motor
const int16_t  FAST_SPEED   = 106;    // PWM on a straight line (0.6 m/s)
const int16_t  MIN_SPEED    = 62;     // PWM floor in a sharp curve (0.35 m/s)
const float    SPEED_DROP   = (FAST_SPEED - MIN_SPEED) / 2.0;   // PWM lost per position unit (22)
const uint32_t LOOP_US      = 5000;   // 5 ms = 200 Hz
const uint32_t CAL_MS       = 4000;   // calibration time
const uint32_t START_WAIT_MS = 1000;  // pause after calibration so I can put the robot down

// Line-lost timeout: stop after driving one body length without the line.
const uint16_t BODY_LENGTH_MM = 130;
const uint16_t SPEED_MM_S     = 500;
const uint32_t LINE_LOST_MS   = (uint32_t)BODY_LENGTH_MM * 1000UL / SPEED_MM_S;  // 260 ms

// ---------- HELPERS ----------
// Busy-wait for setup and the failure blink only. It is never used in the control loop.
void waitMs(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) { }
}

// One sensor reading. Right after the ADC switches channel it can still hold a little
// of the previous channel, so with SETTLE_READ the first read is thrown away and the
// second is kept. Cost: 5 sensors x 2 reads x about 0.1 ms = about 1 ms of the 5 ms loop.
uint16_t readSensor(uint8_t i) {
  if (SETTLE_READ) analogRead(SENSOR_PINS[i]);
  return analogRead(SENSOR_PINS[i]);
}

// ---------- CALIBRATION ----------
const int32_t CAL_MIN_RANGE = 150;    // each sensor must see at least this much change (0..1023)

uint16_t rMin[5];   // smallest reading seen by each sensor (floor)
uint16_t rMax[5];   // largest reading seen by each sensor (line)

// Slide the robot across the line by hand while the LED is on.
void calibrate() {
  for (uint8_t i = 0; i < 5; i++) {
    rMin[i] = 1023;   // start high, so any real reading is lower
    rMax[i] = 0;      // start low, so any real reading is higher
  }

  digitalWrite(LED_BUILTIN, HIGH);          // LED on = calibrating
  uint32_t start = millis();
  while (millis() - start < CAL_MS) {       // repeat for 4 seconds
    for (uint8_t i = 0; i < 5; i++) {
      uint16_t v = readSensor(i);
      if (v < rMin[i]) rMin[i] = v;
      if (v > rMax[i]) rMax[i] = v;
    }
  }
  digitalWrite(LED_BUILTIN, LOW);           // LED off = done
}

// First sensor (0..4) that did not see enough change, or -1 if every sensor is fine.
int8_t firstBadSensor() {
  for (uint8_t i = 0; i < 5; i++) {
    if ((int32_t)rMax[i] - (int32_t)rMin[i] < CAL_MIN_RANGE) return i;
  }
  return -1;
}

// Calibration failed: blink "sensor number" times, pause, repeat. Never drives.
void failBlink(uint8_t sensorNumber) {      // 1 = A0 ... 5 = A4
  for (;;) {
    for (uint8_t b = 0; b < sensorNumber; b++) {
      digitalWrite(LED_BUILTIN, HIGH);  waitMs(200);
      digitalWrite(LED_BUILTIN, LOW);   waitMs(200);
    }
    waitMs(1200);
  }
}

// ---------- LINE POSITION ----------
// Same idea as my concept note: a weighted average of the sensor positions.
// One change: readings below NOISE_FLOOR are ignored, so faint noise from the
// white floor cannot drag the answer away from the real line.
float position     = 0;       // -2 (far left) ... +2 (far right)
float lastPosition = 0;       // remembered for when the line is lost
bool  lineSeen     = false;   // true if the line is under the sensor bar

const int32_t LINE_PEAK_MIN = 200;    // darkest sensor must reach 20 % (scale 0..1000)
const int32_t NOISE_FLOOR   = 150;    // readings below 15 % count as zero
const float   LOST_POSITION = 2.5;    // when lost, pretend the line is just past the outer sensor

static_assert(LINE_PEAK_MIN > NOISE_FLOOR, "LINE_PEAK_MIN must be above NOISE_FLOOR");

void readLine() {
  int32_t n[5];                                  // 0 = floor, 1000 = line
  int32_t darkest = 0;
  for (uint8_t i = 0; i < 5; i++) {
    int32_t v     = readSensor(i);
    int32_t range = (int32_t)rMax[i] - (int32_t)rMin[i];
    if (range < 20) range = 20;                  // avoid dividing by zero
    int32_t x = (v - rMin[i]) * 1000L / range;
    n[i] = constrain(x, 0, 1000);
    if (INVERT_READINGS) n[i] = 1000 - n[i];
    if (n[i] > darkest) darkest = n[i];
  }

  if (darkest < LINE_PEAK_MIN) {                 // nothing dark enough: line lost
    lineSeen = false;
    if (lastPosition > 0)      position =  LOST_POSITION;
    else if (lastPosition < 0) position = -LOST_POSITION;
    else                       position = 0.0;
    return;
  }

  int32_t sum = 0, wsum = 0;
  for (uint8_t i = 0; i < 5; i++) {
    int32_t w = n[i] - NOISE_FLOOR;              // ignore the faint part
    if (w < 0) w = 0;
    sum  += w;
    wsum += w * WEIGHTS[i];
  }
  position     = (float)wsum / (float)sum;       // sum >= 50, never zero
  lastPosition = position;
  lineSeen     = true;
}

// ---------- PID with anti-windup and a filtered D term ----------
const float DT = LOOP_US / 1000000.0;   // 0.005 s, fixed time step

const float KP = 53.0;     // 0.30 m/s per unit x 176.5 PWM per m/s
const float KI = 0.0;      // simulator has no integral term; raise on the real robot
const float KD = 1.76;     // 2.0 per step x 176.5 x DT

const float D_ALPHA   = 0.3;    // D filter: 0.3 new + 0.7 old (1.0 = no filter, smaller = smoother)
const float I_LIMIT   = 4.0;    // anti-windup: max |integral|
const float OUT_LIMIT = PWM_MAX;      // the wheels are clamped to 0..PWM_MAX in drive(), never backwards

float integral  = 0;
float lastError = 0;
float dFilt     = 0;            // smoothed derivative

void resetPID() {
  integral  = 0;
  lastError = 0;
  dFilt     = 0;
}

float computePID(float error) {         // error = position (target is 0)
  integral += error * DT;
  integral  = constrain(integral, -I_LIMIT, I_LIMIT);   // anti-windup

  float dRaw = (error - lastError) / DT;                // how fast the error is changing
  lastError  = error;
  dFilt      = D_ALPHA * dRaw + (1.0 - D_ALPHA) * dFilt;  // smooth out sensor noise

  float out = KP * error + KI * integral + KD * dFilt;
  return constrain(out, -OUT_LIMIT, OUT_LIMIT);
}

// ---------- MOTORS ----------
void driverEnable(bool on) {
  digitalWrite(PIN_STBY, on ? HIGH : LOW);   // HIGH = driver awake
}

void stopMotors() {
  analogWrite(PIN_PWMA, 0);
  analogWrite(PIN_PWMB, 0);
  digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, LOW);
}

void setMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, int16_t speed) {
  speed = constrain(speed, -PWM_MAX, PWM_MAX);   // never above the cap
  if (speed >= 0) {                              // forward
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, speed);
  } else {                                       // reverse
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -speed);
  }
}

void drive(int16_t left, int16_t right) {
  setMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, left);    // left  = channel A
  setMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, right);   // right = channel B
}

// Adaptive speed: fastest on a straight, slower as the line moves away from the centre.
// The line is lost at |position| = 2.5, so a lost line also gives MIN_SPEED.
int16_t speedFor(float pos) {
  float s = FAST_SPEED - SPEED_DROP * fabs(pos);
  if (s < MIN_SPEED) s = MIN_SPEED;
  return (int16_t)s;
}

void motorsInit() {
  pinMode(PIN_PWMA, OUTPUT);  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  driverEnable(false);   // driver asleep until we are ready
  stopMotors();
}

// ---------- MAIN ----------

uint32_t nextTick  = 0;      // when the next 5 ms step is due (micros)
bool     lost      = false;  // line currently lost?
uint32_t lostStart = 0;      // when the loss began (millis)
bool     prevSeen  = true;   // was the line seen on the previous step?
bool     halted    = false;  // latched stop (press reset to restart)

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  for (uint8_t i = 0; i < 5; i++) pinMode(SENSOR_PINS[i], INPUT);

  motorsInit();          // pins set, driver asleep, motors stopped
  calibrate();           // 4 s, slide robot across the line

  int8_t bad = firstBadSensor();
  if (bad >= 0) failBlink(bad + 1);      // never returns

  waitMs(START_WAIT_MS); // short wait so I can put the robot down

  // Start the PID from where the line really is, so the first step has no fake kick.
  resetPID();
  readLine();
  lastError = position;
  prevSeen  = lineSeen;

  driverEnable(true);    // wake the driver
  nextTick = micros() + LOOP_US;
}

void loop() {
  if (halted) return;                          // stay stopped until reset

  uint32_t now = micros();
  if ((int32_t)(now - nextTick) < 0) return;   // not time yet
  nextTick += LOOP_US;
  if ((int32_t)(now - nextTick) > 0) nextTick = now + LOOP_US;  // fell behind

  readLine();

  // When the reading jumps between a real value and the made-up "lost" value,
  // a derivative would see a huge fake change. Restart it cleanly instead.
  if (lineSeen != prevSeen) {
    lastError = position;
    dFilt     = 0;
    integral  = 0;
    prevSeen  = lineSeen;
  }

  if (!lineSeen) {                             // ----- line-lost safety -----
    if (!lost) { lost = true; lostStart = millis(); }
    if (millis() - lostStart >= LINE_LOST_MS) {
      halted = true;
      stopMotors();
      driverEnable(false);
      digitalWrite(LED_BUILTIN, HIGH);         // LED on = stopped
      return;
    }
  } else {
    lost = false;
  }

  float   corr  = computePID(position);
  int16_t speed = speedFor(position);
  drive(constrain(speed + (int16_t)corr, 0, PWM_MAX),     // never backwards, never above the cap
        constrain(speed - (int16_t)corr, 0, PWM_MAX));
}
