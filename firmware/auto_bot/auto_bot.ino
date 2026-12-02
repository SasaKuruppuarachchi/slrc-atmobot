// auto_bot.ino - Arduino Mega 2560 HAL of the AUTO bot (SLRC 2016 "Avengers").
//
// All behaviour lives in src/auto_core.cpp (hardware independent, shared with the simulators).
// This file only reads sensors, drives actuators and stores the map in EEPROM, at a fixed 100 Hz.
//
// Hardware as photographed in 2016 (docs/img/build_2016): GB37Y3530 37 mm 12 V 366 rpm gearmotors with hall
// encoders, red L298N module, 3S LiPo + two LM2596 bucks (5 V logic, 6 V servos), HC-SR04 with a Sharp
// GP2Y0A41SK0F IR ranger below it, 8-sensor QTR array, custom "HyperMECH [Auto]" shield (buzzer, LED, reset).
//
// Pin map (keep in sync with hardware/PINOUT.md and hardware/gen_wiring.py):
//   L298N      ENA D9  IN1 D30 IN2 D31 (left motor, OUT1/OUT2)    ENA/ENB jumpers removed
//              ENB D10 IN3 D32 IN4 D33 (right motor, OUT3/OUT4)   D9/D10 = Timer2 PWM (Servo uses Timer5:
//              44/45/46 have no PWM; tone() would steal Timer2 -> the buzzer is an ACTIVE one, on/off only)
//   QTR-8RC    sensor 1..8 -> A8..A15 (PORTK, sensor 1 = robot's right = line[0]), LEDON D47
//   HC-SR04    TRIG D23, ECHO D19 (external interrupt, non-blocking)
//   Sharp      GP2Y0A41SK0F (4..30 cm) analog out -> A1; fused with the HC-SR04 into in.us_mm (rangeFused)
//   Encoders   left A D2 / B D24, right A D3 / B D25 (hall, 11 PPR; set ENC_TICKS_PER_WHEEL_REV = 0 to use the PWM model)
//   Servos     arm (MG996R) D11, gripper (MG90S) D12, powered from the 6 V LM2596 rail
//   UI         start button D26 -> GND, mode switch D27 -> GND (closed = DRY RUN), LED D13 + D28, buzzer D29
//   Bluetooth  HC-05 on the shield header: Serial3 (TX3 D14 -> RXD via 1k/2k, RX3 D15 <- TXD), 9600 baud,
//              mirrors the USB log and accepts the same one-letter commands
//   Battery    A0 via 20k/10k divider (3S LiPo, 12.6 V -> 4.2 V)
#include <Servo.h>
#include <EEPROM.h>
#include <avr/io.h>
#include "src/auto_core.h"

// ------------------------------------------------------------------------------------------ pins
const uint8_t PIN_ENA = 9, PIN_IN1 = 30, PIN_IN2 = 31;     // L298N channel A: left motor
const uint8_t PIN_ENB = 10, PIN_IN3 = 32, PIN_IN4 = 33;    // L298N channel B: right motor
const uint8_t PIN_QTR_LEDON = 47;          // QTR sensors 1..8 are A8..A15 = PORTK bits 0..7
const uint8_t PIN_US_TRIG = 23, PIN_US_ECHO = 19;
const uint8_t PIN_SHARP = A1;              // Sharp GP2Y0A41SK0F analog output
const uint8_t PIN_BUZZER = 29;             // active 5 V buzzer on the shield (HIGH = sound)
const uint8_t PIN_ENC_LA = 2, PIN_ENC_LB = 24, PIN_ENC_RA = 3, PIN_ENC_RB = 25;
const uint8_t PIN_ARM = 11, PIN_GRIP = 12;
const uint8_t PIN_BUTTON = 26, PIN_MODE = 27;
const uint8_t PIN_LED = 13, PIN_LED_EXT = 28;
const uint8_t PIN_VBAT = A0;

// ------------------------------------------------------------------------------------- settings
const bool MOTOR_L_INVERT = false, MOTOR_R_INVERT = true;   // right motor is mirrored on the chassis
const int8_t ENC_L_SIGN = 1, ENC_R_SIGN = -1;
// Encoder counts per WHEEL revolution as counted by the ISRs below (RISING edges of channel A only).
// The core works in 360 ticks/rev; the HAL rescales from the running total (no drift).
// GB37Y3530 (DC12V 366 rpm): hall encoder with 11 pulses per MOTOR rev per channel, gearbox ~30:1 (a ~11000 rpm
// 3530 motor / 30 = 366 rpm) -> 11 x 30 = 330 rising A edges per wheel rev. PLACEHOLDER: the ratio is inferred
// from the rpm, not read off the label (30:1 and 34:1 boxes exist). MEASURE IT: mark a wheel, push the robot exactly
// 10 wheel turns, read the 'r' command's raw counts and divide by 10. Set to 0 to disable the encoders (the core
// then dead-reckons with its PWM -> speed model, which needs a well calibrated cfg::PWM_MIN / VMAX).
const int32_t ENC_TICKS_PER_WHEEL_REV = 330;
const uint16_t QTR_TIMEOUT_US = 2500;
const uint32_t LOOP_MS = 10;               // 100 Hz
const uint32_t US_PERIOD_MS = 30;          // HC-SR04 ping period (>= 25 ms echo timeout)
const uint32_t US_TIMEOUT_US = 25000;
const float US_MM_PER_US = 0.1715f;        // 343 m/s, round trip
// servo calibration: arm phi (deg) -> servo deg, gripper gap (mm) -> servo deg
const int ARM_SERVO_AT_0 = 45, ARM_SERVO_SIGN = 1;           // phi -8 -> 37, 90 -> 135
const float GRIP_SERVO_AT_140 = 30.0f, GRIP_SERVO_PER_MM = 1.5f;  // 140 mm -> 30, 110 mm -> 75
const float VBAT_SCALE = 5.0f / 1023.0f * 3.0f;               // 20k/10k divider: 12.6 V -> 4.2 V
const float VBAT_LOW = 10.5f;              // 3.5 V/cell under load: warning beeps while idle
// Sharp GP2Y0A41SK0F: power-law fit of the datasheet curve, d[cm] = 12.08 * V^-1.058 (valid 4..30 cm). Below 4 cm
// the output FOLDS BACK (falls again), so a reading near the 40 mm floor means "40 mm or closer": it is clamped to
// 40 mm and never reported smaller. CALIBRATE: print 'r' at 50/100/150/200/250 mm from a white card and refit.
const float SHARP_K = 120.8f, SHARP_EXP = -1.058f;       // mm, volts
const float SHARP_MIN_MM = 40.0f, SHARP_MAX_MM = 300.0f;  // datasheet range; beyond 300 mm = no target
const float SHARP_USE_BELOW_MM = 250.0f;   // fusion: the Sharp wins below this, the HC-SR04 above
const float SHARP_FACE_OFFSET_MM = 0.0f;   // Sharp lens plane BEHIND the HC-SR04 face (+) - photos: flush, measure

// ------------------------------------------------------------------------------- EEPROM layout
//   0..3 magic "SLRC", 4 version, 5 NX, 6 NY, 7..86 map (80 B), 87 checksum
//   128..129 magic 0xCA 0x1B, 130.. QTR min[8] / max[8] (uint16)
const int EE_MAP = 0, EE_CAL = 128;
const uint8_t EE_VERSION = 1;

Servo armServo, gripServo;
AutoInputs in;
AutoOutputs out;
uint16_t qtrMin[8], qtrMax[8];
// USB Serial + Bluetooth (Serial3) log, so the same prints reach both
class DualLog : public Print {
 public:
  size_t write(uint8_t c) override { Serial.write(c); Serial3.write(c); return 1; }
} LOG;

volatile int32_t encL = 0, encR = 0;
volatile uint32_t usRise = 0, usWidth = 0;
volatile bool usReady = false;
uint32_t usTrigMs = 0;
bool usWaiting = false;
float usLast = -1.0f;
uint16_t sharpRaw[3] = {0, 0, 0};
uint8_t sharpIdx = 0;
float sharpLast = -1.0f;
uint8_t beepLeft = 0;        // buzzer: remaining beeps of the current pattern
uint16_t beepOnMs = 0, beepOffMs = 0;
uint32_t beepT0 = 0;
bool beepOn = false;
uint32_t vbatCheckMs = 0;
float vbatLast = 0.0f;
uint8_t lastState = 255;
uint32_t nextLoop = 0;
bool btnStable = false, btnRaw = false;
uint32_t btnChangeMs = 0;

// ------------------------------------------------------------------------------------ interrupts
void isrEncL() { encL += (digitalRead(PIN_ENC_LB) ? -1 : 1) * ENC_L_SIGN; }
void isrEncR() { encR += (digitalRead(PIN_ENC_RB) ? -1 : 1) * ENC_R_SIGN; }
void isrEcho() {
  if (digitalRead(PIN_US_ECHO)) usRise = micros();
  else { usWidth = micros() - usRise; usReady = true; }
}

// --------------------------------------------------------------------------------- QTR-8RC (RC)
void qtrReadRaw(uint16_t raw[8]) {
  for (uint8_t k = 0; k < 8; ++k) raw[k] = QTR_TIMEOUT_US;
  DDRK = 0xFF; PORTK = 0xFF;          // charge the sensor capacitors
  delayMicroseconds(10);
  noInterrupts();
  DDRK = 0x00; PORTK = 0x00;          // inputs, no pull-ups: decay time ~ darkness
  interrupts();
  uint32_t t0 = micros();
  uint8_t pending = 0xFF;
  while (pending) {
    uint32_t dt = micros() - t0;
    if (dt >= QTR_TIMEOUT_US) break;
    uint8_t fell = pending & (uint8_t)~PINK;
    if (fell) {
      for (uint8_t k = 0; k < 8; ++k) if (fell & (1 << k)) raw[k] = (uint16_t)dt;
      pending &= (uint8_t)~fell;
    }
  }
}

void qtrReadCalibrated(uint16_t v[8]) {
  uint16_t raw[8];
  qtrReadRaw(raw);
  for (uint8_t k = 0; k < 8; ++k) {
    int32_t den = (int32_t)qtrMax[k] - qtrMin[k];
    int32_t x = den > 0 ? ((int32_t)raw[k] - qtrMin[k]) * 1000L / den : 500;
    v[k] = (uint16_t)constrain(x, 0L, 1000L);
  }
}

void calLoad() {
  if (EEPROM.read(EE_CAL) == 0xCA && EEPROM.read(EE_CAL + 1) == 0x1B) {
    EEPROM.get(EE_CAL + 2, qtrMin);
    EEPROM.get(EE_CAL + 2 + sizeof(qtrMin), qtrMax);
  } else {
    for (uint8_t k = 0; k < 8; ++k) { qtrMin[k] = 150; qtrMax[k] = 2000; }
  }
}

// Hold the start button while powering up: the bot rocks left/right over the start stub for 3 s
// (white stub + red square) and stores the per-sensor min/max.
void calibrate() {
  for (uint8_t k = 0; k < 8; ++k) { qtrMin[k] = QTR_TIMEOUT_US; qtrMax[k] = 0; }
  beep(1, 300, 0);
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    uint32_t ph = (millis() - t0) / 375;               // 8 swings of ~25 deg (adjust the PWM on the robot)
    int16_t p = (ph % 2 == 0) ? 30 : -30;            // ~85 mm/s wheel speed (366 rpm motors, PWM_MIN 12)
    if (ph == 0 || ph == 7) p /= 2;                    // start/end half swings: come back centred
    setMotor(p, PIN_ENA, PIN_IN1, PIN_IN2, MOTOR_L_INVERT);
    setMotor(-p, PIN_ENB, PIN_IN3, PIN_IN4, MOTOR_R_INVERT);
    beepUpdate(millis());
    uint16_t raw[8];
    qtrReadRaw(raw);
    for (uint8_t k = 0; k < 8; ++k) {
      if (raw[k] < qtrMin[k]) qtrMin[k] = raw[k];
      if (raw[k] > qtrMax[k]) qtrMax[k] = raw[k];
    }
    digitalWrite(PIN_LED, (millis() / 100) & 1);
  }
  setMotor(0, PIN_ENA, PIN_IN1, PIN_IN2, MOTOR_L_INVERT);
  setMotor(0, PIN_ENB, PIN_IN3, PIN_IN4, MOTOR_R_INVERT);
  EEPROM.update(EE_CAL, 0xCA);
  EEPROM.update(EE_CAL + 1, 0x1B);
  EEPROM.put(EE_CAL + 2, qtrMin);
  EEPROM.put(EE_CAL + 2 + sizeof(qtrMin), qtrMax);
  LOG.println(F("# QTR calibrated"));
  beep(2, 80, 80);
}

// --------------------------------------------------------------------------------------- motors
// L298N: EN = PWM (sign-magnitude), INx/INy = direction; INx = INy with EN high = fast motor brake.
void setMotor(int16_t pwm, uint8_t pinEn, uint8_t inA, uint8_t inB, bool invert) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW);  analogWrite(pinEn, pwm); }
  else if (pwm < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); analogWrite(pinEn, -pwm); }
  else              { digitalWrite(inA, LOW);  digitalWrite(inB, LOW);  analogWrite(pinEn, 255); }  // brake
}

void motorsOff() {           // coast, used before the first core step
  digitalWrite(PIN_ENA, LOW); digitalWrite(PIN_ENB, LOW);
}

void writeServos(int16_t armDeg, int16_t gripMm) {
  int a = ARM_SERVO_AT_0 + ARM_SERVO_SIGN * armDeg;
  float g = GRIP_SERVO_AT_140 + (140.0f - gripMm) * GRIP_SERVO_PER_MM;
  armServo.write(constrain(a, 0, 180));
  gripServo.write(constrain((int)(g + 0.5f), 0, 180));
}

// ----------------------------------------------------------------------------------- ultrasonic
void ultrasonicUpdate(uint32_t now) {
  if (usReady) {
    noInterrupts();
    uint32_t w = usWidth;
    usReady = false;
    interrupts();
    usWaiting = false;
    usLast = (w > 0 && w < US_TIMEOUT_US) ? w * US_MM_PER_US : -1.0f;
  } else if (usWaiting && now - usTrigMs > US_TIMEOUT_US / 1000 + 1) {
    usWaiting = false;
    usLast = -1.0f;                                   // no echo within the timeout
  }
  if (!usWaiting && now - usTrigMs >= US_PERIOD_MS) {
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);
    usTrigMs = now;
    usWaiting = true;
  }
}

// ------------------------------------------------------------------------------- Sharp + fusion
// One ADC sample per 10 ms loop (the sensor itself updates every ~16.5 ms), median of the last 3.
void sharpUpdate() {
  sharpRaw[sharpIdx] = (uint16_t)analogRead(PIN_SHARP);
  sharpIdx = (sharpIdx + 1) % 3;
  uint16_t a = sharpRaw[0], b = sharpRaw[1], c = sharpRaw[2];
  uint16_t med = max(min(a, b), min(max(a, b), c));
  float v = med * (5.0f / 1023.0f);
  if (v < 0.25f) { sharpLast = -1.0f; return; }            // nothing within ~45 cm (or unplugged)
  float d = SHARP_K * pow(v, SHARP_EXP);
  if (d > SHARP_MAX_MM) { sharpLast = -1.0f; return; }
  sharpLast = d < SHARP_MIN_MM ? SHARP_MIN_MM : d;
}

// What the core gets as in.us_mm (distance from the HC-SR04 face): below 250 mm the Sharp (precise, no 20 mm
// HC-SR04 dead zone garbage, no specular misses on the panel), otherwise the HC-SR04 (up to 4 m). The Sharp never
// reports < 40 mm: the handover creep (stop at 25 mm) therefore ends on its odometry limit, see firmware/README.md.
float rangeFused() {
  if (sharpLast > 0.0f && sharpLast < SHARP_USE_BELOW_MM) {
    float d = sharpLast - SHARP_FACE_OFFSET_MM;
    return d > 1.0f ? d : 1.0f;
  }
  return usLast;
}

// ---------------------------------------------------------------------------------------- buzzer
void beep(uint8_t n, uint16_t onMs, uint16_t offMs) {
  beepLeft = n; beepOnMs = onMs; beepOffMs = offMs;
  beepOn = true; beepT0 = millis();
  digitalWrite(PIN_BUZZER, HIGH);
}

void beepUpdate(uint32_t now) {
  if (!beepLeft) return;
  if (beepOn && now - beepT0 >= beepOnMs) {
    digitalWrite(PIN_BUZZER, LOW);
    beepOn = false; beepT0 = now;
    if (--beepLeft == 0) return;
  } else if (!beepOn && now - beepT0 >= beepOffMs) {
    digitalWrite(PIN_BUZZER, HIGH);
    beepOn = true; beepT0 = now;
  }
}

void beepForState(uint8_t s) {
  switch (s) {
    case AUTO_S_ERROR: case AUTO_S_ABORTED: beep(3, 150, 100); break;   // error / aborted
    case AUTO_S_DONE: case AUTO_S_DRY_DONE: beep(2, 80, 80); break;
    case AUTO_S_IDLE: break;
    default: beep(1, 25, 0);                                            // short chirp on every transition
  }
}

// ----------------------------------------------------------------------------------- EEPROM map
void mapSave() {
  uint8_t m[AUTO_MAP_BYTES];
  if (auto_get_map(m, sizeof(m)) != AUTO_MAP_BYTES) return;
  uint8_t sum = 0;
  EEPROM.update(EE_MAP + 0, 'S'); EEPROM.update(EE_MAP + 1, 'L');
  EEPROM.update(EE_MAP + 2, 'R'); EEPROM.update(EE_MAP + 3, 'C');
  EEPROM.update(EE_MAP + 4, EE_VERSION); EEPROM.update(EE_MAP + 5, 8); EEPROM.update(EE_MAP + 6, 10);
  for (int k = 0; k < AUTO_MAP_BYTES; ++k) { EEPROM.update(EE_MAP + 7 + k, m[k]); sum += m[k]; }
  EEPROM.update(EE_MAP + 7 + AUTO_MAP_BYTES, sum);
  LOG.println(F("# map saved to EEPROM"));
}

bool mapLoad() {
  if (EEPROM.read(EE_MAP) != 'S' || EEPROM.read(EE_MAP + 1) != 'L' || EEPROM.read(EE_MAP + 2) != 'R' ||
      EEPROM.read(EE_MAP + 3) != 'C' || EEPROM.read(EE_MAP + 4) != EE_VERSION) return false;
  uint8_t m[AUTO_MAP_BYTES], sum = 0;
  for (int k = 0; k < AUTO_MAP_BYTES; ++k) { m[k] = EEPROM.read(EE_MAP + 7 + k); sum += m[k]; }
  if (sum != EEPROM.read(EE_MAP + 7 + AUTO_MAP_BYTES)) return false;
  auto_set_map(m, AUTO_MAP_BYTES);
  return true;
}

void mapPrint() {  // ASCII map: '+' junction, '-'/'|' segments
  uint8_t m[AUTO_MAP_BYTES];
  auto_get_map(m, sizeof(m));
  for (int j = 9; j >= 0; --j) {
    for (int i = 0; i < 8; ++i) { LOG.print('+'); LOG.print(i < 7 ? ((m[j * 8 + i] & 2) ? "---" : "   ") : ""); }
    LOG.println();
    if (j > 0) {
      for (int i = 0; i < 8; ++i) { LOG.print((m[j * 8 + i] & 4) ? '|' : ' '); LOG.print(i < 7 ? "   " : ""); }
      LOG.println();
    }
  }
}

// ------------------------------------------------------------------------------------------ LED
void ledUpdate(uint8_t pattern, uint32_t now) {
  bool on;
  switch (pattern) {
    case AUTO_LED_IDLE:  on = (now % 1000) < 100; break;                 // heartbeat
    case AUTO_LED_DRY:   on = (now % 400) < 200; break;                  // 2.5 Hz
    case AUTO_LED_MAIN:  on = true; break;
    case AUTO_LED_WAIT:  on = (now % 200) < 100; break;                  // 5 Hz: waiting at the pit
    case AUTO_LED_DONE:  on = (now % 1500) < 1200; break;
    case AUTO_LED_ERROR: on = (now % 100) < 50; break;                   // 10 Hz
    default:             on = false;
  }
  digitalWrite(PIN_LED, on);
  digitalWrite(PIN_LED_EXT, on);
}

// ---------------------------------------------------------------------------------------- setup
void setup() {
  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_ENB, OUTPUT); motorsOff();     // first: L298N enables low
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  Serial.begin(115200);
  Serial3.begin(9600);                        // HC-05 on the shield's Bluetooth header
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_QTR_LEDON, OUTPUT); digitalWrite(PIN_QTR_LEDON, HIGH);   // emitters always on
  pinMode(PIN_US_TRIG, OUTPUT); pinMode(PIN_US_ECHO, INPUT);
  pinMode(PIN_SHARP, INPUT);
  for (uint8_t k = 0; k < 3; ++k) sharpUpdate();
  vbatLast = analogRead(PIN_VBAT) * VBAT_SCALE;
  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  pinMode(PIN_BUTTON, INPUT_PULLUP); pinMode(PIN_MODE, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_LED_EXT, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), isrEcho, CHANGE);

  auto_init();
  armServo.attach(PIN_ARM);
  gripServo.attach(PIN_GRIP);
  writeServos(90, 110);                       // STOW, CLOSED (same as the core's power-on state)

  calLoad();
  if (digitalRead(PIN_BUTTON) == LOW) {       // button held at power-on -> line sensor calibration
    delay(500);
    calibrate();
    while (digitalRead(PIN_BUTTON) == LOW) {}
  }
  bool haveMap = mapLoad();
  LOG.print(F("# AUTO bot ready, map "));
  LOG.println(haveMap ? F("loaded from EEPROM") : F("missing (full grid assumed)"));
  beep(haveMap ? 1 : 2, haveMap ? 60 : 400, 150);   // long double beep: no map stored yet
  nextLoop = millis();
}

// ----------------------------------------------------------------------------------------- loop
void loop() {
  uint32_t now = millis();
  ultrasonicUpdate(now);
  beepUpdate(now);
  int ci = Serial.available() ? Serial.read() : (Serial3.available() ? Serial3.read() : -1);
  if (ci == 'm') mapPrint();
  if (ci == 'e') { EEPROM.update(EE_MAP, 0xFF); LOG.println(F("# map erased (reboot)")); }
  if (ci == 'r') {   // raw sensors for calibration: sonar, Sharp, fused, raw encoder counts, battery
    noInterrupts();
    int32_t el = encL, er = encR;
    interrupts();
    LOG.print(F("# us ")); LOG.print(usLast, 1); LOG.print(F(" sharp ")); LOG.print(sharpLast, 1);
    LOG.print(F(" fused ")); LOG.print(rangeFused(), 1); LOG.print(F(" encA ")); LOG.print(el);
    LOG.print(' '); LOG.print(er); LOG.print(F(" vbat ")); LOG.println(analogRead(PIN_VBAT) * VBAT_SCALE, 2);
  }
  if ((int32_t)(now - nextLoop) < 0) return;
  nextLoop += LOOP_MS;
  if ((int32_t)(now - nextLoop) > 5 * (int32_t)LOOP_MS) nextLoop = now;   // overrun: resync

  // debounced start button (level), the core reacts to the rising edge
  bool raw = digitalRead(PIN_BUTTON) == LOW;
  if (raw != btnRaw) { btnRaw = raw; btnChangeMs = now; }
  if (now - btnChangeMs >= 30) btnStable = btnRaw;

  in.t_ms = now;
  qtrReadCalibrated(in.line);
  sharpUpdate();
  in.us_mm = rangeFused();
  noInterrupts();
  int32_t el = encL, er = encR;
  interrupts();
  if (ENC_TICKS_PER_WHEEL_REV > 0) {
    in.enc_l = (int32_t)((int64_t)el * 360 / ENC_TICKS_PER_WHEEL_REV);
    in.enc_r = (int32_t)((int64_t)er * 360 / ENC_TICKS_PER_WHEEL_REV);
  } else {
    in.enc_l = in.enc_r = 0;   // core never sees a tick -> PWM speed model
  }
  in.button = btnStable ? 1 : 0;
  in.start_mode = digitalRead(PIN_MODE) == LOW ? 1 : 0;

  auto_step(&in, &out);

  setMotor(out.pwm_l, PIN_ENA, PIN_IN1, PIN_IN2, MOTOR_L_INVERT);
  setMotor(out.pwm_r, PIN_ENB, PIN_IN3, PIN_IN4, MOTOR_R_INVERT);
  writeServos(out.arm_deg, out.grip_mm);
  ledUpdate(out.led, now);

  if (out.state != lastState) {
    if (out.state == AUTO_S_DRY_DONE) mapSave();
    if (lastState != 255) beepForState(out.state);
    lastState = out.state;
    LOG.print(now); LOG.print(F(" state ")); LOG.print(auto_state_name(out.state));
    LOG.print(F(" node ")); LOG.print(out.node_i); LOG.print(','); LOG.print(out.node_j);
    LOG.print(F(" h ")); LOG.print(out.heading);
    LOG.print(F(" vbat ")); LOG.println(analogRead(PIN_VBAT) * VBAT_SCALE, 2);
  }

  // low battery: 3 short beeps every 5 s while idle (VBAT < 6 V = running from USB only, ignore)
  if (now - vbatCheckMs >= 1000) {
    vbatCheckMs = now;
    vbatLast = 0.8f * vbatLast + 0.2f * (analogRead(PIN_VBAT) * VBAT_SCALE);
    bool idle = out.state == AUTO_S_IDLE || out.state == AUTO_S_DONE || out.state == AUTO_S_DRY_DONE;
    if (idle && vbatLast > 6.0f && vbatLast < VBAT_LOW && (now / 1000) % 5 == 0 && !beepLeft) beep(3, 40, 60);
  }
}
