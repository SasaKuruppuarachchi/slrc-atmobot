// auto_bot.ino - Arduino Mega 2560 HAL of the AUTO bot (SLRC 2016 "Avengers").
//
// All behaviour lives in src/auto_core.cpp (hardware independent, shared with the simulators).
// This file only reads sensors, drives actuators and stores the map in EEPROM, at a fixed 100 Hz.
//
// Buildable redesign (cad/auto_bot, hardware/BOM.md): two N20 12 V metal gearmotors with magnetic quadrature
// encoders on PETG clamps, TB6612FNG dual driver (the 2016 build's L298N still works: DRIVER_TB6612 = false),
// 3S LiPo + two bucks (5 V logic, 6 V servos), HC-SR04 with a Sharp GP2Y0A41SK0F IR ranger below it, QTR-8RC array,
// MG996R shoulder through a 24:36 PETG gear pair, MG90S gripper on a rack-and-pinion (src/joints_auto.h).
//
// Pin map (keep in sync with hardware/PINOUT.md and hardware/gen_wiring.py):
//   TB6612FNG  PWMA D9  AIN1 D30 AIN2 D31 (left motor, AO1/AO2)   STBY D34 (low = all outputs off)
//              PWMB D10 BIN1 D32 BIN2 D33 (right motor, BO1/BO2)  D9/D10 = Timer2 PWM (Servo uses Timer5:
//              44/45/46 have no PWM; tone() would steal Timer2 -> the buzzer is an ACTIVE one, on/off only)
//              (L298N: ENA/ENB on D9/D10, IN1..IN4 on D30..D33, STBY unused)
//   QTR-8RC    sensor 1..8 -> A8..A15 (PORTK, sensor 1 = robot's right = line[0]), LEDON D47
//   HC-SR04    TRIG D23, ECHO D19 (external interrupt, non-blocking)
//   Sharp      GP2Y0A41SK0F (4..30 cm) analog out -> A1; fused with the HC-SR04 into in.us_mm (rangeFused)
//   Encoders   left A D2 / B D24, right A D3 / B D25 (N20 magnetic encoder, both edges of A counted = 2 x PPR per
//              motor rev; set ENC_TICKS_PER_WHEEL_REV = 0 to use the PWM model)
//   Servos     arm (MG996R) D11, gripper (MG90S) D12, powered from the 6 V rail; joint values -> pulses in
//              src/joints_auto.h, per-robot trims in EEPROM (bench commands below)
//   UI         start button D26 -> GND, mode switch D27 -> GND (closed = DRY RUN), LED D13 + D28, buzzer D29
//   Bluetooth  HC-05 on the shield header: Serial3 (TX3 D14 -> RXD via 1k/2k, RX3 D15 <- TXD), 9600 baud,
//              mirrors the USB log and accepts the same one-letter commands
//   Battery    A0 via 20k/10k divider (3S LiPo, 12.6 V -> 4.2 V)
#include <Servo.h>
#include <EEPROM.h>
#include <avr/io.h>
#include "src/auto_core.h"
#include "src/auto_config.h"   // cfg:: presets (ARM_STOW, GRIP_CLOSED, WHEEL_D) shared with the core
#include "src/joints_auto.h"

// ------------------------------------------------------------------------------------------ pins
const uint8_t PIN_ENA = 9, PIN_IN1 = 30, PIN_IN2 = 31;     // driver channel A (PWMA/ENA): left motor
const uint8_t PIN_ENB = 10, PIN_IN3 = 32, PIN_IN4 = 33;    // driver channel B (PWMB/ENB): right motor
const uint8_t PIN_STBY = 34;                               // TB6612FNG standby (HIGH = enabled)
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
const bool DRIVER_TB6612 = true;           // false: L298N module (2016 build) - only the brake/standby logic differs
const bool MOTOR_L_INVERT = false, MOTOR_R_INVERT = true;   // right motor is mirrored on the chassis
const int8_t ENC_L_SIGN = 1, ENC_R_SIGN = -1;
// Encoder counts per WHEEL revolution as counted by the ISRs below (BOTH edges of channel A, direction from B).
// The core works in 360 ticks/rev; the HAL rescales from the running total (no drift).
// N20 magnetic encoder: ENC_PPR pulses per MOTOR rev per channel, times the gearbox ratio, times 2 edges.
// Check them on the robot with the bench command 'k' (drives each wheel briefly, prints counts and signs) and by
// pushing the robot exactly 10 wheel turns: 'r' raw counts / 10 must equal ENC_TICKS_PER_WHEEL_REV. The core's
// per-wheel speed PI runs on these ticks (a wrong count scales every speed and distance; a wheel that counts
// backwards makes the loop run away - ENC_L_SIGN / ENC_R_SIGN). Set to 0 to disable the encoders (feed-forward only).
const int32_t ENC_PPR = 7;                 // Olimex MG-12V-1:100-DE datasheet: 7 pulses / motor rev / channel
const int32_t GEAR_RATIO = 100;            // 1:100 (hardware/SOURCING.md; Pololu #5216 fallback: ENC_PPR = 3)
const int32_t ENC_TICKS_PER_WHEEL_REV = 2 * ENC_PPR * GEAR_RATIO;
const int16_t CAL_PWM = 45;                // line-sensor calibration swing (slow rocking over the start stub)
const uint16_t QTR_TIMEOUT_US = 2500;
const uint32_t LOOP_MS = 10;               // 100 Hz
const uint32_t US_PERIOD_MS = 30;          // HC-SR04 ping period (>= 25 ms echo timeout)
const uint32_t US_TIMEOUT_US = 25000;
const float US_MM_PER_US = 0.1715f;        // 343 m/s, round trip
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
//   200..201 magic 0x10 0x1A, 202.. joint trims arm / gripper (int16 us)
const int EE_MAP = 0, EE_CAL = 128, EE_JOINT = 200;
const uint8_t EE_VERSION = 1;

Servo armServo, gripServo;
ServoJoint armJ, gripJ;      // joint -> pulse (src/servo_joint.h), trims from EEPROM
bool bench = false;          // bench override: joints follow the 'a' / 'g' commands instead of the core (IDLE only)
float benchArm = 90.0f, benchGrip = 117.0f;
bool streamEnc = false;      // 'v': 10 Hz encoder stream
uint32_t streamMs = 0;
int32_t streamL = 0, streamR = 0;
char cmdBuf[24];
uint8_t cmdLen = 0;
AutoInputs in;
AutoOutputs out;
uint16_t qtrMin[8], qtrMax[8];
// USB Serial + Bluetooth (Serial3) log, so the same prints reach both
class DualLog : public Print {
 public:
  size_t write(uint8_t c) override { Serial.write(c); Serial3.write(c); return 1; }
} LOG;

volatile int32_t encL = 0, encR = 0;
volatile uint8_t *encLA_in, *encLB_in, *encRA_in, *encRB_in;   // input port registers (set in setup)
uint8_t encLA_m, encLB_m, encRA_m, encRB_m;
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
// Both edges of A: forward (A leads B) gives A != B after every A edge. Direct port reads keep each ISR ~2 us:
// an N20 at full speed gives ~7 kHz of A edges per motor.
void isrEncL() {
  bool a = *encLA_in & encLA_m, b = *encLB_in & encLB_m;
  encL += (a != b) ? ENC_L_SIGN : -ENC_L_SIGN;
}
void isrEncR() {
  bool a = *encRA_in & encRA_m, b = *encRB_in & encRB_m;
  encR += (a != b) ? ENC_R_SIGN : -ENC_R_SIGN;
}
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
    int16_t p = (ph % 2 == 0) ? CAL_PWM : -CAL_PWM;  // slow swing just above the motor dead band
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
// PWM pin = speed (sign-magnitude), INx/INy = direction. Brake (PWM 0 from the core):
//   TB6612FNG: IN1 = IN2 = HIGH = short brake;   L298N: IN1 = IN2 = LOW with EN high = fast motor stop.
void setMotor(int16_t pwm, uint8_t pinEn, uint8_t inA, uint8_t inB, bool invert) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW);  analogWrite(pinEn, pwm); }
  else if (pwm < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); analogWrite(pinEn, -pwm); }
  else {
    uint8_t lvl = DRIVER_TB6612 ? HIGH : LOW;
    digitalWrite(inA, lvl); digitalWrite(inB, lvl); analogWrite(pinEn, 255);
  }
}

void motorsOff() {           // coast, used before the first core step
  digitalWrite(PIN_ENA, LOW); digitalWrite(PIN_ENB, LOW);
}

// ---------------------------------------------------------------------------------------- joints
void jointsLoad() {
  int16_t t[2] = {0, 0};
  if (EEPROM.read(EE_JOINT) == 0x10 && EEPROM.read(EE_JOINT + 1) == 0x1A) EEPROM.get(EE_JOINT + 2, t);
  armJ.begin(&joints::ARM, cfg::ARM_STOW, t[0]);
  gripJ.begin(&joints::GRIP, cfg::GRIP_CLOSED, t[1]);
}

void jointsSave() {
  int16_t t[2] = {(int16_t)armJ.trim_us, (int16_t)gripJ.trim_us};
  EEPROM.update(EE_JOINT, 0x10); EEPROM.update(EE_JOINT + 1, 0x1A);
  EEPROM.put(EE_JOINT + 2, t);
  LOG.println(F("# joint trims saved"));
}

// joint commands (arm phi deg, gripper gap mm) -> servo pulses, every loop (dt = LOOP_MS)
void writeJoints(float armDeg, float gripMm) {
  if (bench) { armDeg = benchArm; gripMm = benchGrip; }
  armServo.writeMicroseconds(armJ.update(armDeg, LOOP_MS * 0.001f));
  gripServo.writeMicroseconds(gripJ.update(gripMm, LOOP_MS * 0.001f));
}

void jointsPrint() {
  LOG.print(F("# arm phi ")); LOG.print(armJ.q, 1); LOG.print(F(" deg  pulse ")); LOG.print(armJ.pulse(armJ.q));
  LOG.print(F(" us  trim ")); LOG.print((int)armJ.trim_us);
  LOG.print(F(" | grip gap ")); LOG.print(gripJ.q, 1); LOG.print(F(" mm  pulse ")); LOG.print(gripJ.pulse(gripJ.q));
  LOG.print(F(" us  trim ")); LOG.print((int)gripJ.trim_us);
  LOG.println(bench ? F("  [bench]") : F(""));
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

// ------------------------------------------------------------------------- bench / calibration
// Commands on USB (115200) or Bluetooth (9600), one per line; single-letter commands also act on their own:
//   m  print the stored map        e  erase the map             r  raw sensors, encoder counts, battery
//   v  toggle a 10 Hz encoder stream (counts and wheel speed in mm/s)
//   k  encoder + motor check (IDLE only, give the robot room): each wheel forward for 0.4 s, counts and verdicts
//   j  joint table: command, pulse, trim
//   a <deg>  arm phi       g <mm>  gripper gap       (IDLE only: bench mode, the joints follow these)
//   t a <us> / t g <us>    joint trim = pulse offset at the joint's centre value (arm 41.5 deg, gap 127.5 mm)
//   w  save the trims to EEPROM    x  leave bench mode (the core drives the joints again)
// Trim procedure: 'a 0' -> adjust 't a ..' until the arm is level; 'g 120' -> adjust 't g ..' until the pads are
// 120 mm apart (a clone block slides in without play); 'w'.
const int16_t CHECK_PWM = 90;

int32_t encSnapL() { noInterrupts(); int32_t v = encL; interrupts(); return v; }
int32_t encSnapR() { noInterrupts(); int32_t v = encR; interrupts(); return v; }

void encoderCheck() {
  LOG.println(F("# encoder check: each wheel must roll FORWARD (else flip MOTOR_x_INVERT first)"));
  for (uint8_t w = 0; w < 2; ++w) {
    int32_t l0 = encSnapL(), r0 = encSnapR();
    if (w == 0) setMotor(CHECK_PWM, PIN_ENA, PIN_IN1, PIN_IN2, MOTOR_L_INVERT);
    else        setMotor(CHECK_PWM, PIN_ENB, PIN_IN3, PIN_IN4, MOTOR_R_INVERT);
    delay(400);
    setMotor(0, PIN_ENA, PIN_IN1, PIN_IN2, MOTOR_L_INVERT);
    setMotor(0, PIN_ENB, PIN_IN3, PIN_IN4, MOTOR_R_INVERT);
    delay(200);
    int32_t dl = encSnapL() - l0, dr = encSnapR() - r0;
    int32_t d = w == 0 ? dl : dr, other = w == 0 ? dr : dl;
    LOG.print(w == 0 ? F("# left : ") : F("# right: "));
    LOG.print(d); LOG.print(F(" counts = ")); LOG.print((float)d / ENC_TICKS_PER_WHEEL_REV, 2);
    LOG.print(F(" wheel turns (other wheel ")); LOG.print(other); LOG.print(F(") -> "));
    if (d > 20) LOG.println(F("OK"));
    else if (d < -20) LOG.println(w == 0 ? F("WRONG SIGN: flip ENC_L_SIGN") : F("WRONG SIGN: flip ENC_R_SIGN"));
    else LOG.println(F("NO COUNTS: check encoder VCC/GND/A/B wiring"));
  }
}

void command(const char* c) {
  bool idle = lastState == AUTO_S_IDLE || lastState == 255;
  switch (c[0]) {
    case 'm': mapPrint(); break;
    case 'e': EEPROM.update(EE_MAP, 0xFF); LOG.println(F("# map erased (reboot)")); break;
    case 'r': {   // raw sensors for calibration: sonar, Sharp, fused, raw encoder counts, battery
      int32_t el = encSnapL(), er = encSnapR();
      LOG.print(F("# us ")); LOG.print(usLast, 1); LOG.print(F(" sharp ")); LOG.print(sharpLast, 1);
      LOG.print(F(" fused ")); LOG.print(rangeFused(), 1); LOG.print(F(" enc ")); LOG.print(el);
      LOG.print(' '); LOG.print(er); LOG.print(F(" vbat ")); LOG.println(analogRead(PIN_VBAT) * VBAT_SCALE, 2);
      break;
    }
    case 'v': streamEnc = !streamEnc; streamL = encSnapL(); streamR = encSnapR(); streamMs = millis(); break;
    case 'k': if (idle) encoderCheck(); else LOG.println(F("# 'k' only in IDLE")); break;
    case 'j': jointsPrint(); break;
    case 'a': case 'g': {
      if (!idle) { LOG.println(F("# joint commands only in IDLE")); break; }
      float v = atof(c + 1);
      if (!bench) { bench = true; benchArm = armJ.q; benchGrip = gripJ.q; }
      if (c[0] == 'a') benchArm = v; else benchGrip = v;
      break;
    }
    case 't': {
      const char* q = c + 1;
      while (*q == ' ') ++q;
      ServoJoint* j = *q == 'a' ? &armJ : (*q == 'g' ? &gripJ : nullptr);
      if (!j) { LOG.println(F("# t a <us> | t g <us>")); break; }
      j->trim_us = constrain(atoi(q + 1), -300, 300);
      jointsPrint();
      break;
    }
    case 'w': jointsSave(); break;
    case 'x': bench = false; LOG.println(F("# bench off")); break;
    default: break;
  }
}

void commandsPoll() {
  int ci = Serial.available() ? Serial.read() : (Serial3.available() ? Serial3.read() : -1);
  if (ci < 0) return;
  char c = (char)ci;
  if (c == '\n' || c == '\r') {
    if (cmdLen) { cmdBuf[cmdLen] = 0; command(cmdBuf); cmdLen = 0; }
    return;
  }
  if (cmdLen == 0 && strchr("merkvjwx", c)) { char one[2] = {c, 0}; command(one); return; }   // single letters
  if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c;
}

void streamUpdate(uint32_t now) {
  if (!streamEnc || now - streamMs < 100) return;
  float dt = (now - streamMs) * 0.001f;
  streamMs = now;
  int32_t l = encSnapL(), r = encSnapR();
  float k = 3.14159265f * cfg::WHEEL_D / (ENC_TICKS_PER_WHEEL_REV > 0 ? ENC_TICKS_PER_WHEEL_REV : 1) / dt;
  LOG.print(F("enc ")); LOG.print(l); LOG.print(' '); LOG.print(r);
  LOG.print(F(" mm/s ")); LOG.print((l - streamL) * k, 0); LOG.print(' '); LOG.println((r - streamR) * k, 0);
  streamL = l; streamR = r;
}

// ---------------------------------------------------------------------------------------- setup
void setup() {
  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_ENB, OUTPUT); motorsOff();     // first: PWM / enables low
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, HIGH);              // TB6612FNG out of standby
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
  encLA_in = portInputRegister(digitalPinToPort(PIN_ENC_LA)); encLA_m = digitalPinToBitMask(PIN_ENC_LA);
  encLB_in = portInputRegister(digitalPinToPort(PIN_ENC_LB)); encLB_m = digitalPinToBitMask(PIN_ENC_LB);
  encRA_in = portInputRegister(digitalPinToPort(PIN_ENC_RA)); encRA_m = digitalPinToBitMask(PIN_ENC_RA);
  encRB_in = portInputRegister(digitalPinToPort(PIN_ENC_RB)); encRB_m = digitalPinToBitMask(PIN_ENC_RB);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), isrEcho, CHANGE);

  auto_init();
  jointsLoad();                               // STOW, CLOSED (the core's power-on state), EEPROM trims
  armServo.writeMicroseconds(armJ.pulse(armJ.q));     // first pulse = the stowed pose: no jump at attach
  gripServo.writeMicroseconds(gripJ.pulse(gripJ.q));
  armServo.attach(PIN_ARM, 500, 2500);
  gripServo.attach(PIN_GRIP, 500, 2500);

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
  commandsPoll();
  streamUpdate(now);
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
  int32_t el = encSnapL(), er = encSnapR();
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
  if (out.state != AUTO_S_IDLE) bench = false;     // a run always takes the joints back
  writeJoints(out.arm_deg, out.grip_mm);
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
