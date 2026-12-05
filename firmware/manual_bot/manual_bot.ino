// manual_bot.ino - Arduino Mega 2560 HAL of the MANUAL bot (SLRC 2016 "Avengers").
//
// Protocol parsing, mixing, slew limiting, watchdog and feeder timing live in src/manual_core.cpp
// (hardware independent, shared with the simulators). This file moves bytes and drives pins.
//
// Pin map (keep in sync with hardware/PINOUT.md and hardware/gen_wiring.py):
//   HC-05        TXD -> RX1 D19, RXD <- TX1 D18 (via 1k/2k divider), 9600 baud
//   L298N #1     (left side)  ENA D4 IN1 D22 IN2 D23 -> front-left  | ENB D5 IN3 D24 IN4 D25 -> rear-left
//   L298N #2     (right side) ENA D6 IN1 D26 IN2 D27 -> front-right | ENB D7 IN3 D28 IN4 D29 -> rear-right
//   Flywheels    IRF540N gate D8 (220R series, 10k pull-down), both 130 motors in parallel on 11.1 V
//   Servos       lift (MG996R) D9, claw (MG996R) D10, feeder (SG90) D11; joint values -> pulses through the
//                mechanisms in src/joints_manual.h (direct-drive lift, rack-and-pinion claw), trims in EEPROM
//   UI           LED D13, battery A0 via 33k/10k divider (3S LiPo 12.6 V -> 2.93 V)
// The USB serial port (115200) accepts the same commands for bench tests, plus calibration lines starting with '!':
//   !j                 joint table (command, pulse, trim)
//   !t l|c|f <us>      joint trim = pulse offset at the joint's centre value (lift 2.5 deg, claw 130 mm, feed 90)
//   !w                 save the trims to EEPROM
// Trim procedure: 'L 0' -> adjust '!t l ..' until the claw arm is level; 'C 120' -> adjust '!t c ..' until the pads
// are 120 mm apart; '!t f ..' so that the pusher just clears the ball at rest; '!w'.
#include <Servo.h>
#include <EEPROM.h>
#include "src/manual_core.h"
#include "src/joints_manual.h"

const uint8_t PIN_FL_EN = 4, PIN_FL_IN1 = 22, PIN_FL_IN2 = 23;
const uint8_t PIN_RL_EN = 5, PIN_RL_IN1 = 24, PIN_RL_IN2 = 25;
const uint8_t PIN_FR_EN = 6, PIN_FR_IN1 = 26, PIN_FR_IN2 = 27;
const uint8_t PIN_RR_EN = 7, PIN_RR_IN1 = 28, PIN_RR_IN2 = 29;
const uint8_t PIN_FLY = 8;
// Flywheel motors: the 130-size motors sold locally are rated 3-6 V and run from the 3S pack (11.1-12.6 V), so the
// HAL scales the core's 0..255 flywheel command into 0..FLY_PWM_MAX: ~6 V average at full command. The muzzle speed
// per command step is set by test shots (the sim assumes 10 m/s at 255). With 12 V-rated 130 motors set 255.
const uint16_t FLY_PWM_MAX = 130;
const uint8_t PIN_LIFT = 9, PIN_CLAW = 10, PIN_FEED = 11;
const uint8_t PIN_LED = 13;
const uint8_t PIN_VBAT = A0;

const bool INVERT_LEFT = false, INVERT_RIGHT = true;   // right-side motors are mirrored
const uint32_t LOOP_MS = 10;                           // 100 Hz
const float VBAT_SCALE = 5.0f / 1023.0f * 4.3f;        // 33k/10k divider
const int EE_JOINT = 0;                                // 0..1 magic 0x10 0x1B, 2.. trims lift / claw / feed (int16 us)

Servo liftServo, clawServo, feedServo;
ServoJoint liftJ, clawJ, feedJ;
char usbBuf[48];
uint8_t usbLen = 0;
ManualInputs in;
ManualOutputs out;
uint32_t nextLoop = 0, lastReport = 0;

void driveOne(int16_t pwm, uint8_t en, uint8_t in1, uint8_t in2, bool invert) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  analogWrite(en, pwm); }
  else if (pwm < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); analogWrite(en, -pwm); }
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  analogWrite(en, 0); }  // coast
}

void jointsLoad() {
  int16_t t[3] = {0, 0, 0};
  if (EEPROM.read(EE_JOINT) == 0x10 && EEPROM.read(EE_JOINT + 1) == 0x1B) EEPROM.get(EE_JOINT + 2, t);
  liftJ.begin(&joints::LIFT, out.lift_deg, t[0]);
  clawJ.begin(&joints::CLAW, out.claw_mm, t[1]);
  feedJ.begin(&joints::FEED, joints::FEED_REST, t[2]);
}

void jointsPrint() {
  ServoJoint* js[3] = {&liftJ, &clawJ, &feedJ};
  const char* names[3] = {"lift deg", "claw mm", "feed deg"};
  for (uint8_t k = 0; k < 3; ++k) {
    Serial.print(F("# ")); Serial.print(names[k]); Serial.print(' '); Serial.print(js[k]->q, 1);
    Serial.print(F("  pulse ")); Serial.print(js[k]->pulse(js[k]->q)); Serial.print(F(" us  trim "));
    Serial.println((int)js[k]->trim_us);
  }
}

// '!' lines on USB: calibration; anything else goes to the core's protocol parser
void usbLine(const char* c) {
  if (c[1] == 'j') { jointsPrint(); return; }
  if (c[1] == 'w') {
    int16_t t[3] = {(int16_t)liftJ.trim_us, (int16_t)clawJ.trim_us, (int16_t)feedJ.trim_us};
    EEPROM.update(EE_JOINT, 0x10); EEPROM.update(EE_JOINT + 1, 0x1B);
    EEPROM.put(EE_JOINT + 2, t);
    Serial.println(F("# joint trims saved"));
    return;
  }
  if (c[1] == 't') {
    const char* q = c + 2;
    while (*q == ' ') ++q;
    ServoJoint* j = *q == 'l' ? &liftJ : (*q == 'c' ? &clawJ : (*q == 'f' ? &feedJ : nullptr));
    if (!j) { Serial.println(F("# !t l|c|f <us>")); return; }
    j->trim_us = constrain(atoi(q + 1), -300, 300);
    jointsPrint();
  }
}

void usbPoll() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (usbLen && usbBuf[0] == '!') { usbBuf[usbLen] = 0; usbLine(usbBuf); }
      else if (usbLen) { for (uint8_t k = 0; k < usbLen; ++k) manual_rx_byte((uint8_t)usbBuf[k]); manual_rx_byte('\n'); }
      usbLen = 0;
    } else if (usbLen < sizeof(usbBuf) - 1) {
      usbBuf[usbLen++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);                                  // HC-05 default data-mode baud rate
  const uint8_t outs[] = {PIN_FL_EN, PIN_FL_IN1, PIN_FL_IN2, PIN_RL_EN, PIN_RL_IN1, PIN_RL_IN2,
                          PIN_FR_EN, PIN_FR_IN1, PIN_FR_IN2, PIN_RR_EN, PIN_RR_IN1, PIN_RR_IN2,
                          PIN_FLY, PIN_LED};
  for (uint8_t k = 0; k < sizeof(outs); ++k) { pinMode(outs[k], OUTPUT); digitalWrite(outs[k], LOW); }
  manual_init();
  in.t_ms = millis();
  manual_step(&in, &out);
  jointsLoad();                                         // start at the core's power-on pose: no jump at attach
  liftServo.writeMicroseconds(liftJ.pulse(liftJ.q));
  clawServo.writeMicroseconds(clawJ.pulse(clawJ.q));
  feedServo.writeMicroseconds(feedJ.pulse(feedJ.q));
  liftServo.attach(PIN_LIFT, 500, 2500);
  clawServo.attach(PIN_CLAW, 500, 2500);
  feedServo.attach(PIN_FEED, 500, 2500);
  Serial.println(F("# MANUAL bot ready (HC-05 on Serial1 @ 9600)"));
  nextLoop = millis();
}

void loop() {
  while (Serial1.available()) manual_rx_byte((uint8_t)Serial1.read());
  usbPoll();

  uint32_t now = millis();
  if ((int32_t)(now - nextLoop) < 0) return;
  nextLoop += LOOP_MS;
  if ((int32_t)(now - nextLoop) > 5 * (int32_t)LOOP_MS) nextLoop = now;

  in.t_ms = now;
  manual_step(&in, &out);

  driveOne(out.pwm_l, PIN_FL_EN, PIN_FL_IN1, PIN_FL_IN2, INVERT_LEFT);
  driveOne(out.pwm_l, PIN_RL_EN, PIN_RL_IN1, PIN_RL_IN2, INVERT_LEFT);
  driveOne(out.pwm_r, PIN_FR_EN, PIN_FR_IN1, PIN_FR_IN2, INVERT_RIGHT);
  driveOne(out.pwm_r, PIN_RR_EN, PIN_RR_IN1, PIN_RR_IN2, INVERT_RIGHT);
  analogWrite(PIN_FLY, (uint8_t)((uint16_t)constrain(out.fly_pwm, 0, 255) * FLY_PWM_MAX / 255));   // core 0..255 = 0..max shot
  const float dt = LOOP_MS * 0.001f;
  liftServo.writeMicroseconds(liftJ.update(out.lift_deg, dt));    // clamped to the mechanism, slew-limited
  clawServo.writeMicroseconds(clawJ.update(out.claw_mm, dt));
  feedServo.writeMicroseconds(feedJ.update(out.feed ? joints::FEED_PUSH : joints::FEED_REST, dt));

  ManualDebug dbg;
  manual_get_debug(&dbg);
  digitalWrite(PIN_LED, dbg.watchdog ? ((now % 1000) < 100) : HIGH);  // solid while driven

  if (now - lastReport >= 1000) {                       // 1 Hz status back to the phone / pilot
    lastReport = now;
    Serial1.print(F("# vbat "));
    Serial1.print(analogRead(PIN_VBAT) * VBAT_SCALE, 2);
    Serial1.print(F(" cmds "));
    Serial1.print(dbg.cmd_count);
    Serial1.print(F(" errs "));
    Serial1.println(dbg.err_count);
  }
}
