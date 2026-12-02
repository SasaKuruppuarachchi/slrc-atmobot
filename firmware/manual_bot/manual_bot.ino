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
//   Servos       lift (MG996R) D9, claw (MG996R) D10, feeder (SG90) D11
//   UI           LED D13, battery A0 via 33k/10k divider (3S LiPo 12.6 V -> 2.93 V)
// The USB serial port (115200) accepts the same commands for bench tests.
#include <Servo.h>
#include "src/manual_core.h"

const uint8_t PIN_FL_EN = 4, PIN_FL_IN1 = 22, PIN_FL_IN2 = 23;
const uint8_t PIN_RL_EN = 5, PIN_RL_IN1 = 24, PIN_RL_IN2 = 25;
const uint8_t PIN_FR_EN = 6, PIN_FR_IN1 = 26, PIN_FR_IN2 = 27;
const uint8_t PIN_RR_EN = 7, PIN_RR_IN1 = 28, PIN_RR_IN2 = 29;
const uint8_t PIN_FLY = 8;
const uint8_t PIN_LIFT = 9, PIN_CLAW = 10, PIN_FEED = 11;
const uint8_t PIN_LED = 13;
const uint8_t PIN_VBAT = A0;

const bool INVERT_LEFT = false, INVERT_RIGHT = true;   // right-side motors are mirrored
const uint32_t LOOP_MS = 10;                           // 100 Hz
const int LIFT_SERVO_AT_0 = 60;                        // psi -25 (PICK) -> 35, 30 (CARRY) -> 90
const float CLAW_SERVO_AT_150 = 20.0f, CLAW_SERVO_PER_MM = 1.25f;  // 150 -> 20, 110 -> 70
const int FEED_REST_DEG = 20, FEED_PUSH_DEG = 110;
const float VBAT_SCALE = 5.0f / 1023.0f * 4.3f;        // 33k/10k divider

Servo liftServo, clawServo, feedServo;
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
  liftServo.attach(PIN_LIFT);
  clawServo.attach(PIN_CLAW);
  feedServo.attach(PIN_FEED);
  feedServo.write(FEED_REST_DEG);
  Serial.println(F("# MANUAL bot ready (HC-05 on Serial1 @ 9600)"));
  nextLoop = millis();
}

void loop() {
  while (Serial1.available()) manual_rx_byte((uint8_t)Serial1.read());
  while (Serial.available()) manual_rx_byte((uint8_t)Serial.read());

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
  analogWrite(PIN_FLY, constrain(out.fly_pwm, 0, 255));
  liftServo.write(constrain(LIFT_SERVO_AT_0 + out.lift_deg, 0, 180));
  clawServo.write(constrain((int)(CLAW_SERVO_AT_150 + (150 - out.claw_mm) * CLAW_SERVO_PER_MM + 0.5f), 0, 180));
  feedServo.write(out.feed ? FEED_PUSH_DEG : FEED_REST_DEG);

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
