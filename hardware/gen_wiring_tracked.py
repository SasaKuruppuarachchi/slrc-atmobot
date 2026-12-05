#!/usr/bin/env python3
"""Wiring diagram and pin table of the TRACKED bot (pure Python, no dependencies).

  python3 hardware/gen_wiring_tracked.py
    -> hardware/tracked_bot_wiring.svg, hardware/PINOUT_tracked_bot.md

Reuses the drawing code of gen_wiring.py (same look, same rail colours) without touching its outputs for the
ATMoBOT and the manual bot. The netlist below is the single source of truth; the script fails if a PIN_*
constant in firmware/tracked_bot/tracked_bot.ino disagrees with it.
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import gen_wiring as GW  # noqa: E402
from gen_wiring import Box  # noqa: E402

INO = os.path.join(REPO, "firmware", "tracked_bot", "tracked_bot.ino")


def tracked_spec():
    L, M, R = 40, 300, 1080
    mot_l = Box("motL", "Left motor + encoder", "N20 12 V 100:1 (rear, left track)", L, 100, 210,
                right=["M1", "M2", "GND", "VCC", "C1 (A)", "C2 (B)"], fill="#f3e5f5")
    mot_r = Box("motR", "Right motor + encoder", "N20 12 V 100:1 (front, right track)", L, 280, 210,
                right=["M1", "M2", "GND", "VCC", "C1 (A)", "C2 (B)"], fill="#f3e5f5")
    drv = Box("drv", "TB6612FNG breakout", "belly, beside the battery", M + 60, 470, 200,
              left=["AO1", "AO2", "BO1", "BO2", "VM", "VCC", "GND"],
              right=["PWMA", "AIN1", "AIN2", "BIN1", "BIN2", "PWMB", "STBY"], fill="#fde0dc")
    us = Box("us", "HC-SR04", "on the mast, faces +X", R, 100, 200, left=["VCC", "TRIG", "ECHO", "GND"], fill="#fff8e1")
    imu = Box("imu", "MPU-6050 (GY-521)", "right deck wing, X fwd / Y left", R, 224, 200,
              left=["VCC", "GND", "SCL", "SDA"], fill="#fff8e1")
    bt = Box("bt", "HC-05 Bluetooth", "left deck wing, Serial2 9600", R, 348, 200, left=["TXD", "RXD (1k/2k)", "VCC", "GND"],
             fill="#fff8e1")
    arm = Box("arm", "Shoulder servo MG90S", "right wall, arm phi (6 V rail)", R, 472, 200, left=["SIG", "V+", "GND"],
              fill="#e0f7fa")
    grip = Box("grip", "Gripper servo SG90", "in the head, pad gap (6 V rail)", R, 578, 200, left=["SIG", "V+", "GND"],
               fill="#e0f7fa")
    btn = Box("btn", "Start button", "roof, momentary NO", R, 684, 200, left=["1", "2"], fill="#f1f8e9")
    led = Box("led", "Status LED", "roof, 5 mm + 330 R", R, 772, 200, left=["A (330R)", "K"], fill="#f1f8e9")
    buz = Box("buz", "Active buzzer", "5 V, 2N2222 low side, 1k base", R, 860, 200, left=["IN (1k)", "+5V", "GND"],
              fill="#f1f8e9")
    div = Box("div", "VBAT divider", "20k (top) / 10k (bottom)", R, 966, 200, left=["MID", "TOP", "BOT"],
              fill="#f1f8e9")
    boxes = [mot_l, mot_r, drv, us, imu, bt, arm, grip, btn, led, buz, div]

    def n(mega, const, comp, pin, colour, side, label=""):
        return dict(mega=mega, const=const, comp=comp, pin=pin, colour=colour, side=side, label=label)

    nets = [
        n("D2", "PIN_ENC_LA", "motL", "C1 (A)", "yellow", "L", "enc L A (INT4)"),
        n("D3", "PIN_ENC_LB", "motL", "C2 (B)", "white", "L", "enc L B (INT5)"),
        n("D18", "PIN_ENC_RA", "motR", "C1 (A)", "yellow", "L", "enc R A (INT3)"),
        n("D19", "PIN_ENC_RB", "motR", "C2 (B)", "white", "L", "enc R B (INT2)"),
        n("D6", "PIN_ENA", "drv", "PWMA", "yellow", "L", "PWM left (Timer4)"),
        n("D22", "PIN_IN1", "drv", "AIN1", "green", "L"),
        n("D23", "PIN_IN2", "drv", "AIN2", "blue", "L"),
        n("D24", "PIN_IN3", "drv", "BIN1", "green", "L"),
        n("D25", "PIN_IN4", "drv", "BIN2", "blue", "L"),
        n("D7", "PIN_ENB", "drv", "PWMB", "yellow", "L", "PWM right (Timer4)"),
        n("D30", "PIN_STBY", "drv", "STBY", "pink", "L", "HIGH = run"),
        n("D26", "PIN_US_TRIG", "us", "TRIG", "cyan", "R", "trigger"),
        n("D10", "PIN_US_ECHO", "us", "ECHO", "green", "R", "echo (PCINT4)"),
        n("D21", None, "imu", "SCL", "grey", "R", "I2C SCL"),
        n("D20", None, "imu", "SDA", "pink", "R", "I2C SDA"),
        n("D17", None, "bt", "TXD", "green", "R", "RX2 <- TXD"),
        n("D16", None, "bt", "RXD (1k/2k)", "yellow", "R", "TX2 -> RXD 3.3 V"),
        n("D11", "PIN_SERVO_ARM", "arm", "SIG", "orange", "R", "servo pulse (Servo lib, Timer5)"),
        n("D12", "PIN_SERVO_GRIP", "grip", "SIG", "orange", "R", "servo pulse (Servo lib, Timer5)"),
        n("D27", "PIN_BUTTON", "btn", "1", "blue", "R", "pull-up, low = pressed"),
        n("D28", "PIN_LED_EXT", "led", "A (330R)", "green", "R", "status"),
        n("D29", "PIN_BUZZER", "buz", "IN (1k)", "cyan", "R", "HIGH = beep"),
        n("A0", "PIN_VBAT", "div", "MID", "brown", "R", "VBAT / 3"),
    ]
    local = [
        dict(a=("drv", "AO1"), b=("motL", "M1"), colour="red", lane=310),
        dict(a=("drv", "AO2"), b=("motL", "M2"), colour="black", lane=322),
        dict(a=("drv", "BO1"), b=("motR", "M1"), colour="red", lane=334),
        dict(a=("drv", "BO2"), b=("motR", "M2"), colour="black", lane=346),
    ]
    flags = [("motL", "GND", "GND"), ("motL", "VCC", "+5V"), ("motR", "GND", "GND"), ("motR", "VCC", "+5V"),
             ("drv", "VM", "VBAT"), ("drv", "VCC", "+5V"), ("drv", "GND", "GND"),
             ("us", "VCC", "+5V"), ("us", "GND", "GND"), ("imu", "VCC", "+5V"), ("imu", "GND", "GND"),
             ("bt", "VCC", "+5V"), ("bt", "GND", "GND"),
             ("arm", "V+", "+6V"), ("arm", "GND", "GND"), ("grip", "V+", "+6V"), ("grip", "GND", "GND"),
             ("btn", "2", "GND"), ("led", "K", "GND"),
             ("buz", "+5V", "+5V"), ("buz", "GND", "GND"), ("div", "TOP", "VBAT"), ("div", "BOT", "GND")]
    power = dict(
        height=300, rail_x=640, rails_used=("VBAT", "+5V", "+6V", "GND"),
        chain=[("3S LiPo 11.1 V", "1200 mAh 25C, XT60"), ("Main switch", "roof rocker (KCD1)"),
               ("Blade fuse 3 A", "inline holder"), ("VBAT node", "WAGO / solder bus")],
        cons_x=40,
        consumers=[
            ("LM2596 #1 5.0V", "logic, left wing", [("IN+", "VBAT"), ("IN-", "GND"), ("OUT+", "+5V"), ("OUT-", "GND")]),
            ("LM2596 #2 6.0V", "servo, right wing", [("IN+", "VBAT"), ("IN-", "GND"), ("OUT+", "+6V"), ("OUT-", "GND")]),
            ("TB6612FNG", "VM, VCC, GND", [("VM", "VBAT"), ("VCC", "+5V"), ("GND", "GND")]),
            ("Mega 2560", "on the deck, 5V pin", [("5V", "+5V"), ("GND", "GND")]),
            ("Shoulder MG90S", "red/brown", [("V+", "+6V"), ("GND", "GND")]),
            ("Gripper SG90", "red/brown", [("V+", "+6V"), ("GND", "GND")]),
            ("C1 470uF/10V", "servo rail", [("+", "+6V"), ("-", "GND")]),
            ("HC-SR04", "VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("MPU-6050", "GY-521 has LDO", [("VCC", "+5V"), ("GND", "GND")]),
            ("Enc L", "hall VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("Enc R", "hall VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("HC-05", "VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("Buzzer", "via NPN", [("+", "+5V"), ("E", "GND")]),
            ("Divider", "20k/10k", [("TOP", "VBAT"), ("BOT", "GND")]),
        ])
    notes = [
        "1. One common ground: battery -, both LM2596 IN-/OUT-, TB6612 GND, Mega GND, servos, encoders, sensors.",
        "2. LM2596 #1 set to 5.0 V BEFORE connecting; it feeds the Mega 5V pin (regulator bypassed). Never also feed VIN.",
        "3. LM2596 #2 set to 6.0 V BEFORE plugging the servos; it feeds only the MG90S + SG90 (470 uF on the servo rail).",
        "4. TB6612FNG: VM = VBAT (3S, 12.6 V full: inside the 13.5 V rating, never 4S), VCC = +5 V, 10-47 uF at VM.",
        "   PWMA/PWMB on Timer4 (D6/D7, raised to 3.9 kHz in setup()). The Servo library owns Timer5 (D44-46 lose PWM),",
        "   so motor PWM and servo pulses never share a timer. STBY D30 HIGH = run; AIN1 = AIN2 = HIGH = short brake.",
        "5. N20 magnetic encoders (Olimex MG-12V-1:100-DE, 6-pin M1, GND, C1, C2, VCC, M2 on the silkscreen; its datasheet",
        "   table swaps GND/VCC: follow the board). A and B of each motor on external-interrupt pins -> 4x quadrature,",
        "   2800 counts per sprocket turn. Serial1 (D18/D19) is therefore unavailable: the HC-05 uses Serial2",
        "   (TX2 D16 -> 1k -> RXD, RXD -> 2k -> GND).",
        "6. The right motor is the left one turned 180 deg about Z (front, right track): MOTOR_R_INVERT / ENC_R_INVERT.",
        "7. HC-SR04 ECHO on D10 (PB4, pin-change interrupt PCINT0_vect); MPU-6050 on the hardware I2C pins D20/D21.",
        "8. Battery sense: VBAT -> 20k -> A0 -> 10k -> GND (12.6 V -> 4.2 V). Fuse 3 A: two N20 stall ~0.8 A each at",
        "   11 V + servos ~1 A peak on the 6 V buck (~0.6 A from VBAT).",
    ]
    legend = [("maroon", "VBAT 11.1 V switched/fused"), ("red", "+5 V logic / motor M1"), ("violet", "+6 V servo rail"),
              ("black", "GND / motor M2"), ("yellow", "PWMA/PWMB, encoder A, TX2"), ("white", "encoder B"),
              ("green", "AIN1/BIN1, echo, LED, RX2"), ("blue", "AIN2/BIN2, button"), ("orange", "servo signal"),
              ("cyan", "US trigger, buzzer"), ("grey", "I2C SCL"), ("pink", "I2C SDA, STBY"),
              ("brown", "battery sense")]
    return dict(size=(1560, 1760), title="TRACKED bot wiring - Arduino Mega 2560 (rough-terrain mini tracked robot)",
                subtitle="2016 robot, rebuilt 2026: Pololu 30T tracks, N20 drives, TB6612FNG, front gripper | "
                         "firmware/tracked_bot/tracked_bot.ino | pins match hardware/PINOUT_tracked_bot.md",
                boxes=boxes, mega_x=640, mega_sub="ATmega2560 @ 16 MHz", nets=nets, local=local, flags=flags,
                mega_power=[("5V", "+5V"), ("GND", "GND"), ("GND ", "GND")], power=power, power_y=1160,
                notes_y=1480, notes=notes, legend=legend)


def write_pinout(spec, path):
    out = ["# Pin table - TRACKED bot", "",
           "Generated by `hardware/gen_wiring_tracked.py` from the same netlist as `tracked_bot_wiring.svg`; the",
           "script fails if a `PIN_*` constant in `firmware/tracked_bot/tracked_bot.ino` disagrees.", "",
           "| Mega pin | Sketch constant | Connected to | Wire colour | Function |", "|---|---|---|---|---|"]
    for r in GW.pinout_rows(spec):
        out.append(f"| {r[0]} | `{r[1]}` | {r[2]} | {r[3]} | {r[4]} |")
    out.append("| D13 | `PIN_LED` | on-board LED (mirrors the status LED) | - |  |")
    out += ["", "Power pins:", ""]
    for title, sub, taps in spec["power"]["consumers"]:
        out.append(f"* **{title}**" + (f" ({sub})" if sub else "") + ": " + ", ".join(f"{p} -> {r}" for p, r in taps))
    out += ["", "Rails: " + "; ".join(f"**{r}** = {GW.RAIL[r][2]}" for r in spec["power"]["rails_used"]), ""]
    merged = []
    for line in spec["notes"]:
        if line.startswith(" ") and merged:
            merged[-1] += " " + line.strip()
        else:
            merged.append(line.strip())
    out += ["Notes:", ""] + merged + [""]
    with open(path, "w") as f:
        f.write("\n".join(out))


def main():
    spec = tracked_spec()
    errs, _ = GW.check_ino(spec, INO)
    for e in errs:
        print("PIN MISMATCH:", e)
    svg = GW.build_sheet(spec)
    svg.save(os.path.join(HERE, "tracked_bot_wiring.svg"), spec["title"])
    write_pinout(spec, os.path.join(HERE, "PINOUT_tracked_bot.md"))
    print("wrote", os.path.join(HERE, "tracked_bot_wiring.svg"), "and PINOUT_tracked_bot.md")
    return 1 if errs else 0


if __name__ == "__main__":
    sys.exit(main())
