# Bill of materials - TRACKED bot (rough-terrain mini tracked robot, rebuilt)

2026 redesign to the robot as built in 2016 (per its builder): **Pololu 30T track set**, two **N20 encoder gearmotors
coaxial with the drive sprockets** (left track driven at the rear, right track at the front), TB6612FNG + battery
between the motors, the Arduino Mega low on the deck above them (2026 follow-up: as on the real robot), and a servo **front gripper** on the front of the tall side panels.

Design: `cad/tracked_bot/` (dimensions designed to are in the Spec column), wiring: `tracked_bot_wiring.svg`, pins:
`PINOUT_tracked_bot.md`, firmware: `firmware/tracked_bot/`. Fastener quantities are counted from the CAD fastener
bodies (`cad/tracked_bot/fab/fasteners.json`). **LINK and PRICE**: from `SOURCING.md` (checked 2026-12-04; * = price
from a search snippet, confirm before ordering); parts that are new in this redesign copy the sourcing of the same part
on the other robots (N20, TB6612FNG, MG90S, SG90, LM2596); the Pololu track set price is from the product page given
in the brief. Machine-readable: `tracked_bot_parts_to_source.json` (obsolete rows kept with qty 0).

Robot-specific purchases ≈ **Rs 27,017** (1 USD = 300, 1 EUR = 330 LKR, no shipping/duty; + shared fasteners / PETG /
perspex / cutting, + an M3 threaded rod not yet priced).

## Electronics

| # | Part | Qty | Spec / dimensions designed to | LINK | PRICE |
|---|---|---|---|---|---|
| E1 | Arduino Mega 2560 R3 (or CH340 clone) | 1 | 101.6 x 53.3 mm, Rev3 hole pattern (4 corner holes, M3 x 10 standoffs low on the deck between the walls; USB + barrel jack open at the rear) | [alphatronic.lk](https://alphatronic.lk/product/arduino-compatible-mega-2560-with-usb-cable/) | Rs 5,450 |
| E2 | Olimex MG-12V-1:100-DE N20 gearmotor + encoder | 2 | Olimex MG-12V-1:100-DE: 12 V, 330 rpm, stall 1.75 kg cm / 0.9 A, 7 PPR (2800 counts per sprocket turn, 4x); gearbox 10 x 12 x 9, can 12 x 15, encoder board 17.3 x 10.5; 3 mm D shaft 10 long (press fit in the Pololu sprocket, 8.5 mm engaged) | [Olimex](https://www.olimex.com/Products/Robot-CNC-Parts/GearMotors/MG-12V-1-100-DE/) | EUR 9.95 |
| E3 | TB6612FNG dual motor driver breakout | 1 | 1.2 A/ch continuous, VM <= 13.5 V; 15.2 x 20.3 (Pololu) or 20.3 x 20.3 (clone), foam-taped on the belly | [Pololu](https://www.pololu.com/product/713) | USD 4.95 |
| E4 | LM2596 DC-DC buck module | 2 | 43 x 21 mm; #1 = 5.0 V logic, #2 = 6.0 V servo rail (on the deck wings, left / right, outboard of the walls) | [tronic.lk](https://tronic.lk/product/lm2596s-3-40v-to-1-5-35v-4a-dc-to-dc-adjustable-step-do) | Rs 250 |
| E5 | MG90S metal-gear micro servo (shoulder) | 1 | 22.8 x 12.2 x 22.7 case, flange 32.2 (M2 holes 27.8 apart): outside the right wall, 16 T gear on its spline | [Duino.lk](https://www.duino.lk/product/mg90s-9g-180-metal-gear-servo-motor/) | Rs 590 * |
| E6 | SG90 micro servo (gripper) | 1 | same envelope as the MG90S: in the gripper head, 16 T pinion on its spline | [LK-Tronics](https://lk-tronics.com/product/servo-sg90-9g-180-degree/) | Rs 430 |
| E7 | HC-SR04 ultrasonic ranger | 1 | 45 x 20 mm board, transducers dia 16 at 26 mm centres, behind the sonar mast | [alphatronic.lk](https://alphatronic.lk/product/hc-sr04-ultrasonic-sensor-module/) | Rs 280 |
| E8 | MPU-6050 IMU breakout (GY-521) | 1 | ~21 x 16 mm, 3.3-5 V (on-board LDO), right deck wing, X arrow forward | [lk-tronics.com](https://lk-tronics.com/product/mpu6050-acceleration-sensor/) | Rs 900 |
| E9 | HC-05 Bluetooth module on breakout board | 1 | ~37 x 16 mm, 3.6-6 V supply, 3.3 V RXD; left deck wing | [alphatronic.lk](https://alphatronic.lk/product/hc05-wireless-bluetooth-module/) | Rs 1,100 |
| E10 | 3S LiPo 11.1 V 1200 mAh 25C, XT60 | 1 | designed to <= 75 x 36 x 24 (+1 mm hook-and-loop pad), along y on the belly plate; ~105 g | [alphatronic.lk](https://alphatronic.lk/product/3s-lipo-battery-11-1v-1200mah-25c-xt60/) | Rs 3,350 |
| E11 | XT60 connector pair | 1 | male + female | [alphatronic.lk](https://alphatronic.lk/product/xt60-connector-pair/) | Rs 200 |
| E12 | Rocker switch KCD1, SPST | 1 | 13 x 19.2 mm snap-in cut-out (roof bridge) | [alphatronic.lk](https://alphatronic.lk/product/kcd1-2-101-2-pin-on-off-rocker-spst-switch-medium/) | Rs 40 |
| E13 | Inline blade fuse holder + 3 A fuse | 1 | fit a 3 A fuse (2 x N20 stall 0.8 A + servos) | [AliExpress](https://www.aliexpress.us/item/3256809852448505.html) | USD 1.41 * |
| E14 | Momentary push button, 12 mm, NO | 1 | 12 mm hole, ~14 mm below the panel | [alphatronic.lk](https://alphatronic.lk/product/panel-mount-momentary-push-button-pbs-11b/) | Rs 40 |
| E15 | Active buzzer 5 V 12 mm | 1 | 12 mm hole | [nilambaraelectronics.com](https://nilambaraelectronics.com/product/buzzers-small-5v-6v-9v-12v/) | Rs 60 |
| E16 | LED 5 mm + 330 ohm resistor | 1 | 6.2 mm hole | [alphatronic.lk](https://alphatronic.lk/product/led-5mm-bulb-common-anode/) | Rs 5 |
| E17 | Small parts | 1 set | 2N2222, resistors 20k, 10k, 2k, 1k (x2), 100 nF, 470 uF / 10 V (servo rail), 10-47 uF / 25 V (TB6612 VM) | [alphatronic.lk](https://alphatronic.lk/product/2n2222-npn-transistor/) | Rs 10 |
| E18 | Wire, Dupont, heat-shrink | 1 set | silicone 18 AWG red/black, 24 AWG, Dupont jumpers, 3-pin servo extensions, heat-shrink | [alphatronic.lk](https://alphatronic.lk/product/14awg-silicone-wire-1m-red-black/) | Rs 340 |

## Mechanical (purchased)

| # | Part | Qty | Spec / dimensions designed to | LINK | PRICE |
|---|---|---|---|---|---|
| M1 | Pololu 30T Track Set - White (#3035) | 1 | 2 silicone tracks (30 links, 15 wide, 39 tall over the sprockets), 2 drive sprockets (dia 35, 3 mm D bore), 2 idlers (bore 4) + M3 shoulder bolts (12 mm thread), washers, nuts; 85 mm centres, no tensioner | [Pololu](https://www.pololu.com/product/3035) | USD 17.49 |
| M2 | 623ZZ ball bearing | 2 | 3 x 10 x 4 mm, pressed into the arm hub ends | [Tronic.lk](https://tronic.lk/product/623zz-deep-groove-ball-bearing-3x10x4mm) | Rs 35 per pack (shared purchase 'bearing_623zz', see SOURCING.md) |
| M3 | Clear cast acrylic sheet 4 mm (or a laser-cutting service) | 1 | >= 400 x 232 mm usable (8 part designs, 9 plates, 5.2 m of cut, `fab/dxf/tracked_bot_cut_sheet.dxf`) | [PrintWorks.lk (Biyagama) - material supplied with laser cutting](https://printworks.lk/product/acrylic-cutting-and-engraving/) | n/a per pack (shared purchase 'acrylic_sheet_4mm', see SOURCING.md) |
| M4 | PETG filament 1.75 mm | ~47 g | 10 print designs, 14 parts (`fab/print/`) | [Alphatronic.lk](https://alphatronic.lk/product/esun-petg-1-75mm-1kg-solid-white-filament/) | Rs 4,700 per pack (shared purchase 'petg', see SOURCING.md) |
| M5 | M3 x 12 button head screw (ISO 7380) | 26 | T-slot joints, motor clamp caps, rear anti-tip tail arms (4) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| M6 | M3 x 6 button head screw | 8 | Mega standoffs (4 from below the deck, 4 through the board) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| M7 | M3 x 10 button head screw | 4 | motor clamps to the side panels | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| M8 | M3 x 10 set screw (grub) | 1 | arm hard-stop pin (heat-set insert in the hub disc, runs in the left wall's arc slot) | [AliExpress (search-results page)](https://www.aliexpress.com/item/4001081433504.html) | EUR 2.83 * per pack (shared purchase 'm3_grub_screw', see SOURCING.md) |
| M9 | M3 threaded rod (stainless), cut to 84 mm + 2 M3 nyloc nuts | 1 | arm axle through both walls and both 623ZZ | TBD | TBD |
| M10 | M3 hex nut (ISO 4032, 5.5 AF) | 26 | T-slots (18) + tail arms (4) + idler shoulder bolts (2, supplied with the tracks) + arm axle (2 nyloc) | [tronic.lk](https://tronic.lk/product/m3-stainless-steel-hex-nut) | Rs 10 per pack (shared purchase 'm3_nuts_washers', see SOURCING.md) |
| M11 | M3 washer (DIN 125) | 4 | arm hub to walls (2), idler shoulder bolts (2, supplied) | [tronic.lk](https://tronic.lk/product/m3-stainless-steel-hex-nut) | Rs 10 per pack (shared purchase 'm3_nuts_washers', see SOURCING.md) |
| M12 | M3 heat-set insert, M3 x 4, OD ~4.2 | 9 | motor clamps (8), arm stop pin (1); M3 x 4 x OD 4.2 in dia 4.0 holes, 6 mm deep (M3 x 3 fallback fits) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005004629314742.html) | EUR 6.23 * per pack (shared purchase 'm3_heat_set_insert', see SOURCING.md) |
| M13 | M3 x 10 F-F hex standoff (brass or nylon) | 4 | Arduino Mega on the deck (10 mm leaves room for the leads coming up under the board) | [AliExpress (search-results page)](https://www.aliexpress.com/item/32841023756.html) | EUR 13.28 * per pack (shared purchase 'm3_standoffs', see SOURCING.md) |
| M14 | M3 nylon spacer 3 mm | 2 | idler offset on the shoulder bolt (ID 3.2-3.3; OD 6-7 both fit) | [tronic.lk](https://tronic.lk/product/spacer-m3-h-3mm-id-3mm-od-7mm-nylon-standoff-washer) | Rs 1 * per pack (shared purchase 'nylon_spacers', see SOURCING.md) |
| M15 | M2 x 10 pan head screw | 2 | HC-SR04 to the sonar mast (+ M2 nuts) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| M16 | M2 x 8 pan head screw | 8 | MG90S flange (2 + nuts), SG90 flange (2, supplied), head cover (2), rack pins (2) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| M17 | M2 x 4 pan head screw | 2 | horn screws (supplied with the servos) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| M18 | M2 hex nut | 4 | HC-SR04 (2), MG90S flange (2) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| M19 | Hook-and-loop tape | 1 | hook-and-loop pad 25 x 60 mm under the battery (the deck 1 mm above holds it down) | [Duino.lk](https://www.duino.lk/product/li-po-battery-strap-battery-tie/) | Rs 140 * per pack (shared purchase 'velcro', see SOURCING.md) |
| M20 | Double-sided foam tape + 2 mm foam pad | 1 set | TB6612, 2 x LM2596, MPU-6050, HC-05 | [Shan's Crafts Store](https://www.shanscraftsstore.com/product/double-foam-tape-scsl7/) | Rs 250 per pack (shared purchase 'foam_tape', see SOURCING.md) |

## No longer used (2026 redesign)

| Part (first rebuild) | Replaced by |
|---|---|
| L298N dual H-bridge motor driver module | the TB6612FNG breakout (fits between the motors, no 2 V drop) |
| JGA25-370 gearmotor with hall encoder | 2 x Olimex MG-12V-1:100-DE N20 (3 mm D shaft = the Pololu sprocket bore) |
| HTD 300-5M-15 closed-loop rubber timing belt | the Pololu 30T Track Set #3035 |
| M3 x 30 socket head screw ISO 4762 | nothing (no road wheels) |
| M3 x 35 socket head screw ISO 4762 | the Pololu M3 shoulder bolts (in the track set) |
| M3 x 20 socket head screw ISO 4762 | nothing (no idler tensioner) |
| M3 x 6 set screw (grub), cup point | one M3 x 10 set screw (arm hard-stop pin) |
| M2 x 16 socket screw | M2 x 10 pan head (HC-SR04), M2 x 8 / x 4 (servos, gripper) |
| M2 nylon spacer 8 mm | nothing (the HC-SR04 sits directly behind the mast) |
| Zip ties 3.6 x 150 mm | printed motor clamps (cradle + cap) |

## Tools / shared

| # | Part | Qty | Note | LINK | PRICE |
|---|---|---|---|---|---|
| T1 | LiPo balance charger (iMAX B6 class) + LiPo bag | 1 | shared with the other robots (`BOM.md`) | own tool / not sourced | - |
| T2 | Soldering iron tip for heat-set inserts, 2 / 2.5 mm hex keys, 1.5 mm hex key (M3 grub) | 1 | | own tool / not sourced | - |

## Cut list (4 mm clear cast acrylic, `cad/tracked_bot/fab/cut_list.json`)

| Plate | Qty | Size (mm) | Area (cm2) | Cut length (mm) | Holes |
|---|---|---|---|---|---|
| side panel | 2 | 116 x 36 | 31.9 | 480 | 3 |
| belly plate | 1 | 60 x 97 | 55.2 | 488 | 2 |
| deck | 1 | 120 x 128 | 142.5 | 1151 | 18 |
| wall l | 1 | 120 x 83 | 61.9 | 635 | 2 |
| wall r | 1 | 120 x 83 | 59.3 | 692 | 4 |
| mast bridge | 1 | 38 x 76 | 24.4 | 379 | 2 |
| roof bridge | 1 | 80 x 36 | 22.4 | 478 | 6 |
| sonar mast | 1 | 52 x 45 | 15.4 | 420 | 6 |
| **Total** | **9** | sheet 400 x 232 | **444.9** | **5203** | |

## Print list (PETG, `cad/tracked_bot/fab/print_list.json`)

| Part | Qty | Filament each | Time each | Settings |
|---|---|---|---|---|
| motor cradle | 2 | 1.2 g | ~10 min | flat bottom down, pocket up, no supports; 4 perimeters, 40 % gyroid; 4 x M3 heat-set inserts |
| motor cap | 2 | 1.5 g | ~10 min | top face down, pocket up, no supports; 4 perimeters, 40 % gyroid |
| servo gear | 1 | 1.2 g | ~10 min | screw counterbore face down, horn pocket up; 0.12 mm layers, 100 % infill (gear teeth) |
| arm | 1 | 19.4 g | ~117 min | stop-disc end down (hub axis vertical), tree supports under the head housing only; 0.16 mm layers, 4 perimeters, 40 % gyroid; heat-set insert for the stop pin; ream the 623ZZ seats to a press fit |
| head cover | 1 | 4.7 g | ~28 min | flat, no supports, 100 % infill |
| pinion | 1 | 1.2 g | ~10 min | screw counterbore face down, horn pocket up; 0.12 mm layers, 100 % infill |
| rack | 2 | 1.4 g | ~10 min | on its side (teeth profile up), no supports; 0.12 mm layers, 100 % infill; print 2 |
| finger l | 1 | 3.8 g | ~23 min | pad face down, no supports; 4 perimeters, 40 % gyroid; glue 1 mm rubber to the pad |
| finger r | 1 | 3.0 g | ~18 min | pad face down, no supports; 4 perimeters, 40 % gyroid; glue 1 mm rubber to the pad |
| tail arm | 2 | 2.7 g | ~16 min | flat, wall side down, no supports; 4 perimeters, 60 % gyroid; print 2 (identical: the right arm is the left one flipped) |
| **Total** | **14** | **46.9 g** | **~5.0 h** | |

Estimates: 0.4 mm nozzle, volume x 1.27 g/cm3 x 0.6 (walls + 40 % gyroid) or x 1.0 for 100 % infill parts, ~10 g/h.

## Power and drive notes

* N20 at 11.1 V through the TB6612FNG (~0.3 V drop): ~305 rpm no load = 0.58 m/s track speed (113.3 mm per sprocket
  turn, estimate); `VMAX` 500 mm/s loaded in `firmware/tracked_bot/src/tracked_config.h` (measure and adjust).
* Traction: stall 0.157 N m at 11.1 V on the 18.0 mm sprocket pitch radius = ~8.7 N per track. The 0.71 kg robot with
  the payload needs ~1.2 N per track on a 20 deg slope + ~0.35 N rolling resistance + ~0.8 N skid-turning: < 30 % of
  stall. Stall current 0.82 A per motor < 1.2 A TB6612FNG continuous. Fuse 3 A.
* Servos on their own 6.0 V buck (LM2596 #2, 470 uF on the rail); MG90S shoulder needs ~0.25 kg cm at the servo with
  the 50 g payload (1.5:1 gear), SG90 squeezes ~11 N per finger at stall.
* The firmware warns below 10.8 V (3.6 V/cell, 70 % speed) and stops the motors below 10.2 V (3.4 V/cell) held
  for 3 s (`LOW_BATT`, latched until the button or `X`).
