# Bill of materials

Rough street prices (Sri Lankan hobby-electronics shops / AliExpress, late 2026), 1 USD ~ 300 LKR.
Prices are estimates for budgeting only; clones are assumed where noted. Part choices follow docs/SPEC.md
and the wiring in `auto_bot_wiring.svg` / `manual_bot_wiring.svg`.

## AUTO bot

2026 buildable revision (cad/auto_bot/README.md): 4 mm clear perspex + PETG + the purchased parts below. Quantities
and fastener counts come from the CAD (`cad/auto_bot/fab/*.json`); the machine-readable list with the dimensions the
CAD assumes is `hardware/auto_bot_parts_to_source.json`. Links and prices: sourced 2026-12-04 (web search; \* = price from a search snippet, confirm before ordering); all candidates and the shared purchases are in `SOURCING.md`.

### Purchased parts

| # | Group | Part | Qty | Key dimensions the CAD assumes | Link | Unit price | Total |
|---|---|---|---|---|---|---|---|
| 1 | electronics | Arduino Mega 2560 R3 | 1 | 101.6 x 53.3 mm; Rev3 corner holes (13.97, 2.54), (15.24, 50.8), (90.17, 50.8), (96.52, 2.54) used; USB-B overhang 6.4 mm | [alphatronic.lk](https://alphatronic.lk/product/arduino-compatible-mega-2560-with-usb-cable/) | Rs 5,450 | ≈ Rs 5,450 |
| 2 | electronics | Mega prototype shield (or the custom HyperMECH [Auto] shield PCB) | 1 | 101.6 x 53.3 mm, sits 11 mm above the Mega (clear of the USB-B socket) | [AliExpress](https://www.aliexpress.us/item/3256809682620148.html) | USD 2.01 * | ≈ Rs 603 |
| 3 | electronics | N20 micro metal gearmotor 12 V with magnetic hall encoder | 2 | Olimex MG-12V-1:100-DE: gearbox 10 x 12 x 9 mm; can dia 12 with 10 mm flats x 15; encoder board 17.3 x 10.5 x 1.6 incl. its 6-pin side connector, ~5 mm behind the can (plug along +x, ~53 mm free to the front plate); 3 mm D shaft >= 10 mm (flat at 2.5); 2 x M1.6 holes 9 mm apart on the gearbox face (across the 12 mm side) | [Olimex](https://www.olimex.com/Products/Robot-CNC-Parts/GearMotors/MG-12V-1-100-DE/) | EUR 9.95 | ≈ Rs 6,567 |
| 4 | electronics | TB6612FNG dual motor driver breakout | 1 | clone board 20.3 x 20.3 mm (CAD x -42..-21.7, y +-10.15; a Pololu #713 15.2 x 20.3 also fits); mounted with foam tape on the top deck | [Pololu](https://www.pololu.com/product/713) | USD 4.95 | ≈ Rs 1,485 |
| 5 | electronics | MG996R metal-gear servo | 1 | case 40.7 x 19.7 x 37 (42.9 to the spline top); flange 54.5, holes 49.5 x 10; shaft 10.2 from the case end; separately bought aluminium disc horn dia 20..25 (CAD 25) with 4 x M3 tapped holes on PCD 14, face 2.5 above the spline top | [LK-Tronics](https://lk-tronics.com/product/mg996r-metal-gear-servo-motor/) | Rs 2,370 | ≈ Rs 2,370 |
| 6 | electronics | MG90S metal-gear micro servo | 1 | case 22.8 x 12.2 x 22.7 (28.5 to the spline top); flange 32.2 at 15.6..18.1 mm, holes 27.8 apart; shaft 6.1 from the case end | [Duino.lk](https://www.duino.lk/product/mg90s-9g-180-metal-gear-servo-motor/) | Rs 590 * | ≈ Rs 590 |
| 7 | electronics | Pololu QTR-8RC reflectance sensor array | 1 | Pololu #961: 74.9 x 12.7 x 1.57 mm board; 8 sensors at 9.525 pitch, 1.7 mm tall, row 2.8 mm from the FRONT board edge (header at the rear edge); 2 x dia 2.18 holes at y +-34.95, 2.5 mm from the rear edge (M2 self-tap into the bracket legs) | [Pololu](https://www.pololu.com/product/961) | USD 12.95 | ≈ Rs 3,885 |
| 8 | electronics | HC-SR04 ultrasonic distance sensor | 1 | 45 x 20 x 1.6 mm board; transducers dia 16, 26 mm apart, 11.9 mm tall; 4 corner holes ~+-21.0 x +-8.5 dia 2 (M2); front-plate holes dia 3.0 at +-20.75 x +-8.4 also take the +-20.5 x +-8.3 pattern; header pins point down | [alphatronic.lk](https://alphatronic.lk/product/hc-sr04-ultrasonic-sensor-module/) | Rs 280 | ≈ Rs 280 |
| 9 | electronics | Sharp GP2Y0A41SK0F IR distance sensor + JST PH cable | 1 | body 29.5 x 13 x 13.5 mm; mounting flange 44.5 x 7.5 with rounded ends at the back, 2 x dia 3.2 holes 37 apart; CAD centre y -27.5 (flange 0.5 mm clear of the HC-SR04 header) | [Pololu](https://www.pololu.com/product/2464) | USD 13.95 | ≈ Rs 4,185 |
| 10 | mechanical | Pololu ball caster with 1 inch plastic ball and ball bearings (#2692) | 2 | 29 mm ball bottom to mounting face; base dia 34 x 8.8; 3 x dia 3.2 holes on PCD 14 (M3) | [Pololu (direct, ships worldwide)](https://www.pololu.com/product/2692) | USD 9.95 per pack (shared purchase 'ball_caster', see SOURCING.md) | shared (SOURCING.md) |
| 11 | mechanical | Ball bearing 625ZZ | 2 | OD 16, ID 5, width 5 (press into the printed arm hub) | [Alphatronic.lk](https://alphatronic.lk/product/flange-ball-bearing-miniature-deep-groove/) | 80-120 per pack (shared purchase 'bearing_625zz', see SOURCING.md) | shared (SOURCING.md) |
| 12 | mechanical | Steel rod dia 4 mm (h6 linear shaft or silver steel) | 4 | dia 4.0 h6, 4 x 58 mm (buy 1 x 300 mm) | [AliExpress (search page)](https://www.aliexpress.com/item/1005012390201624.html) | EUR 2.64 * per pack (shared purchase 'rod_4mm', see SOURCING.md) | shared (SOURCING.md) |
| 13 | mechanical | O-ring 57 x 3.5 NBR 70 (AS568-229 equivalent) | 8 | metric 57 x 3.5 NBR70 (AS568-229 equivalent, ID 56.74 x 3.53 also fits); groove dia 59.0 (stretch 3.5 %), 1 mm deep, 3.8 wide; tyre outer dia 66 | [AliExpress (search page)](https://www.aliexpress.com/item/1005009962555939.html) | EUR 6.52 * per pack (shared purchase 'oring_229', see SOURCING.md) | shared (SOURCING.md) |
| 14 | electronics | LM2596 DC-DC step-down module | 2 | 43 x 21 mm, 2 mounting holes on the diagonal (CAD: +-15 x +-8 mm) | [tronic.lk](https://tronic.lk/product/lm2596s-3-40v-to-1-5-35v-4a-dc-to-dc-adjustable-step-do) | Rs 250 | ≈ Rs 500 |
| 15 | electronics | 3S LiPo 11.1 V 2200 mAh 25C | 1 | <= 106 x 34 x 25 mm (CAD), ~185 g; lies across the rear on the caster cups (2 mm under the top deck) | [lk-tronics.com](https://lk-tronics.com/product/lion-2200mah-4200mah-3s-11-1v-35c-xt60-high-power-model-lipo-battery/) | Rs 5,000 | ≈ Rs 5,000 |
| 16 | electronics | Mini rocker switch KCD1 (SPST, 6 A) | 1 | cut-out 13 x 19.2 mm in the 4 mm top deck | [alphatronic.lk](https://alphatronic.lk/product/kcd1-2-101-2-pin-on-off-rocker-spst-switch-medium/) | Rs 40 | ≈ Rs 40 |
| 17 | electronics | XT60 connector pair + inline blade fuse holder + 5 A fuse | 1 |  | [alphatronic.lk](https://alphatronic.lk/product/xt60-connector-pair/) | Rs 200 | ≈ Rs 200 |
| 18 | material | Clear cast acrylic (perspex) sheet 4 mm | 1 | one 400 x 300 mm sheet (nested layout uses 400 x 225 mm, 6.1 m of cut) | [PrintWorks.lk (Biyagama) - material supplied with laser cutting](https://printworks.lk/product/acrylic-cutting-and-engraving/) | n/a per pack (shared purchase 'acrylic_sheet_4mm', see SOURCING.md) | shared (SOURCING.md) |
| 19 | material | PETG filament 1.75 mm | 1 | ~0.25 kg used (print_list.json ~210 g); buy 0.5 kg | [Alphatronic.lk](https://alphatronic.lk/product/esun-petg-1-75mm-1kg-solid-white-filament/) | Rs 4,700 per pack (shared purchase 'petg', see SOURCING.md) | shared (SOURCING.md) |
| 20 | mechanical | Hook-and-loop strap 20 mm x 300 mm | 1 |  | [Duino.lk](https://www.duino.lk/product/li-po-battery-strap-battery-tie/) | Rs 140 * per pack (shared purchase 'velcro', see SOURCING.md) | shared (SOURCING.md) |
| 21 | mechanical | Double-sided foam tape | 1 |  | [Shan's Crafts Store](https://www.shanscraftsstore.com/product/double-foam-tape-scsl7/) | Rs 250 per pack (shared purchase 'foam_tape', see SOURCING.md) | shared (SOURCING.md) |
| 22 | electronics | Silicone wire 16/22/26 AWG, Dupont jumpers, headers, heat-shrink, zip ties | 1 |  | [alphatronic.lk](https://alphatronic.lk/product/14awg-silicone-wire-1m-red-black/) | Rs 340 | ≈ Rs 340 |

### Cut list (4 mm clear cast acrylic, `cad/auto_bot/fab/dxf/`)

One 400 x 300 mm sheet; nested layout 400 x 225 mm (`auto_bot_cut_sheet.dxf`), 6.1 m of cut, 519 cm2.

| Plate | Qty | Size (mm) | Holes | Cut length (mm) | Link (laser service) | Price |
|---|---|---|---|---|---|---|
| lower_deck | 1 | 180.0 x 130.0 | 21 | 1267 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| upper_deck | 1 | 180.0 x 130.0 | 14 | 1627 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| front_plate | 1 | 128.0 x 47.0 | 6 | 714 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| side_wall | 2 | 28.5 x 44.0 | 0 | 252 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| shoulder_plate_l | 1 | 52.0 x 46.0 | 1 | 301 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| shoulder_plate_r | 1 | 98.0 x 46.0 | 5 | 522 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| arm_plate | 2 | 137.6 x 32.0 | 9 | 566 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |

### Print list (PETG, `cad/auto_bot/fab/print/`): ~214 g, ~18.2 h

| Part | Qty | Size (mm) | g each | min each |
|---|---|---|---|---|
| wheel | 2 | 61.0 x 61.0 x 26.0 | 27.8 | 139 |
| motor_mount | 2 | 28.4 x 26.5 x 18.2 | 5.0 | 25 |
| caster_cup | 2 | 37.5 x 39.2 x 9.0 | 5.3 | 26 |
| front_bracket | 1 | 51.0 x 80.0 x 13.0 | 18.2 | 91 |
| skid_dome | 1 | 20.0 x 20.0 x 10.5 | 2.8 | 14 |
| rear_column | 2 | 9.0 x 9.0 x 36.0 | 2.5 | 12 |
| servo_gear | 1 | 26.0 x 26.0 x 10.0 | 4.3 | 22 |
| arm_hub_sector | 1 | 35.7 x 35.7 x 34.0 | 27.0 | 135 |
| sleeve_r | 1 | 7.0 x 7.0 x 14.4 | 0.3 | 8 |
| sleeve_l | 1 | 7.0 x 7.0 x 8.0 | 0.2 | 8 |
| gripper_head | 1 | 80.0 x 46.0 x 42.0 | 30.4 | 152 |
| rod_end_block | 2 | 10.0 x 46.0 x 6.0 | 3.3 | 17 |
| stop_sleeve | 1 | 5.0 x 5.0 x 6.0 | 0.1 | 8 |
| pinion | 1 | 19.0 x 19.0 x 11.5 | 3.0 | 15 |
| finger | 2 | 93.9 x 46.0 x 16.0 | 16.8 | 84 |
| rack | 2 | 84.0 x 6.2 x 6.0 | 3.2 | 16 |

### Fasteners (counted from the CAD, `cad/auto_bot/fab/fasteners.json`; buy ~20 % spare)

| Item | Qty | Where | Link | Price |
|---|---|---|---|---|
| Hex bolt M5 x 75 partially threaded (DIN 931 / ISO 4014) + M5 nyloc nut + 2 x M5 washers | 1 | shoulder axle: the 625ZZ sit on the plain shank (thread length 16) | [SFS (CH)](https://www.sfs.ch/CH/en/dl/p/374743) | CHF 22.60 * per pack (shared purchase 'm5_hex_bolts_din931', see SOURCING.md) |
| M3 heat-set inserts M3 x 4 (OD 4.2) | 22 | brass, knurled | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005004629314742.html) | EUR 6.23 * per pack (shared purchase 'm3_heat_set_insert', see SOURCING.md) |
| Hex nut M2 | 4 | HC-SR04 to front plate | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Hex nut M3 | 28 | LM2596 module; MG996R flange to right shoulder plate; Sharp to front plate; arm drive bolt; front plate to low | [tronic.lk](https://tronic.lk/product/m3-stainless-steel-hex-nut) | Rs 10 per pack (shared purchase 'm3_nuts_washers', see SOURCING.md) |
| Screw M1.6x4 pan head | 4 | N20 gearbox face to motor mount | [AliExpress (search-results page)](https://www.aliexpress.com/item/1667435965.html) | EUR 1.56 * per pack (shared purchase 'm1_6x4', see SOURCING.md) |
| Screw M2x16 pan head | 4 | HC-SR04 to front plate (5 mm spacer) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Screw M2x20 pan head | 2 | rack pin through carriage (self-tap) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Screw M2x8 pan head | 5 | MG90S horn screw through the pinion (supplied); MG90S to gripper head (self-tap, supplied); QTR-8RC to bracket | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Screw M3x10 button head (ISO 7380) | 5 | LM2596 module (3 mm spacer, from below); skid dome through the bracket (heat-set insert) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x12 button head (ISO 7380) | 20 | MG996R flange to right shoulder plate; front plate to lower deck (T-slot, from below); front plate to upper de | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x16 button head (ISO 7380) | 2 | Sharp to front plate (5 mm spacer) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x45 button head (ISO 7380) | 0 | not needed: replaced by the M3x45 socket head | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012170974352.html) | EUR 5.10 * per pack (shared purchase 'm3_button_head_long', see SOURCING.md) |
| Screw M3x50 button head (ISO 7380) | 0 | not needed: replaced by the M3x50 socket head | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012170974352.html) | EUR 5.10 * per pack (shared purchase 'm3_button_head_long', see SOURCING.md) |
| Screw M3x45 socket head (ISO 4762) | 1 | arm drive bolt (lower) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005001975621423.html) | EUR 2.83 * per pack (shared purchase 'm3_socket_head_iso4762', see SOURCING.md) |
| Screw M3x50 socket head (ISO 4762) | 3 | arm drive bolt (upper, carries the printed stop sleeve); rear column through-bolt 2 | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005001975621423.html) | EUR 2.83 * per pack (shared purchase 'm3_socket_head_iso4762', see SOURCING.md) |
| Screw M3x6 button head (ISO 7380) | 14 | Mega standoff (below the top deck); Mega to standoff; caster to caster cup (from inside the caster base into h | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x6 set screw (grub) | 2 | wheel grub screw on the D flat | [AliExpress (search-results page)](https://www.aliexpress.com/item/4001081433504.html) | EUR 2.83 * per pack (shared purchase 'm3_grub_screw', see SOURCING.md) |
| Screw M3x8 button head (ISO 7380) | 15 | arm plate to gripper head (insert); caster cup to lower deck (heat-set insert); front bracket to lower deck (h | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x8 pan head | 1 | MG996R horn screw (supplied) | [tronic.lk](https://tronic.lk/product/m3-bolt-nut-3x16mm-approx-10pcs) | n/a per pack (shared purchase 'm3_pan_head', see SOURCING.md) |
| M2 nylon spacer 5 mm (OD 4) | 4 | HC-SR04 | [tronic.lk](https://tronic.lk/product/spacer-m3-h-3mm-id-3mm-od-7mm-nylon-standoff-washer) | Rs 1 * per pack (shared purchase 'nylon_spacers', see SOURCING.md) |
| M3 nylon spacer 3 mm (OD 7) | 4 | LM2596 modules | [tronic.lk](https://tronic.lk/product/spacer-m3-h-3mm-id-3mm-od-7mm-nylon-standoff-washer) | Rs 1 * per pack (shared purchase 'nylon_spacers', see SOURCING.md) |
| M3 nylon spacer 5 mm (OD 7) | 2 | Sharp GP2Y0A41SK0F | [tronic.lk](https://tronic.lk/product/spacer-m3-h-3mm-id-3mm-od-7mm-nylon-standoff-washer) | Rs 1 * per pack (shared purchase 'nylon_spacers', see SOURCING.md) |
| M3 x 6 mm F-F brass hex standoff | 4 | Arduino Mega | [tronic.lk](https://tronic.lk/product/nylon-m3-hex-standoff-female-female-3x6mm) | Rs 10 * per pack (shared purchase 'm3_standoffs', see SOURCING.md) |
| M3 x 6 mm F-F round brass standoff dia 5 (stop pin) | 0 | not needed: replaced by the printed PETG stop sleeve (fab/print/stop_sleeve.stl) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005013170479279.html) | EUR 4.12 * per pack (shared purchase 'm3_round_stop_pins', see SOURCING.md) |

Mass from the CAD: ~1.089 kg (2016: 0.85 kg); COM per pose in cad/auto_bot/README.md (on the casters at STOW and at CARRY 85 with a block).

Superseded 2016 parts (not needed for the rebuild): L298N, 2 x GB37Y3530 + L-brackets + flange couplings, 66 mm alu-hub wheels, carbon decks.

## MANUAL bot

2026 buildable revision (cad/manual_bot/README.md): 4 mm clear perspex + PETG + the purchased parts below. Quantities
and fastener counts come from the CAD (`cad/manual_bot/fab/*.json`); the machine-readable list with the dimensions the
CAD assumes is `hardware/manual_bot_parts_to_source.json`. Links and prices: sourced 2026-12-04 (web search; \* = price from a search snippet, confirm before ordering); all candidates and the shared purchases are in `SOURCING.md`.

### Purchased parts

| # | Group | Part | Qty | Key dimensions the CAD assumes | Link | Unit price | Total |
|---|---|---|---|---|---|---|---|
| 1 | electronics | Arduino Mega 2560 R3 | 1 | 101.6 x 53.3 mm; Rev3 corner holes (13.97, 2.54), (15.24, 50.8), (90.17, 50.8), (96.52, 2.54) used; mounted along x on 6 mm standoffs, USB-B towards the rear | [alphatronic.lk](https://alphatronic.lk/product/arduino-compatible-mega-2560-with-usb-cable/) | Rs 5,450 | ≈ Rs 5,450 |
| 2 | electronics | HC-05 Bluetooth module on breakout | 1 | ~37.3 x 15.5 mm breakout, foam tape on the upper deck | [alphatronic.lk](https://alphatronic.lk/product/hc05-wireless-bluetooth-module/) | Rs 1,100 | ≈ Rs 1,100 |
| 3 | electronics | L298N dual H-bridge module (with heatsink) | 2 | 43 x 43 mm board, 4 x dia 3 holes, pitch unpublished: 37 assumed, deck holes are radial slots +-1 mm; on 3 mm nylon spacers OD 7; heatsink ~25 mm tall | [Tronic.lk](https://tronic.lk/product/l298n-motor-driver-module-for-arduino-normal) | Rs 520 | ≈ Rs 1,040 |
| 4 | electronics | 25GA-370 / JGA25-370 12 V 300 rpm gearmotor (no encoder) | 4 | gearbox dia 25 x 19 (length depends on the ratio), can dia 24.4 x 31, end cap ~3; 4 mm D shaft 9.8-11.5 long from the gearbox face (Seeed drawing; the wheel hub engages 6.8 mm of a 9.8 shaft with the grub on it, its blind bore takes 11.5); boss dia 7 x 2.5; 2 x M3 tapped holes on the gearbox face 17 mm apart (CAD: above/below the shaft) | [Alphatronic](https://alphatronic.lk/product/dc-12v-300rpm-gear-motor/) | Rs 1,390 | ≈ Rs 5,560 |
| 5 | electronics | MG996R metal-gear servo (claw lift + claw) | 2 | case 40.7 x 19.7 x 37 (42.9 to the spline top); flange 54.5, holes 49.5 x 10; shaft 10.2 from the case end; aluminium 25T disc horn bought separately: dia 20 (some 24; the seats take 20-25) x 2 with 4 x M3 tapped holes on PCD 14 | [LK-Tronics](https://lk-tronics.com/product/mg996r-metal-gear-servo-motor/) | Rs 2,370 | ≈ Rs 4,740 |
| 6 | electronics | SG90 micro servo (ball feeder) | 1 | case 22.8 x 12.2 x 22.7 (28.5 to the spline top); flange 32.2, holes 27.8 apart; shaft 6.1 from the case end; horn hole used at r 14 | [LK-Tronics](https://lk-tronics.com/product/servo-sg90-9g-180-degree/) | Rs 430 | ≈ Rs 430 |
| 7 | electronics | 130-size DC motor (flywheels) | 2 | flat can 20 x 15 x 25, boss dia 6 x 1.5, dia 2 x 8 shaft (flywheel hub press fit over 6.5 mm) | [Alphatronic](https://alphatronic.lk/product/dc-toy-motor/) | Rs 60 | ≈ Rs 120 |
| 8 | electronics | IRF540N MOSFET switch module (IRLZ44N recommended) | 0 | OBSOLETE (replaced by 'D4184 logic-level MOSFET module') | [ProtoSupplies](https://protosupplies.com/product/d4184-mosfet-control-module/) | USD 1.29 | ≈ Rs 387 |
| 9 | electronics | D4184 logic-level MOSFET module | 1 | 35 x 16 mm board, foam tape on the upper deck (x 5..40, y -62..-46) | [ProtoSupplies](https://protosupplies.com/product/d4184-mosfet-control-module/) | USD 1.29 | ≈ Rs 387 |
| 10 | electronics | SR560 Schottky diode (5 A, 60 V, DO-201AD) | 1 | body dia 5.3 x 9.5, taped on the upper deck beside the D4184 (x 17..26.5, y -43) | [RS Components](https://uk.rs-online.com/web/p/schottky-diodes-rectifiers/9179120) (local: 1N5822 at [Lanka Micro](https://www.lanka-micro.com/products/STMicroelectronics/1N5822)) | price not shown (~USD 0.2-0.5) | - |
| 11 | electronics | XL4015 5 A DC-DC step-down module (or 5-6 V / 5 A UBEC) | 1 | room for the 65 x 37 x 20 CC/CV board (the compact 51.6 x 26.3 x 14 one fits too); foam tape + cable tie on the upper deck (x 42..107, y -84..-47) | [alphatronic.lk](https://alphatronic.lk/product/xl4015-dc-to-dc-step-down-buck-adjustable-module/) | Rs 340 | ≈ Rs 340 |
| 12 | electronics | 3S LiPo 11.1 V 2200 mAh 25C, XT60 | 1 | <= 105 x 34 x 25 mm (CAD), ~185 g; along x on the lower deck (x -62..43), hook-and-loop strap | [lk-tronics.com](https://lk-tronics.com/product/lion-2200mah-4200mah-3s-11-1v-35c-xt60-high-power-model-lipo-battery/) | Rs 5,000 | ≈ Rs 5,000 |
| 13 | electronics | Rocker switch >= 15 A (KCD4 class) | 1 | cut-out 32 x 25 mm in the 4 mm upper deck (KCD4 ~32 x 25, 25 deep; up to 35 mm of depth is free under the deck) | [alphatronic.lk](https://alphatronic.lk/product/rocker-switch-6-pin-3-way/) | Rs 100 | ≈ Rs 100 |
| 14 | electronics | Inline blade fuse holder + 10 A fuse + XT60 pair | 1 | holder ~30 x 10 x 9 mm on the lower deck | [alphatronic.lk](https://alphatronic.lk/product/xt60-connector-pair/) | Rs 200 | ≈ Rs 200 |
| 15 | mechanical | Ball bearing 625ZZ | 1 | OD 16, ID 5, width 5 (press into the printed left hub) | [Alphatronic.lk](https://alphatronic.lk/product/flange-ball-bearing-miniature-deep-groove/) | 80-120 per pack (shared purchase 'bearing_625zz', see SOURCING.md) | shared (SOURCING.md) |
| 16 | mechanical | Hex bolt M5 x 25 DIN 931 (partially threaded, plain shank >= 9) + M5 nyloc + 2 x M5 washers | 1 | head inside the arm; 625ZZ inner race on the plain shank, clamped to the left cheek | [SFS (CH)](https://www.sfs.ch/CH/en/dl/p/374743) | CHF 22.60 * per pack (shared purchase 'm5_hex_bolts_din931', see SOURCING.md) | shared (SOURCING.md) |
| 17 | mechanical | Steel rod dia 4 mm (h6 linear shaft or silver steel) | 4 | dia 4.0 h6, 4 x 63 mm (buy 1 x 300 mm) | [AliExpress (search page)](https://www.aliexpress.com/item/1005012390201624.html) | EUR 2.64 * per pack (shared purchase 'rod_4mm', see SOURCING.md) | shared (SOURCING.md) |
| 18 | mechanical | O-ring AS568-237 (or metric 76 x 3.5) NBR 70 | 20 | metric 76 x 3.5 (ID 76, CS 3.5) on a dia 78.0 groove root: stretch 2.6 %, tread dia 85 | [AliExpress (search page)](https://www.aliexpress.com/item/1005012028032798.html) | EUR 36.74 * per pack (shared purchase 'oring_237', see SOURCING.md) | shared (SOURCING.md) |
| 19 | mechanical | O-ring metric 42 x 3.5 NBR 70 | 4 | ID 42, cross-section 3.5 on a dia 43.0 groove root: stretch 2.4 %, flywheel dia 50 | [AliExpress (search page)](https://www.aliexpress.com/item/1005009962555939.html) | EUR 6.52 * per pack (shared purchase 'oring_42x3_5', see SOURCING.md) | shared (SOURCING.md) |
| 20 | mechanical | Clear acrylic tube 50 OD x 46 ID (2 mm wall) | 1 | OD 50.0 +-0.2 (sockets 50.4); clear acrylic 50 x 46 or 50 mm uPVC pressure pipe (ID ~45.5): both clear the 40 mm ball; buy 1 x 200 mm | [Anton online store (uPVC pressure pipe)](https://onlinestore.anton.lk/products/pvc-pipes-40-63mm/pvc-pipes-40-63mm-upvc-pressure-pipes-pe) | Rs 2,942 per pack (shared purchase 'acrylic_tube', see SOURCING.md) | shared (SOURCING.md) |
| 21 | mechanical | Ping-pong balls 40 mm (ITTF 3-star, 2.7 g) | 6 | dia 40.0 | [AliExpress (search page)](https://www.aliexpress.com/item/1005002738551497.html) | EUR 10.99 * per pack (shared purchase 'pingpong', see SOURCING.md) | shared (SOURCING.md) |
| 22 | material | Clear cast acrylic (perspex) sheet 4 mm | 1 | one 600 x 300 mm sheet (nested layout uses 600 x 298 mm, 7.4 m of cut) | [PrintWorks.lk (Biyagama) - material supplied with laser cutting](https://printworks.lk/product/acrylic-cutting-and-engraving/) | n/a per pack (shared purchase 'acrylic_sheet_4mm', see SOURCING.md) | shared (SOURCING.md) |
| 23 | material | PETG filament 1.75 mm | 1 | ~0.57 kg used (print_list.json); buy 1 kg | [Alphatronic.lk](https://alphatronic.lk/product/esun-petg-1-75mm-1kg-solid-white-filament/) | Rs 4,700 per pack (shared purchase 'petg', see SOURCING.md) | shared (SOURCING.md) |
| 24 | mechanical | Hook-and-loop strap 20 mm x 300 mm | 1 |  | [Duino.lk](https://www.duino.lk/product/li-po-battery-strap-battery-tie/) | Rs 140 * per pack (shared purchase 'velcro', see SOURCING.md) | shared (SOURCING.md) |
| 25 | mechanical | Double-sided foam tape | 1 |  | [Shan's Crafts Store](https://www.shanscraftsstore.com/product/double-foam-tape-scsl7/) | Rs 250 per pack (shared purchase 'foam_tape', see SOURCING.md) | shared (SOURCING.md) |
| 26 | material | 2-part epoxy / CA | 1 |  | [Tronic.lk](https://tronic.lk/product/maxmo-super-glue-4g) | Rs 150 per pack (shared purchase 'epoxy', see SOURCING.md) | shared (SOURCING.md) |
| 27 | electronics | Silicone wire 14/16/22 AWG, Dupont jumpers, headers, heat-shrink, zip ties | 1 |  | [alphatronic.lk](https://alphatronic.lk/product/14awg-silicone-wire-1m-red-black/) | Rs 340 | ≈ Rs 340 |

### Cut list (4 mm clear cast acrylic, `cad/manual_bot/fab/dxf/`)

One 600 x 300 mm sheet; nested layout 600 x 298 mm (`manual_bot_cut_sheet.dxf`), 7.4 m of cut, 899 cm2.

| Plate | Qty | Size (mm) | Holes | Cut length (mm) | Link (laser service) | Price |
|---|---|---|---|---|---|---|
| lower_deck | 1 | 260.0 x 170.0 | 22 | 2195 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| upper_deck | 1 | 260.0 x 170.0 | 12 | 1862 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| cheek_l | 1 | 62.0 x 80.0 | 1 | 474 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| cheek_r | 1 | 85.0 x 80.0 | 4 | 623 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| side_wall | 2 | 68.0 x 59.0 | 0 | 476 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| launcher_plate | 2 | 86.1 x 43.2 | 0 | 358 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| arm_plate_l | 1 | 68.6 x 32.0 | 10 | 308 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |
| arm_plate_r | 1 | 68.6 x 32.0 | 11 | 300 | [PrintWorks.lk](https://printworks.lk/product/acrylic-cutting-and-engraving/) | in the cutting job (Rs 120 / machine-minute) |

### Print list (PETG, `cad/manual_bot/fab/print/`): ~569 g, ~47.6 h

| Part | Qty | Size (mm) | g each | min each |
|---|---|---|---|---|
| wheel | 4 | 80.0 x 80.0 x 35.0 | 37.1 | 185 |
| motor_cap | 4 | 44.0 x 55.5 x 15.2 | 20.4 | 102 |
| motor_cradle | 4 | 44.0 x 55.5 x 15.2 | 19.5 | 97 |
| rear_column | 2 | 10.0 x 10.0 x 51.0 | 4.5 | 22 |
| pivot_sleeve | 1 | 7.0 x 7.0 x 4.0 | 0.1 | 8 |
| arm_hub | 1 | 32.0 x 32.0 x 6.0 | 3.8 | 19 |
| stop_sleeve | 1 | 5.0 x 5.0 x 10.0 | 0.2 | 8 |
| arm_spacer | 1 | 7.0 x 34.0 x 20.0 | 5.3 | 26 |
| claw_head | 1 | 75.0 x 67.0 x 58.0 | 40.6 | 203 |
| rod_end_block | 2 | 11.0 x 56.0 x 6.0 | 4.5 | 23 |
| pinion | 1 | 24.0 x 24.0 x 14.0 | 5.6 | 28 |
| finger | 2 | 89.0 x 56.0 x 18.0 | 24.1 | 121 |
| rack | 2 | 85.0 x 7.2 x 8.0 | 5.3 | 26 |
| breech | 1 | 110.5 x 74.0 x 114.0 | 83.5 | 417 |
| feed_slider | 1 | 30.0 x 44.3 x 30.0 | 19.3 | 96 |
| flywheel | 2 | 45.0 x 45.0 x 13.5 | 11.3 | 57 |
| pod_cap | 2 | 28.0 x 24.0 x 3.0 | 1.8 | 9 |

### Fasteners (counted from the CAD, `cad/manual_bot/fab/fasteners.json`; buy ~20 % spare)

| Item | Qty | Where | Link | Price |
|---|---|---|---|---|
| M3 heat-set inserts M3 x 4 (OD 4.2) | 10 | brass, knurled | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005004629314742.html) | EUR 6.23 * per pack (shared purchase 'm3_heat_set_insert', see SOURCING.md) |
| Hex nut M3 | 56 | L298N module; arm spacer through-bolt; breech flange to launcher plate (T-slot); cheek to lower deck (T-slot); | [tronic.lk](https://tronic.lk/product/m3-stainless-steel-hex-nut) | Rs 10 per pack (shared purchase 'm3_nuts_washers', see SOURCING.md) |
| Screw M2x18 pan head | 1 | feeder pin (M2 shank in the slider slot, self-taps into the horn hole) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Screw M2x20 pan head | 2 | rack pin through carriage (self-tap) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Screw M2x4 pan head | 1 | SG90 horn screw (supplied) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Screw M2x8 pan head | 6 | SG90 to breech servo bracket (self-tap, supplied); pod cap to breech (self-tap) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012824693936.html) | n/a per pack (shared purchase 'm2_screws_nuts', see SOURCING.md) |
| Screw M3x10 button head (ISO 7380) | 0 | OBSOLETE (replaced by 'Screw M3x12 button head (ISO 7380)') | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x12 button head (ISO 7380) | 24 | L298N module (3 mm nylon spacer OD 7, from below); breech flange to launcher plate (T-slot); cheek to lower de | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x16 button head (ISO 7380) | 1 | stop pin bolt (self-taps into the printed sleeve) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x16 pan head | 1 | claw MG996R horn screw through the pinion | [tronic.lk](https://tronic.lk/product/m3-bolt-nut-3x16mm-approx-10pcs) | n/a per pack (shared purchase 'm3_pan_head', see SOURCING.md) |
| Screw M3x30 socket head (ISO 4762) | 24 | motor clamp cap + deck + cradle (nut trapped in the cradle) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005001975621423.html) | EUR 2.83 * per pack (shared purchase 'm3_socket_head_iso4762', see SOURCING.md) |
| Screw M3x45 button head (ISO 7380) | 0 | OBSOLETE (replaced by 'Screw M3x45 socket head (ISO 4762)') | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012170974352.html) | EUR 5.10 * per pack (shared purchase 'm3_button_head_long', see SOURCING.md) |
| Screw M3x45 socket head (ISO 4762) | 2 | arm spacer through-bolt | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005001975621423.html) | EUR 2.83 * per pack (shared purchase 'm3_socket_head_iso4762', see SOURCING.md) |
| Screw M3x5 button head (ISO 7380) | 8 | 25GA-370 gearbox face to motor clamp (2 per motor) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x6 button head (ISO 7380) | 12 | Mega standoff (below the upper deck); Mega to standoff; right arm plate to lift horn (tapped M3) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x6 set screw (grub) | 4 | wheel grub screw on the D flat | [AliExpress (search-results page)](https://www.aliexpress.com/item/4001081433504.html) | EUR 2.83 * per pack (shared purchase 'm3_grub_screw', see SOURCING.md) |
| Screw M3x60 socket head (ISO 4762) | 2 | rear column through-bolt | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005001975621423.html) | EUR 2.83 * per pack (shared purchase 'm3_socket_head_iso4762', see SOURCING.md) |
| Screw M3x8 button head (ISO 7380) | 10 | arm plate to claw head (heat-set insert); claw MG996R flange to servo strip (heat-set insert); left arm plate  | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012590966356.html) | EUR 4.87 * per pack (shared purchase 'm3_button_head_iso7380', see SOURCING.md) |
| Screw M3x8 countersunk (ISO 10642) | 4 | pinion boss to claw horn (countersunk, tapped horn) | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005012829421634.html) | EUR 3.78 * per pack (shared purchase 'm3_countersunk', see SOURCING.md) |
| Screw M3x8 pan head | 1 | lift MG996R horn screw (supplied) | [tronic.lk](https://tronic.lk/product/m3-bolt-nut-3x16mm-approx-10pcs) | n/a per pack (shared purchase 'm3_pan_head', see SOURCING.md) |
| M3 nylon spacer 4 mm (OD 5.5) | 0 | OBSOLETE (replaced by 'M3 nylon spacer 3 mm (OD 7)') | [tronic.lk](https://tronic.lk/product/spacer-m3-h-3mm-id-3mm-od-7mm-nylon-standoff-washer) | Rs 1 * per pack (shared purchase 'nylon_spacers', see SOURCING.md) |
| M3 nylon spacer 3 mm (OD 7) | 8 | L298N modules | [tronic.lk](https://tronic.lk/product/spacer-m3-h-3mm-id-3mm-od-7mm-nylon-standoff-washer) | Rs 1 * per pack (shared purchase 'nylon_spacers', see SOURCING.md) |
| M3 x 10 mm F-F round brass standoff dia 5 (stop pin) | 0 | OBSOLETE (replaced by 'printed PETG stop sleeve dia 5 x 10 (fab/print/stop_sleeve.stl)') | [AliExpress (search-results page)](https://www.aliexpress.com/item/1005013170479279.html) | EUR 4.12 * per pack (shared purchase 'm3_round_stop_pins', see SOURCING.md) |
| M3 x 6 mm F-F brass hex standoff | 4 | Arduino Mega | [tronic.lk](https://tronic.lk/product/nylon-m3-hex-standoff-female-female-3x6mm) | Rs 10 * per pack (shared purchase 'm3_standoffs', see SOURCING.md) |
| M5 x 25 DIN 931 + M5 nyloc + 2 x M5 washers | 1 | claw pivot (see purchased parts) | local hardware shop (Colombo) | a few tens of LKR (see SOURCING.md) |

Mass from the CAD: ~2.24 kg (SPEC ~1.9 kg); centre of mass and its margins in cad/manual_bot/README.md.

2016 parts not used by the rebuild: 3 mm decks + standoffs, 85 mm wheels with 6 mm hex couplers, strap motor clamps, 50 mm PVC barrel.

## Shared / tools

| # | Group | Part | Qty | Unit USD | Unit LKR | Total USD | Total LKR | Note |
|---|---|---|---|---|---|---|---|---|
| 1 | Tools | LiPo balance charger (e.g. iMAX B6 clone) + LiPo safe bag | 1 | 25.00 | 7,500 | 25.00 | 7,500 | shared by both robots |
| 2 | Tools | Spare servos / fuses / LiPo connectors | 1 | 10.00 | 3,000 | 10.00 | 3,000 |  |
| | | **Total** | | | | **35.00** | **10,500** | |

**Grand total** (robot-specific parts, ≈ LKR, excluding shipping/import duty and the shared fasteners / PETG / perspex / laser cutting in `SOURCING.md`): AUTO ≈ Rs 31,495, MANUAL ≈ Rs 24,807; shared tools USD 35.00.

Notes:

* (2016 AUTO, superseded by the N20 + TB6612FNG rebuild) The AUTO motors (GB37Y3530, 12 V 366 rpm) ran from 3S (11.1 V) through the L298N (2 A per channel, ~2 V drop).
  The firmware assumes 366 rpm x pi x 66 mm at 11.1 V ~ 1.15 m/s wheel surface speed at PWM 255 (`cfg::VMAX`) with a
  dead band up to PWM 12 (`cfg::PWM_MIN`). With the L298N drop the real top speed may be nearer 0.95-1.0 m/s -
  measure both on the robot (the mission speeds are in mm/s and stay correct once VMAX/PWM_MIN are right).
* The MANUAL L298N modules drop ~2 V; with 3S (11.1 V) the 12 V 300 rpm 25GA-370 motors see ~9 V. The mixing
  assumes 0.55 m/s wheel surface speed at PWM 255 (124 rpm at 85 mm) - calibrate that constant on the real robot.
* IRF540N is what the 2016 robot used; an IRLZ44N (logic level) is a better drop-in for a 5 V gate drive.

## Power review notes (2026-12, independent review)

* **Servo stall budget.** AUTO (2016 build): the servos already have their own LM2596 at 6 V, so a servo stall can no longer
  brown out the Mega. MG996R (~2.5 A stall at 6 V) + MG90S (~0.7 A) ≈ 3.2 A peak is still above what an LM2596 "3 A" module
  delivers continuously (~2 A); short peaks are fine, a held stall makes the 6 V rail sag. Upgrade if that shows up: a
  6 V / 5 A UBEC or XL4015 module (≈ 1 500 LKR, ≈ 5 USD). MANUAL: 2 × MG996R + SG90 ≈ 5.7 A peak on an XL4015 "5 A" module;
  a dedicated 6 V / 5 A UBEC for its servos (shared ground, Mega on its own buck) is recommended.
* The firmware no longer commands the grippers into a stall: AUTO `GRIP_CLOSED` = 117 mm, MANUAL claw `C 116` (3–4 mm past
  contact on the 120 mm box).
* AUTO encoders: the HAL rescales ISR counts to the core's 360 ticks/rev (`ENC_TICKS_PER_WHEEL_REV`, placeholder 330 =
  11 PPR hall encoder x ~30:1 gearbox counting rising edges of channel A). Measure it on the real robot (`r` command).
* AUTO fuse: 7.5 A blade fuse - two GB37Y3530 stall at ~2-3 A each through the L298N (which limits to ~2 A/channel), plus
  ~3 A of servo peaks via the 6 V buck.
