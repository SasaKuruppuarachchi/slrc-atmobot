// auto_core.h - hardware-independent core of the AUTO bot (SLRC 2016 "Avengers").
//
// Plain C++11 (also valid C for the declarations), no Arduino headers, no heap. The Arduino HAL
// (auto_bot.ino) and the simulators (Isaac Sim / sim/sil2d, via ctypes) call exactly this API.
// Contract: docs/SPEC.md section 4. Additions beyond the SPEC are marked [ext]; they are optional.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t t_ms;          // monotonic time
  uint16_t line[8];       // calibrated QTR-8RC, 0 = white ... 1000 = black; index 0 = rightmost (-Y), 7 = leftmost (+Y)
  float    us_mm;         // forward range in mm from the HC-SR04 face, < 0 if none (HAL: Sharp < 250 mm, else HC-SR04)
  int32_t  enc_l, enc_r;  // wheel encoder ticks (360 ticks / wheel rev, + = forward); may be left 0
  uint8_t  button;        // start button (1 = pressed this cycle)
  uint8_t  start_mode;    // 0 = MAIN RUN, 1 = DRY RUN (mapping)
} AutoInputs;

typedef struct {
  int16_t pwm_l, pwm_r;   // -255 ... 255 (positive = forward)
  int16_t arm_deg;        // shoulder elevation phi (deg), see presets
  int16_t grip_mm;        // gripper pad gap (mm)
  uint8_t led;            // status LED pattern id (AUTO_LED_*)
  uint8_t state;          // current state id (AUTO_S_*), see auto_state_name()
  int16_t node_i, node_j; // believed current junction (last junction reached)
  int8_t  heading;        // 0=N(+Y) 1=E(+X) 2=S 3=W
} AutoOutputs;

// Map layout for auto_set_map / auto_get_map (80 bytes, same as EEPROM image):
//   byte k = j*8 + i for junction (i, j), i = 0..7, j = 0..9
//   bit0 = segment to N (j+1), bit1 = E (i+1), bit2 = S (j-1), bit3 = W (i-1), bit4 = visited by dry run,
//   bit5 = clone sticker seen on this junction by the dry run, bit6 = Jedi patch seen on this junction.
#define AUTO_MAP_BYTES 80

// Mission state ids (AutoOutputs.state). Ids of unchanged states are kept from the first release;
// 13 and 17..22 changed meaning with the recovered 2016 rules (gate in the lane, clone blocks, Jedi zone).
enum {
  AUTO_S_IDLE = 0,        // waiting for the start button
  AUTO_S_LEAVE_START,     // follow the stub from the red square to junction (6,9)
  AUTO_S_DRY_EXPLORE,     // dry run: DFS over all reachable junctions
  AUTO_S_DRY_RETURN,      // dry run: back to (6,9) facing N
  AUTO_S_DRY_HOME,        // dry run: follow the stub back onto the red square
  AUTO_S_DRY_DONE,        // dry run finished, map ready (HAL stores it in EEPROM)
  AUTO_S_GOTO_CLONE_A,    // main: drive to a neighbour of clone A's sticker junction (from the dry-run map),
                          //       facing it. Fallback without a mapped sticker: (4, j) facing W, row sweep
  AUTO_S_ARM_DOWN,        // main: arm up (STOW), gripper OPEN ("OPEN_GRIPPER")
  AUTO_S_CLONE_A_APPROACH,// main: line-follow towards the sticker watching the ultrasonic for clone A
                          //       (fallback: sweep the row west to column 1)
  AUTO_S_GRAB_BOX,        // main: sonar fine-positioning (box face at 83 mm), arm GRIP, close, CARRY,
                          //       reverse to the approach junction
  AUTO_S_GOTO_HANDOVER = 10, // main: carry clone A to the grid-edge junction (0,j), j = 7/6/8, entering it
                          //       from (1,j) heading W (out of the grid)
  AUTO_S_HANDOVER = 11,   // main: sonar: wait until the drop spot beside the grid is clear
  AUTO_S_DROP_BOX = 12,   // main: arm GRIP (block on the floor 248 mm ahead = beside the grid), open, STOW
  AUTO_S_WAIT_PICKUP = 13,// main: sonar sees the block until the manual bot has lifted it away
  AUTO_S_PIT_PROBE = 14,  // main: creep from (0,4) towards the pit watching for the box-top cross
  AUTO_S_PIT_BACKOFF,     // main: pit still open / manual bot there -> reverse to (0,4)
  AUTO_S_PIT_WAIT,        // main: wait, then probe again
  AUTO_S_PUSH_GATE = 17,  // main: to (0,4) facing N, sonar sees the closed panel, line-follow (0,4)->(0,5)
                          //       slowly pushing it open, reverse to (0,4), sonar verifies it has gone
  AUTO_S_GOTO_CLONE2,     // main: from the filled pit (0,3) to a neighbour of clone B's sticker, facing it
  AUTO_S_CLONE2_APPROACH, // main: arm GRIP, line-follow towards the sticker watching the ultrasonic for clone B
  AUTO_S_GRAB_CLONE2,     // main: close gripper on clone B, arm CARRY
  AUTO_S_CLONE2_BACK,     // main: reverse to the approach junction
  AUTO_S_GOTO_JEDI = 22,  // main: drive to a neighbour of the Jedi junction (not on the line of fire), facing it
  AUTO_S_DONE = 23,       // main run finished, parked
  AUTO_S_ERROR = 24,      // lost / no path; motors off
  AUTO_S_ABORTED = 25,    // start button pressed during a run
  AUTO_S_PLACE_JEDI = 26, // main: creep 52 mm, lower clone B onto the Jedi junction, open, back off, stow
  AUTO_S_GOTO_PIT = 27,   // main: turn at (0,4) to face S (gate open and verified)
  AUTO_S_COUNT
};

// LED pattern ids (AutoOutputs.led)
enum { AUTO_LED_OFF = 0, AUTO_LED_IDLE = 1, AUTO_LED_DRY = 2, AUTO_LED_MAIN = 3, AUTO_LED_WAIT = 4,
       AUTO_LED_DONE = 5, AUTO_LED_ERROR = 6 };

void auto_init(void);                                    // power-on (map = full grid)
void auto_set_map(const uint8_t *edges, int n);          // load map (EEPROM); n >= 80 else ignored
int  auto_get_map(uint8_t *edges, int cap);              // export map; returns 80 (or -1 if cap < 80)
void auto_step(const AutoInputs *in, AutoOutputs *out);  // call at 100 Hz
const char *auto_state_name(uint8_t state);

// ---- [ext] debug / telemetry (optional, additive) ---------------------------------------------------
typedef struct {
  float odo_mm;           // dead-reckoned forward travel (avg of wheels)
  float yaw_deg;          // dead-reckoned yaw since power-on (CCW +)
  float node_fix_mm;      // odo value at the last junction
  uint8_t prim;           // motion primitive id, see auto_prim_name()
  uint8_t seg_phase;      // 0 follow, 1 advance-to-node
  uint8_t box_found;      // 1 once the box has been grabbed
  uint8_t clone2_found;   // 1 once clone B has been grabbed
  uint8_t map_valid;      // 1 after a completed dry run or auto_set_map()
  uint8_t enc_used;       // 1 if encoder ticks are used for odometry
  uint16_t pit_tries;     // pit probes so far
  int16_t err_code;       // last error (0 = none)
  uint8_t clone_a_node;   // sticker junction of clone A (j*8+i), 255 = not grabbed yet
  uint8_t sticker_mask;   // bit0 clone A sticker active, bit1 clone B picked, bit2 gate still closed
  uint8_t clone_a_sticker;// clone A sticker junction from the dry-run map (j*8+i), 255 = none mapped
  uint8_t clone_b_sticker;// clone B sticker junction (mapped, else the configured fallback)
  uint8_t jedi_node;      // Jedi junction (mapped, else the configured fallback)
  float v_ref_l, v_ref_r; // wheel speed loop: reference (first-order response of the command), mm/s
  float v_enc_l, v_enc_r; // wheel speed from the encoders over the loop window, mm/s
  int16_t pi_l, pi_r;     // PI correction added to the feed-forward PWM
  uint8_t spd_loop;       // 1 = closed loop (encoders), 0 = feed-forward only
} AutoDebug;
void auto_get_debug(AutoDebug *dbg);
const char *auto_prim_name(uint8_t prim);
// [ext] the planned path being driven: junction indices (j*8+i) from the last junction to the goal; 0 if none
int auto_get_path(uint8_t *nodes, int cap);

#ifdef __cplusplus
}  // extern "C"

#if !defined(__AVR__)
// Host ABI check (the simulator mirrors these structs with ctypes). AVR packs without padding.
#include <stddef.h>
static_assert(sizeof(AutoInputs) == 36, "AutoInputs ABI");
static_assert(offsetof(AutoInputs, us_mm) == 20 && offsetof(AutoInputs, enc_l) == 24 &&
              offsetof(AutoInputs, button) == 32 && offsetof(AutoInputs, start_mode) == 33, "AutoInputs ABI");
static_assert(sizeof(AutoOutputs) == 16, "AutoOutputs ABI");
static_assert(offsetof(AutoOutputs, led) == 8 && offsetof(AutoOutputs, node_i) == 10 &&
              offsetof(AutoOutputs, heading) == 14, "AutoOutputs ABI");
#endif
#endif
