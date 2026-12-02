// grid_map.h - junction grid map (edge bitmask) and turn-aware shortest-path planner.
// Plain C++11, no heap, no Arduino headers. Used by auto_core.cpp.
//
// Map layout (also the EEPROM / auto_set_map / auto_get_map format):
//   one byte per junction, index k = j * NX + i  (i = column 0..7, j = row 0..9), 80 bytes total
//   bit 0 = segment to the north (j+1) exists      bit 1 = east  (i+1)
//   bit 2 = south (j-1)                            bit 3 = west  (i-1)
//   bit 4 = junction visited by the dry run
//   bit 5 = clone sticker seen on the junction       bit 6 = Jedi patch seen on the junction   bit 7 = 0
// Segments are stored on both endpoints; loading OR-merges the two halves.
#pragma once
#include <stdint.h>
#include "auto_config.h"

namespace grid {

enum { DIR_N = 0, DIR_E = 1, DIR_S = 2, DIR_W = 3 };
static const uint8_t VISITED_BIT = 0x10;
static const uint8_t STICKER_BIT = 0x20;
static const uint8_t JEDI_BIT = 0x40;
static const uint8_t FLAG_BITS = VISITED_BIT | STICKER_BIT | JEDI_BIT;
static const int8_t DI[4] = {0, 1, 0, -1};
static const int8_t DJ[4] = {1, 0, -1, 0};

inline int node_idx(int i, int j) { return j * cfg::NX + i; }
inline int node_i(int n) { return n % cfg::NX; }
inline int node_j(int n) { return n / cfg::NX; }
inline bool in_grid(int i, int j) { return i >= 0 && i < cfg::NX && j >= 0 && j < cfg::NY; }
// neighbour of node n in direction d, -1 if outside the grid
int neighbour(int n, int d);
// direction from node a to 4-neighbour b, -1 if not adjacent
int dir_to(int a, int b);

struct Map {
  uint8_t e[cfg::NNODES];

  void clear();
  void full();                                  // every in-grid segment present
  bool has(int n, int d) const { return (e[n] >> d) & 1; }
  void set(int n, int d, bool on);              // sets both endpoints
  bool visited(int n) const { return (e[n] & VISITED_BIT) != 0; }
  void set_visited(int n) { e[n] |= VISITED_BIT; }
  bool sticker(int n) const { return n >= 0 && (e[n] & STICKER_BIT) != 0; }
  bool jedi(int n) const { return n >= 0 && (e[n] & JEDI_BIT) != 0; }
  void set_flag(int n, uint8_t bit) { e[n] |= bit; }
  void load(const uint8_t *src, int n);         // OR-merge + clip out-of-grid bits
  int segment_count() const;
};

// Turn-aware shortest path (Dijkstra on (node, heading) states, small open list).
//   start node/heading, goal node; goal_heading = -1 for "any".
//   blocked: optional NNODES-byte array, nonzero = node may not be entered (start/goal always allowed).
// Writes node indices start..goal into path (cap entries). Returns the number of nodes or -1.
int plan(const Map &m, int start, int start_h, int goal, int goal_h, const uint8_t *blocked,
         uint8_t *path, int cap);

}  // namespace grid
