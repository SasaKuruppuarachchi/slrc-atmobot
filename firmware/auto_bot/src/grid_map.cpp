// grid_map.cpp - see grid_map.h
#include "grid_map.h"
#include <string.h>

namespace grid {

int neighbour(int n, int d) {
  int i = node_i(n) + DI[d & 3], j = node_j(n) + DJ[d & 3];
  return in_grid(i, j) ? node_idx(i, j) : -1;
}

int dir_to(int a, int b) {
  for (int d = 0; d < 4; ++d)
    if (neighbour(a, d) == b) return d;
  return -1;
}

void Map::clear() { memset(e, 0, sizeof(e)); }

void Map::full() {
  clear();
  for (int n = 0; n < cfg::NNODES; ++n)
    for (int d = 0; d < 4; ++d)
      if (neighbour(n, d) >= 0) e[n] |= (uint8_t)(1u << d);
}

void Map::set(int n, int d, bool on) {
  int m = neighbour(n, d);
  if (m < 0) return;
  uint8_t b1 = (uint8_t)(1u << d), b2 = (uint8_t)(1u << ((d + 2) & 3));
  if (on) { e[n] |= b1; e[m] |= b2; }
  else    { e[n] &= (uint8_t)~b1; e[m] &= (uint8_t)~b2; }
}

void Map::load(const uint8_t *src, int n) {
  clear();
  for (int k = 0; k < cfg::NNODES && k < n; ++k) {
    e[k] |= (uint8_t)(src[k] & FLAG_BITS);
    for (int d = 0; d < 4; ++d)
      if ((src[k] >> d) & 1) set(k, d, true);
  }
}

int Map::segment_count() const {
  int c = 0;
  for (int n = 0; n < cfg::NNODES; ++n) c += has(n, DIR_N) + has(n, DIR_E);
  return c;
}

// ---- planner -------------------------------------------------------------------------------------
static const int NS = cfg::NNODES * 4;
static uint16_t g_dist[NS];
static int16_t g_prev[NS];
static uint16_t g_open[NS];
static uint8_t g_mark[NS];   // 0 = new, 1 = in open list, 2 = closed

static uint8_t turn_cost(int from_h, int to_h) {
  int t = (to_h - from_h) & 3;
  return t == 0 ? 0 : (t == 2 ? cfg::COST_TURN180 : cfg::COST_TURN90);
}

int plan(const Map &m, int start, int start_h, int goal, int goal_h, const uint8_t *blocked,
         uint8_t *path, int cap) {
  if (start < 0 || goal < 0 || start >= cfg::NNODES || goal >= cfg::NNODES || cap < 1) return -1;
  for (int s = 0; s < NS; ++s) { g_dist[s] = 0xFFFF; g_prev[s] = -1; g_mark[s] = 0; }
  int nopen = 0;
  int s0 = start * 4 + (start_h & 3);
  g_dist[s0] = 0;
  g_open[nopen++] = (uint16_t)s0;
  g_mark[s0] = 1;
  int best_goal = -1;
  uint16_t best_cost = 0xFFFF;
  while (nopen > 0) {
    int bi = 0;
    for (int k = 1; k < nopen; ++k)
      if (g_dist[g_open[k]] < g_dist[g_open[bi]]) bi = k;
    int s = g_open[bi];
    g_open[bi] = g_open[--nopen];
    g_mark[s] = 2;
    uint16_t ds = g_dist[s];
    if (ds >= best_cost) break;
    int n = s >> 2, h = s & 3;
    if (n == goal) {
      uint16_t c = (uint16_t)(ds + (goal_h >= 0 ? turn_cost(h, goal_h) : 0));
      if (c < best_cost) { best_cost = c; best_goal = s; }
      continue;  // never route through the goal
    }
    for (int d = 0; d < 4; ++d) {
      if (!m.has(n, d)) continue;
      int nb = neighbour(n, d);
      if (nb < 0) continue;
      if (blocked && blocked[nb] && nb != goal) continue;
      int t = nb * 4 + d;
      uint16_t c = (uint16_t)(ds + turn_cost(h, d) + cfg::COST_EDGE);
      if (g_mark[t] != 2 && c < g_dist[t]) {
        g_dist[t] = c;
        g_prev[t] = (int16_t)s;
        if (g_mark[t] == 0) { g_open[nopen++] = (uint16_t)t; g_mark[t] = 1; }
      }
    }
  }
  if (best_goal < 0) return -1;
  // count and write the node chain (heading-only changes at the same node never occur in g_prev)
  int len = 0;
  for (int s = best_goal; s >= 0; s = g_prev[s]) ++len;
  if (len > cap) return -1;
  int k = len - 1;
  for (int s = best_goal; s >= 0; s = g_prev[s]) path[k--] = (uint8_t)(s >> 2);
  return len;
}

}  // namespace grid
