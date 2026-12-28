// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Shared support for the bare-metal VLSU microbenchmarks.
//   - Regions are marked with custom-use HINTs decoded by p_roi_monitor in ariane_testharness.sv.
//   - mcycle         : region start -> last vector instruction retired.
//   - mcycle_drained : region start -> all vector stores visible in memory. A scalar load
//                      stalls until the WCB, AXI writes and host invalidations have finished.
//   - cold_*() write or rewrite every line with scalar stores. Their snoops invalidate the
//     private vL1D copies, so a region that follows starts cold. ROI_BEGIN drains first.
#pragma once
#include <stdint.h>

#define ALIGNED64 __attribute__((aligned(64)))
#define NOINLINE  __attribute__((noinline, aligned(64)))
#define VCLOB "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v8", "v9", "v10", "v11", "v12", "v13", \
              "v14", "v15", "v16", "v17", "v18", "v19", "memory"

static volatile uint32_t roi_drain ALIGNED64;
static uint64_t roi_c0, roi_c1, roi_c2;

#define ROI_BEGIN()                                                                       \
  asm volatile("lw x0, %1\n fence\n slti x0, x0, 1\n .rept 8\n nop\n .endr\n csrr %0, mcycle" \
               : "=r"(roi_c0) : "m"(roi_drain) : "memory")

#define ROI_END(id)                                                                       \
  do {                                                                                    \
    uint32_t d_;                                                                          \
    asm volatile("csrr %0, mcycle\n slti x0, x0, 2\n lw %2, %3\n fence\n csrr %1, mcycle\n" \
                 " slti x0, x0, 3" : "=&r"(roi_c1), "=&r"(roi_c2), "=&r"(d_) : "m"(roi_drain) : "memory"); \
    asm volatile("sltiu x0, %0, %2\n sltiu x0, %1, %3"                                    \
                 :: "r"(roi_c1 - roi_c0), "r"(roi_c2 - roi_c0), "i"(id), "i"((id) + 1024)); \
  } while (0)

// splitmix-style word pattern: every byte lane differs, so byte misplacement is visible
static inline uint64_t pat64(uint64_t i) {
  uint64_t z = (i + 1) * 0x9E3779B97F4A7C15ull;
  return z ^ (z >> 29);
}
static inline void cold_pat(uint64_t *p, int words, uint64_t seed) {
  for (int i = 0; i < words; i++) p[i] = pat64(seed + i);
}
static inline void cold_fill(uint64_t *p, int words, uint64_t v) {
  for (int i = 0; i < words; i++) p[i] = v;
}
static inline void cold_touch(volatile uint64_t *p, int words) {
  for (int i = 0; i < words; i += 8) p[i] = p[i];
}
// Report the first failing check as tohost = id
#define CHECK(cond, id) do { if (!(cond)) return (id); } while (0)
