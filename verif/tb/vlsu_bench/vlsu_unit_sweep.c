// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Unit-stride throughput: 4 KiB read + 4 KiB write, LMUL=2, 16 double-buffered pairs, cold.
// The byte offset applies to both the source and destination base.
#include "bench.h"

enum {
  unit_e8 = 1, unit_e16 = 2, unit_e32 = 3, unit_e64 = 4,
  unit_e32_off1 = 11, unit_e32_off2 = 12, unit_e32_off3 = 13, unit_e32_off4 = 14,
  unit_e8_off1 = 21, unit_e8_off2 = 22, unit_e8_off3 = 23, unit_e8_off4 = 24,
  mask_e32_100 = 31, mask_e32_50 = 32, mask_e32_12 = 33, mask_e32_0 = 34,
};
#define BYTES 4096
#define WORDS (BYTES / 8)
#define GUARD 0x5AA55AA55AA55AA5ull

static uint64_t src[WORDS + 8] ALIGNED64, dst[WORDS + 8] ALIGNED64;
static uint8_t  vmask[64] ALIGNED64;

#define KERNEL(name, eew, vm)                                                             \
  static NOINLINE void name(const uint8_t *s, uint8_t *d, long pairs) {                   \
    asm volatile(".balign 64\n"                                                           \
                 "1: vle" #eew ".v v8, (%0)" vm "\n addi %0, %0, 128\n"                   \
                 "vle" #eew ".v v12, (%0)" vm "\n addi %0, %0, 128\n"                     \
                 "vse" #eew ".v v8, (%1)" vm "\n addi %1, %1, 128\n"                      \
                 "vse" #eew ".v v12, (%1)" vm "\n addi %1, %1, 128\n"                     \
                 "addi %2, %2, -1\n bnez %2, 1b"                                          \
                 : "+r"(s), "+r"(d), "+r"(pairs) :: VCLOB);                               \
  }
KERNEL(k_e8, 8, "")
KERNEL(k_e16, 16, "")
KERNEL(k_e32, 32, "")
KERNEL(k_e64, 64, "")
KERNEL(k_e32m, 32, ", v0.t")

// off: byte offset; m: per-byte select pattern of each 64-bit word pair (0xFF.. = all written)
static int check(int off, uint8_t mask) {
  for (int w = 0; w <= WORDS; w++) {
    uint64_t sel = ~0ull;                             // bytes that must have been written
    if (w == 0) sel <<= 8 * off;
    if (w == WORDS) sel = off ? ~(~0ull << (8 * off)) : 0;
    if (mask != 0xFF) {                               // masked runs use off == 0
      int e = (2 * w) & 7;
      sel &= ((mask >> e) & 1 ? 0xFFFFFFFFull : 0) | ((mask >> (e + 1)) & 1 ? 0xFFFFFFFFull << 32 : 0);
    }
    if (dst[w] != ((src[w] & sel) | (GUARD & ~sel))) return 0;
  }
  return 1;
}

#define RUN(id, kernel, eew, off, mask)                                                   \
  do {                                                                                    \
    long vl_;                                                                             \
    cold_fill((uint64_t *)vmask, 8, 0x0101010101010101ull * (mask));                      \
    asm volatile("vsetvli %0, %2, e8, m1, ta, ma\n vle8.v v0, (%1)\n"                     \
                 "vsetvli %0, x0, e" #eew ", m2, ta, ma"                                  \
                 : "=&r"(vl_) : "r"(vmask), "r"(64L) : "v0", "memory");                   \
    kernel((uint8_t *)src, (uint8_t *)dst, 1); /* warm the I-cache only */                \
    cold_pat(src, WORDS + 8, (id) * 1000);                                                \
    cold_fill(dst, WORDS + 8, GUARD);                                                     \
    ROI_BEGIN();                                                                          \
    kernel((uint8_t *)src + (off), (uint8_t *)dst + (off), 16);                           \
    ROI_END(id);                                                                          \
    CHECK(check(off, mask), id);                                                          \
  } while (0)

int main(void) {
  RUN(unit_e8,  k_e8,  8,  0, 0xFF);
  RUN(unit_e16, k_e16, 16, 0, 0xFF);
  RUN(unit_e32, k_e32, 32, 0, 0xFF);
  RUN(unit_e64, k_e64, 64, 0, 0xFF);
  RUN(unit_e32_off1, k_e32, 32, 1, 0xFF);
  RUN(unit_e32_off2, k_e32, 32, 2, 0xFF);
  RUN(unit_e32_off3, k_e32, 32, 3, 0xFF);
  RUN(unit_e32_off4, k_e32, 32, 4, 0xFF);
  RUN(unit_e8_off1, k_e8, 8, 1, 0xFF);
  RUN(unit_e8_off2, k_e8, 8, 2, 0xFF);
  RUN(unit_e8_off3, k_e8, 8, 3, 0xFF);
  RUN(unit_e8_off4, k_e8, 8, 4, 0xFF);
  RUN(mask_e32_100, k_e32m, 32, 0, 0xFF);
  RUN(mask_e32_50,  k_e32m, 32, 0, 0xAA);
  RUN(mask_e32_12,  k_e32m, 32, 0, 0x01);
  RUN(mask_e32_0,   k_e32m, 32, 0, 0x00);
  return 0;
}
