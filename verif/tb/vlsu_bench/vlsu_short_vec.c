// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Short-vector start-up cost: 64 iterations of vle32.v + vse32.v on fixed, distinct buffers.
#include "bench.h"

enum {
  short_vl1_m1 = 101, short_vl2_m1 = 102, short_vl4_m1 = 103, short_vl8_m1 = 104,
  short_vl16_m1 = 105, short_vl16_m4 = 106, short_vl32_m2 = 107, short_vl64_m4 = 108,
};
static uint64_t src[40] ALIGNED64, dst[40] ALIGNED64;

static NOINLINE void kernel(const void *s, void *d, long n) {
  asm volatile(".balign 64\n 1: vle32.v v8, (%0)\n vse32.v v8, (%1)\n addi %2, %2, -1\n bnez %2, 1b"
               : "+r"(s), "+r"(d), "+r"(n) :: VCLOB);
}
static int check(int vl) {
  uint32_t *s = (uint32_t *)src, *d = (uint32_t *)dst;
  for (int i = 0; i < 80; i++) if (d[i] != (i < vl ? s[i] : 0xA5A5A5A5u)) return 0;
  return 1;
}
#define RUN(id, vl, lmul)                                                                 \
  do {                                                                                    \
    long got_;                                                                            \
    asm volatile("vsetvli %0, %1, e32, " #lmul ", ta, ma" : "=r"(got_) : "r"((long)(vl))); \
    CHECK(got_ == (vl), id);                                                              \
    kernel(src, dst, 1);                                                                  \
    cold_pat(src, 40, id);                                                                \
    cold_fill(dst, 40, 0xA5A5A5A5A5A5A5A5ull);                                            \
    ROI_BEGIN();                                                                          \
    kernel(src, dst, 64);                                                                 \
    ROI_END(id);                                                                          \
    CHECK(check(vl), id);                                                                 \
  } while (0)

int main(void) {
  RUN(short_vl1_m1, 1, m1);
  RUN(short_vl2_m1, 2, m1);
  RUN(short_vl4_m1, 4, m1);
  RUN(short_vl8_m1, 8, m1);
  RUN(short_vl16_m1, 16, m1);
  RUN(short_vl16_m4, 16, m4);
  RUN(short_vl32_m2, 32, m2);
  RUN(short_vl64_m4, 64, m4);
  return 0;
}
