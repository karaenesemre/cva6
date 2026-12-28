// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Temporal reuse (8 passes over 8 / 16 KiB, e32/m2, loads only) and 64x zero-fence
// scalar <-> vector ping-pong on one line.
#include "bench.h"

enum {
  reuse_8K_x8 = 201, reuse_16K_x8 = 202,
  v2s_vl1 = 211, v2s_vl16 = 212, s2v_vl1 = 213, s2v_vl16 = 214,
};
static uint64_t buf[2048] ALIGNED64, out[32] ALIGNED64;
static uint32_t line[16] ALIGNED64;

static NOINLINE void k_reuse(const void *b, long pairs, long passes) {
  const void *p;
  long n;
  asm volatile(".balign 64\n"
               "2: mv %0, %3\n mv %1, %4\n"
               "1: vle32.v v8, (%0)\n addi %0, %0, 128\n vle32.v v12, (%0)\n addi %0, %0, 128\n"
               "addi %1, %1, -1\n bnez %1, 1b\n addi %2, %2, -1\n bnez %2, 2b"
               : "=&r"(p), "=&r"(n), "+r"(passes) : "r"(b), "r"(pairs) : VCLOB);
}
static NOINLINE uint64_t k_v2s(uint32_t *a, long n) {
  uint64_t sum = 0, t;
  asm volatile(".balign 64\n"
               "1: vmv.s.x v8, %0\n vse32.v v8, (%3)\n lwu %2, 0(%3)\n add %1, %1, %2\n"
               "addi %0, %0, -1\n bnez %0, 1b"
               : "+r"(n), "+r"(sum), "=&r"(t) : "r"(a) : VCLOB);
  return sum;
}
static NOINLINE uint64_t k_s2v(uint32_t *a, long n) {
  uint64_t sum = 0, t;
  asm volatile(".balign 64\n"
               "1: sw %0, 0(%3)\n vle32.v v8, (%3)\n vmv.x.s %2, v8\n add %1, %1, %2\n"
               "addi %0, %0, -1\n bnez %0, 1b"
               : "+r"(n), "+r"(sum), "=&r"(t) : "r"(a) : VCLOB);
  return sum;
}
static void set_vl(long vl) { asm volatile("vsetvli x0, %0, e32, m1, ta, ma" :: "r"(vl)); }

#define REUSE(id, bytes)                                                                  \
  do {                                                                                    \
    asm volatile("vsetvli x0, %0, e32, m2, ta, ma" :: "r"(32L));                          \
    k_reuse(buf, 1, 2);                                                                   \
    cold_pat(buf, (bytes) / 8, id);                                                       \
    ROI_BEGIN();                                                                          \
    k_reuse(buf, (bytes) / 256, 8);                                                       \
    ROI_END(id);                                                                          \
    /* the registers must hold the last 256 B of the final pass */                        \
    asm volatile("vse32.v v8, (%0)\n vse32.v v12, (%1)" :: "r"(out), "r"(out + 16) : "memory"); \
    for (int i = 0; i < 32; i++) CHECK(out[i] == pat64((id) + (bytes) / 8 - 32 + i), id); \
  } while (0)

#define PING(id, fn, vl)                                                                  \
  do {                                                                                    \
    set_vl(vl);                                                                           \
    asm volatile("vmv.v.i v8, 0" ::: "v8");                                               \
    fn(line, 2);                                                                          \
    for (int i = 0; i < 16; i++) line[i] = 0;                                             \
    ROI_BEGIN();                                                                          \
    uint64_t s_ = fn(line, 64);                                                           \
    ROI_END(id);                                                                          \
    CHECK(s_ == 64 * 65 / 2, id);  /* every iteration observed the other side's value */  \
  } while (0)

int main(void) {
  REUSE(reuse_8K_x8, 8192);
  REUSE(reuse_16K_x8, 16384);
  PING(v2s_vl1, k_v2s, 1);
  PING(v2s_vl16, k_v2s, 16);
  PING(s2v_vl1, k_s2v, 1);
  PING(s2v_vl16, k_s2v, 16);
  return 0;
}
