// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Irregular and strided stores, N = 512 elements, cold.
#include "bench.h"

enum {
  scatter_clustered_512 = 301, scatter_sparse_512 = 302,
  vsse8_s2 = 311, vsse8_s3 = 312, vsse8_s8 = 313,
  vsse16_s4 = 321, vsse16_s8 = 322, vsse16_s64 = 323,
};
#define N 512
#define FILL 0x7E7E7E7E7E7E7E7Eull
static uint64_t dst[4096 + 8] ALIGNED64;  // 32 KiB for vsse16 stride 64
static uint64_t data[N / 2] ALIGNED64;
static uint32_t idx[N] ALIGNED64;

static NOINLINE void k_scatter(const void *d, const void *ix, void *b, long n) {
  asm volatile(".balign 64\n"
               "1: vle32.v v8, (%1)\n vle32.v v12, (%0)\n vsuxei32.v v12, (%2), v8\n"
               "addi %0, %0, 128\n addi %1, %1, 128\n addi %3, %3, -1\n bnez %3, 1b"
               : "+r"(d), "+r"(ix), "+r"(b), "+r"(n) :: VCLOB);
}
#define KSTRIDE(name, eew)                                                                \
  static NOINLINE void name(const void *d, void *b, long stride, long step, long n) {     \
    asm volatile(".balign 64\n"                                                           \
                 "1: vle" #eew ".v v8, (%0)\n vsse" #eew ".v v8, (%1), %3\n"              \
                 "addi %0, %0, 64\n add %1, %1, %4\n addi %2, %2, -1\n bnez %2, 1b"       \
                 : "+r"(d), "+r"(b), "+r"(n) : "r"(stride), "r"(step) : VCLOB);           \
  }
KSTRIDE(k_vsse8, 8)
KSTRIDE(k_vsse16, 16)

static int untouched(int words) {
  for (int i = 0; i < words; i++) if (dst[i] != FILL) return 0;
  return 1;
}

#define SCATTER(id, expr, words)                                                          \
  do {                                                                                    \
    asm volatile("vsetvli x0, %0, e32, m2, ta, ma" :: "r"(32L));                          \
    for (int i = 0; i < 32; i++) idx[i] = 4 * i;                                          \
    k_scatter(data, idx, dst, 1);                                                         \
    for (int i = 0; i < N; i++) idx[i] = (expr);                                          \
    cold_pat(data, N / 2, id);                                                            \
    cold_fill(dst, words, FILL);                                                          \
    ROI_BEGIN();                                                                          \
    k_scatter(data, idx, dst, N / 32);                                                    \
    ROI_END(id);                                                                          \
    for (int i = 0; i < N; i++) {  /* restore, so stray writes and duplicates also fail */ \
      uint32_t *p = (uint32_t *)((uint8_t *)dst + idx[i]);                                \
      CHECK(*p == ((uint32_t *)data)[i], id);                                             \
      *p = (uint32_t)FILL;                                                                \
    }                                                                                     \
    CHECK(untouched(words), id);                                                          \
  } while (0)

#define STRIDE(id, fn, type, sew, vl, stride)                                             \
  do {                                                                                    \
    const int words_ = N * (stride) / 8 + 1;                                              \
    asm volatile("vsetvli x0, %0, e" #sew ", m1, ta, ma" :: "r"((long)(vl)));             \
    fn(data, dst, stride, (long)(vl) * (stride), 1);                                      \
    cold_pat(data, N * (int)sizeof(type) / 8, id);                                        \
    cold_fill(dst, words_, FILL);                                                         \
    ROI_BEGIN();                                                                          \
    fn(data, dst, stride, (long)(vl) * (stride), N / (vl));                               \
    ROI_END(id);                                                                          \
    for (int i = 0; i < N; i++) {                                                         \
      type *p = (type *)((uint8_t *)dst + i * (stride));                                  \
      CHECK(*p == ((type *)data)[i], id);                                                 \
      *p = (type)FILL;                                                                    \
    }                                                                                     \
    CHECK(untouched(words_), id);                                                         \
  } while (0)

int main(void) {
  // clustered: 512 unique slots filling 32 lines, shuffled inside each line
  SCATTER(scatter_clustered_512, (uint32_t)((i / 16) * 64 + ((i * 5) % 16) * 4), 256);
  // sparse: 148 B apart, wrapping through 16 KiB
  SCATTER(scatter_sparse_512, (uint32_t)((i * 148) & 16383), 2048);
  STRIDE(vsse8_s2, k_vsse8, uint8_t, 8, 64, 2);
  STRIDE(vsse8_s3, k_vsse8, uint8_t, 8, 64, 3);
  STRIDE(vsse8_s8, k_vsse8, uint8_t, 8, 64, 8);
  STRIDE(vsse16_s4, k_vsse16, uint16_t, 16, 32, 4);
  STRIDE(vsse16_s8, k_vsse16, uint16_t, 16, 32, 8);
  STRIDE(vsse16_s64, k_vsse16, uint16_t, 16, 32, 64);
  return 0;
}
