// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Basic access patterns, e32/m2, cold: unit-stride copy (4 KiB + 4 KiB), strided load +
// strided store (512 elements each), and indexed gather (512 elements) + unit-stride store.
#include "bench.h"

enum {
  micro_unit = 401, micro_strided_8B = 411, micro_strided_64B = 412,
  micro_gather_clustered = 421, micro_gather_sparse = 422,
};
#define N 512
#define FILL 0x3C3C3C3C3C3C3C3Cull
static uint64_t src[4096] ALIGNED64, dst[4096] ALIGNED64;
static uint32_t idx[N] ALIGNED64;

static NOINLINE void k_unit(const void *s, void *d, long n) {
  asm volatile(".balign 64\n"
               "1: vle32.v v8, (%0)\n addi %0, %0, 128\n vle32.v v12, (%0)\n addi %0, %0, 128\n"
               "vse32.v v8, (%1)\n addi %1, %1, 128\n vse32.v v12, (%1)\n addi %1, %1, 128\n"
               "addi %2, %2, -1\n bnez %2, 1b"
               : "+r"(s), "+r"(d), "+r"(n) :: VCLOB);
}
static NOINLINE void k_strided(const void *s, void *d, long stride, long step, long n) {
  asm volatile(".balign 64\n"
               "1: vlse32.v v8, (%0), %3\n add %0, %0, %4\n vsse32.v v8, (%1), %3\n add %1, %1, %4\n"
               "addi %2, %2, -1\n bnez %2, 1b"
               : "+r"(s), "+r"(d), "+r"(n) : "r"(stride), "r"(step) : VCLOB);
}
static NOINLINE void k_gather(const void *s, const void *ix, void *d, long n) {
  asm volatile(".balign 64\n"
               "1: vle32.v v8, (%1)\n addi %1, %1, 128\n vluxei32.v v12, (%0), v8\n"
               "vse32.v v12, (%2)\n addi %2, %2, 128\n addi %3, %3, -1\n bnez %3, 1b"
               : "+r"(s), "+r"(ix), "+r"(d), "+r"(n) :: VCLOB);
}

#define STRIDED(id, stride)                                                               \
  do {                                                                                    \
    k_strided(src, dst, stride, 32 * (stride), 1);                                        \
    cold_pat(src, N * (stride) / 8, id);                                                  \
    cold_fill(dst, N * (stride) / 8, FILL);                                               \
    ROI_BEGIN();                                                                          \
    k_strided(src, dst, stride, 32 * (stride), N / 32);                                   \
    ROI_END(id);                                                                          \
    for (int i = 0; i < N * (stride) / 8; i++) {                                          \
      uint64_t e = (i % ((stride) / 8)) ? FILL : ((FILL >> 32) << 32) | (uint32_t)src[i]; \
      CHECK(dst[i] == e, id);                                                             \
    }                                                                                     \
  } while (0)

#define GATHER(id, expr, words)                                                           \
  do {                                                                                    \
    for (int i = 0; i < 32; i++) idx[i] = 4 * i;                                          \
    k_gather(src, idx, dst, 1);                                                           \
    for (int i = 0; i < N; i++) idx[i] = (expr);                                          \
    cold_pat(src, words, id);                                                             \
    cold_fill(dst, N / 2 + 8, FILL);                                                      \
    ROI_BEGIN();                                                                          \
    k_gather(src, idx, dst, N / 32);                                                      \
    ROI_END(id);                                                                          \
    for (int i = 0; i < N; i++)                                                           \
      CHECK(((uint32_t *)dst)[i] == *(uint32_t *)((uint8_t *)src + idx[i]), id);          \
    CHECK(dst[N / 2] == FILL, id);                                                        \
  } while (0)

int main(void) {
  asm volatile("vsetvli x0, %0, e32, m2, ta, ma" :: "r"(32L));
  k_unit(src, dst, 1);
  cold_pat(src, 512, micro_unit);
  cold_fill(dst, 520, FILL);
  ROI_BEGIN();
  k_unit(src, dst, 16);
  ROI_END(micro_unit);
  for (int i = 0; i < 520; i++) CHECK(dst[i] == (i < 512 ? src[i] : FILL), micro_unit);

  STRIDED(micro_strided_8B, 8);
  STRIDED(micro_strided_64B, 64);
  GATHER(micro_gather_clustered, (uint32_t)((i / 16) * 64 + ((i * 5) % 16) * 4), 256);
  GATHER(micro_gather_sparse, (uint32_t)((i * 148) & 16383), 2048);
  return 0;
}
