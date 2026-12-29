// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// A rejected vector instruction reports its illegal-instruction exception on the write-back port that
// also carries coprocessor results. If the result of an older vector instruction arrives in the same
// cycle it must wait, not get lost: a lost result leaves the older instruction at the ROB head forever
// (the test then times out). The distance between the two is swept for results of the vector ALU, of
// loads, of stores and of vmv.x.s.
#include <stdint.h>
asm(".option arch, +v");
#define AL __attribute__((aligned(64)))
#define DIST 32
static uint64_t src[8] AL, dst[8] AL;
static volatile uint64_t n_ill, bad_cause;

uintptr_t handle_trap(uintptr_t cause, uintptr_t epc, uintptr_t *regs) {
  if (cause == 2) n_ill++; else bad_cause = cause;
  return epc + 4;
}

// older instruction, d single-cycle instructions, rejected instruction (reserved funct6)
#define PROBE(older, d, x)                                                                          \
  asm volatile(".option push\n .option norvc\n lla t0, 1f\n sub t0, t0, %[off]\n"                   \
               older "\n jr t0\n .rept 32\n addi t1, t1, 1\n .endr\n"                               \
               "1: .insn r 0x57, 0, 0x7f, x0, x0, x0\n .option pop\n"                               \
               : [x] "+r"(x) : [off] "r"((d) * 4ul), [src] "r"(src), [dst] "r"(dst)                 \
               : "t0", "t1", "memory")

// The same without a jump in between, for results that come after a few cycles. The nops in front let
// the instruction queue fill up, so that the two are issued back to back.
#define NEAR(older, k)                                                                              \
  asm volatile(".balign 64\n .rept 12\n nop\n .endr\n" older                                       \
               "\n .rept " #k "\n nop\n .endr\n .insn r 0x57, 0, 0x7f, x0, x0, x0\n"                \
               : [x] "+r"(x) : [src] "r"(src), [dst] "r"(dst) : "memory")
#define NEAR4(k)                                                                                    \
  NEAR("vadd.vv v2, v2, v1", k); NEAR("vle64.v v3, (%[src])", k);                                   \
  NEAR("vse64.v v1, (%[dst])", k); NEAR("vmv.x.s %[x], v1", k); near += 4

int main(void) {
  uint64_t x = 0, sum = 0, n = 0, near = 0;
  for (int i = 0; i < 8; i++) src[i] = i + 1;
  asm volatile("vsetivli x0, 8, e64, m1, ta, ma\n vle64.v v1, (%0)\n vmv.v.i v2, 0" ::"r"(src) : "memory");
  for (uint64_t d = 0; d < DIST; d++) {
    PROBE("vadd.vv v2, v2, v1", d, x);
    PROBE("vle64.v v3, (%[src])", d, x);
    PROBE("vse64.v v1, (%[dst])", d, x);
    PROBE("vmv.x.s %[x], v1", d, x);
    n += 4; sum += x;
    if (n_ill != n) return 2;
  }
  for (int i = 0; i < 3; i++) {  // the first pass misses the instruction cache
    NEAR4(0); NEAR4(1); NEAR4(2); NEAR4(3); NEAR4(4); NEAR4(5); NEAR4(6); NEAR4(7);
  }
  if (n_ill != n + near) return 2;
  asm volatile("vse64.v v2, (%0)\n fence" ::"r"(dst) : "memory");
  for (int i = 0; i < 8; i++) if (dst[i] != (DIST + near / 4) * src[i]) return 3;
  if (sum != DIST * src[0]) return 4;
  return bad_cause ? 5 : 0;
}
