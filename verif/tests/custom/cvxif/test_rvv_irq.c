// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Precise interrupts over vector code. Every vector instruction of the two loops changes the result if
// it executes twice, or executes although an older instruction took the interrupt:
//   - v3 and mem[] are accumulated (vadd.vv, vle/vse read-modify-write, vredsum, vmv.s.x)
//   - vl alternates between 8 and 4, so a vsetivli that leaks past an interrupt changes the next op
// Each loop runs without and with interrupts; both results must be bit-identical.
//
// level(): the timer interrupt stays pending until the handler clears it. Every instruction decoded
//          meanwhile carries the interrupt itself.
// pulse(): the interrupt is gone again when the vector instructions are decoded, but an older
//          instruction has already taken it and waits for a div at the ROB head. The vector
//          instructions carry no exception of their own: only the flush at commit can stop them.
//          The distance between the end of the pulse and the div is swept cycle by cycle. Dependent
//          multiplications space out the decoding, so that a pulse can end between two instructions
//          while the ROB still has room (ALU instructions and jumps cannot issue next to a div).
#include <stdint.h>
asm(".option arch, +v");
#define AL __attribute__((aligned(64)))
#define MTIME    (*(volatile uint64_t *)0x0200bff8)
#define MTIMECMP (*(volatile uint64_t *)0x02004000)
#define BIG  0x7123456789abcdefl
#define SLED 64

typedef struct { uint64_t acc[8], out[8], sum; } res_t;
static uint64_t src[8] AL, tmp[8] AL;
static res_t res[4] AL;
static volatile uint64_t scalar_mem AL, dummy;
static volatile uint64_t n_irq, bad_cause, rearm;  // rearm: ticks to the next interrupt, 0 = none

uintptr_t handle_trap(uintptr_t cause, uintptr_t epc, uintptr_t *regs) {
  if (cause != ((1ul << 63) | 7)) { bad_cause = cause; MTIMECMP = ~0ul; return epc + 4; }
  n_irq++;
  MTIMECMP = rearm ? MTIME + rearm + (n_irq * 7) % 23 : ~0ul;  // never in step with the loop
  return epc;
}

static void level(res_t *r) {
  uint64_t s = 0, t;
  asm volatile("vsetivli x0, 8, e64, m1, ta, ma\n vmv.v.i v3, 0\n" ::: "memory");
  for (uint64_t i = 0; i < 300; i++) {
    asm volatile(
        "sd      %[i], 0(%[sm])\n"          // scalar store ahead of the vector code
        "vsetivli x0, 8, e64, m1, ta, ma\n"
        "vle64.v v1, (%[src])\n"
        "div     %[t], %[big], %[i7]\n"     // holds the ROB head
        "vadd.vv v3, v3, v1\n"              // accumulate, vl = 8
        "vsetivli x0, 4, e64, m1, ta, ma\n"
        "vadd.vv v3, v3, v1\n"              // accumulate, vl = 4
        "vle64.v v4, (%[acc])\n"
        "vadd.vv v4, v4, v3\n"
        "ld      %[t], 0(%[sm])\n"
        "vse64.v v4, (%[acc])\n"            // memory read-modify-write
        "vsetivli x0, 8, e64, m1, ta, ma\n"
        "vmv.s.x v5, %[t]\n"
        "vredsum.vs v5, v1, v5\n"
        "vmv.x.s %[t], v5\n"                // scalar result of vector code
        "add     %[s], %[s], %[t]\n"
        "vse64.v v3, (%[tmp])\n"
        : [s] "+r"(s), [t] "=&r"(t)
        : [i] "r"(i), [i7] "r"(i | 7), [big] "r"(BIG), [sm] "r"(&scalar_mem), [src] "r"(src),
          [acc] "r"(r->acc), [tmp] "r"(tmp)
        : "memory");
  }
  asm volatile("vsetivli x0, 8, e64, m1, ta, ma\n vse64.v v3, (%0)\n fence\n" ::"r"(r->out) : "memory");
  r->sum = s;
}

static void pulse(res_t *r, volatile uint64_t *cmp) {
  uint64_t s = 0, t, u;
  asm volatile("vsetivli x0, 8, e64, m1, ta, ma\n vmv.v.i v3, 0\n vmv.v.i v6, 0\n vmv.v.i v7, 0\n" ::: "memory");
  for (uint64_t i = 0; i < 4 * SLED; i++) {
    asm volatile(
        "vsetivli x0, 8, e64, m1, ta, ma\n"
        "vle64.v v1, (%[src])\n"
        ".option push\n .option norvc\n"
        "lla     %[t], 1f\n"
        "sub     %[t], %[t], %[off]\n"
        "sd      x0, 0(%[cmp])\n"           // pulse on
        "sd      %[m1], 0(%[cmp])\n"        // pulse off
        "jr      %[t]\n"
        ".rept 64\n addi %[s], %[s], 1\n .endr\n"  // one cycle each
        "1:\n .option pop\n"
        "div     %[u], %[big], %[i7]\n"     // holds the ROB head
        "fmul.d  ft0, ft0, ft0\n"
        "fmul.d  ft0, ft0, ft0\n"           // each waits for the one before it
        "fmul.d  ft0, ft0, ft0\n"           // one of these takes the interrupt ...
        "fmul.d  ft0, ft0, ft0\n"
        "vle64.v v8, (%[acc])\n"            // ... and none of these may execute before the handler.
        "vle64.v v9, (%[src])\n"            // Several of them wait for their commit and are killed together.
        "vadd.vv v3, v3, v1\n"
        "vadd.vv v6, v6, v9\n"
        "vadd.vv v7, v7, v8\n"
        "vsetivli x0, 4, e64, m1, ta, ma\n"
        "vadd.vv v3, v3, v1\n"
        "vle64.v v4, (%[acc])\n"
        "vadd.vv v4, v4, v3\n"
        "vse64.v v4, (%[acc])\n"
        "add     %[s], %[s], %[u]\n"
        : [s] "+r"(s), [t] "=&r"(t), [u] "=&r"(u)
        : [off] "r"((i % SLED) * 4), [i7] "r"(i | 7), [big] "r"(BIG), [src] "r"(src), [acc] "r"(r->acc),
          [m1] "r"(~0ul), [cmp] "r"(cmp)
        : "memory", "ft0");
  }
  asm volatile("vsetivli x0, 8, e64, m1, ta, ma\n vadd.vv v3, v3, v6\n vadd.vv v3, v3, v7\n"
               "vse64.v v3, (%0)\n fence\n" ::"r"(r->out) : "memory");
  r->sum = s;
}

static int differ(const res_t *a, const res_t *b) {
  if (a->sum != b->sum) return 1;
  for (int i = 0; i < 8; i++) {
    if (a->out[i] != b->out[i]) return 2;
    if (a->acc[i] != b->acc[i]) return 3;
  }
  return 0;
}

int main(void) {
  int d;
  asm volatile("csrs mstatus, %0" ::"r"(1ul << 13));  // FS
  for (int i = 0; i < 8; i++) src[i] = 0x0101010101010101ul * (i + 1);
  uint64_t t0 = MTIME;
  level(&res[0]);
  uint64_t ticks = MTIME - t0;
  pulse(&res[2], &dummy);

  rearm = ticks / 80;  // a few iterations at any memory latency, so that the loop makes progress
  MTIMECMP = MTIME + 2;
  asm volatile("csrs mie, %0\n csrsi mstatus, 8" ::"r"(1ul << 7));
  level(&res[1]);
  asm volatile("csrci mstatus, 8");
  MTIMECMP = ~0ul;
  uint64_t n_level = n_irq;

  rearm = 0;
  asm volatile("fence\n csrsi mstatus, 8");
  pulse(&res[3], &MTIMECMP);
  asm volatile("csrci mstatus, 8");

  if (bad_cause) return 2;
  if (n_level < 40 || n_irq - n_level < 40) return 3;  // the test must actually be interrupted
  if ((d = differ(&res[0], &res[1]))) return 10 + d;
  if ((d = differ(&res[2], &res[3]))) return 20 + d;
  return 0;
}
