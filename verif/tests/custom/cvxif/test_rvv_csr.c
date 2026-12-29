// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Vector CSRs are owned by the coprocessor: vstart (read/write), vl, vtype, vlenb (read-only).
// Unsupported vector CSRs and writes to read-only ones raise an illegal-instruction exception.
#include <stdint.h>
asm(".option arch, +v");
#define AL __attribute__((aligned(64)))
#define RD(csr) ({ uint64_t v_; asm volatile("csrr %0, " #csr : "=r"(v_)); v_; })
static uint64_t src[8] AL, dst[8] AL;
static volatile uint64_t n_ill, bad_cause;

uintptr_t handle_trap(uintptr_t cause, uintptr_t epc, uintptr_t *regs) {
  if (cause == 2) n_ill++; else bad_cause = cause;
  return epc + 4;
}
#define CHECK(c) do { chk++; if (!(c)) return chk; } while (0)

int main(void) {
  int chk = 0;
  uint64_t t;
  for (int i = 0; i < 8; i++) { src[i] = 0x1111111111111111ul * (i + 1); dst[i] = 0; }
  CHECK(RD(vlenb) == 64);                                   // 1
  asm volatile("vsetivli %0, 5, e64, m1, ta, ma" : "=r"(t));
  CHECK(t == 5 && RD(vl) == 5);                             // 2
  CHECK(RD(vtype) == 0xd8);                                 // 3  ta, ma, e64, m1
  asm volatile("vsetvli %0, x0, e8, m2, tu, mu" : "=r"(t));
  CHECK(RD(vl) == 128 && RD(vtype) == 0x01);                // 4
  // read-after-write of every access form
  asm volatile("csrw vstart, %0" ::"r"(3ul));
  CHECK(RD(vstart) == 3);                                   // 5
  CHECK(RD(vl) == 128 && RD(vstart) == 3);                  // 6  reading vl keeps vstart
  asm volatile("csrrsi %0, vstart, 4" : "=r"(t));
  CHECK(t == 3 && RD(vstart) == 7);                         // 7
  asm volatile("csrrci %0, vstart, 1" : "=r"(t));
  CHECK(t == 7 && RD(vstart) == 6);                         // 8
  asm volatile("csrrwi %0, vstart, 2" : "=r"(t));
  CHECK(t == 6 && RD(vstart) == 2);                         // 9
  asm volatile("csrrs %0, vstart, %1" : "=r"(t) : "r"(8ul));
  CHECK(t == 2 && RD(vstart) == 10);                        // 10
  asm volatile("csrrc %0, vstart, %1" : "=r"(t) : "r"(2ul));
  CHECK(t == 10 && RD(vstart) == 8);                        // 11
  // vset* clears vstart; a store starts at vstart and clears it
  asm volatile("vsetivli x0, 8, e64, m1, ta, ma");
  CHECK(RD(vstart) == 0);                                   // 12
  asm volatile("vle64.v v1, (%0)\n csrwi vstart, 3\n vse64.v v1, (%1)" ::"r"(src), "r"(dst) : "memory");
  CHECK(RD(vstart) == 0);                                   // 13
  for (int i = 0; i < 8; i++) CHECK(dst[i] == (i < 3 ? 0 : src[i]));  // 14..21
  // illegal accesses
  CHECK(n_ill == 0 && bad_cause == 0);                      // 22
  asm volatile("csrw 0xc20, x0");
  CHECK(n_ill == 1);                                        // 23
  asm volatile("csrsi 0xc21, 1");
  CHECK(n_ill == 2);                                        // 24
  asm volatile("csrr x0, vxsat"); asm volatile("csrr x0, vxrm"); asm volatile("csrr x0, vcsr");
  CHECK(n_ill == 5 && bad_cause == 0);                      // 25
  CHECK(RD(vl) == 8 && RD(vtype) == 0xd8);                  // 26
  // a value written in front of a trap survives it, one written behind the trap is never visible
  asm volatile("csrwi vstart, 5\n .insn r 0x57, 0, 0x7f, x0, x0, x0\n csrr %0, vstart\n csrwi vstart, 0" : "=r"(t));
  CHECK(n_ill == 6 && t == 5);                              // 27
  // vtype with vill
  asm volatile("vsetvli x0, x0, e64, mf8, ta, ma");
  CHECK(RD(vtype) == 1ul << 63 && RD(vl) == 0);             // 28
  return 0;
}
