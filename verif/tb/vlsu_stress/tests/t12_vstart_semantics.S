// Scenario 12: Non-Zero vstart Resume, Bounds, Illegal Preservation, Mask & Whole-Reg Semantics
//   12A: Prestart preservation (vstart=3, vl=8, tu, mu) across vle32, vse32, vlse32, vluxei32, vadd.vv
//        Elems 0..2 MUST issue ZERO memory accesses (invalid OOB addresses on strided/indexed elems 0..2),
//        elems 0..2 remain undisturbed, elems 3..7 execute normally, vstart resets to 0.
//   12B: vstart >= vl safety (vstart=vl and vstart=vl+4 under ta, ma) -> 0 mem txns, 0 VRF bits altered, vstart->0.
//   12C: ILLEGAL_INSTR preserves vstart (vstart=3 + illegal vle32.v v0,(a0),v0.t -> reject, vstart stays 3).
//   12D: vlm.v / vsm.v with byte-unit vstart=1; vl1re32.v whole-register with vstart=2 & vl=0.

  .section .text
  .globl _start
_start:
  li       a0, 0x80010040         // Buf A (256 B) - source data
  li       a1, 0x80010180         // Buf B (256 B) - load source
  li       a2, 0x800102C0         // Buf C (256 B) - store target
  li       a3, 0x80010400         // Buf D (512 B) - mask/whole-reg target
  li       a4, 0x80010640         // Buf E (256 B) - index vector scratchpad

  // Invalid OOB base for strided elems 0..2 (base + 0..2*0x100 < 0x80010000; elem 3..7 valid!)
  li       s0, 0x8000FD80         // i=0:FD80(OOB), i=1:FE80(OOB), i=2:FF80(OOB), i=3:80010080(valid!)..i=7:80010480
  li       s1, 0x100              // stride = 256 B

  // Completely invalid address for vstart >= vl and indexed prestart elements 0..2
  li       s11, 0xDEAD
  slli     s11, s11, 20
  li       t2, 0xBEEF0
  or       s11, s11, t2
  slli     s11, s11, 4

  // Build indexed offset vector v10 in Buf E:
  //   elems 0..2 = 0x50000000 (OOB if accessed!)
  //   elems 3..7 = [0, 4, 8, 12, 16] (valid offsets inside Buf B!)
  vsetivli t0, 1, e32, m1, tu, ma
  addi     t6, a4, 0
  li       t1, 0x50000000
  vmv.s.x  v10, t1
  vse32.v  v10, (t6)
  addi     t6, t6, 4
  vse32.v  v10, (t6)
  addi     t6, t6, 4
  vse32.v  v10, (t6)
  addi     t6, t6, 4
  li       t1, 0
  vmv.s.x  v10, t1
  vse32.v  v10, (t6)
  addi     t6, t6, 4
  li       t1, 4
  vmv.s.x  v10, t1
  vse32.v  v10, (t6)
  addi     t6, t6, 4
  li       t1, 8
  vmv.s.x  v10, t1
  vse32.v  v10, (t6)
  addi     t6, t6, 4
  li       t1, 12
  vmv.s.x  v10, t1
  vse32.v  v10, (t6)
  addi     t6, t6, 4
  li       t1, 16
  vmv.s.x  v10, t1
  vse32.v  v10, (t6)

  // Baseline setup: vl = 8, e32, m1, tu, mu
  vsetivli t0, 8, e32, m1, tu, mu
  vle32.v  v10, (a4)              // index vector (elems 0..2 invalid, 3..7 valid)
  vle32.v  v1, (a0)               // source data
  li       t3, 0x11111111
  vmv.v.x  v2, t3
  li       t3, 0x22222222
  vmv.v.x  v3, t3
  li       t3, 0x33333333
  vmv.v.x  v4, t3
  li       t3, 0x44444444
  vmv.v.x  v5, t3

  // =========================================================================
  // 12A: Prestart preservation (vstart=3, vl=8, tu, mu)
  // =========================================================================
  csrwi    vstart, 3
  vle32.v  v2, (a1)               // elems 0..2 stay 0x11111111, elems 3..7 loaded, vstart->0
  csrr     t4, vstart             // MUST read 0

  csrwi    vstart, 3
  vse32.v  v1, (a2)               // Buf C elems 0..2 undisturbed, elems 3..7 written, vstart->0

  csrwi    vstart, 3
  vlse32.v v3, (s0), s1           // elems 0..2 OOB (MUST NOT access!), elems 3..7 valid, vstart->0

  csrwi    vstart, 3
  vluxei32.v v4, (a1), v10        // elems 0..2 OOB offset (MUST NOT access!), elems 3..7 valid, vstart->0

  csrwi    vstart, 3
  vadd.vv  v5, v1, v2             // elems 0..2 stay 0x44444444, elems 3..7 updated, vstart->0

  // =========================================================================
  // 12B: vstart >= vl safety under ta, ma (vstart=vl and vstart=vl+4)
  // =========================================================================
  vsetivli t0, 8, e32, m1, ta, ma
  csrwi    vstart, 8              // vstart == vl
  vle32.v  v5, (s11)              // MUST issue 0 mem txns, 0 VRF bits altered, vstart->0
  csrwi    vstart, 12             // vstart == vl + 4
  vse32.v  v5, (s11)              // MUST issue 0 mem txns, vstart->0
  csrwi    vstart, 12
  vadd.vv  v5, v1, v2             // MUST alter 0 VRF bits, vstart->0

  // =========================================================================
  // 12C: ILLEGAL_INSTR preserves vstart unchanged
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, mu
  csrwi    vstart, 3
  vle32.v  v0, (a0), v0.t         // ILLEGAL (RVV 1.0 Sec 5.3) -> reject, vstart MUST stay 3!
  csrr     t5, vstart             // MUST read 3!
  csrwi    vstart, 0              // clean reset to 0

  // =========================================================================
  // 12D: vlm.v / vsm.v (byte-unit vstart=1) and vl1re32.v (vstart=2, vl=0)
  // =========================================================================
  vsetivli t0, 16, e8, m1, tu, mu // mask evl = ceil(16/8) = 2 bytes
  li       t3, 0x5A
  vmv.v.x  v7, t3
  csrwi    vstart, 1
  vlm.v    v7, (a0)               // byte 0 stays 0x5A, byte 1 loaded, vstart->0
  csrwi    vstart, 1
  vsm.v    v7, (a3)               // Buf D byte 0 untouched, byte 1 written, vstart->0

  // Whole-register vl1re32.v with vl=0 and vstart=2 (ignores vl=0, respects vstart=2!)
  vsetivli t0, 16, e32, m1, tu, mu
  li       t3, 0x6B6B6B6B
  vmv.v.x  v8, t3                 // seed v8 with sentinel before setting vl=0
  vsetivli t0, 0, e32, m1, tu, mu // vl = 0!
  csrwi    vstart, 2
  vl1re32.v v8, (a0)              // elems 0..1 stay 0x6B6B6B6B, elems 2..15 loaded, vstart->0

  ecall
