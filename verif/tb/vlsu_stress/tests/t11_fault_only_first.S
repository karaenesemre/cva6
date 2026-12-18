// Scenario 11: Fault-Only-First Memory Error Injection (vle32ff.v / vlseg2e32ff.v)
// Deterministic fault window in TB: FAULT_BASE = 0x80013800 .. 0x80013BFF (rsp.error = 1)
//   Case A: Elem 0 fault (vle32ff.v at FAULT_BASE) -> MUST trap (exc_valid==1), vl unchanged
//   Case B: Elem i>0 fault (vle32ff.v at FAULT_BASE-12) -> NO trap, vl=3, immediate vadd+vse32 uses vl=3
//   Case C: Masked-off elem fault (vle32ff.v v0.t at FAULT_BASE-12, vl=4, v0=0x7) -> NO trap, vl stays 4
//   Case D: Unaligned split-beat fault (vle32ff.v at FAULT_BASE-6) -> NO trap, vl=1, elem 1 untouched
//   Case E: Segmented FF (vlseg2e32ff.v):
//           E1: seg 0 fault at FAULT_BASE -> trap, vl unchanged
//           E2: seg 2 fault at FAULT_BASE-16 -> NO trap, vl=2
//           E3: seg 2 field 1 fault at FAULT_BASE-20 -> NO trap, vl=2, seg 2 field 0 NOT leaked!

  .section .text
  .globl _start
_start:
  li       a1, 0x80010180         // Buf B (256 B) - Case B & C store targets
  li       a2, 0x800102C0         // Buf C (256 B) - Case D store target
  li       a3, 0x80010400         // Buf D (512 B) - Case E store targets

  li       s0, 0x80013800         // FAULT_BASE
  addi     s1, s0, -12            // FAULT_BASE - 12 (elems 0..2 valid, elem 3 faults)
  addi     s2, s0, -6             // FAULT_BASE - 6  (elem 0 valid, elem 1 crosses boundary & faults)
  addi     s3, s0, -16            // FAULT_BASE - 16 (vlseg2e32ff seg 0..1 valid, seg 2 faults)
  addi     s4, s0, -20            // FAULT_BASE - 20 (vlseg2e32ff seg 2 field 0 valid, field 1 faults!)

  // =========================================================================
  // Case A: Elem 0 fault -> synchronous trap (exc_valid==1), vl unchanged (8)
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  li       t1, 0x11223344
  vmv.v.x  v1, t1
  vle32ff.v v1, (s0)              // Elem 0 faults -> exc_valid=1, vl=8, v1 untouched

  // =========================================================================
  // Case B: Elem 3 fault -> NO trap, vl truncates to 3, propagated to vadd+vse32
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  li       t1, 0x55667788
  vmv.v.x  v2, t1
  vle32ff.v v2, (s1)              // elems 0..2 valid, elem 3 faults -> vl becomes 3!
  vadd.vi  v2, v2, 1              // NO vsetvli! MUST operate with vl=3!
  vse32.v  v2, (a1)               // MUST store ONLY 3 elements (12 B) to Buf B!

  // =========================================================================
  // Case C: Masked-off elem 3 at FAULT_BASE (v0[3]=0) -> NO trap, vl stays 4
  // =========================================================================
  vsetivli t0, 4, e32, m1, tu, ma
  li       t2, 0x07               // active: elems 0, 1, 2; masked off: elem 3!
  vmv.v.x  v0, t2
  li       t1, 0x33445566
  vmv.v.x  v3, t1
  vle32ff.v v3, (s1), v0.t        // elem 3 is masked off -> NO fault, NO truncation (vl stays 4!)
  addi     s5, a1, 64
  vse32.v  v3, (s5)               // MUST store 4 elements (16 B) to Buf B + 64!

  // =========================================================================
  // Case D: Unaligned split-beat fault at FAULT_BASE - 6 -> NO trap, vl = 1
  // =========================================================================
  vsetivli t0, 4, e32, m1, tu, ma
  li       t1, 0x778899AA
  vmv.v.x  v4, t1
  vle32ff.v v4, (s2)              // elem 0 valid (-6..-3), elem 1 splits (-2..+1) -> faults, vl=1!
  vse32.v  v4, (a2)               // MUST store ONLY 1 element (4 B) to Buf C!

  // =========================================================================
  // Case E: Segmented fault-only-first (vlseg2e32ff.v)
  // =========================================================================
  // E1: Segment 0 fault -> trap, vl unchanged (4), v6/v7 untouched
  vsetivli t0, 4, e32, m1, tu, ma
  li       t1, 0x22334455
  vmv.v.x  v6, t1
  vmv.v.x  v7, t1
  vlseg2e32ff.v v6, (s0)          // seg 0 faults -> exc_valid=1, vl stays 4

  // E2: Segment 2 fault (aligned at FAULT_BASE - 16) -> NO trap, vl = 2
  vsetivli t0, 4, e32, m1, tu, ma
  li       t1, 0x44556677
  vmv.v.x  v8, t1
  vmv.v.x  v9, t1
  vlseg2e32ff.v v8, (s3)          // seg 0 & 1 valid, seg 2 faults -> vl becomes 2!
  vsseg2e32.v v8, (a3)            // MUST store ONLY 2 segments (16 B) to Buf D!

  // E3: Segment 2 field 1 fault (FAULT_BASE - 20) -> atomic rollback of field 0, vl = 2
  vsetivli t0, 4, e32, m1, tu, ma
  li       t1, 0x66778899
  vmv.v.x  v10, t1
  vmv.v.x  v11, t1
  vlseg2e32ff.v v10, (s4)         // seg 2 field 0 valid (-4), field 1 faults -> vl=2, v10[2] stays 0x66778899!
  addi     s6, a3, 64
  vsseg2e32.v v10, (s6)           // MUST store ONLY 2 segments (16 B) to Buf D + 64!

  ecall
