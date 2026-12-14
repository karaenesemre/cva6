// Scenario 2: LMUL Sub-Register Overlap
// - Launch an LMUL=4 load into v4..v7 (256 B).
// - While still in flight, switch to LMUL=2 with odd vl=3 and target ONLY upper half (v6..v7)
//   with back-to-back vle32 -> vmacc.vv -> vse32 (zero bubbles).
// - Second wave: unaligned upper-half sub-register overlap + in-place vmacc.vv + store,
//   plus full LMUL=4 storeback of v4..v7 to verify every element (active & tail).

  .section .text
  .globl _start
_start:
  li       s0, 0x80010040         // Buf A (256 B source for LMUL=4 load)
  li       s1, 0x80010180         // Buf B (256 B source for LMUL=2 upper-half load)
  li       s2, 0x800102C0         // Buf C (256 B destination)
  addi     s3, s1, 1              // Buf B + 1 (unaligned upper-half load)
  li       s4, 0x80010400         // Buf D (512 B destination)
  addi     s5, s4, 3              // Buf D + 3 (unaligned destination)
  addi     s6, s4, 128            // Buf D + 128 (full LMUL=4 dump of v4..v7)
  li       s7, 0x80010640         // Buf E (256 B source for pre-filling v8..v15)

  // Pre-fill accumulator v8..v11 and multiplier v12..v15 with non-zero patterns
  vsetvli  t0, x0, e32, m4, tu, ma
  vle32.v  v8, (s7)
  vle32.v  v12, (s2)
  // Pre-fill v4..v7 and v16..v19 with distinct known non-zero values before overlap
  vmv.v.i  v4, 9
  vmv.v.i  v16, -5

  // --- Wave 2A: Exact mandatory LMUL=4 -> LMUL=2(vl=3) upper-half v6..v7 overlap ---
  vsetvli  t0, x0, e32, m4, tu, ma   // vl=64 (256 B into v4..v7)
  vle32.v  v4, (s0)                  // LMUL=4 load into v4..v7 (long, stays in flight!)
  vsetivli t1, 3, e32, m2, tu, ma    // switch to LMUL=2, odd vl=3 IMMEDIATELY
  vle32.v  v6, (s1)                  // target ONLY upper half v6..v7 (zero gap!)
  vmacc.vv v8, v6, v12               // back-to-back vmacc.vv reading v6..v7
  vse32.v  v8, (s2)                  // back-to-back vse32 to Buf C

  // --- Wave 2B: Unaligned LMUL=4 -> LMUL=2(vl=3) upper-half v18..v19 + in-place vmacc ---
  vsetvli  t0, x0, e32, m4, tu, ma
  vle32.v  v16, (s0)                 // LMUL=4 load into v16..v19 (stays in flight!)
  vsetivli t1, 3, e32, m2, tu, ma    // switch to LMUL=2, odd vl=3
  vle32.v  v18, (s3)                 // unaligned load (Buf B + 1) into upper half v18..v19
  vmacc.vv v18, v18, v12             // in-place vmacc.vv on v18..v19
  vse32.v  v18, (s5)                 // unaligned store (Buf D + 3)

  // --- Wave 2C: Lower-half v20..v21 overlap while LMUL=4 v20..v23 is in flight,
  //     plus LMUL=1 single-reg v23 overlap at tail of LMUL=4 group! ---
  vsetvli  t0, x0, e32, m4, tu, ma
  vle32.v  v20, (s0)                 // LMUL=4 load into v20..v23
  vsetivli t1, 5, e32, m1, tu, ma    // switch to LMUL=1, odd vl=5
  vle32.v  v23, (s3)                 // target ONLY v23 (top quarter of v20..v23!)
  vmacc.vv v23, v23, v12             // zero-gap vmacc.vv on v23
  vse32.v  v23, (s4)                 // store to Buf D + 0

  // Restore full LMUL=4 and store back full v4..v7 to verify every element (v4,v5,v6,v7)
  vsetvli  t0, x0, e32, m4, tu, ma
  vse32.v  v4, (s6)

  ecall
