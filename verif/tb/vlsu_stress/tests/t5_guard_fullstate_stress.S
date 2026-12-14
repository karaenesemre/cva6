// Scenario 5: Guard-Byte & Full-State Torture + Mixed-EEW / Negative-Stride / Phase 3A VALU
// - Exercises edge-hugging unaligned accesses right up to 64B pre/post guard boundaries.
// - Exercises negative odd-strided stores (vsse32, stride=-5) -> overlapping positive
//   odd-strided loads (vlse32, stride=+5) -> Phase 3A VALU chain -> overlapping stores.
// - Exercises WarpPool multi-IQ coalescing + WAR flush + mixed EEW (e8/e16/e32/e64).
// - Uses ONLY Phase 3A VALU subset: vadd, vsub, vmul, vmacc, vsrl, vsll, vand, vor, vmv.v.

  .section .text
  .globl _start
_start:
  li       a0, 0x80010040         // Buf A (256 B: 0x80010040..0x8001013F)
  li       a1, 0x80010180         // Buf B (256 B: 0x80010180..0x8001027F)
  li       a2, 0x800102C0         // Buf C (256 B: 0x800102C0..0x800103BF)
  li       a3, 0x80010400         // Buf D (512 B: 0x80010400..0x800105FF)
  li       a4, 0x80010640         // Buf E (256 B: 0x80010640..0x8001073F)

  addi     s0, a1, 192            // Buf B + 192 (exact last 64B before Guard 2 at +256!)
  addi     s1, a1, 191            // Buf B + 191 (unaligned, touches Buf B + 254, 1B from Guard 2!)
  addi     s2, a3, 240            // Buf D + 240 (for stride=-5 store/load)
  addi     s3, a3, 165            // Buf D + 165 (for stride=+5 load overlapping stride=-5 store!)
  li       s4, -5                 // negative odd stride
  li       s5, 5                  // positive odd stride
  li       s6, 3                  // shift/scalar operand
  li       s7, 0x0F0F0F0F         // mask scalar operand
  addi     s8, a2, 1              // Buf C + 1
  addi     s9, a2, 129            // Buf C + 129
  addi     s10, a4, 3             // Buf E + 3
  addi     s11, a4, 128           // Buf E + 128

  // --- Part 5A: Edge-hugging unaligned e8/e16/e32/e64 loads & stores near guard boundaries ---
  vsetvli  t0, x0, e8, m1, tu, ma
  vle8.v   v1, (a0)               // exact start of Buf A (right after Guard 0!)
  vadd.vi  v2, v1, 5
  vse8.v   v2, (s0)               // exact last 64B of Buf B (right before Guard 2!)

  vsetvli  t0, x0, e16, m1, tu, ma
  vle16.v  v3, (s1)               // unaligned e16 touching byte 254 of Buf B!
  vsll.vx  v4, v3, s6
  vsrl.vi  v5, v4, 2
  vse16.v  v5, (s8)               // unaligned store to Buf C + 1

  vsetvli  t0, x0, e64, m1, tu, ma
  vle64.v  v6, (s8)               // unaligned e64 reading back Buf C + 1 (RAW!)
  vmul.vx  v7, v6, s6
  vsub.vx  v8, v7, s6
  vse64.v  v8, (s11)              // exact last 128B half of Buf E (touches up to +191)

  // --- Part 5B: Negative odd-strided vsse32 -> overlapping positive odd-strided vlse32 (RAW) ---
  vsetvli  t0, x0, e32, m1, tu, ma
  vle32.v  v10, (a0)
  vle32.v  v11, (a1)
  vsse32.v v10, (s2), s4          // negative stride -5 store in Buf D (240 down to 165)
  vlse32.v v12, (s3), s5          // immediate positive stride +5 load over EXACT SAME BYTES!
  vmacc.vv v11, v12, v10          // zero-gap RMW using stride-reversed data!

  // --- Part 5C: Full Phase 3A VALU subset + WarpPool concurrent loads + WAR store ---
  vadd.vv  v13, v11, v12
  vadd.vx  v14, v13, s6
  vsub.vv  v15, v14, v10
  vmul.vv  v16, v15, v12
  vmacc.vx v16, s6, v11
  vand.vv  v17, v16, v10
  vand.vx  v18, v17, s7
  vor.vv   v19, v18, v12
  vor.vx   v20, v19, s6
  vsll.vi  v21, v20, 3
  vsrl.vx  v22, v21, s6
  vmv.v.v  v23, v22
  vmv.v.x  v24, s7
  vmv.v.i  v25, -12

  // Concurrent loads sharing cache lines (WarpPool CQ coalescing) -> immediate WAR store!
  vlse32.v v26, (s3), s5          // load 1 (stride +5)
  vlse32.v v27, (s2), s4          // load 2 (stride -5, overlaps SAME words as load 1!)
  vsse32.v v23, (s2), s4          // WAR store overwriting same words immediately!
  vlse32.v v28, (s3), s5          // RAW load reading back v23's bytes!
  vmacc.vv v28, v26, v27          // combines pre-WAR (v26, v27) with post-WAR (v28)!
  vse32.v  v28, (s10)             // unaligned store to Buf E + 3
  vse32.v  v16, (s9)              // unaligned store to Buf C + 129

  ecall
