// Scenario 6 (Bonus Deep Torture): Queue Saturation, Self-Overlapping Strides (-1/-2/-3/0),
// In-Flight vl=0, Mixed EEW!=SEW EMUL Overlap, Masked (v0.t) Unaligned + All-Zero Mask Safety,
// cl_order (vl=8, stride=-8) Unaligned+Masked, Indexed In-Place Gather, and Segmented Unaligned Aliasing.

  .section .text
  .globl _start
_start:
  li       a0, 0x80010040         // Buf A (256 B)
  li       a1, 0x80010180         // Buf B (256 B)
  li       a2, 0x800102C0         // Buf C (256 B)
  li       a3, 0x80010400         // Buf D (512 B)
  li       a4, 0x80010640         // Buf E (256 B)

  addi     s0, a1, 7              // Buf B + 7 (crosses 8B boundary on elem 0!)
  addi     s1, a2, 1              // Buf C + 1
  addi     s2, a2, 3              // Buf C + 3
  addi     s3, a3, 240            // Buf D + 240 (for negative self-overlapping strides)
  addi     s4, a3, 243            // Buf D + 243 (unaligned)
  addi     s5, a3, 400            // Buf D + 400 (for vl=8, stride=-8)
  addi     s6, a3, 405            // Buf D + 405 (unaligned, vl=8, stride=-8)
  li       s7, -1                 // self-overlapping stride -1
  li       s8, -3                 // self-overlapping stride -3
  li       s9, 0                  // stride 0 (16 waiters -> overflows 8-waiter CQ slot!)
  li       s10, -8                // triggers use_cl_order when vl=8!

  // Invalid unaligned address for in-flight vl=0 and all-zero v0.t mask safety
  li       s11, 0xDEAD
  slli     s11, s11, 20
  li       t2, 0xBEEF0
  or       s11, s11, t2
  slli     s11, s11, 4
  ori      s11, s11, 0x3

  // --- 6A: Self-overlapping stride=0 (>8 waiters on SAME 8B word -> dual CQ entries) + WAR/RAW ---
  vsetvli  t0, x0, e32, m1, tu, ma   // vl=16
  vlse32.v v1, (s0), s9              // 16 elems all cross Buf B+7 -> 2 CQ entries per word!
  vse32.v  v1, (s0)                  // WAR on BOTH CQ entries sharing the same word_addr!
  vlse32.v v2, (s0), s9              // RAW reading back newly written Buf B+7!
  vmacc.vv v2, v1, v1

  // --- 6B: Self-overlapping negative strides (-1, -3) store -> load -> VALU ---
  vsse32.v v2, (s3), s7              // stride=-1 (every consecutive element overlaps 3 bytes!)
  vlse32.v v3, (s3), s7              // RAW stride=-1 load
  vsse32.v v3, (s4), s8              // unaligned stride=-3 store (every elem overlaps 1 byte!)
  vlse32.v v4, (s4), s8              // RAW unaligned stride=-3 load
  vmacc.vv v4, v3, v2

  // --- 6C: vl=0 issued WHILE LMUL=4 load is STILL IN FLIGHT ---
  vsetvli  t0, x0, e32, m4, tu, ma   // vl=64
  vle32.v  v4, (a0)                  // long LMUL=4 load into v4..v7 (in flight!)
  vsetivli t1, 0, e32, m4, tu, ma    // switch to vl=0 IMMEDIATELY while v4..v7 is in flight!
  vle32.v  v4, (s11)                 // MUST NOT issue mem txn & MUST NOT disturb v4..v7!
  vse32.v  v4, (s11)                 // MUST NOT issue mem txn!
  vsetvli  t0, x0, e32, m4, tu, ma   // restore vl=64
  vmacc.vv v8, v4, v4                // must read completed v4..v7!

  // --- 6D: Mixed EEW != SEW (SEW=32, LMUL=2 -> vle64 EMUL=4 into v12..v15!) + sub-reg overlap on v15 ---
  vsetvli  t0, x0, e32, m2, tu, ma   // vl=32, SEW=32, LMUL=2
  vle64.v  v12, (a0)                 // EMUL=4 -> writes 256 B across v12..v15!
  vsetivli t1, 3, e32, m1, tu, ma    // switch to LMUL=1, vl=3 while EMUL=4 load is in flight!
  vle32.v  v15, (s0)                 // target ONLY v15 (top quarter of EMUL=4 group!)
  vmacc.vv v15, v15, v1              // zero-gap RMW on v15
  vse32.v  v15, (s1)                 // unaligned store to Buf C + 1

  // --- 6E: Masked (v0.t) unaligned loads/stores + v0 WAW/RAW/WAR + all-zero mask invalid addr ---
  vsetvli  t0, x0, e32, m1, tu, ma
  vlse32.v v0, (s3), s8              // slow negative odd-strided load into MASK register v0!
  vle32.v  v16, (s0), v0.t           // immediate RAW on v0 mask + unaligned load!
  vse32.v  v16, (s2), v0.t           // immediate masked unaligned store to Buf C + 3!
  vmv.v.i  v0, 0                     // immediate WAR on v0 -> clear mask to ALL ZEROS!
  vle32.v  v17, (s11), v0.t          // ALL elements masked off -> MUST NOT touch invalid addr s11!
  vse32.v  v17, (s11), v0.t          // ALL elements masked off -> MUST NOT touch invalid addr s11!

  // --- 6F: use_cl_order path (vl=8, stride=-8) unaligned + masked + RAW/WAR ---
  vsetivli t0, 8, e32, m1, tu, ma    // vl=8!
  vmv.v.i  v0, -11                 // non-trivial mask bits (0xF5 -> alternating active/inactive)
  vlse32.v v18, (s6), s10, v0.t      // unaligned + masked + vl=8 + stride=-8 (use_cl_order=1!)
  vsse32.v v18, (s6), s10, v0.t      // WAR on same unaligned words
  vlse32.v v19, (s6), s10            // unmasked vl=8 + stride=-8 (use_cl_order=1!)
  vadd.vv  v19, v19, v18

  // --- 6G: Full 8-entry scoreboard saturation (4 concurrent IQ loads + 4 concurrent SQ stores) ---
  vsetvli  t0, x0, e32, m1, tu, ma   // vl=16
  vle32.v  v20, (a0)                 // IQ 0
  vle32.v  v21, (s0)                 // IQ 1 (unaligned)
  vle32.v  v22, (s1)                 // IQ 2 (unaligned)
  vle32.v  v23, (s2)                 // IQ 3 (unaligned, overlaps IQ 2!)
  vse32.v  v20, (a4)                 // SQ 0
  vse32.v  v21, (s1)                 // SQ 1 (WAR with IQ 2 & IQ 3!)
  vse32.v  v22, (s2)                 // SQ 2 (WAW/WAR with SQ 1 & IQ 2/3!)
  vse32.v  v23, (s0)                 // SQ 3 (WAR with IQ 1!)
  vle32.v  v24, (s1)                 // RAW with SQ 1 & SQ 2!
  vmacc.vv v24, v20, v21

  // --- 6H: Indexed in-place gather (vd == vs2) + unaligned segmented load/store ---
  vsetivli t0, 8, e32, m1, tu, ma
  vmv.v.i  v25, 0
  vadd.vi  v25, v25, 5               // all indices = 5 (unaligned offset +5!)
  vluxei32.v v25, (a0), v25          // in-place gather vd == vs2!
  vlseg3e32.v v26, (s0)              // unaligned 3-field segmented load into v26,v27,v28
  vsseg3e32.v v26, (a4)              // segmented store into Buf E
  vlseg3e32.v v29, (a4)              // immediate RAW segmented load into v29,v30,v31

  ecall
