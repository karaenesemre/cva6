// Scenario 4: WAW (Write-After-Write) Race
// - Issue a slow, negative, odd-strided load (stride=-5, vlse32 v16, ...) immediately
//   followed (ZERO gap) by a fast vmv.v.i targeting the EXACT same destination register v16.
// - Verify late-returning load data does NOT overwrite the vmv.v.i result.
// - Also tests:
//   * Unaligned stride=-5 -> immediate vmv.v.i -> immediate vse32
//   * Partial-vl (tu) WAW race: vl=16 vlse32 v18 -> vsetivli vl=5, tu -> vmv.v.i v18
//   * LMUL=2 vlse32 v20 -> immediate LMUL=2 vmv.v.i v20
//   * LMUL=2 vlse32 v24 -> vsetvli m1 -> immediate sub-register WAW vmv.v.i v25

  .section .text
  .globl _start
_start:
  // Buf D = 0x80010400..0x800105FF (512 B).
  // For vl=16, stride=-5: addresses span base..base-75 (+3 bytes). Safe from 0x800104F0!
  // For vl=32, stride=-5: addresses span base..base-155 (+3 bytes). Safe from 0x800105E0!
  li       s0, 0x800104F0         // high address in Buf D (aligned)
  addi     s1, s0, 3              // high address in Buf D (unaligned +3)
  li       s2, 0x800105E0         // high address in Buf D for LMUL=2 (vl=32, stride=-5)
  addi     s3, s2, 1              // unaligned high address in Buf D for LMUL=2
  li       s4, -5                 // negative odd stride = -5
  li       s5, 0x800102C0         // Buf C (destination for storebacks)
  addi     s6, s5, 64             // Buf C + 64
  addi     s7, s5, 128            // Buf C + 128

  // --- Case 4A: Exact mandatory WAW race on v16 (vlse32 stride=-5 -> vmv.v.i v16) ---
  vsetvli  t0, x0, e32, m1, tu, ma   // vl=16
  vlse32.v v16, (s0), s4             // slow negative odd-strided load into v16
  vmv.v.i  v16, 13                   // immediate fast WAW into v16 (ZERO gap!)

  // --- Case 4B: Unaligned negative odd-strided load -> vmv.v.i -> immediate vse32 ---
  vlse32.v v17, (s1), s4             // unaligned stride=-5 into v17
  vmv.v.i  v17, -7                   // immediate fast WAW into v17
  vse32.v  v17, (s5)                 // store v17 to Buf C + 0 (must see all -7, never load data!)

  // --- Case 4C: Partial-vl (tu) WAW race on v18 ---
  // Elements 0..4 MUST get 11 from vmv.v.i; elements 5..15 MUST retain vlse32 data!
  vlse32.v v18, (s0), s4             // slow stride=-5 load into v18[0..15]
  vsetivli t1, 5, e32, m1, tu, ma    // switch to vl=5, tu while vlse32 is in flight!
  vmv.v.i  v18, 11                   // fast WAW on v18[0..4] ONLY!
  vsetvli  t0, x0, e32, m1, tu, ma   // restore vl=16
  vse32.v  v18, (s6)                 // store full v18 to Buf C + 64

  // --- Case 4D: LMUL=2 WAW race on v20..v21 ---
  vsetvli  t0, x0, e32, m2, tu, ma   // vl=32
  vlse32.v v20, (s2), s4             // slow LMUL=2 stride=-5 load into v20..v21
  vmv.v.i  v20, 9                    // immediate fast LMUL=2 WAW into v20..v21

  // --- Case 4E: LMUL=2 load into v24..v25 -> sub-register m1 WAW on v25 ONLY ---
  vlse32.v v24, (s3), s4             // slow unaligned LMUL=2 stride=-5 load into v24..v25
  vsetvli  t0, x0, e32, m1, tu, ma   // switch to LMUL=1 while v24..v25 load is in flight!
  vmv.v.i  v25, 5                    // fast WAW on v25 ONLY; v24 must retain vlse32 data!
  vse32.v  v25, (s7)                 // store v25 to Buf C + 128

  ecall
