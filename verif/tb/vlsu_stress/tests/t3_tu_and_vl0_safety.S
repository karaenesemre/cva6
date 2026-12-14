// Scenario 3: Tail-Undisturbed (tu) and vl=0 Safety
// - Pre-fill v4..v7 with known non-zero unique pattern (256 B).
// - Switch to tu mode with odd vl=3 and run an unaligned load (Buf B + 5).
// - Also test tu mode with odd vl=17 (crosses v4->v5 boundary) + unaligned load (Buf B + 3)
//   and tu mode VALU op (vl=5).
// - Restore full VLMAX and verify NOT A SINGLE BIT in tail elements was altered.
// - Switch to vl=0 and issue loads & stores (unit-stride & strided) to INVALID/UNALIGNED
//   addresses (0x000000DEADBEEF03 / 0x000000BAADCAFE05) and verify ZERO memory transactions
//   and ZERO exceptions.

  .section .text
  .globl _start
_start:
  li       s0, 0x80010040         // Buf A (256 B unique non-zero pre-fill pattern)
  li       s1, 0x80010185         // Buf B + 5 (unaligned, elem 0 crosses 8B boundary!)
  li       s2, 0x80010183         // Buf B + 3 (unaligned)
  li       s3, 0x800102C0         // Buf C (256 B dump of v4..v7 after restoring VLMAX)
  li       s4, 0x80010400         // Buf D (256 B dump of v8..v11 after vl=3 tu load)

  // Construct invalid, unmapped, unaligned 56-bit addresses for vl=0 safety test
  // s6 = 0x0000_00DE_ADBE_EF03
  li       s6, 0xDEAD
  slli     s6, s6, 20
  li       t2, 0xBEEF0
  or       s6, s6, t2
  slli     s6, s6, 4
  ori      s6, s6, 0x3

  // s7 = 0x0000_00BA_ADCA_FE05
  li       s7, 0xBAAD
  slli     s7, s7, 20
  li       t2, 0xCAFE0
  or       s7, s7, t2
  slli     s7, s7, 4
  ori      s7, s7, 0x5

  li       s8, -5                 // odd negative stride for vl=0 strided check

  // --- Part 3A-1: Pre-fill v8..v11 with unique non-zero pattern, then vl=3 tu unaligned load ---
  vsetvli  t0, x0, e32, m4, tu, ma   // vl=64 (full VLMAX)
  vle32.v  v8, (s0)                  // pre-fill all 256 B of v8..v11
  vsetivli t0, 3, e32, m4, tu, ma    // switch to tu mode, odd vl=3
  vle32.v  v8, (s1)                  // unaligned load from Buf B + 5 (elems 0..2 only!)
  vsetvli  t0, x0, e32, m4, tu, ma   // restore full VLMAX (vl=64)
  vse32.v  v8, (s4)                  // dump full v8..v11 to Buf D

  // --- Part 3A-2: Pre-fill v4..v7, vl=3 tu unaligned load, then vl=17 tu unaligned load
  //     (crossing v4->v5), then vl=5 tu VALU op, then restore full VLMAX ---
  vsetvli  t0, x0, e32, m4, tu, ma   // vl=64
  vle32.v  v4, (s0)                  // pre-fill all 256 B of v4..v7
  vsetivli t0, 3, e32, m4, tu, ma    // tu mode, odd vl=3
  vle32.v  v4, (s1)                  // unaligned load (Buf B + 5)
  vsetivli t0, 17, e32, m4, tu, ma   // tu mode, odd vl=17 (touches v4 + elem 0 of v5; v5[1..15], v6, v7 tail!)
  vle32.v  v4, (s2)                  // unaligned load (Buf B + 3)
  vsetivli t0, 5, e32, m4, tu, ma    // tu mode, odd vl=5
  vadd.vi  v4, v4, 7                 // VALU op must preserve elems 5..63 untouched!
  vsetvli  t0, x0, e32, m4, tu, ma   // restore full VLMAX (vl=64)
  vse32.v  v4, (s3)                  // dump full v4..v7 to Buf C

  // --- Part 3B: vl=0 Safety to Invalid / Unaligned Addresses ---
  vsetivli t0, 0, e32, m4, tu, ma    // vl = 0
  vle32.v  v4, (s6)                  // MUST generate ZERO memory txns & ZERO exceptions!
  vse32.v  v4, (s7)                  // MUST generate ZERO memory txns & ZERO exceptions!
  vlse32.v v4, (s6), s8              // strided load with vl=0 -> ZERO mem txns!
  vsse32.v v4, (s7), s8              // strided store with vl=0 -> ZERO mem txns!
  vmv.v.i  v4, 0                     // VALU with vl=0 -> v4..v7 MUST stay completely undisturbed!

  // Also test vl=0 with e8/m1, e16/m2, e64/m1
  vsetivli t0, 0, e8,  m1, tu, ma
  vle8.v   v4, (s6)
  vse8.v   v4, (s7)
  vsetivli t0, 0, e16, m2, tu, ma
  vle16.v  v4, (s6)
  vse16.v  v4, (s7)
  vsetivli t0, 0, e64, m1, tu, ma
  vle64.v  v4, (s6)
  vse64.v  v4, (s7)

  ecall
