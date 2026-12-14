// Scenario 8: Legal Zero-Gap v0 Mask RAW / WAR Stress Hazards
// Tests 100% legal RVV 1.0 zero-gap dependencies on the live v0 mask register:
//   1. Legal Mask WAR (Load -> VALU):
//      slow unaligned vle32.v v4,(a0),v0.t & negative odd-strided vlse32.v v8,(a1),s0,v0.t
//      followed immediately (ZERO gap) by fast vmv.v.i v0, 0.
//   2. Legal Mask WAR (Store -> VALU):
//      unaligned vse32.v v4,(a2),v0.t & strided vsse32.v v8,(a7),s0,v0.t
//      followed immediately (ZERO gap) by fast vmv.v.i v0, 0.
//   3. Legal Mask WAR (Load/Store -> Local 1-cycle vmv.s.x):
//      vle32.v v12,(a0),v0.t -> vmv.s.x v0, t0 (zeroes mask!)
//      vse32.v v12,(a3),v0.t -> vmv.s.x v0, t0 (zeroes mask!)
//   4. Legal Mask RAW (Load -> Masked Load/Store/VALU):
//      slow unaligned vle32.v v0,(a4) & negative odd-strided vlse32.v v0,(s2),s0
//      followed immediately (ZERO gap) by vle32.v/vse32.v/vadd.vv ..., v0.t.

  .section .text
  .globl _start
_start:
  // Pre-compute all addresses and scalars so zero scalar bubbles sit inside vector chains
  li       a0, 0x80010045         // Buf A + 5 (unaligned, crosses 8B boundary)
  li       a1, 0x800104F3         // Buf D + 243 (high unaligned for stride=-5)
  li       a2, 0x800102C1         // Buf C + 1 (unaligned store dst)
  li       a3, 0x80010303         // Buf C + 67 (unaligned store dst)
  li       a4, 0x80010183         // Buf B + 3 (unaligned mask source for RAW)
  li       a5, 0x80010085         // Buf A + 69 (unaligned masked load source)
  li       a6, 0x80010643         // Buf E + 3 (unaligned masked store dst)
  li       a7, 0x800105E5         // Buf D + 485 (high unaligned for vsse32 stride=-5)
  li       s0, -5                 // negative odd stride
  li       s1, 0x00005A3C         // non-trivial alternating mask pattern
  li       s2, 0x800104B1         // Buf D + 177 (high unaligned mask source for strided RAW)
  li       s3, 0x80010685         // Buf E + 69 (second masked store dst)
  li       s4, 0x0000A5C3         // second distinct non-trivial mask pattern
  li       t0, 0                  // zero mask for WAR vmv.s.x v0, t0
  li       t1, 0x00006996         // third distinct mask pattern for vmv.s.x

  // Pre-fill all destination/source vector registers with known non-zero data
  vsetvli  t2, x0, e32, m1, tu, ma   // vl=16
  vmv.v.i  v4, 7
  vmv.v.i  v8, -3
  vmv.v.i  v12, 11
  vmv.v.i  v16, -9
  vmv.v.i  v17, 13
  vmv.v.i  v20, 5
  vmv.v.i  v23, -6
  vle32.v  v21, (a0)
  vle32.v  v22, (a5)

  // =========================================================================
  // 1. Legal Mask WAR (Load -> VALU): slow masked load -> immediate vmv.v.i v0, 0
  // =========================================================================
  vmv.v.x  v0, s1
  vle32.v  v4, (a0), v0.t         // slow unaligned masked load reading live v0
  vmv.v.i  v0, 0                  // ZERO-GAP WAR: MUST stall until vle32 completes!

  vmv.v.x  v0, s4
  vlse32.v v8, (a1), s0, v0.t     // slow negative odd-strided masked load reading live v0
  vmv.v.i  v0, 0                  // ZERO-GAP WAR: MUST stall until vlse32 completes!

  // =========================================================================
  // 2. Legal Mask WAR (Store -> VALU): masked store -> immediate vmv.v.i v0, 0
  // =========================================================================
  vmv.v.x  v0, s1
  vse32.v  v4, (a2), v0.t         // unaligned masked store reading live v0
  vmv.v.i  v0, 0                  // ZERO-GAP WAR: MUST stall until vse32 completes!

  vmv.v.x  v0, s4
  vsse32.v v8, (a7), s0, v0.t     // negative odd-strided masked store reading live v0
  vmv.v.i  v0, 0                  // ZERO-GAP WAR: MUST stall until vsse32 completes!

  // =========================================================================
  // 3. Legal Mask WAR (Load/Store -> Local 1-cycle vmv.s.x v0, t0)
  // =========================================================================
  vmv.s.x  v0, s1                 // set mask in v0[31:0] via local sequencer path
  vle32.v  v12, (a0), v0.t        // slow unaligned masked load reading live v0
  vmv.s.x  v0, t0                 // ZERO-GAP WAR via local seq_wr: MUST stall on vreg_busy_read[0]!

  vmv.s.x  v0, t1                 // set new mask in v0[31:0]
  vse32.v  v12, (a3), v0.t        // unaligned masked store reading live v0
  vmv.s.x  v0, t0                 // ZERO-GAP WAR via local seq_wr: MUST stall on vreg_busy_read[0]!

  // =========================================================================
  // 4. Legal Mask RAW (Load -> Masked Load / Store / VALU) + chained WAR
  // =========================================================================
  // 4A: Slow unaligned vle32 into v0 -> immediate masked vle32, vse32, vadd.vv
  vmv.v.i  v0, 0                  // clear v0 so stale mask != loaded mask
  vle32.v  v0, (a4)               // slow unaligned load producing new v0 mask
  vle32.v  v16, (a5), v0.t        // ZERO-GAP RAW on v0
  vse32.v  v16, (a6), v0.t        // ZERO-GAP RAW on v0 & v16
  vadd.vv  v20, v21, v22, v0.t    // ZERO-GAP RAW on v0 (VALU)

  // 4B: Slow negative odd-strided vlse32 into v0 -> immediate masked vle32, vse32, vadd.vv -> vmv.s.x WAR
  vmv.v.i  v0, 0                  // clear v0 so stale mask != loaded mask
  vlse32.v v0, (s2), s0           // slow stride=-5 load producing new v0 mask
  vle32.v  v17, (a5), v0.t        // ZERO-GAP RAW on v0
  vse32.v  v17, (s3), v0.t        // ZERO-GAP RAW on v0 & v17
  vadd.vv  v23, v21, v22, v0.t    // ZERO-GAP RAW on v0 (VALU)
  vmv.s.x  v0, t0                 // ZERO-GAP WAR after masked VALU/store

  ecall
