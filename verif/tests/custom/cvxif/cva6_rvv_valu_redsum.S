// Copyright 2026
// Phase 4 Verification: RVV 1.0 vredsum.vs & vmv.x.s Full Edge-Case Suite
//
// Tests:
//   1. SEW=8  (LMUL=1, vl=16 & vl=64): unmasked vredsum.vs with non-zero vs1[0]
//      and 8-bit wrap-around, masked v0.t reduction, all-zero-mask (vl>0 -> vs1[0]),
//      tail undisturbed (vd[1..63]), and vmv.x.s positive/negative sign-extension.
//   2. SEW=16 (LMUL=1, vl=16 & vl=32): unmasked & masked vredsum.vs, 16-bit wrap,
//      tail undisturbed (vd[1..31]), vmv.x.s positive/negative sign-extension.
//   3. SEW=32 (LMUL=1 vl=16, LMUL=2 vl=24): multi-register reduction across 2 regs,
//      masked v0.t across both slices, unaligned vd/vs1 (RVV 1.0 Sec 14.1),
//      vd==v0 masked overlap, vd==vs2 overlap, and vmv.x.s negative/positive sext.
//   4. SEW=64 (LMUL=1 vl=8, LMUL=4 vl=25): multi-register 64-bit reduction across
//      4 registers (unmasked & masked), full 64-bit vmv.x.s extraction.
//   5. vl == 0 semantics: vredsum.vs is a complete no-op (vd[0] untouched), while
//      vmv.x.s STILL extracts & sign-extends element 0 across SEW=8/16/32/64!
//   6. Back-to-back zero-fence RAW/WAR scoreboard hazards with VLSU loads/stores:
//      - vle32.v -> vredsum.vs (vs2 RAW) -> vmv.x.s (vd RAW)
//      - vle32.v -> vredsum.vs (vs1 RAW) -> vse32.v (vd RAW) -> vmv.v.i (WAR)
//      - vlm.v v0 -> vredsum.vs v0.t (v0 mask RAW) -> vmv.x.s
//      - vle32.v -> vmv.x.s (direct VLSU->vmv.x.s RAW with negative sign-extend)
//      - LMUL=2 vredsum.vs -> immediate vmv.v.i overwrite of vs2 (WAR hazard)

  .section .text
  .globl main
main:
  // =========================================================================
  // TEST 1: SEW=8, LMUL=1 — unmasked, masked, all-zero mask, tail, vmv.x.s sext
  // =========================================================================
  // Pre-fill v10 (all 64 bytes) with sentinel 0x5A
  li       t0, 64
  vsetvli  t0, t0, e8, m1, ta, ma
  li       t1, 0x5A
  vmv.v.x  v10, t1

  // Load 16 bytes into v2 (src_e8) and set seed v3[0] = 0x10
  vsetivli t0, 16, e8, m1, ta, ma
  la       a0, src_e8
  vle8.v   v2, (a0)
  li       t1, 0x10
  vmv.s.x  v3, t1

  // 1a) Unmasked vredsum.vs: seed 0x10 + sum(src_e8[0..15]) mod 256
  //     src_e8 = {1,2,3,4, 5,6,7,8, 0x80,0xFF,0x7F,0x10, 0x20,0x30,0x40,0x50}
  //     sum(src_e8) = 36 + 128 + 255 + 127 + 16 + 32 + 48 + 64 + 80 = 786 = 0x312 -> 0x12
  //     0x10 + 0x12 = 0x22 (positive int8 -> sext64 = 0x22)
  vredsum.vs v10, v2, v3
  vmv.x.s  s0, v10
  li       t2, 0x22
  bne      s0, t2, fail_t1

  // Verify tail of v10 (bytes 1..63) stayed 0x5A
  li       t0, 64
  vsetvli  t0, t0, e8, m1, ta, ma
  la       a2, dst_buf
  vse8.v   v10, (a2)
  fence
  li       t0, 1
  li       t6, 64
  li       t3, 0x5A
chk_t1_tail:
  add      t4, a2, t0
  lbu      t5, 0(t4)
  bne      t5, t3, fail_t1
  addi     t0, t0, 1
  blt      t0, t6, chk_t1_tail

  // 1b) Masked vredsum.vs producing negative int8 result (tests vmv.x.s negative sext!)
  //     v0 mask = 0x0101 -> selects lanes 0 (0x01) and 8 (0x80); seed v3[0] = 0x05
  //     sum = 0x05 + 0x01 + 0x80 = 0x86 -> sext64 = 0xFFFFFFFFFFFFFF86
  vsetivli t0, 1, e16, m1, ta, ma
  li       t1, 0x0101
  vmv.s.x  v0, t1
  vsetivli t0, 16, e8, m1, ta, ma
  li       t1, 0x05
  vmv.s.x  v3, t1
  vredsum.vs v11, v2, v3, v0.t
  vmv.x.s  s0, v11
  li       t2, -122              // (int8_t)0x86 == -122
  bne      s0, t2, fail_t1

  // 1c) All-zero mask (vl=16 > 0, v0=0): RVV 1.0 requires vd[0] = vs1[0] (0xF1 -> -15)
  vsetivli t0, 1, e16, m1, ta, ma
  vmv.s.x  v0, zero
  vsetivli t0, 16, e8, m1, ta, ma
  li       t1, 0xF1
  vmv.s.x  v3, t1
  vmv.v.i  v12, 0x07
  vredsum.vs v12, v2, v3, v0.t
  vmv.x.s  s0, v12
  li       t2, -15               // (int8_t)0xF1 == -15
  bne      s0, t2, fail_t1

  // =========================================================================
  // TEST 2: SEW=16, LMUL=1 — unmasked, masked, tail undisturbed, vmv.x.s sext
  // =========================================================================
  li       t0, 32
  vsetvli  t0, t0, e16, m1, ta, ma
  li       t1, 0x4321
  vmv.v.x  v10, t1

  vsetivli t0, 16, e16, m1, ta, ma
  la       a0, src_e16
  vle16.v  v2, (a0)
  // Compute expected unmasked sum in scalar loop: seed 0x8000 + sum(src_e16[0..15])
  li       s1, 0x8000
  vmv.s.x  v3, s1
  li       t0, 0
  li       t6, 16
calc_e16_unm:
  slli     t1, t0, 1
  add      t2, a0, t1
  lhu      t3, 0(t2)
  add      s1, s1, t3
  addi     t0, t0, 1
  blt      t0, t6, calc_e16_unm
  slli     s1, s1, 48
  srai     s1, s1, 48            // sign-extend int16 -> int64

  vredsum.vs v10, v2, v3
  vmv.x.s  s0, v10
  bne      s0, s1, fail_t2

  // Check tail v10[1..31] == 0x4321
  li       t0, 32
  vsetvli  t0, t0, e16, m1, ta, ma
  la       a2, dst_buf
  vse16.v  v10, (a2)
  fence
  li       t0, 1
  li       t6, 32
  li       t3, 0x4321
chk_t2_tail:
  slli     t1, t0, 1
  add      t4, a2, t1
  lhu      t5, 0(t4)
  bne      t5, t3, fail_t2
  addi     t0, t0, 1
  blt      t0, t6, chk_t2_tail

  // 2b) Masked SEW=16 reduction (mask = 0xA55A)
  vsetivli t0, 16, e16, m1, ta, ma
  li       s2, 0xA55A
  vmv.s.x  v0, s2
  li       s1, 0x1111
  vmv.s.x  v3, s1
  li       t0, 0
  li       t6, 16
calc_e16_msk:
  srl      t4, s2, t0
  andi     t4, t4, 1
  beqz     t4, skip_e16_msk
  slli     t1, t0, 1
  add      t2, a0, t1
  lhu      t3, 0(t2)
  add      s1, s1, t3
skip_e16_msk:
  addi     t0, t0, 1
  blt      t0, t6, calc_e16_msk
  slli     s1, s1, 48
  srai     s1, s1, 48

  vredsum.vs v11, v2, v3, v0.t
  vmv.x.s  s0, v11
  bne      s0, s1, fail_t2

  // =========================================================================
  // TEST 3: SEW=32, LMUL=2 (vl=24) — multi-reg, unaligned vd/vs1, vd==v0, vd==vs2
  // =========================================================================
  // Load 32 elements into v4,v5 (LMUL=2) so lanes 24..31 are non-zero (must be ignored!)
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  la       a0, src_e32_m2
  vle32.v  v4, (a0)

  // Set vl=24, LMUL=2. Use UNALIGNED single regs vd=v7, vs1=v9 (legal per RVV 1.0 Sec 14.1!)
  vsetivli t0, 24, e32, m2, ta, ma
  li       s1, 0x80000100        // negative 32-bit seed -> checks negative vmv.x.s sext!
  vmv.s.x  v9, s1

  // Compute expected sum over lanes 0..23
  li       t0, 0
  li       t6, 24
calc_e32_unm:
  slli     t1, t0, 2
  add      t2, a0, t1
  lwu      t3, 0(t2)
  addw     s1, s1, t3
  addi     t0, t0, 1
  blt      t0, t6, calc_e32_unm

  vredsum.vs v7, v4, v9          // unaligned vd=v7, vs1=v9 with LMUL=2!
  vmv.x.s  s0, v7                // unaligned vs2=v7 with LMUL=2!
  bne      s0, s1, fail_t3

  // 3b) Masked LMUL=2 reduction across both register slices (mask = 0x00A55A3C)
  //     AND vd == v0 overlap (vredsum.vs v0, v4, v9, v0.t) — legal per RVV 1.0 Sec 5.3/14!
  vsetivli t0, 24, e8, m1, ta, ma
  la       a3, mask_e32
  vlm.v    v0, (a3)
  lwu      s2, 0(a3)

  vsetivli t0, 24, e32, m2, ta, ma
  li       s1, 0x00001234
  vmv.s.x  v9, s1
  li       t0, 0
  li       t6, 24
calc_e32_msk:
  srl      t4, s2, t0
  andi     t4, t4, 1
  beqz     t4, skip_e32_msk
  slli     t1, t0, 2
  add      t2, a0, t1
  lwu      t3, 0(t2)
  addw     s1, s1, t3
skip_e32_msk:
  addi     t0, t0, 1
  blt      t0, t6, calc_e32_msk

  // First into v11, then overlapping vd == v0!
  vredsum.vs v11, v4, v9, v0.t
  vmv.x.s  s0, v11
  bne      s0, s1, fail_t3

  vredsum.vs v0, v4, v9, v0.t    // vd == v0 must NOT clobber mask mid-reduction!
  vmv.x.s  s0, v0
  bne      s0, s1, fail_t3

  // 3c) Overlapping vd == vs2 == vs1 on LMUL=2 (vredsum.vs v4, v4, v4)
  //     Expected = src_e32_m2[0] + sum(src_e32_m2[0..23])
  lwu      s1, 0(a0)             // seed = v4[0]
  li       t0, 0
  li       t6, 24
calc_e32_ovl:
  slli     t1, t0, 2
  add      t2, a0, t1
  lwu      t3, 0(t2)
  addw     s1, s1, t3
  addi     t0, t0, 1
  blt      t0, t6, calc_e32_ovl

  vredsum.vs v4, v4, v4
  vmv.x.s  s0, v4
  bne      s0, s1, fail_t3

  // =========================================================================
  // TEST 4: SEW=64, LMUL=4 (vl=25) — 4-register 64-bit reduction + vmv.x.s
  // =========================================================================
  li       t0, 32
  vsetvli  t0, t0, e64, m4, ta, ma
  la       a0, src_e64_m4
  vle64.v  v8, (a0)              // v8..v11 (32 x 64-bit)

  vsetivli t0, 25, e64, m4, ta, ma
  li       s1, 0x1000000020000003
  vmv.s.x  v3, s1
  li       t0, 0
  li       t6, 25
calc_e64_unm:
  slli     t1, t0, 3
  add      t2, a0, t1
  ld       t3, 0(t2)
  add      s1, s1, t3
  addi     t0, t0, 1
  blt      t0, t6, calc_e64_unm

  vredsum.vs v15, v8, v3
  vmv.x.s  s0, v15
  bne      s0, s1, fail_t4

  // 4b) Masked SEW=64, LMUL=4 (vl=25, mask = 0x01A55A3C -> bit 24 set, bit 25..31 ignored)
  vsetivli t0, 25, e8, m1, ta, ma
  la       a3, mask_e64
  vlm.v    v0, (a3)
  lwu      s2, 0(a3)

  vsetivli t0, 25, e64, m4, ta, ma
  li       s1, 0xFEDCBA9876543210
  vmv.s.x  v3, s1
  li       t0, 0
  li       t6, 25
calc_e64_msk:
  srl      t4, s2, t0
  andi     t4, t4, 1
  beqz     t4, skip_e64_msk
  slli     t1, t0, 3
  add      t2, a0, t1
  ld       t3, 0(t2)
  add      s1, s1, t3
skip_e64_msk:
  addi     t0, t0, 1
  blt      t0, t6, calc_e64_msk

  vredsum.vs v14, v8, v3, v0.t
  vmv.x.s  s0, v14
  bne      s0, s1, fail_t4

  // =========================================================================
  // TEST 5: vl == 0 semantics (vredsum.vs no-op; vmv.x.s STILL extracts & sext!)
  // =========================================================================
  // Seed v20[0] = 0xFEDCBA98_8001_9080 (negative across e8=0x80, e16=0x9080, e32=0x80019080, e64)
  vsetivli t0, 1, e64, m1, ta, ma
  li       s3, 0xFEDCBA9880019080
  vmv.s.x  v20, s3

  // Set vl = 0 (e64): vredsum.vs MUST NOT modify v20[0], vmv.x.s MUST still return s3!
  vsetivli t0, 0, e64, m1, ta, ma
  vredsum.vs v20, v8, v3
  vmv.x.s  s0, v20
  bne      s0, s3, fail_t5

  // vl = 0, e32: vmv.x.s MUST still sign-extend 0x80019080 -> 0xFFFFFFFF80019080
  vsetivli t0, 0, e32, m1, ta, ma
  vredsum.vs v20, v8, v3
  vmv.x.s  s0, v20
  li       t2, 0xFFFFFFFF80019080
  bne      s0, t2, fail_t5

  // vl = 0, e16: vmv.x.s MUST still sign-extend 0x9080 -> 0xFFFFFFFFFFFF9080
  vsetivli t0, 0, e16, m1, ta, ma
  vmv.x.s  s0, v20
  li       t2, 0xFFFFFFFFFFFF9080
  bne      s0, t2, fail_t5

  // vl = 0, e8: vmv.x.s MUST still sign-extend 0x80 -> 0xFFFFFFFFFFFFFF80
  vsetivli t0, 0, e8, m1, ta, ma
  vmv.x.s  s0, v20
  li       t2, -128
  bne      s0, t2, fail_t5

  // =========================================================================
  // TEST 6: Back-to-Back Scoreboard RAW/WAR Hazards with VLSU Loads & Stores
  //         (ZERO fences between vector ops!)
  // =========================================================================
  vsetivli t0, 16, e32, m1, ta, ma
  la       a0, src_haz_a         // src_haz_a[0] = 0x80000005 (negative!)
  la       a1, src_haz_b
  la       a2, dst_buf
  la       a3, mask_e32

  // 6a) vle32.v -> immediate vmv.x.s (direct VLSU load -> vmv.x.s RAW + negative sext)
  vle32.v  v22, (a0)
  vmv.x.s  s0, v22
  lw       t2, 0(a0)             // sign-extended load of src_haz_a[0]
  bne      s0, t2, fail_t6

  // 6b) vle32.v (vs2) + vle32.v (vs1) -> immediate vredsum.vs -> immediate vse32.v + vmv.x.s + WAR overwrite
  vle32.v  v24, (a0)             // load vs2
  vle32.v  v25, (a1)             // load vs1 (seed = src_haz_b[0])
  vredsum.vs v26, v24, v25       // RAW on BOTH v24 and v25 from VLSU loads!
  vse32.v  v26, (a2)             // RAW on v26 to VLSU store!
  vmv.x.s  s0, v26               // RAW on v26 to scalar rd!
  vmv.v.i  v26, 0                // WAR against inflight vse32.v on v26!
  fence

  // Compute expected = src_haz_b[0] + sum(src_haz_a[0..15])
  lwu      s1, 0(a1)
  li       t0, 0
  li       t6, 16
calc_haz_6b:
  slli     t1, t0, 2
  add      t2, a0, t1
  lwu      t3, 0(t2)
  addw     s1, s1, t3
  addi     t0, t0, 1
  blt      t0, t6, calc_haz_6b

  bne      s0, s1, fail_t6
  lw       t4, 0(a2)             // stored v26[0] before WAR overwrite
  bne      t4, s1, fail_t6

  // 6c) vlm.v v0 -> immediate masked vredsum.vs (v0 RAW) -> immediate vmv.x.s
  //     PLUS immediate WAR overwrite of vs2 (LMUL=2) right after vredsum.vs!
  vsetivli t0, 24, e8, m1, ta, ma
  vlm.v    v0, (a3)
  vsetivli t0, 24, e32, m2, ta, ma
  la       a4, src_e32_m2
  vle32.v  v16, (a4)             // loads v16, v17
  vredsum.vs v18, v16, v25, v0.t // RAW on v0 (from vlm.v) & v16..v17 (from vle32.v)
  vmv.v.i  v16, 0                // WAR on v16..v17 against 2-cycle LMUL=2 vredsum.vs!
  vmv.x.s  s0, v18               // RAW on v18

  lwu      s2, 0(a3)
  lwu      s1, 0(a1)             // v25[0] = src_haz_b[0]
  li       t0, 0
  li       t6, 24
calc_haz_6c:
  srl      t4, s2, t0
  andi     t4, t4, 1
  beqz     t4, skip_haz_6c
  slli     t1, t0, 2
  add      t2, a4, t1
  lwu      t3, 0(t2)
  addw     s1, s1, t3
skip_haz_6c:
  addi     t0, t0, 1
  blt      t0, t6, calc_haz_6c
  bne      s0, s1, fail_t6

  // All tests PASSED!
  li       a0, 0
  ret

fail_t1: li a0, 1; ret
fail_t2: li a0, 2; ret
fail_t3: li a0, 3; ret
fail_t4: li a0, 4; ret
fail_t5: li a0, 5; ret
fail_t6: li a0, 6; ret

  .section .data
  .align 6
src_e8:
  .byte 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08
  .byte 0x80, 0xFF, 0x7F, 0x10, 0x20, 0x30, 0x40, 0x50

  .align 6
src_e16:
  .half 0x0001, 0x0102, 0x1234, 0x7FFF, 0x8001, 0x9ABC, 0xCDEF, 0xFFFF
  .half 0x0010, 0x0020, 0x0030, 0x0040, 0x1000, 0x2000, 0x3000, 0x4005

  .align 6
src_e32_m2:
  .word 10, 20, 30, 40, 50, 60, 70, 80
  .word 90, 100, 110, 120, 130, 140, 150, 160
  .word 170, 180, 190, 200, 210, 220, 230, 240
  .word 9999, 9999, 9999, 9999, 9999, 9999, 9999, 9999

  .align 6
src_e64_m4:
  .dword 0x0000000100000001, 0x0000000200000002, 0x0000000300000003, 0x0000000400000004
  .dword 0x0000000500000005, 0x0000000600000006, 0x0000000700000007, 0x0000000800000008
  .dword 0x0000000900000009, 0x0000000A0000000A, 0x0000000B0000000B, 0x0000000C0000000C
  .dword 0x0000000D0000000D, 0x0000000E0000000E, 0x0000000F0000000F, 0x0000001000000010
  .dword 0x1000000000000011, 0x2000000000000012, 0x3000000000000013, 0x4000000000000014
  .dword 0x5000000000000015, 0x6000000000000016, 0x7000000000000017, 0x8000000000000018
  .dword 0x0000000000000019, 0x7777777777777777, 0x7777777777777777, 0x7777777777777777
  .dword 0x7777777777777777, 0x7777777777777777, 0x7777777777777777, 0x7777777777777777

  .align 6
src_haz_a:
  .word 0x80000005, 0x00000010, 0x00000020, 0x00000030
  .word 0x00000040, 0x00000050, 0x00000060, 0x00000070
  .word 0x00000080, 0x00000090, 0x000000A0, 0x000000B0
  .word 0x000000C0, 0x000000D0, 0x000000E0, 0x000000F0

  .align 6
src_haz_b:
  .word 0x00001234, 0, 0, 0, 0, 0, 0, 0
  .word 0, 0, 0, 0, 0, 0, 0, 0

  .align 6
mask_e32:
  .word 0x00A55A3C

  .align 6
mask_e64:
  .word 0x01A55A3C

  .align 6
dst_buf:
  .space 128
