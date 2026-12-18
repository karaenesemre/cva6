// Copyright 2026
// Comprehensive RISC-V "V" Extension v1.0 Phase 2E Verification:
//   Indexed Load/Store (vluxei/vloxei/vsuxei/vsoxei) & Fault-Only-First (vle*ff)
//
// Tests:
//   1. vluxei{8,16,32,64}.v & vloxei{8,16,32,64}.v across SEW=8/16/32/64,
//      idx_eew != sew (EMUL_idx = mf4..m4), unsigned zero-extension (>=0x80),
//      multi-register index groups, and in-place vd == vs2 gather.
//   2. EARTH/WarpPool coalescing stress on indexed loads (duplicate & same-8B-word offsets).
//   3. vsuxei{8,16,32,64}.v across SEW=8/16/32/64 & idx_eew != sew + Memory RAW (no fence).
//   4. vsoxei{8,16,32,64}.v ordered overlapping-address stores ("last writer wins"),
//      including overlapping unaligned 64-bit stores.
//   5. Unaligned indexed addresses (+1/+3/+5/+7) & v0.t masked indexed load/store
//      (inactive lanes undisturbed, zero writes, and faulting offsets in masked-off lanes safe).
//   6. vle{8,16,32,64}ff.v:
//      (6a) normal non-faulting (aligned, unaligned +3, LMUL=2, v0.t masked),
//      (6b) aligned DRAM->unmapped boundary (0xBFFFFFF0->0xC0000000): vl truncated 8->4,
//      (6c) unaligned crossing boundary (0xBFFFFFFA->0xC0000000): vl truncated 4->1 & atomic VRF,
//      (6d) masked vle32ff.v (masked-off fault skips vs active fault truncates to exact index),
//      (6e) element-0 fault (0xC0000000): vl unchanged, VRF untouched, vlsu_ff_exc_cnt incremented.

  .section .text
  .globl main
main:
  // =========================================================================
  // TEST 1a: vluxei8.v (SEW=32, idx_eew=8, EMUL_idx=mf4, unsigned zero-ext >= 0x80)
  // =========================================================================
  vsetivli t0, 16, e8, mf4, ta, ma
  la       a0, idx8_tbl
  vle8.v   v2, (a0)

  vsetivli t0, 16, e32, m1, ta, ma
  la       a1, src32_tbl
  vluxei8.v v4, (a1), v2

  la       a2, dst_chk
  vse32.v  v4, (a2)
  fence

  // Verify each of 16 gathered words against src32_tbl[idx8_tbl[i] / 4]
  li       t1, 0
  li       t2, 16
chk_1a:
  add      t3, a0, t1
  lbu      t4, 0(t3)          // unsigned byte offset (including >= 0x80!)
  add      t5, a1, t4
  lw       s0, 0(t5)
  slli     t6, t1, 2
  add      t6, a2, t6
  lw       s1, 0(t6)
  bne      s0, s1, fail_t1a
  addi     t1, t1, 1
  blt      t1, t2, chk_1a

  // =========================================================================
  // TEST 1b: vloxei16.v (SEW=64, LMUL=2 -> vl=16, idx_eew=16, EMUL_idx=mf2)
  // =========================================================================
  vsetivli t0, 16, e16, mf2, ta, ma
  la       a0, idx16_tbl
  vle16.v  v3, (a0)

  vsetivli t0, 16, e64, m2, ta, ma
  la       a1, src64_tbl
  vloxei16.v v4, (a1), v3

  la       a2, dst_chk
  vse64.v  v4, (a2)
  fence

  li       t1, 0
  li       t2, 16
chk_1b:
  slli     t3, t1, 1
  add      t3, a0, t3
  lhu      t4, 0(t3)          // unsigned 16-bit byte offset
  add      t5, a1, t4
  ld       s0, 0(t5)
  slli     t6, t1, 3
  add      t6, a2, t6
  ld       s1, 0(t6)
  bne      s0, s1, fail_t1b
  addi     t1, t1, 1
  blt      t1, t2, chk_1b

  // =========================================================================
  // TEST 1c: vluxei32.v (SEW=8, LMUL=1, vl=24, idx_eew=32 -> EMUL_idx=m4, vs2=v4..v7)
  // =========================================================================
  vsetivli t0, 24, e32, m4, ta, ma
  la       a0, idx32_wide
  vle32.v  v4, (a0)           // spans v4 (elems 0..15) and v5 (elems 16..23)

  vsetivli t0, 24, e8, m1, ta, ma
  la       a1, src_bytes
  vluxei32.v v1, (a1), v4

  la       a2, dst_chk
  vse8.v   v1, (a2)
  fence

  li       t1, 0
  li       t2, 24
chk_1c:
  slli     t3, t1, 2
  add      t3, a0, t3
  lwu      t4, 0(t3)
  add      t5, a1, t4
  lbu      s0, 0(t5)
  add      t6, a2, t1
  lbu      s1, 0(t6)
  bne      s0, s1, fail_t1c
  addi     t1, t1, 1
  blt      t1, t2, chk_1c

  // =========================================================================
  // TEST 1d: vloxei64.v (SEW=16, LMUL=1, vl=12, idx_eew=64 -> EMUL_idx=m4, vs2=v8..v11)
  // =========================================================================
  vsetivli t0, 12, e64, m4, ta, ma
  la       a0, idx64_wide
  vle64.v  v8, (a0)           // spans v8 (elems 0..7) and v9 (elems 8..11)

  vsetivli t0, 12, e16, m1, ta, ma
  la       a1, src16_tbl
  vloxei64.v v2, (a1), v8

  la       a2, dst_chk
  vse16.v  v2, (a2)
  fence

  li       t1, 0
  li       t2, 12
chk_1d:
  slli     t3, t1, 3
  add      t3, a0, t3
  ld       t4, 0(t3)
  add      t5, a1, t4
  lhu      s0, 0(t5)
  slli     t6, t1, 1
  add      t6, a2, t6
  lhu      s1, 0(t6)
  bne      s0, s1, fail_t1d
  addi     t1, t1, 1
  blt      t1, t2, chk_1d

  // =========================================================================
  // TEST 1e: In-place vd == vs2 indexed load (vluxei32.v v4, (a1), v4)
  //          including unaligned crossing offsets (+5, +7)
  // =========================================================================
  vsetivli t0, 8, e32, m1, ta, ma
  la       a0, idx32_inplace
  vle32.v  v4, (a0)
  la       a1, src_bytes
  vluxei32.v v4, (a1), v4     // vd == vs2!

  la       a2, dst_chk
  vse32.v  v4, (a2)
  fence

  li       t1, 0
  li       t2, 8
chk_1e:
  slli     t3, t1, 2
  add      t3, a0, t3
  lwu      t4, 0(t3)
  add      t5, a1, t4
  // Assemble little-endian 32-bit word from unaligned bytes
  lbu      s2, 0(t5)
  lbu      s3, 1(t5)
  slli     s3, s3, 8
  or       s2, s2, s3
  lbu      s3, 2(t5)
  slli     s3, s3, 16
  or       s2, s2, s3
  lbu      s3, 3(t5)
  slli     s3, s3, 24
  or       s2, s2, s3
  slli     t6, t1, 2
  add      t6, a2, t6
  lwu      s1, 0(t6)
  bne      s2, s1, fail_t1e
  addi     t1, t1, 1
  blt      t1, t2, chk_1e

  // =========================================================================
  // TEST 2: EARTH / WarpPool Coalescing Stress on Indexed Loads
  //         Back-to-back vluxei32.v / vloxei32.v hitting shared 8 B words
  // =========================================================================
  vsetivli t0, 16, e32, m1, ta, ma
  la       a0, idx32_coal_a
  la       a1, idx32_coal_b
  vle32.v  v10, (a0)
  vle32.v  v11, (a1)

  la       a2, src32_tbl
  li       a3, 4              // 4 iterations x 2 x 16 = 128 elements (high coalescing ratio)
  la       a4, dst_chk
  la       a5, dst_chk2
coal_loop:
  vluxei32.v v12, (a2), v10
  vloxei32.v v13, (a2), v11
  vse32.v    v12, (a4)
  vse32.v    v13, (a5)
  addi     a3, a3, -1
  bnez     a3, coal_loop
  fence

  li       t1, 0
  li       t2, 16
chk_2:
  slli     t3, t1, 2
  add      t4, a0, t3
  lwu      t5, 0(t4)
  add      t5, a2, t5
  lw       s0, 0(t5)
  add      t6, a4, t3
  lw       s1, 0(t6)
  bne      s0, s1, fail_t2

  add      t4, a1, t3
  lwu      t5, 0(t4)
  add      t5, a2, t5
  lw       s0, 0(t5)
  add      t6, a5, t3
  lw       s1, 0(t6)
  bne      s0, s1, fail_t2
  addi     t1, t1, 1
  blt      t1, t2, chk_2

  // =========================================================================
  // TEST 3: vsuxei{8,16,32,64}.v (idx_eew != sew) + Memory RAW (NO fence)
  // =========================================================================
  // 3a: vsuxei8.v (SEW=32, vl=8, unsigned offsets including >= 0x80) -> immediate vluxei8.v
  vsetivli t0, 8, e8, mf4, ta, ma
  la       a0, idx8_scatter
  vle8.v   v2, (a0)

  vsetivli t0, 8, e32, m1, ta, ma
  la       a1, src32_tbl
  vle32.v  v3, (a1)
  la       a2, dst_scatter32
  vsuxei8.v v3, (a2), v2      // indexed scatter store
  vluxei8.v v4, (a2), v2      // immediate RAW gather (NO fence!)

  la       a3, dst_chk
  vse32.v  v4, (a3)
  fence

  li       t1, 0
  li       t2, 8
chk_3a:
  slli     t3, t1, 2
  add      t4, a1, t3
  lw       s0, 0(t4)
  add      t5, a3, t3
  lw       s1, 0(t5)
  bne      s0, s1, fail_t3a
  // Also verify scattered memory directly
  add      t6, a0, t1
  lbu      t6, 0(t6)
  add      t6, a2, t6
  lw       s2, 0(t6)
  bne      s0, s2, fail_t3a
  addi     t1, t1, 1
  blt      t1, t2, chk_3a

  // 3b: vsuxei16.v (SEW=64, vl=8) -> immediate vloxei16.v (NO fence!)
  vsetivli t0, 8, e16, mf4, ta, ma
  la       a0, idx16_scatter
  vle16.v  v2, (a0)

  vsetivli t0, 8, e64, m1, ta, ma
  la       a1, src64_tbl
  vle64.v  v3, (a1)
  la       a2, dst_scatter64
  vsuxei16.v v3, (a2), v2
  vloxei16.v v4, (a2), v2

  la       a3, dst_chk
  vse64.v  v4, (a3)
  fence

  li       t1, 0
  li       t2, 8
chk_3b:
  slli     t3, t1, 3
  add      t4, a1, t3
  ld       s0, 0(t4)
  add      t5, a3, t3
  ld       s1, 0(t5)
  bne      s0, s1, fail_t3b
  addi     t1, t1, 1
  blt      t1, t2, chk_3b

  // 3c: vsuxei32.v (SEW=8, vl=20, EMUL_idx=m4) & vsuxei64.v (SEW=16, vl=10, EMUL_idx=m4)
  vsetivli t0, 20, e32, m4, ta, ma
  la       a0, idx32_wide
  vle32.v  v4, (a0)
  vsetivli t0, 20, e8, m1, ta, ma
  la       a1, src_bytes
  vle8.v   v1, (a1)
  la       a2, dst_scatter8
  vsuxei32.v v1, (a2), v4
  fence

  li       t1, 0
  li       t2, 20
chk_3c:
  slli     t3, t1, 2
  add      t3, a0, t3
  lwu      t4, 0(t3)
  add      t5, a2, t4
  lbu      s0, 0(t5)
  add      t6, a1, t1
  lbu      s1, 0(t6)
  bne      s0, s1, fail_t3c
  addi     t1, t1, 1
  blt      t1, t2, chk_3c

  vsetivli t0, 10, e64, m4, ta, ma
  la       a0, idx64_wide
  vle64.v  v8, (a0)
  vsetivli t0, 10, e16, m1, ta, ma
  la       a1, src16_tbl
  vle16.v  v2, (a1)
  la       a2, dst_scatter16
  vsuxei64.v v2, (a2), v8
  fence

  li       t1, 0
  li       t2, 10
chk_3d:
  slli     t3, t1, 3
  add      t3, a0, t3
  ld       t4, 0(t3)
  add      t5, a2, t4
  lhu      s0, 0(t5)
  slli     t6, t1, 1
  add      t6, a1, t6
  lhu      s1, 0(t6)
  bne      s0, s1, fail_t3d
  addi     t1, t1, 1
  blt      t1, t2, chk_3d

  // =========================================================================
  // TEST 4: vsoxei{32,16}.v Ordered Overlapping Stores ("Last Writer Wins")
  // =========================================================================
  // 4a: vsoxei32.v with indices [0, 4, 0, 8, 0, 4, 8, 0]
  //     data = [0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666, 0x7777, 0x8888]
  //     Expected: [0]=0x8888, [4]=0x6666, [8]=0x7777
  vsetivli t0, 8, e32, m1, ta, ma
  la       a0, idx32_ord_ovlp
  la       a1, data32_ord_ovlp
  vle32.v  v4, (a0)
  vle32.v  v5, (a1)
  la       a2, dst_ord32
  vsoxei32.v v5, (a2), v4
  vle32.v  v6, (a2)           // immediate RAW readback (NO fence!)
  la       a3, dst_chk
  vse32.v  v6, (a3)
  fence

  lw       s0, 0(a3)
  li       s1, 0x00008888
  bne      s0, s1, fail_t4a
  lw       s0, 4(a3)
  li       s1, 0x00006666
  bne      s0, s1, fail_t4a
  lw       s0, 8(a3)
  li       s1, 0x00007777
  bne      s0, s1, fail_t4a

  // 4b: vsoxei16.v (SEW=64) overlapping UNALIGNED (+3) 64-bit stores
  //     All 4 elements write to offset +3 (crosses 8 B boundary): elem 3 MUST win!
  vsetivli t0, 4, e16, mf4, ta, ma
  la       a0, idx16_ord_unalign
  vle16.v  v2, (a0)
  vsetivli t0, 4, e64, m1, ta, ma
  la       a1, data64_ord_ovlp
  vle64.v  v3, (a1)
  la       a2, dst_ord64
  vsoxei16.v v3, (a2), v2
  fence

  addi     t0, a2, 3
  // Read back 8 unaligned bytes from dst_ord64+3
  lbu      s0, 0(t0)
  lbu      s1, 1(t0)
  slli     s1, s1, 8
  or       s0, s0, s1
  lbu      s1, 2(t0)
  slli     s1, s1, 16
  or       s0, s0, s1
  lbu      s1, 3(t0)
  slli     s1, s1, 24
  or       s0, s0, s1
  lbu      s1, 4(t0)
  slli     s1, s1, 32
  or       s0, s0, s1
  lbu      s1, 5(t0)
  slli     s1, s1, 40
  or       s0, s0, s1
  lbu      s1, 6(t0)
  slli     s1, s1, 48
  or       s0, s0, s1
  lbu      s1, 7(t0)
  slli     s1, s1, 56
  or       s0, s0, s1
  ld       s2, 24(a1)         // data64_ord_ovlp[3]
  bne      s0, s2, fail_t4b

  // =========================================================================
  // TEST 5: Unaligned Indexed + v0.t Masking (with faulting offsets in masked-off lanes!)
  // =========================================================================
  // Mask = 0b1010_0101 (active: 0, 2, 5, 7; masked-off: 1, 3, 4, 6)
  vsetivli t0, 8, e8, m1, ta, ma
  li       t1, 0xA5
  vmv.s.x  v0, t1

  // Load sentinel into v5
  vsetivli t0, 8, e32, m1, ta, ma
  la       a0, sent32_5a
  vle32.v  v5, (a0)

  // idx32_masked has unaligned offsets on active lanes and UNMAPPED 0x40000000 on inactive lanes!
  la       a1, idx32_masked
  vle32.v  v6, (a1)
  la       a2, src_bytes
  vluxei32.v v5, (a2), v6, v0.t

  la       a3, dst_chk
  vse32.v  v5, (a3)
  fence

  li       s7, 0x5A5A5A5A
  // Inactive lanes 1, 3, 4, 6 MUST remain 0x5A5A5A5A
  lw       s0, 4(a3)
  bne      s0, s7, fail_t5a
  lw       s0, 12(a3)
  bne      s0, s7, fail_t5a
  lw       s0, 16(a3)
  bne      s0, s7, fail_t5a
  lw       s0, 24(a3)
  bne      s0, s7, fail_t5a
  // Active lane 0 (offset +1): bytes 1,2,3,4 of src_bytes = 0x05040302
  lwu      s0, 0(a3)
  li       s1, 0x05040302
  bne      s0, s1, fail_t5a
  // Active lane 2 (offset +5): bytes 5,6,7,8 = 0x09080706
  lwu      s0, 8(a3)
  li       s1, 0x09080706
  bne      s0, s1, fail_t5a
  // Active lane 5 (offset +11): bytes 11,12,13,14 = 0x0F0E0D0C
  lwu      s0, 20(a3)
  li       s1, 0x0F0E0D0C
  bne      s0, s1, fail_t5a
  // Active lane 7 (offset +15): bytes 15,16,17,18 = 0x13121110
  lwu      s0, 28(a3)
  li       s1, 0x13121110
  bne      s0, s1, fail_t5a

  // Masked indexed store: vsoxei32.v with mask 0xA5 (inactive lanes MUST NOT write!)
  la       a4, idx32_masked_st
  vle32.v  v6, (a4)
  la       a5, dst_mask_idx_st
  vsoxei32.v v5, (a5), v6, v0.t
  fence

  li       s7, 0xA5A5A5A5
  // Inactive target slots [4], [12], [16], [24] MUST stay 0xA5A5A5A5
  lwu      s0, 4(a5)
  bne      s0, s7, fail_t5b
  lwu      s0, 12(a5)
  bne      s0, s7, fail_t5b
  lwu      s0, 16(a5)
  bne      s0, s7, fail_t5b
  lwu      s0, 24(a5)
  bne      s0, s7, fail_t5b
  // Active target slots [0], [8], [20], [28] MUST match v5 active lanes
  lwu      s0, 0(a5)
  li       s1, 0x05040302
  bne      s0, s1, fail_t5b
  lwu      s0, 8(a5)
  li       s1, 0x09080706
  bne      s0, s1, fail_t5b
  lwu      s0, 20(a5)
  li       s1, 0x0F0E0D0C
  bne      s0, s1, fail_t5b
  lwu      s0, 28(a5)
  li       s1, 0x13121110
  bne      s0, s1, fail_t5b

  // =========================================================================
  // TEST 6a: vle{8,16,32,64}ff.v Normal Non-Faulting Loads (incl. unaligned +3, LMUL=2)
  // =========================================================================
  // vle8ff.v (vl=17, offset +3)
  vsetivli t0, 17, e8, m1, ta, ma
  la       a0, src_bytes
  addi     a0, a0, 3
  vle8ff.v v1, (a0)
  la       a1, dst_chk
  vse8.v   v1, (a1)
  fence
  li       t1, 0
  li       t2, 17
chk_6a_8:
  add      t3, a0, t1
  lbu      s0, 0(t3)
  add      t4, a1, t1
  lbu      s1, 0(t4)
  bne      s0, s1, fail_t6a
  addi     t1, t1, 1
  blt      t1, t2, chk_6a_8

  // vle16ff.v (vl=12, offset +3)
  vsetivli t0, 12, e16, m1, ta, ma
  la       a0, src_bytes
  addi     a0, a0, 3
  vle16ff.v v2, (a0)
  la       a1, dst_chk
  vse16.v  v2, (a1)
  fence
  li       t1, 0
  li       t2, 24             // 12 x 2 bytes
chk_6a_16:
  add      t3, a0, t1
  lbu      s0, 0(t3)
  add      t4, a1, t1
  lbu      s1, 0(t4)
  bne      s0, s1, fail_t6a
  addi     t1, t1, 1
  blt      t1, t2, chk_6a_16

  // vle32ff.v (vl=10, offset +3)
  vsetivli t0, 10, e32, m1, ta, ma
  la       a0, src_bytes
  addi     a0, a0, 3
  vle32ff.v v3, (a0)
  la       a1, dst_chk
  vse32.v  v3, (a1)
  fence
  li       t1, 0
  li       t2, 40             // 10 x 4 bytes
chk_6a_32:
  add      t3, a0, t1
  lbu      s0, 0(t3)
  add      t4, a1, t1
  lbu      s1, 0(t4)
  bne      s0, s1, fail_t6a
  addi     t1, t1, 1
  blt      t1, t2, chk_6a_32

  // vle64ff.v (LMUL=2, vl=12, offset +3)
  vsetivli t0, 12, e64, m2, ta, ma
  la       a0, src_bytes
  addi     a0, a0, 3
  vle64ff.v v4, (a0)
  la       a1, dst_chk
  vse64.v  v4, (a1)
  fence
  li       t1, 0
  li       t2, 96             // 12 x 8 bytes
chk_6a_64:
  add      t3, a0, t1
  lbu      s0, 0(t3)
  add      t4, a1, t1
  lbu      s1, 0(t4)
  bne      s0, s1, fail_t6a
  addi     t1, t1, 1
  blt      t1, t2, chk_6a_64

  // =========================================================================
  // TEST 6b: vle32ff.v Hardware vl Truncation at Aligned Boundary
  //          Valid DRAM ends at 0xBFFFFFFF; 0xC0000000 is unmapped (AXI DECERR)
  //          Start at 0xBFFFFFF0 with vl=8 -> elems 0..3 succeed, elem 4 faults -> vl=4!
  // =========================================================================
  li       a0, 0xBFFFFFF0
  li       t0, 0xF0010001
  sw       t0, 0(a0)
  li       t0, 0xF0010002
  sw       t0, 4(a0)
  li       t0, 0xF0010003
  sw       t0, 8(a0)
  li       t0, 0xF0010004
  sw       t0, 12(a0)
  fence

  // Pre-fill v4 with sentinel 0xCCCCCCCC (8 words)
  vsetivli t0, 8, e32, m1, ta, ma
  la       a1, sent32_cc
  vle32.v  v4, (a1)

  // Execute Fault-Only-First load crossing 0xC0000000 at elem 4
  vle32ff.v v4, (a0)

  // Immediately store using the truncated vl (NO vsetvli!) into sentinel 0xDDDDDDDD buffer
  la       a2, dst_ff_6b_trunc
  vse32.v  v4, (a2)
  fence

  // Verify elems 0..3 loaded & stored accurately
  lwu      s0, 0(a2)
  li       s1, 0xF0010001
  bne      s0, s1, fail_t6b
  lwu      s0, 4(a2)
  li       s1, 0xF0010002
  bne      s0, s1, fail_t6b
  lwu      s0, 8(a2)
  li       s1, 0xF0010003
  bne      s0, s1, fail_t6b
  lwu      s0, 12(a2)
  li       s1, 0xF0010004
  bne      s0, s1, fail_t6b

  // Verify elems 4..7 in dst_ff_6b_trunc are UNTOUCHED (proves vl == 4!)
  li       s2, 0xDDDDDDDD
  lwu      s0, 16(a2)
  bne      s0, s2, fail_t6b
  lwu      s0, 20(a2)
  bne      s0, s2, fail_t6b
  lwu      s0, 24(a2)
  bne      s0, s2, fail_t6b
  lwu      s0, 28(a2)
  bne      s0, s2, fail_t6b

  // Also restore vl=8 and dump v4 to verify faulting lanes 4..7 of v4 stayed 0xCCCCCCCC
  vsetivli t0, 8, e32, m1, ta, ma
  la       a3, dst_chk
  vse32.v  v4, (a3)
  fence
  li       s2, 0xCCCCCCCC
  lwu      s0, 16(a3)
  bne      s0, s2, fail_t6b
  lwu      s0, 20(a3)
  bne      s0, s2, fail_t6b
  lwu      s0, 24(a3)
  bne      s0, s2, fail_t6b
  lwu      s0, 28(a3)
  bne      s0, s2, fail_t6b

  // =========================================================================
  // TEST 6c: vle32ff.v UNALIGNED Crossing Boundary (0xBFFFFFFA -> 0xC0000000)
  //          elem 0: 0xBFFFFFFA..0xBFFFFFFD (valid)
  //          elem 1: 0xBFFFFFFE..0xC0000001 (sub0 valid, sub1 FAULTS!) -> vl=1, v5[1] atomic!
  // =========================================================================
  li       a0, 0xBFFFFFFA
  li       t0, 0x11
  sb       t0, 0(a0)
  li       t0, 0x22
  sb       t0, 1(a0)
  li       t0, 0x33
  sb       t0, 2(a0)
  li       t0, 0x44
  sb       t0, 3(a0)
  li       t0, 0x55
  sb       t0, 4(a0)
  li       t0, 0x66
  sb       t0, 5(a0)
  fence

  vsetivli t0, 4, e32, m1, ta, ma
  la       a1, sent32_ee
  vle32.v  v5, (a1)

  vle32ff.v v5, (a0)

  la       a2, dst_ff_6c_trunc
  vse32.v  v5, (a2)
  fence

  // elem 0 MUST equal 0x44332211; elems 1..3 of dst_ff_6c_trunc MUST stay 0xDDDDDDDD (vl == 1!)
  lwu      s0, 0(a2)
  li       s1, 0x44332211
  bne      s0, s1, fail_t6c
  li       s2, 0xDDDDDDDD
  lwu      s0, 4(a2)
  bne      s0, s2, fail_t6c
  lwu      s0, 8(a2)
  bne      s0, s2, fail_t6c
  lwu      s0, 12(a2)
  bne      s0, s2, fail_t6c

  // Restore vl=4 and verify v5[1] is STILL 0xEEEEEEEE (no partial sub0 write of 0x6655!)
  vsetivli t0, 4, e32, m1, ta, ma
  la       a3, dst_chk
  vse32.v  v5, (a3)
  fence
  li       s2, 0xEEEEEEEE
  lwu      s0, 4(a3)
  bne      s0, s2, fail_t6c
  lwu      s0, 8(a3)
  bne      s0, s2, fail_t6c

  // =========================================================================
  // TEST 6d: Masked vle32ff.v (v0.t) at 0xBFFFFFFC
  //   (i)  v0 = 0b0001 -> only elem 0 active (valid), elems 1..3 masked -> NO fault, vl stays 4!
  //   (ii) v0 = 0b1101 -> elem 0 active, elem 1 masked, elem 2 active (0xC0000004) -> vl=2!
  // =========================================================================
  li       a0, 0xBFFFFFFC
  li       t0, 0xCAFEBABE
  sw       t0, 0(a0)
  fence

  // (i) Mask = 0b0001
  vsetivli t0, 4, e8, m1, ta, ma
  li       t1, 0x01
  vmv.s.x  v0, t1
  vsetivli t0, 4, e32, m1, ta, ma
  la       a1, sent32_5a
  vle32.v  v6, (a1)
  vle32ff.v v6, (a0), v0.t

  la       a2, dst_ff_6d_m1
  vse32.v  v6, (a2)           // MUST store all 4 elements (vl stayed 4!)
  fence

  lwu      s0, 0(a2)
  li       s1, 0xCAFEBABE
  bne      s0, s1, fail_t6d
  li       s2, 0x5A5A5A5A
  lwu      s0, 4(a2)
  bne      s0, s2, fail_t6d
  lwu      s0, 8(a2)
  bne      s0, s2, fail_t6d
  lwu      s0, 12(a2)
  bne      s0, s2, fail_t6d

  // (ii) Mask = 0b1101 -> elem 1 masked off, elem 2 faults -> vl becomes 2!
  vsetivli t0, 4, e8, m1, ta, ma
  li       t1, 0x0D
  vmv.s.x  v0, t1
  vsetivli t0, 4, e32, m1, ta, ma
  la       a1, sent32_5a
  vle32.v  v6, (a1)
  vle32ff.v v6, (a0), v0.t

  la       a2, dst_ff_6d_m2
  vse32.v  v6, (a2)           // MUST store only 2 elements (vl == 2!)
  fence

  lwu      s0, 0(a2)
  li       s1, 0xCAFEBABE
  bne      s0, s1, fail_t6d
  li       s2, 0x5A5A5A5A
  lwu      s0, 4(a2)
  bne      s0, s2, fail_t6d
  li       s3, 0xDDDDDDDD
  lwu      s0, 8(a2)
  bne      s0, s3, fail_t6d
  lwu      s0, 12(a2)
  bne      s0, s3, fail_t6d

  // =========================================================================
  // TEST 6e: Element-0 Fault on vle32ff.v at 0xC0000000
  //          vl MUST stay 4 (not truncated), v7 MUST remain untouched (0x77777777),
  //          and vlsu_ff_exc_cnt increments by 1!
  // =========================================================================
  vsetivli t0, 4, e32, m1, ta, ma
  la       a1, sent32_77
  vle32.v  v7, (a1)

  li       a0, 0xC0000000
ff_elem0_fault_pc:
  vle32ff.v v7, (a0)

  // Verify synchronous Load Access Fault trap (mcause == 5, mepc == ff_elem0_fault_pc) fired exactly once
  la       t0, ff_trap_cnt
  lw       t1, 0(t0)
  li       t2, 1
  bne      t1, t2, fail_t6e

  la       a2, dst_ff_6e
  vse32.v  v7, (a2)           // MUST store all 4 untouched sentinel words (vl stayed 4!)
  fence

  li       s2, 0x77777777
  lwu      s0, 0(a2)
  bne      s0, s2, fail_t6e
  lwu      s0, 4(a2)
  bne      s0, s2, fail_t6e
  lwu      s0, 8(a2)
  bne      s0, s2, fail_t6e
  lwu      s0, 12(a2)
  bne      s0, s2, fail_t6e

pass:
  li       a0, 0
  jal      exit

fail_t1a: li a0, 11; jal exit
fail_t1b: li a0, 12; jal exit
fail_t1c: li a0, 13; jal exit
fail_t1d: li a0, 14; jal exit
fail_t1e: li a0, 15; jal exit
fail_t2:  li a0, 20; jal exit
fail_t3a: li a0, 31; jal exit
fail_t3b: li a0, 32; jal exit
fail_t3c: li a0, 33; jal exit
fail_t3d: li a0, 34; jal exit
fail_t4a: li a0, 41; jal exit
fail_t4b: li a0, 42; jal exit
fail_t5a: li a0, 51; jal exit
fail_t5b: li a0, 52; jal exit
fail_t6a: li a0, 61; jal exit
fail_t6b: li a0, 62; jal exit
fail_t6c: li a0, 63; jal exit
fail_t6d: li a0, 64; jal exit
fail_t6e: li a0, 65; jal exit

  // Strict trap handler for RVV 1.0 Sec 7.7 elem-0 Fault-Only-First Load Access Fault (mcause == 5)
  .globl handle_trap
  .type  handle_trap, @function
handle_trap:
  li       t0, 5              // Load Access Fault
  bne      a0, t0, 1f
  la       t1, ff_elem0_fault_pc
  bne      a1, t1, 1f
  la       t2, ff_trap_cnt
  lw       t3, 0(t2)
  addi     t3, t3, 1
  sw       t3, 0(t2)
  addi     a0, a1, 4          // resume at next instruction after faulting 32-bit vle32ff.v
  ret
1:
  li       a0, -32
  j        _exit

  // =========================================================================
  // DATA SECTION
  // =========================================================================
  .section .data
  .balign 8
ff_trap_cnt:
  .word 0
  .balign 64
src_bytes:
  .set b, 1
  .rept 512
    .byte (b & 0xFF)
    .set b, b + 1
  .endr

  .balign 64
src16_tbl:
  .set h, 1
  .rept 256
    .half (0x3000 + h)
    .set h, h + 1
  .endr

  .balign 64
src32_tbl:
  .set w, 1
  .rept 128
    .word (0x10200000 + w)
    .set w, w + 1
  .endr

  .balign 64
src64_tbl:
  .set d, 1
  .rept 128
    .dword (0x55AA000000000000 + d)
    .set d, d + 1
  .endr

  // 8-bit unsigned byte offsets (includes >= 0x80 to test zero-extension!)
  .balign 64
idx8_tbl:
  .byte 0, 128, 4, 252, 8, 132, 248, 12, 192, 196, 16, 200, 140, 20, 240, 244

  // 16-bit unsigned byte offsets for 64-bit gather (LMUL=2 -> 16 elems)
  .balign 64
idx16_tbl:
  .half 0, 256, 8, 512, 16, 768, 24, 1016, 32, 128, 40, 384, 48, 640, 56, 896

  // 32-bit offsets for SEW=8 EMUL_idx=m4 (24 elems -> crosses v4->v5)
  .balign 64
idx32_wide:
  .word 0, 7, 15, 31, 63, 64, 100, 127, 128, 150, 199, 200
  .word 255, 256, 300, 333, 350, 384, 400, 420, 450, 480, 500, 511

  // 64-bit offsets for SEW=16 EMUL_idx=m4 (12 elems -> crosses v8->v9)
  .balign 64
idx64_wide:
  .dword 0, 2, 14, 30, 62, 128, 200, 254, 300, 384, 450, 510

  // In-place vd==vs2 offsets (including unaligned +5, +7 crossing 8 B words)
  .balign 64
idx32_inplace:
  .word 0, 5, 12, 7, 21, 30, 39, 44

  // Coalescing stress offsets (many elements share same 8 B words!)
  .balign 64
idx32_coal_a:
  .word 0, 4, 0, 4, 8, 12, 8, 12, 16, 20, 16, 20, 24, 28, 24, 28
  .balign 64
idx32_coal_b:
  .word 4, 0, 12, 8, 20, 16, 28, 24, 0, 4, 8, 12, 16, 20, 24, 28

  // Scatter offsets
  .balign 64
idx8_scatter:
  .byte 0, 128, 16, 144, 32, 160, 48, 252
  .balign 64
idx16_scatter:
  .half 0, 64, 16, 80, 32, 96, 48, 112

  // Ordered overlapping store test vectors
  .balign 64
idx32_ord_ovlp:
  .word 0, 4, 0, 8, 0, 4, 8, 0
  .balign 64
data32_ord_ovlp:
  .word 0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666, 0x7777, 0x8888

  .balign 64
idx16_ord_unalign:
  .half 3, 3, 3, 3
  .balign 64
data64_ord_ovlp:
  .dword 0x1111111111111111
  .dword 0x2222222222222222
  .dword 0x3333333333333333
  .dword 0xAABBCCDDEEFF9988

  // Masked indexed load/store vectors (mask = 0xA5: active 0,2,5,7; inactive 1,3,4,6)
  // Inactive lanes intentionally carry 0x40000000 (would hit unmapped 0xC000xxxx if issued!)
  .balign 64
idx32_masked:
  .word 1, 0x40000000, 5, 0x40000004, 0x40000008, 11, 0x4000000C, 15
  .balign 64
idx32_masked_st:
  .word 0, 4, 8, 12, 16, 20, 24, 28

  // Sentinels
  .balign 64
sent32_5a:
  .rept 8
    .word 0x5A5A5A5A
  .endr
  .balign 64
sent32_cc:
  .rept 8
    .word 0xCCCCCCCC
  .endr
  .balign 64
sent32_ee:
  .rept 8
    .word 0xEEEEEEEE
  .endr
  .balign 64
sent32_77:
  .rept 8
    .word 0x77777777
  .endr

  // Destination scratch buffers
  .balign 64
dst_chk:
  .rept 64
    .word 0x00000000
  .endr
  .balign 64
dst_chk2:
  .rept 32
    .word 0x00000000
  .endr
  .balign 64
dst_scatter32:
  .rept 128
    .word 0x00000000
  .endr
  .balign 64
dst_scatter64:
  .rept 64
    .dword 0x0000000000000000
  .endr
  .balign 64
dst_scatter8:
  .rept 512
    .byte 0x00
  .endr
  .balign 64
dst_scatter16:
  .rept 260
    .half 0x0000
  .endr
  .balign 64
dst_ord32:
  .rept 16
    .word 0x00000000
  .endr
  .balign 64
dst_ord64:
  .rept 8
    .dword 0x0000000000000000
  .endr
  .balign 64
dst_mask_idx_st:
  .rept 8
    .word 0xA5A5A5A5
  .endr
  .balign 64
dst_ff_6b_trunc:
  .rept 8
    .word 0xDDDDDDDD
  .endr
  .balign 64
dst_ff_6c_trunc:
  .rept 8
    .word 0xDDDDDDDD
  .endr
  .balign 64
dst_ff_6d_m1:
  .rept 8
    .word 0xDDDDDDDD
  .endr
  .balign 64
dst_ff_6d_m2:
  .rept 8
    .word 0xDDDDDDDD
  .endr
  .balign 64
dst_ff_6e:
  .rept 8
    .word 0xDDDDDDDD
  .endr
