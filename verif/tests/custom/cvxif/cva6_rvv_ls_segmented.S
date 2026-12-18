// Copyright 2026
// Comprehensive RISC-V "V" Extension v1.0 Phase 2F Verification:
//   Segmented Load/Store (vlseg* / vsseg* / vlsseg* / vssseg* / vl{u,o}xseg* / vs{u,o}xseg* / vlseg*ff)
//
// Tests:
//   1. Unit-stride segmented AoS <-> SoA:
//      (1a) vlseg2e32 / vsseg2e32 (LMUL=2, vl=20, regs_per_field=2 crossing v4->v5 & v6->v7)
//      (1b) vlseg2e64 / vsseg2e64 (LMUL=1, vl=8)
//      (1c) vlseg3e8  / vsseg3e8  (RGB 3-byte AoS, vl=24, unaligned boundaries + coalescing)
//      (1d) vlseg4e8  / vsseg4e8  (RGBA 4-byte AoS, vl=32, 8 fields/word coalescing)
//      (1e) vlseg8e8  / vsseg8e8  (max NFIELDS=8, vl=16)
//      (1f) vlseg4e16 / vsseg4e16 (4x16-bit, vl=12)
//   2. Strided segmented:
//      (2a) vlsseg3e16 / vssseg3e16 (positive stride = +16B, padding untouched)
//      (2b) vlsseg2e32 / vssseg2e32 (negative stride = -16B + immediate RAW readback)
//   3. Indexed segmented:
//      (3a) vluxseg3ei16 / vsuxseg3ei16 (SEW=8, idx_eew=16 != sew, duplicate offsets coalescing)
//      (3b) vloxseg2ei8  (SEW=32, idx_eew=8 != sew, unsigned zero-ext >= 0x80)
//      (3c) vluxseg2ei64 (SEW=16, idx_eew=64 -> EMUL_idx=m4 crossing vs2 group v8->v9)
//      (3d) vsoxseg2ei32 (ordered overlapping fields across elements: last (i,f) wins!)
//   4. Unaligned base (+3) & v0.t masking on segmented load/store + masked-off faulting offsets
//   5. Segmented Fault-Only-First (vlseg*ff.v):
//      (5a) normal non-faulting vlseg4e8ff + unaligned vlseg2e32ff
//      (5b) vlseg4e32ff @ 0xBFFFFFE8: elem 1 faults on f=2 (0xC0000000) -> vl=1, atomic VRF
//      (5c) vlseg3e32ff @ 0xBFFFFFF2: unaligned crossing fault on elem 1 f=0 -> vl=1, atomic VRF
//      (5d) vlseg4e32ff @ 0xBFFFFFF8: elem 0 faults on f=2 -> vl unchanged, ZERO partial VRF writes!

  .section .text
  .globl main
main:
  // =========================================================================
  // TEST 1a: vlseg2e32.v / vsseg2e32.v (LMUL=2 -> regs_per_field=2, vl=20)
  //          Field 0 -> v4..v5, Field 1 -> v6..v7
  // =========================================================================
  vsetivli   t0, 20, e32, m2, ta, ma
  la         a0, src_seg2e32
  vlseg2e32.v v4, (a0)

  // Dump SoA fields separately via vse32.v (LMUL=2)
  la         a1, dst_soa0
  la         a2, dst_soa1
  vse32.v    v4, (a1)
  vse32.v    v6, (a2)
  // Re-interleave into dst_aos via vsseg2e32.v
  la         a3, dst_aos
  vsseg2e32.v v4, (a3)
  fence

  li         t1, 0
  li         t2, 20
chk_1a:
  slli       t3, t1, 3          // i * 8
  add        t4, a0, t3
  lwu        s0, 0(t4)          // expected field 0
  lwu        s1, 4(t4)          // expected field 1
  slli       t5, t1, 2          // i * 4
  add        t6, a1, t5
  lwu        s2, 0(t6)
  bne        s0, s2, fail_t1a
  add        t6, a2, t5
  lwu        s3, 0(t6)
  bne        s1, s3, fail_t1a
  // Check re-interleaved AoS
  add        t6, a3, t3
  lwu        s4, 0(t6)
  lwu        s5, 4(t6)
  bne        s0, s4, fail_t1a
  bne        s1, s5, fail_t1a
  addi       t1, t1, 1
  blt        t1, t2, chk_1a

  // =========================================================================
  // TEST 1b: vlseg2e64.v / vsseg2e64.v (LMUL=1, vl=8)
  // =========================================================================
  vsetivli   t0, 8, e64, m1, ta, ma
  la         a0, src_seg2e64
  vlseg2e64.v v4, (a0)
  la         a1, dst_soa0
  la         a2, dst_soa1
  vse64.v    v4, (a1)
  vse64.v    v5, (a2)
  la         a3, dst_aos
  vsseg2e64.v v4, (a3)
  fence

  li         t1, 0
  li         t2, 8
chk_1b:
  slli       t3, t1, 4          // i * 16
  add        t4, a0, t3
  ld         s0, 0(t4)
  ld         s1, 8(t4)
  slli       t5, t1, 3          // i * 8
  add        t6, a1, t5
  ld         s2, 0(t6)
  bne        s0, s2, fail_t1b
  add        t6, a2, t5
  ld         s3, 0(t6)
  bne        s1, s3, fail_t1b
  add        t6, a3, t3
  ld         s4, 0(t6)
  ld         s5, 8(t6)
  bne        s0, s4, fail_t1b
  bne        s1, s5, fail_t1b
  addi       t1, t1, 1
  blt        t1, t2, chk_1b

  // =========================================================================
  // TEST 1c: vlseg3e8.v / vsseg3e8.v (RGB 3-byte AoS, vl=24)
  // =========================================================================
  vsetivli   t0, 24, e8, m1, ta, ma
  la         a0, src_bytes
  vlseg3e8.v v1, (a0)
  la         a1, dst_soa0
  la         a2, dst_soa1
  la         a3, dst_soa2
  vse8.v     v1, (a1)
  vse8.v     v2, (a2)
  vse8.v     v3, (a3)
  la         a4, dst_aos
  vsseg3e8.v v1, (a4)
  fence

  li         t1, 0
  li         t2, 24
chk_1c:
  add        t3, t1, t1
  add        t3, t3, t1         // i * 3
  add        t4, a0, t3
  lbu        s0, 0(t4)
  lbu        s1, 1(t4)
  lbu        s2, 2(t4)
  add        t5, a1, t1
  lbu        s3, 0(t5)
  bne        s0, s3, fail_t1c
  add        t5, a2, t1
  lbu        s3, 0(t5)
  bne        s1, s3, fail_t1c
  add        t5, a3, t1
  lbu        s3, 0(t5)
  bne        s2, s3, fail_t1c
  add        t6, a4, t3
  lbu        s3, 0(t6)
  bne        s0, s3, fail_t1c
  lbu        s3, 1(t6)
  bne        s1, s3, fail_t1c
  lbu        s3, 2(t6)
  bne        s2, s3, fail_t1c
  addi       t1, t1, 1
  blt        t1, t2, chk_1c

  // =========================================================================
  // TEST 1d: vlseg4e8.v / vsseg4e8.v (RGBA 4-byte AoS, vl=32, 8 fields/word!)
  // =========================================================================
  li         t0, 32
  vsetvli    t0, t0, e8, m1, ta, ma
  la         a0, src_bytes
  vlseg4e8.v v4, (a0)
  la         a1, dst_soa0
  la         a2, dst_soa1
  la         a3, dst_soa2
  la         a4, dst_soa3
  vse8.v     v4, (a1)
  vse8.v     v5, (a2)
  vse8.v     v6, (a3)
  vse8.v     v7, (a4)
  la         a5, dst_aos
  vsseg4e8.v v4, (a5)
  fence

  li         t1, 0
  li         t2, 32
chk_1d:
  slli       t3, t1, 2
  add        t4, a0, t3
  lbu        s0, 0(t4)
  lbu        s1, 1(t4)
  lbu        s2, 2(t4)
  lbu        s3, 3(t4)
  add        t5, a1, t1
  lbu        s4, 0(t5)
  bne        s0, s4, fail_t1d
  add        t5, a2, t1
  lbu        s4, 0(t5)
  bne        s1, s4, fail_t1d
  add        t5, a3, t1
  lbu        s4, 0(t5)
  bne        s2, s4, fail_t1d
  add        t5, a4, t1
  lbu        s4, 0(t5)
  bne        s3, s4, fail_t1d
  add        t6, a5, t3
  lwu        s5, 0(t4)
  lwu        s6, 0(t6)
  bne        s5, s6, fail_t1d
  addi       t1, t1, 1
  blt        t1, t2, chk_1d

  // =========================================================================
  // TEST 1e: vlseg8e8.v / vsseg8e8.v (max NFIELDS=8, v8..v15, vl=16)
  // =========================================================================
  vsetivli   t0, 16, e8, m1, ta, ma
  la         a0, src_bytes
  vlseg8e8.v v8, (a0)
  // Check fields 0 and 7 via vmv.x.s (element 0) and full re-interleave via vsseg8e8.v
  vmv.x.s    s0, v8
  andi       s0, s0, 0xFF
  lbu        s1, 0(a0)
  bne        s0, s1, fail_t1e
  vmv.x.s    s0, v15
  andi       s0, s0, 0xFF
  lbu        s1, 7(a0)
  bne        s0, s1, fail_t1e

  la         a1, dst_aos
  vsseg8e8.v v8, (a1)
  fence
  li         t1, 0
  li         t2, 128            // 16 * 8 bytes
chk_1e:
  add        t3, a0, t1
  lbu        s0, 0(t3)
  add        t4, a1, t1
  lbu        s1, 0(t4)
  bne        s0, s1, fail_t1e
  addi       t1, t1, 1
  blt        t1, t2, chk_1e

  // =========================================================================
  // TEST 1f: vlseg4e16.v / vsseg4e16.v (4x16-bit, vl=12)
  // =========================================================================
  vsetivli   t0, 12, e16, m1, ta, ma
  la         a0, src_seg16
  vlseg4e16.v v4, (a0)
  la         a1, dst_aos
  vsseg4e16.v v4, (a1)
  fence
  li         t1, 0
  li         t2, 48             // 12 * 4 halfwords
chk_1f:
  slli       t3, t1, 1
  add        t4, a0, t3
  lhu        s0, 0(t4)
  add        t5, a1, t3
  lhu        s1, 0(t5)
  bne        s0, s1, fail_t1f
  addi       t1, t1, 1
  blt        t1, t2, chk_1f

  // =========================================================================
  // TEST 2a: vlsseg3e16.v / vssseg3e16.v (positive stride = +16B, vl=8)
  // =========================================================================
  vsetivli    t0, 8, e16, m1, ta, ma
  la          a0, src_strided_seg
  li          a1, 16
  vlsseg3e16.v v1, (a0), a1
  la          a2, dst_strided_pos
  vssseg3e16.v v1, (a2), a1
  fence

  li          t1, 0
  li          t2, 8
  li          s7, 0xAAAA
chk_2a:
  slli        t3, t1, 4         // i * 16
  add         t4, a0, t3
  add         t5, a2, t3
  lhu         s0, 0(t4); lhu s1, 0(t5); bne s0, s1, fail_t2a
  lhu         s0, 2(t4); lhu s1, 2(t5); bne s0, s1, fail_t2a
  lhu         s0, 4(t4); lhu s1, 4(t5); bne s0, s1, fail_t2a
  // Padding halfwords at +6, +8, +14 MUST remain sentinel 0xAAAA
  lhu         s1, 6(t5); bne s1, s7, fail_t2a
  lhu         s1, 8(t5); bne s1, s7, fail_t2a
  lhu         s1, 14(t5); bne s1, s7, fail_t2a
  addi        t1, t1, 1
  blt         t1, t2, chk_2a

  // =========================================================================
  // TEST 2b: vlsseg2e32.v / vssseg2e32.v (NEGATIVE stride = -16B, vl=8)
  //          + immediate RAW readback (NO fence!)
  // =========================================================================
  vsetivli    t0, 8, e32, m1, ta, ma
  la          a0, src_strided_seg
  addi        a0, a0, 112       // element 7 address (7 * 16 = 112)
  li          a1, -16
  vlsseg2e32.v v4, (a0), a1     // v4[k] = src[(7-k)*16 + 0], v5[k] = src[(7-k)*16 + 4]

  la          a2, dst_strided_neg
  addi        a3, a2, 112
  vssseg2e32.v v4, (a3), a1     // reverses back to forward order!
  li          a4, 16
  vlsseg2e32.v v6, (a2), a4     // immediate RAW load (NO fence!)
  la          a5, dst_soa0
  la          a6, dst_soa1
  vse32.v     v6, (a5)
  vse32.v     v7, (a6)
  fence

  la          a0, src_strided_seg
  li          t1, 0
  li          t2, 8
chk_2b:
  slli        t3, t1, 4
  add         t4, a0, t3
  lwu         s0, 0(t4)
  lwu         s1, 4(t4)
  slli        t5, t1, 2
  add         t6, a5, t5
  lwu         s2, 0(t6)
  bne         s0, s2, fail_t2b
  add         t6, a6, t5
  lwu         s3, 0(t6)
  bne         s1, s3, fail_t2b
  addi        t1, t1, 1
  blt         t1, t2, chk_2b

  // =========================================================================
  // TEST 3a: vluxseg3ei16.v / vsuxseg3ei16.v (SEW=8, idx_eew=16 != sew, vl=12)
  //          Includes duplicate offsets for EARTH coalescing!
  // =========================================================================
  vsetivli    t0, 12, e16, m2, ta, ma
  la          a0, idx16_seg3
  vle16.v     v10, (a0)

  vsetivli    t0, 12, e8, m1, ta, ma
  la          a1, src_bytes
  vluxseg3ei16.v v1, (a1), v10
  la          a2, dst_soa0
  la          a3, dst_soa1
  la          a4, dst_soa2
  vse8.v      v1, (a2)
  vse8.v      v2, (a3)
  vse8.v      v3, (a4)

  // Scatter into dst_idx_seg3 with unique offsets and immediately gather back (NO fence!)
  vsetivli    t0, 12, e16, m2, ta, ma
  la          a5, idx16_seg3_uniq
  vle16.v     v12, (a5)
  vsetivli    t0, 12, e8, m1, ta, ma
  la          a6, dst_idx_seg3
  vsuxseg3ei16.v v1, (a6), v12
  vluxseg3ei16.v v4, (a6), v12
  la          a7, dst_aos
  vsseg3e8.v  v4, (a7)
  fence

  li          t1, 0
  li          t2, 12
chk_3a:
  slli        t3, t1, 1
  add         t3, a0, t3
  lhu         t4, 0(t3)
  add         t5, a1, t4
  lbu         s0, 0(t5)
  lbu         s1, 1(t5)
  lbu         s2, 2(t5)
  add         t6, a2, t1; lbu s3, 0(t6); bne s0, s3, fail_t3a
  add         t6, a3, t1; lbu s3, 0(t6); bne s1, s3, fail_t3a
  add         t6, a4, t1; lbu s3, 0(t6); bne s2, s3, fail_t3a
  // Check gathered-back dst_aos (3 bytes per elem)
  add         t6, t1, t1
  add         t6, t6, t1
  add         t6, a7, t6
  lbu         s3, 0(t6); bne s0, s3, fail_t3a
  lbu         s3, 1(t6); bne s1, s3, fail_t3a
  lbu         s3, 2(t6); bne s2, s3, fail_t3a
  addi        t1, t1, 1
  blt         t1, t2, chk_3a

  // =========================================================================
  // TEST 3b: vloxseg2ei8.v (SEW=32, idx_eew=8 != sew, unsigned offsets >= 0x80)
  // =========================================================================
  vsetivli    t0, 8, e8, mf4, ta, ma
  la          a0, idx8_seg2
  vle8.v      v10, (a0)

  vsetivli    t0, 8, e32, m1, ta, ma
  la          a1, src_seg2e32
  vloxseg2ei8.v v4, (a1), v10
  la          a2, dst_soa0
  la          a3, dst_soa1
  vse32.v     v4, (a2)
  vse32.v     v5, (a3)
  fence

  li          t1, 0
  li          t2, 8
chk_3b:
  add         t3, a0, t1
  lbu         t4, 0(t3)         // unsigned 8-bit offset (>= 0x80 tested!)
  add         t5, a1, t4
  lwu         s0, 0(t5)
  lwu         s1, 4(t5)
  slli        t6, t1, 2
  add         t3, a2, t6; lwu s2, 0(t3); bne s0, s2, fail_t3b
  add         t3, a3, t6; lwu s3, 0(t3); bne s1, s3, fail_t3b
  addi        t1, t1, 1
  blt         t1, t2, chk_3b

  // =========================================================================
  // TEST 3c: vluxseg2ei64.v (SEW=16, idx_eew=64 -> EMUL_idx=m4, vl=10, vs2=v8..v11)
  // =========================================================================
  vsetivli    t0, 10, e64, m4, ta, ma
  la          a0, idx64_seg2
  vle64.v     v8, (a0)          // crosses v8 -> v9

  vsetivli    t0, 10, e16, m1, ta, ma
  la          a1, src_seg16
  vluxseg2ei64.v v2, (a1), v8
  la          a2, dst_soa0
  la          a3, dst_soa1
  vse16.v     v2, (a2)
  vse16.v     v3, (a3)
  fence

  li          t1, 0
  li          t2, 10
chk_3c:
  slli        t3, t1, 3
  add         t3, a0, t3
  ld          t4, 0(t3)
  add         t5, a1, t4
  lhu         s0, 0(t5)
  lhu         s1, 2(t5)
  slli        t6, t1, 1
  add         t3, a2, t6; lhu s2, 0(t3); bne s0, s2, fail_t3c
  add         t3, a3, t6; lhu s3, 0(t3); bne s1, s3, fail_t3c
  addi        t1, t1, 1
  blt         t1, t2, chk_3c

  // =========================================================================
  // TEST 3d: vsoxseg2ei32.v Ordered Overlapping Segmented Store ("Last (i,f) Wins")
  //   vs2 = [0, 4, 8, 4]
  //   f0  = [0x1000, 0x2000, 0x3000, 0x4000]
  //   f1  = [0x1001, 0x2001, 0x3001, 0x4001]
  //   Expected final memory: [0]=0x1000, [4]=0x4000, [8]=0x4001, [12]=0x3001
  // =========================================================================
  vsetivli    t0, 4, e32, m1, ta, ma
  la          a0, idx32_ord_seg
  la          a1, data32_ord_f0
  la          a2, data32_ord_f1
  vle32.v     v10, (a0)
  vle32.v     v4, (a1)
  vle32.v     v5, (a2)
  la          a3, dst_ord_seg
  vsoxseg2ei32.v v4, (a3), v10
  vle32.v     v6, (a3)          // immediate RAW readback (NO fence!)
  la          a4, dst_soa0
  vse32.v     v6, (a4)
  fence

  lwu         s0, 0(a4);  li s1, 0x1000; bne s0, s1, fail_t3d
  lwu         s0, 4(a4);  li s1, 0x4000; bne s0, s1, fail_t3d
  lwu         s0, 8(a4);  li s1, 0x4001; bne s0, s1, fail_t3d
  lwu         s0, 12(a4); li s1, 0x3001; bne s0, s1, fail_t3d

  // =========================================================================
  // TEST 4a: Unaligned Base (+3) vlseg2e32.v / vsseg2e32.v (vl=8)
  // =========================================================================
  vsetivli    t0, 8, e32, m1, ta, ma
  la          a0, src_bytes
  addi        a0, a0, 3
  vlseg2e32.v v4, (a0)
  la          a1, dst_unalign_seg
  addi        a1, a1, 3
  vsseg2e32.v v4, (a1)
  fence

  li          t1, 0
  li          t2, 64            // 8 * 2 * 4 = 64 bytes
chk_4a:
  add         t3, a0, t1; lbu s0, 0(t3)
  add         t4, a1, t1; lbu s1, 0(t4)
  bne         s0, s1, fail_t4a
  addi        t1, t1, 1
  blt         t1, t2, chk_4a

  // =========================================================================
  // TEST 4b & 4c: v0.t Masked vlseg3e32 / vsseg3e32 + Masked vluxseg2ei32 w/ Faulting Inactive Offsets
  // =========================================================================
  vsetivli    t0, 8, e8, m1, ta, ma
  li          t1, 0xA5          // active: 0, 2, 5, 7; inactive: 1, 3, 4, 6
  vmv.s.x     v0, t1

  vsetivli    t0, 8, e32, m1, ta, ma
  la          a0, sent32_5a
  vle32.v     v4, (a0)
  vle32.v     v5, (a0)
  vle32.v     v6, (a0)

  la          a1, src_seg3e32
  vlseg3e32.v v4, (a1), v0.t
  la          a2, dst_soa0
  la          a3, dst_soa1
  la          a4, dst_soa2
  vse32.v     v4, (a2)
  vse32.v     v5, (a3)
  vse32.v     v6, (a4)
  la          a5, dst_mask_seg_st
  vsseg3e32.v v4, (a5), v0.t
  fence

  li          s7, 0x5A5A5A5A
  li          s6, 0xA5A5A5A5
  // Inactive lane 1, 3, 4, 6 must remain 0x5A5A5A5A in v4,v5,v6 and 0xA5A5A5A5 in dst_mask_seg_st
  lwu s0, 4(a2);  bne s0, s7, fail_t4b
  lwu s0, 4(a3);  bne s0, s7, fail_t4b
  lwu s0, 4(a4);  bne s0, s7, fail_t4b
  lwu s0, 12(a5); bne s0, s6, fail_t4b   // elem 1 f0 (1*12+0)
  lwu s0, 16(a5); bne s0, s6, fail_t4b   // elem 1 f1 (1*12+4)
  lwu s0, 20(a5); bne s0, s6, fail_t4b   // elem 1 f2 (1*12+8)
  lwu s0, 36(a5); bne s0, s6, fail_t4b   // elem 3 f0
  // Active lane 0 (elem 0: offsets 0, 4, 8) and lane 2 (offsets 24, 28, 32)
  lwu s0, 0(a1);  lwu s1, 0(a2);  bne s0, s1, fail_t4b
  lwu s0, 4(a1);  lwu s1, 0(a3);  bne s0, s1, fail_t4b
  lwu s0, 8(a1);  lwu s1, 0(a4);  bne s0, s1, fail_t4b
  lwu s0, 24(a1); lwu s1, 24(a5); bne s0, s1, fail_t4b
  lwu s0, 28(a1); lwu s1, 28(a5); bne s0, s1, fail_t4b
  lwu s0, 32(a1); lwu s1, 32(a5); bne s0, s1, fail_t4b

  // 4c: Masked vluxseg2ei32.v with 0x40000000 unmapped offsets in masked-off lanes (ZERO faults!)
  la          a0, idx32_mask_seg
  vle32.v     v10, (a0)
  la          a1, sent32_5a
  vle32.v     v4, (a1)
  vle32.v     v5, (a1)
  la          a2, src_seg2e32
  vluxseg2ei32.v v4, (a2), v10, v0.t
  la          a3, dst_soa0
  la          a4, dst_soa1
  vse32.v     v4, (a3)
  vse32.v     v5, (a4)
  fence
  lwu s0, 0(a2);  lwu s1, 0(a3); bne s0, s1, fail_t4c
  lwu s0, 4(a2);  lwu s1, 0(a4); bne s0, s1, fail_t4c
  lwu s0, 4(a3);  bne s0, s7, fail_t4c
  lwu s0, 4(a4);  bne s0, s7, fail_t4c

  // =========================================================================
  // TEST 5a: Normal Non-Faulting vlseg4e8ff.v & Unaligned (+3) vlseg2e32ff.v
  // =========================================================================
  vsetivli      t0, 16, e8, m1, ta, ma
  la            a0, src_bytes
  vlseg4e8ff.v  v4, (a0)
  la            a1, dst_aos
  vsseg4e8.v    v4, (a1)
  fence
  li            t1, 0
  li            t2, 64
chk_5a_8:
  add           t3, a0, t1; lbu s0, 0(t3)
  add           t4, a1, t1; lbu s1, 0(t4)
  bne           s0, s1, fail_t5a
  addi          t1, t1, 1
  blt           t1, t2, chk_5a_8

  vsetivli      t0, 6, e32, m1, ta, ma
  la            a0, src_bytes
  addi          a0, a0, 3
  vlseg2e32ff.v v4, (a0)
  la            a1, dst_unalign_seg
  addi          a1, a1, 3
  vsseg2e32.v   v4, (a1)
  fence
  li            t1, 0
  li            t2, 48
chk_5a_32:
  add           t3, a0, t1; lbu s0, 0(t3)
  add           t4, a1, t1; lbu s1, 0(t4)
  bne           s0, s1, fail_t5a
  addi          t1, t1, 1
  blt           t1, t2, chk_5a_32

  // =========================================================================
  // TEST 5b: vlseg4e32ff.v Aligned Multi-Field Boundary Truncation
  //          Start at 0xBFFFFFE8 (24 valid bytes before 0xC0000000):
  //          elem 0 (16B): 0xBFFFFFE8..0xBFFFFFF7 -> ALL 4 fields valid!
  //          elem 1 (16B): f0=FFF8 (valid), f1=FFFC (valid), f2=C0000000 (FAULTS!)
  //          -> vl truncated 4->1; elem 0 committed; elem 1 f0..f3 UNTOUCHED (atomic)!
  // =========================================================================
  li            a0, 0xBFFFFFE8
  li            t0, 0xAA000001; sw t0,  0(a0)
  li            t0, 0xAA000002; sw t0,  4(a0)
  li            t0, 0xAA000003; sw t0,  8(a0)
  li            t0, 0xAA000004; sw t0, 12(a0)
  li            t0, 0xBAD10001; sw t0, 16(a0)   // elem 1 f0 (must NOT leak to VRF!)
  li            t0, 0xBAD10002; sw t0, 20(a0)   // elem 1 f1 (must NOT leak to VRF!)
  fence

  vsetivli      t0, 4, e32, m1, ta, ma
  la            a1, sent32_cc
  vle32.v       v4, (a1)
  vle32.v       v5, (a1)
  vle32.v       v6, (a1)
  vle32.v       v7, (a1)

  vlseg4e32ff.v v4, (a0)

  // Immediately store using truncated vl (NO vsetvli!) into sentinel 0xDDDDDDDD buffer
  la            a2, dst_ff_5b
  vsseg4e32.v   v4, (a2)
  fence

  // elem 0 (offsets 0..12) MUST equal 0xAA000001..4; elem 1 (offsets 16..28) MUST stay 0xDDDDDDDD (vl==1!)
  lwu s0,  0(a2); li s1, 0xAA000001; bne s0, s1, fail_t5b
  lwu s0,  4(a2); li s1, 0xAA000002; bne s0, s1, fail_t5b
  lwu s0,  8(a2); li s1, 0xAA000003; bne s0, s1, fail_t5b
  lwu s0, 12(a2); li s1, 0xAA000004; bne s0, s1, fail_t5b
  li  s2, 0xDDDDDDDD
  lwu s0, 16(a2); bne s0, s2, fail_t5b
  lwu s0, 20(a2); bne s0, s2, fail_t5b

  // Restore vl=4 and verify elem 1 of v4..v7 STILL holds sentinel 0xCCCCCCCC (ZERO partial write of f0/f1!)
  vsetivli      t0, 4, e32, m1, ta, ma
  la            a3, dst_soa0
  la            a4, dst_soa1
  la            a5, dst_soa2
  la            a6, dst_soa3
  vse32.v       v4, (a3)
  vse32.v       v5, (a4)
  vse32.v       v6, (a5)
  vse32.v       v7, (a6)
  fence
  li  s2, 0xCCCCCCCC
  lwu s0, 4(a3); bne s0, s2, fail_t5b
  lwu s0, 4(a4); bne s0, s2, fail_t5b
  lwu s0, 4(a5); bne s0, s2, fail_t5b
  lwu s0, 4(a6); bne s0, s2, fail_t5b

  // =========================================================================
  // TEST 5c: vlseg3e32ff.v UNALIGNED Crossing Boundary (0xBFFFFFF2 -> 0xC0000000)
  //          elem 0 (12B): 0xBFFFFFF2..0xBFFFFFFD (f1 crosses 8B word -> valid!)
  //          elem 1 (12B): f0 crosses 0xBFFFFFFE..0xC0000001 (sub0 valid, sub1 FAULTS!)
  //          -> vl truncated 4->1; elem 0 committed; elem 1 UNTOUCHED!
  // =========================================================================
  li            a0, 0xBFFFFFF2
  li            t0, 0x11; sb t0,  0(a0)
  li            t0, 0x22; sb t0,  1(a0)
  li            t0, 0x33; sb t0,  2(a0)
  li            t0, 0x44; sb t0,  3(a0)
  li            t0, 0x55; sb t0,  4(a0)
  li            t0, 0x66; sb t0,  5(a0)
  li            t0, 0x77; sb t0,  6(a0)
  li            t0, 0x88; sb t0,  7(a0)
  li            t0, 0x99; sb t0,  8(a0)
  li            t0, 0xAA; sb t0,  9(a0)
  li            t0, 0xBB; sb t0, 10(a0)
  li            t0, 0xCC; sb t0, 11(a0)
  li            t0, 0xDE; sb t0, 12(a0)         // elem 1 f0 sub0 (must NOT leak!)
  li            t0, 0xAD; sb t0, 13(a0)
  fence

  vsetivli      t0, 4, e32, m1, ta, ma
  la            a1, sent32_ee
  vle32.v       v4, (a1)
  vle32.v       v5, (a1)
  vle32.v       v6, (a1)

  vlseg3e32ff.v v4, (a0)

  la            a2, dst_ff_5c
  vsseg3e32.v   v4, (a2)
  fence

  lwu s0, 0(a2);  li s1, 0x44332211; bne s0, s1, fail_t5c
  lwu s0, 4(a2);  li s1, 0x88776655; bne s0, s1, fail_t5c
  lwu s0, 8(a2);  li s1, 0xCCBBAA99; bne s0, s1, fail_t5c
  li  s2, 0xDDDDDDDD
  lwu s0, 12(a2); bne s0, s2, fail_t5c          // proves vl == 1!

  // Verify v4[1]..v6[1] STILL equal 0xEEEEEEEE
  vsetivli      t0, 4, e32, m1, ta, ma
  la            a3, dst_soa0
  vse32.v       v4, (a3)
  fence
  li  s2, 0xEEEEEEEE
  lwu s0, 4(a3);  bne s0, s2, fail_t5c

  // =========================================================================
  // TEST 5d: vlseg4e32ff.v Element-0 Mid-Field Fault (0xBFFFFFF8)
  //          elem 0: f0=FFF8 (valid), f1=FFFC (valid), f2=C0000000 (FAULTS!)
  //          -> vl STAYS 4, v4..v7 COMPLETELY UNTOUCHED (0x77777777), vlsu_ff_exc_cnt == 1!
  // =========================================================================
  vsetivli      t0, 4, e32, m1, ta, ma
  la            a1, sent32_77
  vle32.v       v4, (a1)
  vle32.v       v5, (a1)
  vle32.v       v6, (a1)
  vle32.v       v7, (a1)

  li            a0, 0xBFFFFFF8
ff_elem0_fault_pc:
  vlseg4e32ff.v v4, (a0)

  // Verify synchronous Load Access Fault trap (mcause == 5, mepc == ff_elem0_fault_pc) fired exactly once
  la            t0, ff_trap_cnt
  lw            t1, 0(t0)
  li            t2, 1
  bne           t1, t2, fail_t5d

  la            a2, dst_ff_5d
  vsseg4e32.v   v4, (a2)                        // MUST store all 4x4=16 sentinel words (vl stayed 4!)
  fence

  li            t1, 0
  li            t2, 16
  li            s2, 0x77777777
chk_5d:
  slli          t3, t1, 2
  add           t4, a2, t3
  lwu           s0, 0(t4)
  bne           s0, s2, fail_t5d
  addi          t1, t1, 1
  blt           t1, t2, chk_5d

pass:
  li            a0, 0
  jal           exit

fail_t1a: li a0, 11; jal exit
fail_t1b: li a0, 12; jal exit
fail_t1c: li a0, 13; jal exit
fail_t1d: li a0, 14; jal exit
fail_t1e: li a0, 15; jal exit
fail_t1f: li a0, 16; jal exit
fail_t2a: li a0, 21; jal exit
fail_t2b: li a0, 22; jal exit
fail_t3a: li a0, 31; jal exit
fail_t3b: li a0, 32; jal exit
fail_t3c: li a0, 33; jal exit
fail_t3d: li a0, 34; jal exit
fail_t4a: li a0, 41; jal exit
fail_t4b: li a0, 42; jal exit
fail_t4c: li a0, 43; jal exit
fail_t5a: li a0, 51; jal exit
fail_t5b: li a0, 52; jal exit
fail_t5c: li a0, 53; jal exit
fail_t5d: li a0, 54; jal exit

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
  addi     a0, a1, 4          // resume at next instruction after faulting 32-bit vlseg4e32ff.v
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
  .rept 256
    .byte (b & 0xFF)
    .set b, b + 1
  .endr

  .balign 64
src_seg16:
  .set h, 1
  .rept 128
    .half (0x4100 + h)
    .set h, h + 1
  .endr

  .balign 64
src_seg2e32:
  .set w, 1
  .rept 80
    .word (0x20100000 + w)
    .set w, w + 1
  .endr

  .balign 64
src_seg3e32:
  .set w, 1
  .rept 32
    .word (0x30200000 + w)
    .set w, w + 1
  .endr

  .balign 64
src_seg2e64:
  .set d, 1
  .rept 20
    .dword (0x66BB000000000000 + d)
    .set d, d + 1
  .endr

  // 8 structs x 16 bytes (stride=16)
  .balign 64
src_strided_seg:
  .set s, 1
  .rept 32
    .word (0x70000000 + s)
    .set s, s + 1
  .endr

  // Indexed segmented offset tables
  .balign 64
idx16_seg3:
  .half 0, 3, 0, 3, 6, 9, 6, 9, 12, 15, 24, 30
  .balign 64
idx16_seg3_uniq:
  .half 0, 3, 6, 9, 12, 15, 18, 21, 24, 27, 30, 33

  .balign 64
idx8_seg2:
  .byte 0, 128, 8, 136, 16, 240, 24, 248

  .balign 64
idx64_seg2:
  .dword 0, 4, 16, 20, 32, 64, 80, 96, 128, 144

  .balign 64
idx32_ord_seg:
  .word 0, 4, 8, 4
  .balign 64
data32_ord_f0:
  .word 0x1000, 0x2000, 0x3000, 0x4000
  .balign 64
data32_ord_f1:
  .word 0x1001, 0x2001, 0x3001, 0x4001

  // Masked indexed segmented (inactive lanes carry faulting 0x40000000)
  .balign 64
idx32_mask_seg:
  .word 0, 0x40000000, 16, 0x40000008, 0x40000010, 32, 0x40000018, 48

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

  // Scratch destination buffers
  .balign 64
dst_soa0:
  .rept 32
    .word 0
  .endr
  .balign 64
dst_soa1:
  .rept 32
    .word 0
  .endr
  .balign 64
dst_soa2:
  .rept 32
    .word 0
  .endr
  .balign 64
dst_soa3:
  .rept 32
    .word 0
  .endr
  .balign 64
dst_aos:
  .rept 64
    .word 0
  .endr
  .balign 64
dst_strided_pos:
  .rept 64
    .half 0xAAAA
  .endr
  .balign 64
dst_strided_neg:
  .rept 32
    .word 0
  .endr
  .balign 64
dst_idx_seg3:
  .rept 64
    .byte 0
  .endr
  .balign 64
dst_ord_seg:
  .rept 16
    .word 0
  .endr
  .balign 64
dst_unalign_seg:
  .rept 32
    .word 0
  .endr
  .balign 64
dst_mask_seg_st:
  .rept 32
    .word 0xA5A5A5A5
  .endr
  .balign 64
dst_ff_5b:
  .rept 16
    .word 0xDDDDDDDD
  .endr
  .balign 64
dst_ff_5c:
  .rept 16
    .word 0xDDDDDDDD
  .endr
  .balign 64
dst_ff_5d:
  .rept 16
    .word 0xDDDDDDDD
  .endr
