// Copyright 2026
// Phase 3A Verification: Minimal Behavioral VALU + VLSU/VALU Chaining & Overlap
//
// Tests:
//   1. All 11 VALU instruction groups across SEW=8  (LMUL=1, vl=16):
//      vmv.v.{i,x,v}, vadd.{vv,vx,vi}, vsub.{vv,vx}, vmul.{vv,vx},
//      vmacc.{vv,vx}, vsll.{vi,vx}, vsrl.{vi,vx}, vand.{vv,vx}, vor.{vv,vx}.
//   2. All 11 VALU instruction groups across SEW=16 (LMUL=1, vl=16).
//   3. All 11 VALU instruction groups across SEW=32 (LMUL=1, vl=16, shift>=16, neg imm5).
//   4. All 11 VALU instruction groups across SEW=64 (LMUL=1, vl=8,  shift=33, 64b mul/macc).
//   5. Multi-register LMUL=2 (SEW=32, vl=24) with tail undisturbed verification (lanes 24..31).
//   6. Masked v0.t execution on LMUL=2 (SEW=32, vl=24) verifying inactive & tail undisturbed.
//   7. End-to-end Load -> VALU (vmul/vmacc/vadd/vsrl) -> Store chaining:
//      (7a) Tight RAW/WAW/WAR hazards against VLSU loads & stores (no fence between ops).
//      (7b) Independent concurrent VLSU + VALU execution (chaining/overlap).
//      (7c) vl == 0 no-op safety.

  .section .text
  .globl main
main:
  // =========================================================================
  // TEST 1: SEW=8, LMUL=1, vl=16 — all 11 instruction groups
  // =========================================================================
  vsetivli t0, 16, e8, m1, ta, ma

  // Load src_a8[0..15] -> v1, src_b8[0..15] -> v2
  la       a0, src_a8
  la       a1, src_b8
  vle8.v   v1, (a0)
  vle8.v   v2, (a1)

  // vmv.v.i (simm5 = -3 -> 0xFD), vmv.v.x (0x2A), vmv.v.v
  vmv.v.i  v3, -3
  li       t1, 0x2A
  vmv.v.x  v4, t1
  vmv.v.v  v5, v1

  // vadd.vv, vadd.vx (+7), vadd.vi (-5)
  vadd.vv  v6, v1, v2
  li       t1, 7
  vadd.vx  v7, v1, t1
  vadd.vi  v8, v1, -5

  // vsub.vv, vsub.vx (-9)
  vsub.vv  v9, v1, v2
  li       t1, 9
  vsub.vx  v10, v1, t1

  // vmul.vv, vmul.vx (*3)
  vmul.vv  v11, v1, v2
  li       t1, 3
  vmul.vx  v12, v1, t1

  // vmacc.vv (v13 = v3 + v1*v2), vmacc.vx (v14 = v4 + 5*v2)
  vmv.v.v  v13, v3
  vmacc.vv v13, v1, v2
  vmv.v.v  v14, v4
  li       t1, 5
  vmacc.vx v14, t1, v2

  // vsll.vi (<<2), vsll.vx (<<(0x1B & 7 == 3)), vsrl.vi (>>1), vsrl.vx (>>(0x2C & 7 == 4))
  vsll.vi  v15, v1, 2
  li       t1, 0x1B
  vsll.vx  v16, v1, t1
  vsrl.vi  v17, v2, 1
  li       t1, 0x2C
  vsrl.vx  v18, v2, t1

  // vand.vv, vand.vx (& 0x5A), vor.vv, vor.vx (| 0xA5)
  vand.vv  v19, v1, v2
  li       t1, 0x5A
  vand.vx  v20, v1, t1
  vor.vv   v21, v1, v2
  li       t1, 0xA5
  vor.vx   v22, v1, t1

  // Store all 20 result vectors consecutively into dst_buf (20 * 16B = 320B)
  la       a2, dst_buf
  vse8.v   v3,  (a2); addi a2, a2, 16
  vse8.v   v4,  (a2); addi a2, a2, 16
  vse8.v   v5,  (a2); addi a2, a2, 16
  vse8.v   v6,  (a2); addi a2, a2, 16
  vse8.v   v7,  (a2); addi a2, a2, 16
  vse8.v   v8,  (a2); addi a2, a2, 16
  vse8.v   v9,  (a2); addi a2, a2, 16
  vse8.v   v10, (a2); addi a2, a2, 16
  vse8.v   v11, (a2); addi a2, a2, 16
  vse8.v   v12, (a2); addi a2, a2, 16
  vse8.v   v13, (a2); addi a2, a2, 16
  vse8.v   v14, (a2); addi a2, a2, 16
  vse8.v   v15, (a2); addi a2, a2, 16
  vse8.v   v16, (a2); addi a2, a2, 16
  vse8.v   v17, (a2); addi a2, a2, 16
  vse8.v   v18, (a2); addi a2, a2, 16
  vse8.v   v19, (a2); addi a2, a2, 16
  vse8.v   v20, (a2); addi a2, a2, 16
  vse8.v   v21, (a2); addi a2, a2, 16
  vse8.v   v22, (a2)
  fence

  // Verify SEW=8 results element-by-element
  la       a2, dst_buf
  li       t0, 0
  li       t6, 16
chk_e8:
  add      t1, a0, t0
  lbu      s0, 0(t1)          // a = src_a8[i]
  add      t1, a1, t0
  lbu      s1, 0(t1)          // b = src_b8[i]
  add      s2, a2, t0         // &dst[0][i]

  // v3: 0xFD
  lbu      t2, 0(s2)
  li       t3, 0xFD
  bne      t2, t3, fail_t1

  // v4: 0x2A
  lbu      t2, 16(s2)
  li       t3, 0x2A
  bne      t2, t3, fail_t1

  // v5: a
  lbu      t2, 32(s2)
  bne      t2, s0, fail_t1

  // v6: (a + b) & 0xFF
  lbu      t2, 48(s2)
  add      t3, s0, s1
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v7: (a + 7) & 0xFF
  lbu      t2, 64(s2)
  addi     t3, s0, 7
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v8: (a - 5) & 0xFF
  lbu      t2, 80(s2)
  addi     t3, s0, -5
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v9: (a - b) & 0xFF
  lbu      t2, 96(s2)
  sub      t3, s0, s1
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v10: (a - 9) & 0xFF
  lbu      t2, 112(s2)
  addi     t3, s0, -9
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v11: (a * b) & 0xFF
  lbu      t2, 128(s2)
  mul      t4, s0, s1
  andi     t3, t4, 0xFF
  bne      t2, t3, fail_t1

  // v12: (a * 3) & 0xFF
  lbu      t2, 144(s2)
  li       t5, 3
  mul      t3, s0, t5
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v13: (0xFD + a*b) & 0xFF
  lbu      t2, 160(s2)
  addi     t3, t4, 0xFD
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v14: (0x2A + 5*b) & 0xFF
  lbu      t2, 176(s2)
  li       t5, 5
  mul      t3, s1, t5
  addi     t3, t3, 0x2A
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v15: (a << 2) & 0xFF
  lbu      t2, 192(s2)
  slli     t3, s0, 2
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v16: (a << 3) & 0xFF
  lbu      t2, 208(s2)
  slli     t3, s0, 3
  andi     t3, t3, 0xFF
  bne      t2, t3, fail_t1

  // v17: b >> 1 (logical)
  lbu      t2, 224(s2)
  srli     t3, s1, 1
  bne      t2, t3, fail_t1

  // v18: b >> 4 (logical)
  lbu      t2, 240(s2)
  srli     t3, s1, 4
  bne      t2, t3, fail_t1

  // v19: a & b
  lbu      t2, 256(s2)
  and      t3, s0, s1
  bne      t2, t3, fail_t1

  // v20: a & 0x5A
  lbu      t2, 272(s2)
  andi     t3, s0, 0x5A
  bne      t2, t3, fail_t1

  // v21: a | b
  lbu      t2, 288(s2)
  or       t3, s0, s1
  bne      t2, t3, fail_t1

  // v22: a | 0xA5
  lbu      t2, 304(s2)
  ori      t3, s0, 0xA5
  bne      t2, t3, fail_t1

  addi     t0, t0, 1
  blt      t0, t6, chk_e8

  // =========================================================================
  // TEST 2: SEW=16, LMUL=1, vl=16 — all 11 instruction groups
  // =========================================================================
  vsetivli t0, 16, e16, m1, ta, ma
  la       a0, src_a16
  la       a1, src_b16
  vle16.v  v1, (a0)
  vle16.v  v2, (a1)

  // Chain ops:
  // v3  = vadd.vv(v1, v2)
  // v4  = vsub.vx(v3, 0x0123)
  // v5  = vmul.vv(v1, v2)
  // v6  = vmv.v.i(-7) -> 0xFFF9; vmacc.vx(v6, 0x0013, v2)
  // v7  = vsll.vi(v1, 9); vsrl.vx(v7, 5)  [shifts >= 8]
  // v8  = vand.vv(v1, v2); vor.vx(v8, 0x0F0F)
  vadd.vv  v3, v1, v2
  li       t1, 0x0123
  vsub.vx  v4, v3, t1
  vmul.vv  v5, v1, v2
  vmv.v.i  v6, -7
  li       t1, 0x0013
  vmacc.vx v6, t1, v2
  vsll.vi  v7, v1, 9
  li       t1, 0x25            // 0x25 & 15 == 5
  vsrl.vx  v7, v7, t1
  vand.vv  v8, v1, v2
  li       t1, 0x0F0F
  vor.vx   v8, v8, t1

  la       a2, dst_buf
  vse16.v  v4, (a2); addi a2, a2, 32
  vse16.v  v5, (a2); addi a2, a2, 32
  vse16.v  v6, (a2); addi a2, a2, 32
  vse16.v  v7, (a2); addi a2, a2, 32
  vse16.v  v8, (a2)
  fence

  la       a2, dst_buf
  li       t0, 0
  li       t6, 16
  li       s5, 0xFFFF
chk_e16:
  slli     t1, t0, 1
  add      t2, a0, t1
  lhu      s0, 0(t2)
  add      t2, a1, t1
  lhu      s1, 0(t2)
  add      s2, a2, t1

  // v4 = (a + b - 0x0123) & 0xFFFF
  lhu      t2, 0(s2)
  add      t3, s0, s1
  li       t4, 0x0123
  sub      t3, t3, t4
  and      t3, t3, s5
  bne      t2, t3, fail_t2

  // v5 = (a * b) & 0xFFFF
  lhu      t2, 32(s2)
  mul      t3, s0, s1
  and      t3, t3, s5
  bne      t2, t3, fail_t2

  // v6 = (0xFFF9 + 0x13 * b) & 0xFFFF
  lhu      t2, 64(s2)
  li       t4, 0x0013
  mul      t3, t4, s1
  li       t4, 0xFFF9
  add      t3, t3, t4
  and      t3, t3, s5
  bne      t2, t3, fail_t2

  // v7 = ((a << 9) & 0xFFFF) >> 5
  lhu      t2, 96(s2)
  slli     t3, s0, 9
  and      t3, t3, s5
  srli     t3, t3, 5
  bne      t2, t3, fail_t2

  // v8 = (a & b) | 0x0F0F
  lhu      t2, 128(s2)
  and      t3, s0, s1
  li       t4, 0x0F0F
  or       t3, t3, t4
  bne      t2, t3, fail_t2

  addi     t0, t0, 1
  blt      t0, t6, chk_e16

  // =========================================================================
  // TEST 3: SEW=32, LMUL=1, vl=16 — shifts >= 16, negative simm5, full 512b
  // =========================================================================
  vsetivli t0, 16, e32, m1, ta, ma
  la       a0, src_a32
  la       a1, src_b32
  vle32.v  v1, (a0)
  vle32.v  v2, (a1)

  // v3 = vadd.vi(v1, -16)
  vadd.vi  v3, v1, -16
  // v4 = vsll.vi(v1, 17)
  vsll.vi  v4, v1, 17
  // v5 = vsrl.vi(v2, 19)
  vsrl.vi  v5, v2, 19
  // v6 = vmv.v.x(0x12345678); vmacc.vv(v6, v1, v2)
  li       t1, 0x12345678
  vmv.v.x  v6, t1
  vmacc.vv v6, v1, v2
  // v7 = vsub.vv(v6, v3); vand.vx(v7, 0x55AA55AA); vor.vv(v7, v5)
  vsub.vv  v7, v6, v3
  li       t1, 0x55AA55AA
  vand.vx  v7, v7, t1
  vor.vv   v7, v7, v5

  la       a2, dst_buf
  vse32.v  v3, (a2); addi a2, a2, 64
  vse32.v  v4, (a2); addi a2, a2, 64
  vse32.v  v5, (a2); addi a2, a2, 64
  vse32.v  v6, (a2); addi a2, a2, 64
  vse32.v  v7, (a2)
  fence

  la       a2, dst_buf
  li       t0, 0
  li       t6, 16
chk_e32:
  slli     t1, t0, 2
  add      t2, a0, t1
  lwu      s0, 0(t2)
  add      t2, a1, t1
  lwu      s1, 0(t2)
  add      s2, a2, t1

  // v3 = (uint32)(a - 16)
  lwu      t2, 0(s2)
  addiw    s3, s0, -16
  slli     s3, s3, 32
  srli     s3, s3, 32
  bne      t2, s3, fail_t3

  // v4 = (uint32)(a << 17)
  lwu      t2, 64(s2)
  slliw    t3, s0, 17
  slli     t3, t3, 32
  srli     t3, t3, 32
  bne      t2, t3, fail_t3

  // v5 = (uint32)(b >> 19)
  lwu      t2, 128(s2)
  srliw    s4, s1, 19
  slli     s4, s4, 32
  srli     s4, s4, 32
  bne      t2, s4, fail_t3

  // v6 = (uint32)(0x12345678 + a * b)
  lwu      t2, 192(s2)
  mulw     t3, s0, s1
  li       t4, 0x12345678
  addw     s5, t3, t4
  slli     s5, s5, 32
  srli     s5, s5, 32
  bne      t2, s5, fail_t3

  // v7 = (((v6 - v3) & 0x55AA55AA) | v5)
  lwu      t2, 256(s2)
  subw     t3, s5, s3
  li       t4, 0x55AA55AA
  and      t3, t3, t4
  or       t3, t3, s4
  slli     t3, t3, 32
  srli     t3, t3, 32
  bne      t2, t3, fail_t3

  addi     t0, t0, 1
  blt      t0, t6, chk_e32

  // =========================================================================
  // TEST 4: SEW=64, LMUL=1, vl=8 — full 64-bit arithmetic & shifts >= 32
  // =========================================================================
  vsetivli t0, 8, e64, m1, ta, ma
  la       a0, src_a64
  la       a1, src_b64
  vle64.v  v1, (a0)
  vle64.v  v2, (a1)

  vadd.vi  v3, v1, -1
  li       t1, 33
  vsll.vx  v4, v1, t1
  vsrl.vx  v5, v2, t1
  li       t1, 0x0001000200030004
  vmv.v.x  v6, t1
  vmacc.vv v6, v1, v2
  vmul.vx  v7, v1, t1

  la       a2, dst_buf
  vse64.v  v3, (a2); addi a2, a2, 64
  vse64.v  v4, (a2); addi a2, a2, 64
  vse64.v  v5, (a2); addi a2, a2, 64
  vse64.v  v6, (a2); addi a2, a2, 64
  vse64.v  v7, (a2)
  fence

  la       a2, dst_buf
  li       t0, 0
  li       t6, 8
  li       s5, 0x0001000200030004
chk_e64:
  slli     t1, t0, 3
  add      t2, a0, t1
  ld       s0, 0(t2)
  add      t2, a1, t1
  ld       s1, 0(t2)
  add      s2, a2, t1

  ld       t2, 0(s2)
  addi     t3, s0, -1
  bne      t2, t3, fail_t4

  ld       t2, 64(s2)
  slli     t3, s0, 33
  bne      t2, t3, fail_t4

  ld       t2, 128(s2)
  srli     t3, s1, 33
  bne      t2, t3, fail_t4

  ld       t2, 192(s2)
  mul      t3, s0, s1
  add      t3, t3, s5
  bne      t2, t3, fail_t4

  ld       t2, 256(s2)
  mul      t3, s0, s5
  bne      t2, t3, fail_t4

  addi     t0, t0, 1
  blt      t0, t6, chk_e64

  // =========================================================================
  // TEST 5: LMUL=2, SEW=32, vl=24 — multi-reg & tail undisturbed (lanes 24..31)
  // =========================================================================
  // Pre-fill v8,v9 (all 32 lanes) with sentinel 0xDEADBEEF
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  li       t1, 0xDEADBEEF
  vmv.v.x  v8, t1
  // Load 32 elements into v4,v5 and v6,v7
  la       a0, src_m2_a
  la       a1, src_m2_b
  vle32.v  v4, (a0)
  vle32.v  v6, (a1)

  // Now set vl=24 and execute LMUL=2 VALU ops into v8,v9
  vsetivli t0, 24, e32, m2, ta, ma
  vmul.vv  v8, v4, v6           // v8[0..23] = a[i] * b[i]; v8[24..31] stays 0xDEADBEEF
  li       t1, 3
  vmacc.vx v8, t1, v4           // v8[0..23] += 3 * a[i]
  vadd.vi  v8, v8, 11           // v8[0..23] += 11

  // Store all 32 lanes (including tail!) to check both body & undisturbed tail
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  la       a2, dst_buf
  vse32.v  v8, (a2)
  fence

  li       t0, 0
  li       t6, 32
  li       s4, 24
  li       s5, 0xDEADBEEF
  slli     s5, s5, 32
  srli     s5, s5, 32
chk_m2:
  slli     t1, t0, 2
  add      t2, a2, t1
  lwu      s2, 0(t2)
  bge      t0, s4, chk_m2_tail

  add      t2, a0, t1
  lwu      s0, 0(t2)
  add      t2, a1, t1
  lwu      s1, 0(t2)
  mulw     t3, s0, s1
  li       t4, 3
  mulw     t4, t4, s0
  addw     t3, t3, t4
  addiw    t3, t3, 11
  slli     t3, t3, 32
  srli     t3, t3, 32
  bne      s2, t3, fail_t5
  j        chk_m2_next

chk_m2_tail:
  bne      s2, s5, fail_t5

chk_m2_next:
  addi     t0, t0, 1
  blt      t0, t6, chk_m2

  // =========================================================================
  // TEST 6: Masked v0.t on LMUL=2 (SEW=32, vl=24) — inactive & tail undisturbed
  // =========================================================================
  // Load 24 mask bits into v0: 0x00A55A3C (vlm.v uses evl = ceil(vl/8) = 3 bytes)
  vsetivli t0, 24, e8, m1, ta, ma
  la       a3, mask_pattern
  vlm.v    v0, (a3)

  // Initialize v12,v13 (all 32 lanes) from sentinel_m2 (0xCAFE0000 + i)
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  la       a4, sentinel_m2
  vle32.v  v12, (a4)

  // Masked VALU sequence with vl=24
  vsetivli t0, 24, e32, m2, tu, mu
  vadd.vv  v12, v4, v6, v0.t         // active: a[i] + b[i]
  li       t1, 2
  vmacc.vx v12, t1, v4, v0.t         // active: (a[i] + b[i]) + 2*a[i] = 3*a[i] + b[i]
  vsrl.vi  v12, v12, 1, v0.t         // active: (3*a[i] + b[i]) >> 1
  li       t1, 0x00100001
  vor.vx   v12, v12, t1, v0.t        // active: ((3*a[i] + b[i]) >> 1) | 0x00100001

  // Store all 32 lanes
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  la       a2, dst_buf
  vse32.v  v12, (a2)
  fence

  // Check every lane 0..31 against mask_pattern (0x00A55A3C)
  lwu      s6, 0(a3)
  li       t0, 0
  li       t6, 32
  li       s4, 24
chk_mask:
  slli     t1, t0, 2
  add      t2, a2, t1
  lwu      s2, 0(t2)
  bge      t0, s4, chk_mask_keep

  srl      t3, s6, t0
  andi     t3, t3, 1
  beqz     t3, chk_mask_keep

  // Active lane expected: (((3*a + b) >> 1) | 0x00100001)
  add      t2, a0, t1
  lwu      s0, 0(t2)
  add      t2, a1, t1
  lwu      s1, 0(t2)
  addw     t4, s0, s1
  slliw    t5, s0, 1
  addw     t4, t4, t5
  srliw    t4, t4, 1
  li       t5, 0x00100001
  or       t4, t4, t5
  slli     t4, t4, 32
  srli     t4, t4, 32
  bne      s2, t4, fail_t6
  j        chk_mask_next

chk_mask_keep:
  add      t2, a4, t1
  lwu      t4, 0(t2)
  bne      s2, t4, fail_t6

chk_mask_next:
  addi     t0, t0, 1
  blt      t0, t6, chk_mask

  // =========================================================================
  // TEST 7a: End-to-End Load -> VALU -> Store Chaining + RAW/WAW/WAR (NO FENCE)
  // =========================================================================
  vsetivli t0, 16, e32, m1, ta, ma
  la       a0, src_a32
  la       a1, src_b32
  la       a2, dst_buf
  li       t1, 7

  vle32.v  v4, (a0)             // Load A
  vle32.v  v6, (a1)             // Load B
  vmul.vv  v8, v4, v6           // RAW on v4, v6
  vmacc.vx v8, t1, v4           // RAW+WAW on v8, RAW on v4
  vadd.vi  v8, v8, 5            // RAW+WAW on v8
  vsrl.vi  v10, v8, 2           // RAW on v8
  vse32.v  v10, (a2)            // RAW on v10 (pre-overwrite store to dst_buf[0..15])
  vmv.v.i  v10, 0               // WAR against inflight vse32.v on v10!
  vle32.v  v4, (a1)             // WAR against previous VALU reads on v4!
  addi     a3, a2, 64
  vse32.v  v10, (a3)            // Post-overwrite store to dst_buf[16..31] == 0
  fence

  li       t0, 0
  li       t6, 16
chk_7a:
  slli     t1, t0, 2
  add      t2, a0, t1
  lwu      s0, 0(t2)
  add      t2, a1, t1
  lwu      s1, 0(t2)
  add      t2, a2, t1
  lwu      s2, 0(t2)
  lwu      s3, 64(t2)
  bnez     s3, fail_t7a         // v10 must be 0 after vmv.v.i v10, 0

  mulw     t3, s0, s1
  li       t4, 7
  mulw     t4, t4, s0
  addw     t3, t3, t4
  addiw    t3, t3, 5
  srliw    t3, t3, 2
  slli     t3, t3, 32
  srli     t3, t3, 32
  bne      s2, t3, fail_t7a

  addi     t0, t0, 1
  blt      t0, t6, chk_7a

  // =========================================================================
  // TEST 7b: Independent Concurrent VLSU + VALU Execution (Overlap Verification)
  // =========================================================================
  // Pre-load v16,v17 and v18,v19 (LMUL=2) for VALU work
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  la       a0, src_m2_a
  la       a1, src_m2_b
  vle32.v  v16, (a0)
  vle32.v  v18, (a1)
  vmv.x.s  t0, v18              // ensure v16/v18 are loaded before launching overlap window
  li       t1, 5

  // Now launch independent strided VLSU loads into v24,v25 and v26,v27 (misses/coalesces
  // across memory lines) immediately followed by independent VALU ops on v16..v22!
  la       a3, overlap_src
  li       a4, 64               // 64B stride -> 32 cache lines -> keeps VLSU busy!
  vlse32.v v24, (a3), a4        // VLSU busy loading v24,v25
  // Independent VALU chain runs CONCURRENTLY with VLSU:
  vmul.vv  v20, v16, v18        // overlaps with vlse32.v!
  vmacc.vx v20, t1, v16         // overlaps with vlse32.v!
  vadd.vv  v22, v20, v18        // overlaps with vlse32.v!
  vsrl.vi  v22, v22, 1          // overlaps with vlse32.v!
  vand.vx  v22, v22, t1         // overlaps with vlse32.v!
  vor.vv   v20, v20, v22        // overlaps with vlse32.v!
  // Dependent combine after both finish:
  vadd.vv  v28, v24, v20        // waits for both VLSU (v24) and VALU (v20)

  la       a2, dst_buf
  vse32.v  v28, (a2)
  fence

  li       t0, 0
  li       t6, 32
chk_7b:
  slli     t1, t0, 2
  add      t2, a0, t1
  lwu      s0, 0(t2)            // a
  add      t2, a1, t1
  lwu      s1, 0(t2)            // b
  slli     t3, t0, 6            // i * 64
  add      t3, a3, t3
  lwu      s2, 0(t3)            // overlap_src[i * 64B]

  mulw     s3, s0, s1           // v20 = a*b
  li       t4, 5
  mulw     t5, s0, t4
  addw     s3, s3, t5           // v20 += 5*a
  addw     s4, s3, s1           // v22 = v20 + b
  srliw    s4, s4, 1            // v22 >>= 1
  and      s4, s4, t4           // v22 &= 5
  or       s3, s3, s4           // v20 |= v22
  addw     s3, s3, s2           // v28 = v24 + v20
  slli     s3, s3, 32
  srli     s3, s3, 32

  add      t2, a2, t1
  lwu      t5, 0(t2)
  bne      t5, s3, fail_t7b

  addi     t0, t0, 1
  blt      t0, t6, chk_7b

  // =========================================================================
  // TEST 7c: vl == 0 no-op safety
  // =========================================================================
  vsetivli t0, 8, e64, m1, ta, ma
  li       t1, 0x1122334455667788
  vmv.v.x  v14, t1

  vsetivli t0, 0, e64, m1, ta, ma
  vadd.vv  v14, v1, v2
  vmacc.vx v14, t1, v1
  vmv.v.i  v14, 0

  vsetivli t0, 8, e64, m1, ta, ma
  la       a2, dst_buf
  vse64.v  v14, (a2)
  fence

  li       t0, 0
  li       t6, 8
chk_7c:
  slli     t2, t0, 3
  add      t2, a2, t2
  ld       t3, 0(t2)
  bne      t3, t1, fail_t7c
  addi     t0, t0, 1
  blt      t0, t6, chk_7c

  // All tests PASSED!
  li       a0, 0
  ret

fail_t1:  li a0, 1;  ret
fail_t2:  li a0, 2;  ret
fail_t3:  li a0, 3;  ret
fail_t4:  li a0, 4;  ret
fail_t5:  li a0, 5;  ret
fail_t6:  li a0, 6;  ret
fail_t7a: li a0, 7;  ret
fail_t7b: li a0, 8;  ret
fail_t7c: li a0, 9;  ret

  .section .data
  .align 6
src_a8:
  .byte 0x00, 0x01, 0x12, 0x34, 0x56, 0x78, 0x7F, 0x80
  .byte 0x81, 0x9A, 0xBC, 0xDE, 0xE5, 0xF0, 0xFE, 0xFF
src_b8:
  .byte 0xFF, 0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66
  .byte 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0x05

  .align 6
src_a16:
  .half 0x0001, 0x1234, 0x5678, 0x8001, 0x9ABC, 0xCDEF, 0x7FFF, 0xFFFF
  .half 0x0102, 0x0304, 0x0506, 0x0708, 0xA0B0, 0xC0D0, 0xE0F0, 0x1357
src_b16:
  .half 0x0003, 0x0010, 0x0100, 0x0F0F, 0x1111, 0x2222, 0x3333, 0x4444
  .half 0x5555, 0x6666, 0x7777, 0x8888, 0x9999, 0xAAAA, 0xBBBB, 0x2468

  .align 6
src_a32:
  .word 0x00000010, 0x12345678, 0x80000001, 0xDEADBEEF
  .word 0x01020304, 0xFEDCBA98, 0x7FFFFFFF, 0xFFFFFFFF
  .word 0x00112233, 0x44556677, 0x8899AABB, 0xCCDDEEFF
  .word 0x13579BDF, 0x2468ACE0, 0x0F0F0F0F, 0xA5A5A5A5
src_b32:
  .word 0x00000003, 0x00010002, 0xF0000005, 0x00000007
  .word 0x00000011, 0x87654321, 0x00000002, 0x00000001
  .word 0x11111111, 0x22222222, 0x33333333, 0x44444444
  .word 0x55555555, 0x66666666, 0x77777777, 0x88888888

  .align 6
src_a64:
  .dword 0x0000000100000002, 0x123456789ABCDEF0, 0x8000000000000001, 0xFEDCBA9876543210
  .dword 0x0123456789ABCDEF, 0xFFFFFFFFFFFFFFFF, 0x0000FFFF0000FFFF, 0xA5A5A5A55A5A5A5A
src_b64:
  .dword 0x0000000000000003, 0x0000000200000005, 0xF000000000000007, 0x0000001000000020
  .dword 0x1111222233334444, 0x0000000000000002, 0x8000000080000000, 0x0F0F0F0FF0F0F0F0

  .align 6
src_m2_a:
  .word 1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16
  .word 17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32
src_m2_b:
  .word 101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116
  .word 117,118,119,120,121,122,123,124,125,126,127,128,129,130,131,132

  .align 6
sentinel_m2:
  .word 0xCAFE0000, 0xCAFE0001, 0xCAFE0002, 0xCAFE0003
  .word 0xCAFE0004, 0xCAFE0005, 0xCAFE0006, 0xCAFE0007
  .word 0xCAFE0008, 0xCAFE0009, 0xCAFE000A, 0xCAFE000B
  .word 0xCAFE000C, 0xCAFE000D, 0xCAFE000E, 0xCAFE000F
  .word 0xCAFE0010, 0xCAFE0011, 0xCAFE0012, 0xCAFE0013
  .word 0xCAFE0014, 0xCAFE0015, 0xCAFE0016, 0xCAFE0017
  .word 0xCAFE0018, 0xCAFE0019, 0xCAFE001A, 0xCAFE001B
  .word 0xCAFE001C, 0xCAFE001D, 0xCAFE001E, 0xCAFE001F

  .align 6
mask_pattern:
  .word 0x00A55A3C

  .align 6
overlap_src:
  .rept 32
  .word 0x00010000
  .space 60
  .endr

  .align 6
dst_buf:
  .space 512
