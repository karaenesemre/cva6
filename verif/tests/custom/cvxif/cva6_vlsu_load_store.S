// Copyright 2026
// Bare-metal CVA6 + VLSU Load/Store & Hazard Verification (Phase 2C)
//
// (a) VST64 + back-to-back VLD64 readback (VRF RAW + Memory RAW) + scalar ld check
// (b) Interleaved strided VSSE32 (base+0 stride=8, base+4 stride=8) + VLSE32 & scalar lw readback
// (c) Same-address back-to-back hazard torture (NO fence):
//     - VSSE32 -> VLSE32 (RAW)
//     - VLSE32 -> VSSE32 -> VLSE32 (WAR + RAW + deadlock freedom + byte-enable isolation)

  // VLD64  vd,  (rs1)
  .macro vld64 vd, rs1
    .insn r 0x0b, 0, \vd, x0, \rs1, x0
  .endm

  // VEXT   rd,  vs1, imm3
  .macro vext rd, vs1, imm3
    .insn r 0x0b, \imm3, (8 + \vs1), \rd, x0, x0
  .endm

  // VLSE32 vd,  (rs1), rs2
  .macro vlse32 vd, rs1, rs2
    .insn r 0x0b, 0, (16 + \vd), x0, \rs1, \rs2
  .endm

  // VLXE32 vd,  (rs1), vs2
  .macro vlxe32 vd, rs1, vs2
    .insn r 0x0b, \vs2, (24 + \vd), x0, \rs1, x0
  .endm

  // VST64  vs3, (rs1)
  .macro vst64 vs3, rs1
    .insn r 0x0b, 0, (32 + \vs3), x0, \rs1, x0
  .endm

  // VSSE32 vs3, (rs1), rs2
  .macro vsse32 vs3, rs1, rs2
    .insn r 0x0b, 0, (40 + \vs3), x0, \rs1, \rs2
  .endm

  // Verify 4 packed 64-bit lanes of \vs against memory buffer at \exp_reg
  // and verify upper 4 lanes of \vs are zero. Jumps to \fail_lbl on mismatch.
  .macro verify_packed_vreg vs, exp_reg, fail_lbl
    vext t0, \vs, 0
    vext t1, \vs, 1
    vext t2, \vs, 2
    vext t3, \vs, 3
    vext t4, \vs, 4
    vext t5, \vs, 5
    vext t6, \vs, 6
    vext a7, \vs, 7
    ld   s0, 0(\exp_reg)
    bne  t0, s0, \fail_lbl
    ld   s0, 8(\exp_reg)
    bne  t1, s0, \fail_lbl
    ld   s0, 16(\exp_reg)
    bne  t2, s0, \fail_lbl
    ld   s0, 24(\exp_reg)
    bne  t3, s0, \fail_lbl
    or   t4, t4, t5
    or   t4, t4, t6
    or   t4, t4, a7
    bnez t4, \fail_lbl
  .endm

  .section .text
  .globl main
main:
  // =========================================================================
  // (a) VST64 + back-to-back VLD64 readback + scalar ld readback
  // =========================================================================
  la   a0, src64_buf
  la   a1, dst64_buf

  // VLD64 -> VST64 tests VRF RAW stall; VST64 -> VLD64 tests Memory RAW (no fence)
  vld64 0, a0
  vst64 0, a1
  vld64 1, a1

  // Verify all 8 x 64-bit lanes of v1 match src64_buf
  vext t0, 1, 0
  ld   s0, 0(a0)
  bne  t0, s0, fail_a_vld
  vext t0, 1, 1
  ld   s0, 8(a0)
  bne  t0, s0, fail_a_vld
  vext t0, 1, 2
  ld   s0, 16(a0)
  bne  t0, s0, fail_a_vld
  vext t0, 1, 3
  ld   s0, 24(a0)
  bne  t0, s0, fail_a_vld
  vext t0, 1, 4
  ld   s0, 32(a0)
  bne  t0, s0, fail_a_vld
  vext t0, 1, 5
  ld   s0, 40(a0)
  bne  t0, s0, fail_a_vld
  vext t0, 1, 6
  ld   s0, 48(a0)
  bne  t0, s0, fail_a_vld
  vext t0, 1, 7
  ld   s0, 56(a0)
  bne  t0, s0, fail_a_vld

  // Serialize before scalar ld readback from dst64_buf
  fence
  li   t1, 8
  mv   t2, a0
  mv   t3, a1
check_a_scalar:
  ld   t4, 0(t2)
  ld   t5, 0(t3)
  bne  t4, t5, fail_a_scalar
  addi t2, t2, 8
  addi t3, t3, 8
  addi t1, t1, -1
  bnez t1, check_a_scalar

  // =========================================================================
  // (b) Interleaved Strided VSSE32 (base+0 stride=8, base+4 stride=8) + VLSE32
  // =========================================================================
  la   a0, even_src
  la   a1, odd_src
  la   a2, interleave_buf
  addi a3, a2, 4
  li   a4, 8                 // byte stride = 8

  vld64 2, a0
  vld64 3, a1

  // Back-to-back interleaved strided stores (lower 32b be=0x0F, upper 32b be=0xF0)
  vsse32 2, a2, a4
  vsse32 3, a3, a4

  // Immediately read back with interleaved VLSE32 pair (NO fence; RAW + coalescing)
  vlse32 4, a2, a4
  vlse32 5, a3, a4

  verify_packed_vreg 4, a0, fail_b_even
  verify_packed_vreg 5, a1, fail_b_odd

  // Also verify via scalar lw that adjacent 32-bit halves are intact
  fence
  li   t1, 8
  mv   t2, a0                // even_src
  mv   t3, a1                // odd_src
  mv   t4, a2                // interleave_buf
check_b_scalar:
  lw   t5, 0(t2)
  lw   t6, 0(t4)
  bne  t5, t6, fail_b_scalar
  lw   t5, 0(t3)
  lw   t6, 4(t4)
  bne  t5, t6, fail_b_scalar
  addi t2, t2, 4
  addi t3, t3, 4
  addi t4, t4, 8
  addi t1, t1, -1
  bnez t1, check_b_scalar

  // =========================================================================
  // (c) Same-address back-to-back RAW & WAR hazard torture (NO fence)
  // =========================================================================
  la   a0, hazard_buf
  addi a1, a0, 4             // odd-element base (must stay untouched = haz_odd_exp)
  la   a2, haz_new_b
  la   a3, haz_new_c
  li   a4, 8                 // stride = 8

  // Load NEW_B into v6, NEW_C into v0
  vld64 6, a2
  vld64 0, a3

  // --- (c1) Back-to-back VSSE32 -> VLSE32 (RAW) ---
  vsse32 6, a0, a4           // write NEW_B into hazard_buf even slots
  vlse32 7, a0, a4           // MUST read NEW_B (not initial OLD_A)
  verify_packed_vreg 7, a2, fail_c_raw

  // --- (c2) Back-to-back VLSE32 -> VSSE32 -> VLSE32 (WAR + RAW chain) ---
  vlse32 1, a0, a4           // Older Load:  MUST read NEW_B (WAR protected against NEW_C)
  vsse32 0, a0, a4           // Middle Store: writes NEW_C into hazard_buf even slots
  vlse32 2, a0, a4           // Younger Load: MUST read NEW_C (RAW protected + no deadlock)

  verify_packed_vreg 1, a2, fail_c_war
  verify_packed_vreg 2, a3, fail_c_war_raw

  // Verify odd 32-bit slots in hazard_buf were NOT corrupted by even-slot stores
  la   a5, haz_odd_exp
  vlse32 3, a1, a4
  verify_packed_vreg 3, a5, fail_c_be

pass:
  li   a0, 0
  jal  exit

fail_a_vld:
  li   a0, 2
  jal  exit
fail_a_scalar:
  li   a0, 3
  jal  exit
fail_b_even:
  li   a0, 4
  jal  exit
fail_b_odd:
  li   a0, 5
  jal  exit
fail_b_scalar:
  li   a0, 6
  jal  exit
fail_c_raw:
  li   a0, 7
  jal  exit
fail_c_war:
  li   a0, 8
  jal  exit
fail_c_war_raw:
  li   a0, 9
  jal  exit
fail_c_be:
  li   a0, 10
  jal  exit

  .section .data
  .balign 4096
src64_buf:
  .dword 0xA001000000000001
  .dword 0xA002000000000002
  .dword 0xA003000000000003
  .dword 0xA004000000000004
  .dword 0xA005000000000005
  .dword 0xA006000000000006
  .dword 0xA007000000000007
  .dword 0xA008000000000008

  .balign 64
dst64_buf:
  .rept 8
    .dword 0xDEADBEEFDEADBEEF
  .endr

  .balign 64
even_src:
  .word 0x0000E001, 0x0000E002, 0x0000E003, 0x0000E004
  .word 0x0000E005, 0x0000E006, 0x0000E007, 0x0000E008
  .word 0, 0, 0, 0, 0, 0, 0, 0

  .balign 64
odd_src:
  .word 0x0000D001, 0x0000D002, 0x0000D003, 0x0000D004
  .word 0x0000D005, 0x0000D006, 0x0000D007, 0x0000D008
  .word 0, 0, 0, 0, 0, 0, 0, 0

  .balign 64
interleave_buf:
  .rept 16
    .word 0x55555555
  .endr

  .balign 64
hazard_buf:
  .word 0x11110001, 0x22220001
  .word 0x11110002, 0x22220002
  .word 0x11110003, 0x22220003
  .word 0x11110004, 0x22220004
  .word 0x11110005, 0x22220005
  .word 0x11110006, 0x22220006
  .word 0x11110007, 0x22220007
  .word 0x11110008, 0x22220008

  .balign 64
haz_new_b:
  .word 0xBBBB0001, 0xBBBB0002, 0xBBBB0003, 0xBBBB0004
  .word 0xBBBB0005, 0xBBBB0006, 0xBBBB0007, 0xBBBB0008
  .word 0, 0, 0, 0, 0, 0, 0, 0

  .balign 64
haz_new_c:
  .word 0xCCCC0001, 0xCCCC0002, 0xCCCC0003, 0xCCCC0004
  .word 0xCCCC0005, 0xCCCC0006, 0xCCCC0007, 0xCCCC0008
  .word 0, 0, 0, 0, 0, 0, 0, 0

  .balign 64
haz_odd_exp:
  .word 0x22220001, 0x22220002, 0x22220003, 0x22220004
  .word 0x22220005, 0x22220006, 0x22220007, 0x22220008
  .word 0, 0, 0, 0, 0, 0, 0, 0
