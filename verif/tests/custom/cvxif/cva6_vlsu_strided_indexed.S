// Copyright 2026
// Bare-metal CVA6 + VLSU Coalescer (EARTH + WarpPool) verification & benchmark (Phase 2B)
//
// Scenario A (Interleaved Strided - Inter-Instruction Coalescing):
//   8 pairs of back-to-back VLSE32 commands (16 commands = 128 x 32-bit elements = 512 B):
//     Cmd 1: VLSE32 v0, (base+0), stride=8  -> elements 0,2,4,6,8,10,12,14
//     Cmd 2: VLSE32 v1, (base+4), stride=8  -> elements 1,3,5,7,9,11,13,15
//   Verifies all packed 64-bit lanes (v[0..3]) via VEXT + upper 256-bit zeroing (v[4..7]).
//
// Scenario B (Indexed Gather - Intra-Instruction EARTH Coalescing):
//   Two VLXE32 gather commands with duplicate & same-8B-word offsets:
//     Idx 0: [0, 16, 4, 20, 0, 8, 12, 4]      (8 elems -> 3 unique 8 B words)
//     Idx 1: [32, 48, 36, 52, 40, 44, 32, 36] (8 elems -> 3 unique 8 B words)
//   Verifies exact packed 64-bit lanes via VEXT + upper 256-bit zeroing (tohost = 0).

  // VLD64  vd, (rs1)
  .macro vld64 vd, rs1
    .insn r 0x0b, 0, \vd, x0, \rs1, x0
  .endm

  // VEXT   rd, vs1, imm3
  .macro vext rd, vs1, imm3
    .insn r 0x0b, \imm3, (8 + \vs1), \rd, x0, x0
  .endm

  // VLSE32 vd, (rs1), rs2
  .macro vlse32 vd, rs1, rs2
    .insn r 0x0b, 0, (16 + \vd), x0, \rs1, \rs2
  .endm

  // VLXE32 vd, (rs1), vs2
  .macro vlxe32 vd, rs1, vs2
    .insn r 0x0b, \vs2, (24 + \vd), x0, \rs1, x0
  .endm

  // Accumulate lower 4 packed 64-bit lanes of \vs into \acc and OR upper 4 lanes into s3
  .macro check_packed_vreg vs, acc
    vext t0, \vs, 0
    vext t1, \vs, 1
    vext t2, \vs, 2
    vext t3, \vs, 3
    vext t4, \vs, 4
    vext t5, \vs, 5
    vext t6, \vs, 6
    vext a7, \vs, 7
    add  \acc, \acc, t0
    add  \acc, \acc, t1
    add  \acc, \acc, t2
    add  \acc, \acc, t3
    or   s3, s3, t4
    or   s3, s3, t5
    or   s3, s3, t6
    or   s3, s3, a7
  .endm

  .section .text
  .globl main
main:
  // =========================================================================
  // Scenario A: Interleaved Strided Loads (8 pairs = 16 x VLSE32 = 512 B)
  // =========================================================================
  la   a0, strided_buf
  li   a1, 8                 // byte stride = 8
  li   a2, 8                 // 8 iterations x 1 pair (v0/v1) = 8 pairs = 512 B
  li   s0, 0                 // Scenario A packed 64-bit checksum
  li   s3, 0                 // OR-accumulator for upper 256-bit zero verification

scen_a_loop:
  addi a3, a0, 4             // odd-element base (base + 4)

  // Issue back-to-back interleaved strided pair (v0: even words, v1: odd words)
  vlse32 0, a0, a1
  vlse32 1, a3, a1

  check_packed_vreg 0, s0
  check_packed_vreg 1, s0

  addi a0, a0, 64
  addi a2, a2, -1
  bnez a2, scen_a_loop

  // Verify Scenario A checksum == 0x00041060_00040FE0
  li   s1, 0x41060
  slli s1, s1, 32
  li   s2, 0x40FE0
  or   s1, s1, s2
  bne  s0, s1, fail
  bnez s3, fail

  // =========================================================================
  // Scenario B: Indexed Gather (VLXE32) with duplicate & same-8B-word offsets
  // =========================================================================
  la   a0, idx_tbl_0
  la   a1, idx_tbl_1
  la   a2, gather_buf

  // Load 8 x 32-bit offset tables into v6 and v7 via VLD64
  vld64 6, a0
  vld64 7, a1

  // Issue 2 VLXE32 gather commands back-to-back
  vlxe32 4, a2, 6
  vlxe32 5, a2, 7

  li   s4, 0
  li   s5, 0
  check_packed_vreg 4, s4
  check_packed_vreg 5, s5
  bnez s3, fail

  // Verify v4 sum == 0x00008010_00008008
  li   s1, 0x8010
  slli s1, s1, 32
  li   s2, 0x8008
  or   s1, s1, s2
  bne  s4, s1, fail

  // Verify v5 sum == 0x00008031_00008027
  li   s1, 0x8031
  slli s1, s1, 32
  li   s2, 0x8027
  or   s1, s1, s2
  bne  s5, s1, fail

pass:
  li   a0, 0
  jal  exit

fail:
  li   a0, 1
  jal  exit

  .section .data
  .balign 4096
strided_buf:
  .set idx, 1
  .rept 128
    .word (0x1000 + idx)
    .set idx, idx + 1
  .endr

  .balign 4096
gather_buf:
  .set gidx, 1
  .rept 32
    .word (0x2000 + gidx)
    .set gidx, gidx + 1
  .endr

  .balign 64
idx_tbl_0:
  .word 0, 16, 4, 20, 0, 8, 12, 4
  .word 0, 0, 0, 0, 0, 0, 0, 0

  .balign 64
idx_tbl_1:
  .word 32, 48, 36, 52, 40, 44, 32, 36
  .word 0, 0, 0, 0, 0, 0, 0, 0
