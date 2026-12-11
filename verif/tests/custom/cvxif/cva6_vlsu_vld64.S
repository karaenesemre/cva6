// Copyright 2026
// Bare-metal CVA6 + VLSU + HPDcache + axi_burst_merger vertical-slice test (Phase 2A)
// Loads 16 contiguous 64 B blocks (1024 B = 128 x 64-bit elements = 64 x 16 B D$ lines)
// using VLD64 across VRF registers v0..v7, extracts every 64-bit element with VEXT,
// and verifies the exact 64-bit checksum (tohost = 0).

  // VLD64 vd, (rs1): opcode=custom-0 (0x0b), funct3=0, funct7={4'b0000, vd[2:0]}, rd=x0, rs2=x0
  .macro vld64 vd, rs1
    .insn r 0x0b, 0, \vd, x0, \rs1, x0
  .endm

  // VEXT rd, vs1, imm3: opcode=custom-0 (0x0b), funct3=imm3, funct7={4'b0001, vs1[2:0]}, rs1=x0, rs2=x0
  .macro vext rd, vs1, imm3
    .insn r 0x0b, \imm3, (8 + \vs1), \rd, x0, x0
  .endm

  // Extract all 8 64-bit lanes of vector register \vs and accumulate into s0
  .macro sum_vreg vs
    vext t0, \vs, 0
    vext t1, \vs, 1
    vext t2, \vs, 2
    vext t3, \vs, 3
    vext t4, \vs, 4
    vext t5, \vs, 5
    vext t6, \vs, 6
    vext a1, \vs, 7
    add  s0, s0, t0
    add  s0, s0, t1
    add  s0, s0, t2
    add  s0, s0, t3
    add  s0, s0, t4
    add  s0, s0, t5
    add  s0, s0, t6
    add  s0, s0, a1
  .endm

  .section .text
  .globl main
main:
  la   a0, vstream_buf
  li   a2, 2                 // 2 iterations x 8 blocks (v0..v7) x 64 B = 16 x 64 B = 1024 B
  li   s0, 0                 // checksum accumulator

block_group_loop:
  // Issue 8 contiguous 64 B vector loads into v0..v7 (512 B per group)
  vld64 0, a0
  addi  a0, a0, 64
  vld64 1, a0
  addi  a0, a0, 64
  vld64 2, a0
  addi  a0, a0, 64
  vld64 3, a0
  addi  a0, a0, 64
  vld64 4, a0
  addi  a0, a0, 64
  vld64 5, a0
  addi  a0, a0, 64
  vld64 6, a0
  addi  a0, a0, 64
  vld64 7, a0
  addi  a0, a0, 64

  // Extract and sum all 64 lanes across v0..v7 to verify full VRF integrity
  sum_vreg 0
  sum_vreg 1
  sum_vreg 2
  sum_vreg 3
  sum_vreg 4
  sum_vreg 5
  sum_vreg 6
  sum_vreg 7

  addi a2, a2, -1
  bnez a2, block_group_loop

  // Expected checksum:
  // 128 dwords: dword[k] = 0x200000000 + (k + 1) for k = 0..127
  // sum = 128 * 0x200000000 + (128 * 129 / 2)
  //     = 0x100_0000_0000 + 8256
  //     = 0x100_0000_2040
  li   s1, 0x100
  slli s1, s1, 32
  li   s2, 0x2040
  add  s1, s1, s2
  bne  s0, s1, fail

pass:
  li   a0, 0
  jal  exit

fail:
  li   a0, 1
  jal  exit

  .section .data
  .balign 4096
vstream_buf:
  .set idx, 1
  .rept 128
    .dword (0x200000000 + idx)
    .set idx, idx + 1
  .endr
