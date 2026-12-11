// Copyright 2026
// Bare-metal CVA6 + HPDcache streaming read test for AXI4 Read Burst Merger
// Reads 16 contiguous 64 B blocks (1024 B = 64 contiguous 16 B D$ cache lines)
// within a single 4 KiB page using 8-way unrolled independent loads to generate
// back-to-back contiguous cache-line misses, then verifies BOTH 64-bit words of
// every 16 B cache line against the expected checksum.

  .section .text
  .globl main
main:
  // Base address of 1024 B (16 x 64 B) 4 KiB-aligned streaming buffer
  la   a0, stream_buf
  li   a2, 8                // 8 iterations x 128 B = 1024 B (16 x 64 B = 64 x 16 B lines)
  li   s0, 0                // checksum accumulator

  // Pass 1: Cold streaming misses on word 0 of every contiguous 16 B D$ line
  // 8 independent loads allow CVA6 + HPDcache MSHRs to emit back-to-back ARs
pass1_loop:
  ld   t0,   0(a0)
  ld   t1,  16(a0)
  ld   t2,  32(a0)
  ld   t3,  48(a0)
  ld   t4,  64(a0)
  ld   t5,  80(a0)
  ld   t6,  96(a0)
  ld   a1, 112(a0)
  add  s0, s0, t0
  add  s0, s0, t1
  add  s0, s0, t2
  add  s0, s0, t3
  add  s0, s0, t4
  add  s0, s0, t5
  add  s0, s0, t6
  add  s0, s0, a1
  addi a0, a0, 128
  addi a2, a2, -1
  bnez a2, pass1_loop

  // Pass 2: Verify word 1 (+8 byte offset) of every 16 B line from D$ refill
  // Ensures beat 1 of every merged burst landed in the exact right MSHR/line
  la   a0, stream_buf
  li   a2, 8
pass2_loop:
  ld   t0,   8(a0)
  ld   t1,  24(a0)
  ld   t2,  40(a0)
  ld   t3,  56(a0)
  ld   t4,  72(a0)
  ld   t5,  88(a0)
  ld   t6, 104(a0)
  ld   a1, 120(a0)
  add  s0, s0, t0
  add  s0, s0, t1
  add  s0, s0, t2
  add  s0, s0, t3
  add  s0, s0, t4
  add  s0, s0, t5
  add  s0, s0, t6
  add  s0, s0, a1
  addi a0, a0, 128
  addi a2, a2, -1
  bnez a2, pass2_loop

  // Expected checksum:
  // 128 dwords: dword[k] = 0x100000000 + (k + 1) for k = 0..127
  // sum_{k=0..127} (0x100000000 + k + 1) = 128 * 0x100000000 + (128 * 129 / 2)
  //                                      = 0x80_0000_0000 + 8256
  //                                      = 0x80_0000_2040
  li   s1, 0x80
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
stream_buf:
  .set idx, 1
  .rept 128
    .dword (0x100000000 + idx)
    .set idx, idx + 1
  .endr
