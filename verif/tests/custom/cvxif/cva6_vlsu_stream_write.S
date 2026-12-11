// Copyright 2026
// Bare-metal CVA6 + VLSU + HPDcache + AXI4 Write Burst Merger streaming test (Phase 1B)
//
// Streams 16 x 64 B (1024 B = 128 x 64-bit words) of contiguous VST64 writes into a
// 4 KiB-aligned destination buffer, driving continuous HPDcache WBUF writes into
// axi_burst_merger, then reads back and verifies all 128 x 64-bit words via VLD64+VEXT.

  // VLD64  vd,  (rs1)
  .macro vld64 vd, rs1
    .insn r 0x0b, 0, \vd, x0, \rs1, x0
  .endm

  // VEXT   rd,  vs1, imm3
  .macro vext rd, vs1, imm3
    .insn r 0x0b, \imm3, (8 + \vs1), \rd, x0, x0
  .endm

  // VST64  vs3, (rs1)
  .macro vst64 vs3, rs1
    .insn r 0x0b, 0, (32 + \vs3), x0, \rs1, x0
  .endm

  // Zicbom cbo.inval (rs1): invalidate 16 B cache line so readback comes fresh from DRAM
  .macro cbo_inval rs1
    .insn i 0x0f, 2, x0, \rs1, 0
  .endm

  .macro accum_vreg vs, acc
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
    add  \acc, \acc, t4
    add  \acc, \acc, t5
    add  \acc, \acc, t6
    add  \acc, \acc, a7
  .endm

  .section .text
  .globl main
main:
  // Preload 4 distinct 64 B vector registers (v0..v3) from pat_buf
  la   a0, pat_buf
  vld64 0, a0
  addi a0, a0, 64
  vld64 1, a0
  addi a0, a0, 64
  vld64 2, a0
  addi a0, a0, 64
  vld64 3, a0

  // Stream 16 x 64 B = 1024 B contiguous VST64 writes to dst_stream_buf
  la   a1, dst_stream_buf
  li   a2, 4                 // 4 iterations x 4 VST64 (256 B) = 16 VST64 (1024 B)
write_loop:
  vst64 0, a1
  addi a1, a1, 64
  vst64 1, a1
  addi a1, a1, 64
  vst64 2, a1
  addi a1, a1, 64
  vst64 3, a1
  addi a1, a1, 64
  addi a2, a2, -1
  bnez a2, write_loop

  // Write back all 64 contiguous dirty 16 B cache lines (1024 B) to DRAM via AXI AW/W/B
  // (profile_perf64_cvxif_axi uses CACHE_WB with DcacheFlushOnFenceI = 1), then
  // invalidate those lines so the subsequent VLD64 readback verifies DRAM contents directly!
  fence.i
  la   a1, dst_stream_buf
  li   a2, 16                // 16 iterations x 4 lines (64 B) = 64 contiguous 16 B lines
inval_loop:
  cbo_inval a1
  addi a1, a1, 16
  cbo_inval a1
  addi a1, a1, 16
  cbo_inval a1
  addi a1, a1, 16
  cbo_inval a1
  addi a1, a1, 16
  addi a2, a2, -1
  bnez a2, inval_loop
  fence

  // Read back all 16 x 64 B (1024 B) fresh from DRAM via VLD64 + VEXT and verify checksum
  la   a1, dst_stream_buf
  li   a2, 16
  li   s0, 0
read_loop:
  vld64 4, a1
  accum_vreg 4, s0
  addi a1, a1, 64
  addi a2, a2, -1
  bnez a2, read_loop

  // Expected checksum: 4 * sum(k=1..32, (k<<32)|k) = 4 * 0x00000210_00000210 = 0x00000840_00000840
  li   s1, 0x840
  slli s1, s1, 32
  li   s2, 0x840
  or   s1, s1, s2
  bne  s0, s1, fail

  // Also spot-check first and last 64-bit words via scalar ld after fence
  fence
  la   a1, dst_stream_buf
  ld   t0, 0(a1)
  la   a0, pat_buf
  ld   t1, 0(a0)
  bne  t0, t1, fail
  ld   t2, 1016(a1)
  ld   t3, 248(a0)
  bne  t2, t3, fail

pass:
  li   a0, 0
  jal  exit

fail:
  li   a0, 1
  jal  exit

  .section .data
  .balign 4096
pat_buf:
  .set idx, 1
  .rept 32
    .dword ((idx << 32) | idx)
    .set idx, idx + 1
  .endr

  .balign 4096
dst_stream_buf:
  .rept 128
    .dword 0xBAD0BAD0BAD0BAD0
  .endr
