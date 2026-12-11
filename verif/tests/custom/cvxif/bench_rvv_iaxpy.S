// Copyright 2026
// Phase 3B Benchmark 1: RVV 1.0 Integer AXPY (y[i] = a * x[i] + y[i])
//   - N = 1024 int32 elements (4 KiB x[], 4 KiB y[], 4 KiB-aligned, cold in DRAM)
//   - Double-buffered LMUL=2 (vl=32, 128 B/tile) software-pipelined loop using
//     vle32.v, vmacc.vx, vse32.v across independent register sets (v0/v2 vs v4/v6)
//     to expose VLSU L1D coalescing, VLSU-VALU overlap, and AXI4 AR/AW burst merging.
//   - Flushes dirty output lines to DRAM via fence.i (WB L1D) before self-check.
//   - Self-checking: verifies all 1024 outputs; returns a0=0 (tohost=0) on PASS.

  .section .text
  .globl main
main:
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma

  la       a0, vec_x            // x pointer
  la       a1, vec_y            // y load pointer
  la       a2, vec_y            // y store pointer
  li       s0, 7                // scalar multiplier a = 7
  li       t1, 15               // 15 double-buffered pairs (30 tiles) + prologue/epilogue = 32 tiles (1024 elems)

  // Prologue: load Tile 0 -> (v0, v2)
  vle32.v  v0, (a0)
  vle32.v  v2, (a1)
  addi     a0, a0, 128
  addi     a1, a1, 128

iaxpy_loop:
  // Load Tile B (v4, v6) concurrently with VALU compute on Tile A (v0, v2)
  vle32.v  v4, (a0)
  vle32.v  v6, (a1)
  vmacc.vx v2, s0, v0           // Tile A compute (overlaps with Tile B loads!)
  addi     a0, a0, 128
  addi     a1, a1, 128
  vse32.v  v2, (a2)             // Tile A store (128 B streaming)
  addi     a2, a2, 128

  // Load next Tile A (v0, v2) concurrently with VALU compute on Tile B (v4, v6)
  vle32.v  v0, (a0)
  vle32.v  v2, (a1)
  vmacc.vx v6, s0, v4           // Tile B compute (overlaps with next Tile A loads!)
  addi     a0, a0, 128
  addi     a1, a1, 128
  vse32.v  v6, (a2)             // Tile B store (128 B streaming)
  addi     a2, a2, 128

  addi     t1, t1, -1
  bnez     t1, iaxpy_loop

  // Final pair: load Tile 15 (v4, v6), compute/store Tile 14 (v2), compute/store Tile 15 (v6)
  vle32.v  v4, (a0)
  vle32.v  v6, (a1)
  vmacc.vx v2, s0, v0
  vse32.v  v2, (a2)
  addi     a2, a2, 128
  vmacc.vx v6, s0, v4
  vse32.v  v6, (a2)
  fence
  fence.i                       // flush dirty y[] lines to DRAM (exercises AXI4 AW burst merger)

  // =========================================================================
  // Self-check: verify all 1024 elements against exact closed-form formula
  //   x_init[i] = (i * 3 + 11)
  //   y_init[i] = (i * 5 + 100)
  //   expected  = y_init[i] + 7 * x_init[i] = 26 * i + 177
  // =========================================================================
  la       a2, vec_y
  li       t0, 0
  li       t1, 1024
  li       t2, 177
chk_iaxpy:
  lwu      t3, 0(a2)
  bne      t3, t2, fail_iaxpy
  addi     a2, a2, 4
  addi     t2, t2, 26
  addi     t0, t0, 1
  blt      t0, t1, chk_iaxpy

  li       a0, 0
  ret

fail_iaxpy:
  li       a0, 1
  ret

  .section .data
  .align 12
vec_x:
  .set idx, 0
  .rept 1024
    .word (idx * 3 + 11)
    .set idx, idx + 1
  .endr

  .align 12
vec_y:
  .set idx, 0
  .rept 1024
    .word (idx * 5 + 100)
    .set idx, idx + 1
  .endr
