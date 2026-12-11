// Copyright 2026
// Phase 3B Benchmark 2: RVV 1.0 Segmented AoS RGB -> Grayscale (512 pixels, uint8)
//   - Input:  512 AoS RGB pixels (1536 B, 4 KiB-aligned, cold in DRAM)
//   - Output: 512 uint8 grayscale pixels (512 B, 4 KiB-aligned)
//   - Kernel: Double-buffered vlseg3e8.v (vl=64, 192 B/tile, 8 tiles = 512 pixels)
//     computing gray = 2*(R>>3) + 5*(G>>3) + (B>>3) (weights 0.25R + 0.625G + 0.125B,
//     guaranteed <= 248 so zero 8-bit overflow across full 0..255 channel range),
//     followed by vse8.v. Highlights segmented L1D coalescing + VLSU/VALU overlap.
//   - Self-checking: verifies all 512 pixels; returns a0=0 (tohost=0) on PASS.

  .section .text
  .globl main
main:
  li       t0, 64
  vsetvli  t0, t0, e8, m1, ta, ma

  la       a0, rgb_in           // AoS RGB input pointer (3 bytes/pixel)
  la       a1, gray_out         // grayscale output pointer (1 byte/pixel)
  li       s0, 2                // R weight
  li       s1, 5                // G weight
  li       t1, 3                // 3 double-buffered pairs (6 tiles) + prologue/epilogue = 8 tiles

  // Prologue: load Tile 0 -> (v1=R, v2=G, v3=B)
  vlseg3e8.v v1, (a0)
  addi     a0, a0, 192

rgb_loop:
  // Load Tile B -> (v4=R, v5=G, v6=B) while computing Tile A (v1..v3)
  vlseg3e8.v v4, (a0)
  addi     a0, a0, 192
  vsrl.vi  v1, v1, 3
  vsrl.vi  v2, v2, 3
  vsrl.vi  v3, v3, 3
  vmul.vx  v7, v1, s0           // 2*(R>>3)
  vmacc.vx v7, s1, v2           // + 5*(G>>3)
  vadd.vv  v7, v7, v3           // + (B>>3)
  vse8.v   v7, (a1)
  addi     a1, a1, 64

  // Load next Tile A -> (v1..v3) while computing Tile B (v4..v6)
  vlseg3e8.v v1, (a0)
  addi     a0, a0, 192
  vsrl.vi  v4, v4, 3
  vsrl.vi  v5, v5, 3
  vsrl.vi  v6, v6, 3
  vmul.vx  v8, v4, s0
  vmacc.vx v8, s1, v5
  vadd.vv  v8, v8, v6
  vse8.v   v8, (a1)
  addi     a1, a1, 64

  addi     t1, t1, -1
  bnez     t1, rgb_loop

  // Final pair: load Tile 7 -> (v4..v6), compute/store Tile 6 & Tile 7
  vlseg3e8.v v4, (a0)
  vsrl.vi  v1, v1, 3
  vsrl.vi  v2, v2, 3
  vsrl.vi  v3, v3, 3
  vmul.vx  v7, v1, s0
  vmacc.vx v7, s1, v2
  vadd.vv  v7, v7, v3
  vse8.v   v7, (a1)
  addi     a1, a1, 64

  vsrl.vi  v4, v4, 3
  vsrl.vi  v5, v5, 3
  vsrl.vi  v6, v6, 3
  vmul.vx  v8, v4, s0
  vmacc.vx v8, s1, v5
  vadd.vv  v8, v8, v6
  vse8.v   v8, (a1)
  fence
  fence.i                       // flush dirty gray_out lines to DRAM (exercises AXI4 AW burst merger)

  // =========================================================================
  // Self-check: verify all 512 output pixels against exact scalar reference
  // =========================================================================
  la       a0, rgb_in
  la       a1, gray_out
  li       t0, 0
  li       t1, 512
chk_rgb:
  lbu      t2, 0(a0)            // R
  lbu      t3, 1(a0)            // G
  lbu      t4, 2(a0)            // B
  srli     t2, t2, 3
  srli     t3, t3, 3
  srli     t4, t4, 3
  slli     t2, t2, 1            // 2 * (R>>3)
  slli     t5, t3, 2            // 4 * (G>>3)
  add      t5, t5, t3           // 5 * (G>>3)
  add      t2, t2, t5
  add      t2, t2, t4           // + (B>>3)
  lbu      t6, 0(a1)
  bne      t6, t2, fail_rgb
  addi     a0, a0, 3
  addi     a1, a1, 1
  addi     t0, t0, 1
  blt      t0, t1, chk_rgb

  li       a0, 0
  ret

fail_rgb:
  li       a0, 1
  ret

  .section .data
  .align 12
rgb_in:
  .set p, 0
  .rept 512
    .byte ((p * 37 + 13) & 0xFF)
    .byte ((p * 73 + 41) & 0xFF)
    .byte ((p * 19 + 97) & 0xFF)
    .set p, p + 1
  .endr

  .align 12
gray_out:
  .space 512
