// Copyright 2026
// Phase 3B Benchmark 4: RVV 1.0 32x32 int16 Strided Matrix Transpose
//   - Input:  32x32 int16 matrix mat_in  (2048 B, 4 KiB-aligned, cold in DRAM)
//   - Output: 32x32 int16 matrix mat_out (2048 B, 4 KiB-aligned)
//   - Kernel: 4-column-unrolled strided loads (vlse16.v with stride=64 B across 4
//     adjacent columns c, c+1, c+2, c+3 -> all 4 columns share the SAME 8B words,
//     exercising WarpPool inter-instruction coalescing!) + contiguous streaming stores
//     (4 x 64 B = 256 B via vse16.v -> exercising Store SQ & AXI4 AW burst merging).
//     Each transposed element also receives a lightweight +1 bias via vadd.vi (in-flight
//     overlap with next columns' strided loads) to exercise VALU+VLSU concurrency.
//   - Self-checking: verifies mat_out[c][r] == mat_in[r][c] + 1 for all 1024 entries.

  .section .text
  .globl main
main:
  li       t0, 32
  vsetvli  t0, t0, e16, m1, ta, ma

  la       a0, mat_in           // column base pointer in mat_in
  la       a1, mat_out          // row output pointer in mat_out
  li       s0, 64               // byte stride = 32 * 2 B = 64 B
  li       t1, 8                // 8 groups x 4 columns = 32 columns

transpose_loop:
  // Issue 4 adjacent strided column loads concurrently (4-entry Load IQ)
  // Columns c, c+1, c+2, c+3 share identical 8-byte words at every row!
  addi     t2, a0, 2
  addi     t3, a0, 4
  addi     t4, a0, 6
  vlse16.v v1, (a0), s0
  vlse16.v v2, (t2), s0
  vlse16.v v3, (t3), s0
  vlse16.v v4, (t4), s0
  addi     a0, a0, 8

  // Lightweight VALU pass (bias +1) + 4 contiguous 64 B streaming stores (256 B total)
  vadd.vi  v1, v1, 1
  vse16.v  v1, (a1)
  addi     a1, a1, 64

  vadd.vi  v2, v2, 1
  vse16.v  v2, (a1)
  addi     a1, a1, 64

  vadd.vi  v3, v3, 1
  vse16.v  v3, (a1)
  addi     a1, a1, 64

  vadd.vi  v4, v4, 1
  vse16.v  v4, (a1)
  addi     a1, a1, 64

  addi     t1, t1, -1
  bnez     t1, transpose_loop
  fence
  fence.i                       // flush dirty mat_out lines to DRAM (exercises AXI4 AW burst merger)

  // =========================================================================
  // Self-check: verify mat_out[c][r] == (mat_in[r][c] + 1) & 0xFFFF
  // =========================================================================
  la       a0, mat_in
  la       a1, mat_out
  li       s1, 0                // c = 0..31
  li       s3, 32
chk_col:
  li       s2, 0                // r = 0..31
chk_row:
  // expected = mat_in[r*32 + c] + 1
  slli     t2, s2, 5            // r * 32
  add      t2, t2, s1           // r*32 + c
  slli     t2, t2, 1
  add      t2, a0, t2
  lhu      t3, 0(t2)
  addi     t3, t3, 1
  li       t5, 0xFFFF
  and      t3, t3, t5

  // actual = mat_out[c*32 + r]
  slli     t4, s1, 5            // c * 32
  add      t4, t4, s2           // c*32 + r
  slli     t4, t4, 1
  add      t4, a1, t4
  lhu      t4, 0(t4)
  bne      t4, t3, fail_transpose

  addi     s2, s2, 1
  blt      s2, s3, chk_row
  addi     s1, s1, 1
  blt      s1, s3, chk_col

  li       a0, 0
  ret

fail_transpose:
  li       a0, 1
  ret

  .section .data
  .align 12
mat_in:
  .set e, 0
  .rept 1024
    .half ((e * 13 + 7) & 0xFFFF)
    .set e, e + 1
  .endr

  .align 12
mat_out:
  .space 2048
