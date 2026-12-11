// Copyright 2026
// Phase 3B Benchmark 3: RVV 1.0 Sparse Gather-Compute-Scatter (512 int32 elements)
//   - Source table src_tbl[512] (2 KiB, 4 KiB-aligned, cold in DRAM)
//   - Gather index table idx_gather[512] (2 KiB): partially clustered irregular
//     byte offsets where pairs/quads hit shared 8B words & hot elements to stress
//     EARTH/WarpPool Load CQ coalescing on indexed accesses.
//   - Scatter index table idx_scatter[512] (2 KiB): bijective permuted byte offsets
//     into dst_tbl[512] (2 KiB) so every scattered word is verified exactly.
//   - Kernel: Double-buffered LMUL=2 (vl=32, 16 tiles) vluxei32.v -> vmul.vx/vadd.vi
//     -> vsuxei32.v.
//   - Self-checking: verifies all 512 elements; returns a0=0 (tohost=0) on PASS.

  .section .text
  .globl main
main:
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma

  la       a0, idx_gather       // gather index pointer
  la       a1, idx_scatter      // scatter index pointer
  la       s0, src_tbl          // source base address
  la       s1, dst_tbl          // destination base address
  li       s2, 5                // scale factor
  li       t1, 8                // 8 double-buffered pairs = 16 tiles = 512 elems

gcs_loop:
  // Tile A: load gather & scatter index vectors (v0, v2), gather into v4
  vle32.v    v0, (a0)
  vle32.v    v2, (a1)
  addi       a0, a0, 128
  addi       a1, a1, 128
  vluxei32.v v4, (s0), v0

  // Tile B: load index vectors (v8, v10) & issue gather (v12) concurrently with Tile A VALU!
  vle32.v    v8, (a0)
  vle32.v    v10, (a1)
  addi       a0, a0, 128
  addi       a1, a1, 128
  vmul.vx    v6, v4, s2         // Tile A compute: 5 * gathered
  vadd.vi    v6, v6, 13         // + 13
  vluxei32.v v12, (s0), v8      // Tile B gather
  vsuxei32.v v6, (s1), v2       // Tile A scatter

  // Tile B compute & scatter
  vmul.vx    v14, v12, s2       // Tile B compute: 5 * gathered
  vadd.vi    v14, v14, 13       // + 13
  vsuxei32.v v14, (s1), v10     // Tile B scatter

  addi       t1, t1, -1
  bnez       t1, gcs_loop
  fence
  fence.i                       // flush dirty dst_tbl lines to DRAM (exercises AXI4 AW burst merger)

  // =========================================================================
  // Self-check: verify dst_tbl[idx_scatter[i]/4] == 5 * src_tbl[idx_gather[i]/4] + 13
  // =========================================================================
  la       a0, idx_gather
  la       a1, idx_scatter
  li       t0, 0
  li       t1, 512
chk_gcs:
  lwu      t2, 0(a0)            // gather byte offset
  lwu      t3, 0(a1)            // scatter byte offset
  add      t4, s0, t2
  lwu      t4, 0(t4)            // src value
  slli     t5, t4, 2
  add      t5, t5, t4           // 5 * src
  addi     t5, t5, 13           // + 13
  slli     t5, t5, 32
  srli     t5, t5, 32
  add      t6, s1, t3
  lwu      t6, 0(t6)            // dst value
  bne      t6, t5, fail_gcs
  addi     a0, a0, 4
  addi     a1, a1, 4
  addi     t0, t0, 1
  blt      t0, t1, chk_gcs

  li       a0, 0
  ret

fail_gcs:
  li       a0, 1
  ret

  .section .data
  .align 12
src_tbl:
  .set i, 0
  .rept 512
    .word (i * 17 + 23)
    .set i, i + 1
  .endr

  .align 12
// Partially clustered gather byte offsets:
// Groups of 4 elements access 2 adjacent 8B words with intra-word reuse & swapped halves:
//   elem 4k+0 -> (2k)*8 + 4
//   elem 4k+1 -> (2k)*8 + 0   (same 8B word!)
//   elem 4k+2 -> (2k)*8 + 4   (duplicate hot word!)
//   elem 4k+3 -> (2k+1)*8 + 0
// plus stride jumps across the 2 KiB table to trigger real cache refills.
idx_gather:
  .set g, 0
  .rept 128
    .set base_word, (((g * 5) & 127) * 16)
    .word (base_word + 4)
    .word (base_word + 0)
    .word (base_word + 4)
    .word (base_word + 8)
    .set g, g + 1
  .endr

  .align 12
// Bijective permuted scatter byte offsets (mod 512 with odd multiplier 13 -> bijection!)
// Clustered in pairs (p, p^1) inside each 8B word while visiting all 512 slots once.
idx_scatter:
  .set k, 0
  .rept 256
    .set pair_idx, ((k * 13) & 255)
    .word (pair_idx * 8 + 4)
    .word (pair_idx * 8 + 0)
    .set k, k + 1
  .endr

  .align 12
dst_tbl:
  .space 2048
