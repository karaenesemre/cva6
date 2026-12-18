// Copyright 2026
// Bare-Metal Shared-L1D Cache-Thrashing Microbenchmark (Mode A vs. Mode B)
//   - Compile with -DTHRASH_MODE=0 (Mode A: Scalar-Only Hot Working Set)
//     or          -DTHRASH_MODE=1 (Mode B: Scalar Hot + 40 KiB Vector Stream Interleaved)
//   - Shared HPDCache geometry: 32 KiB, 8-way, 16 B/line (256 sets), WB, random victim.
//   - Hot Scalar Working Set: 8 KiB (512 x 16 B cache lines = 25% of L1D).
//     1 warmup pass + 3 measured passes = 4 passes x 512 loads = 2048 scalar loads.
//     In Mode A: 512 cold misses + 1536 hits (0% post-warmup miss rate).
//   - Interleaved Vector Stream (Mode B only): 3 passes of 40 KiB (10240 x int32 = 2560 lines
//     = 1.25x L1D capacity) using vle32.v + vadd.vi + vse32.v (LMUL=2, vl=32, 128 B/tile),
//     one full 40 KiB stream before each of the 3 measured scalar passes.
//   - Self-checking: verifies exact 32-bit sum of all 2048 hot scalar loads AND (in Mode B)
//     exact 32-bit sum of all 10240 updated vector elements via zero-traffic pass-3 accumulation.
//     Returns a0 = 0 (tohost = 0) iff 100% bit-exact PASS.

#ifndef THRASH_MODE
#define THRASH_MODE 1
#endif

  .section .text
  .globl main
main:
  la       s0, hot_tbl          // s0 = base of 8 KiB hot scalar table (512 x 16 B lines)
  li       s1, 0                // s1 = running 32-bit scalar checksum
  li       s2, 4                // s2 = 4 scalar passes (1 warmup + 3 measured)
  li       s3, 0                // s3 = pass index (0..3)

#if THRASH_MODE == 1
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  vmv.v.i  v8, 0                // v8..v9 = pass-3 vector checksum accumulator (32 lanes)
#endif

outer_pass:
#if THRASH_MODE == 1
  // Interleave a 40 KiB vector streaming pass BEFORE measured scalar passes 1, 2, 3
  beqz     s3, do_scalar_pass

  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  la       a0, stream_buf       // 40 KiB (10240 int32 = 320 tiles of 128 B = 160 double-buf pairs)
  li       t1, 160
  li       t6, 3                // pass 3 accumulates exact vector checksum into v8

vec_stream_loop:
  vle32.v  v0, (a0)
  addi     a1, a0, 128
  vle32.v  v4, (a1)
  vadd.vi  v0, v0, 1
  vse32.v  v0, (a0)
  vadd.vi  v4, v4, 1
  vse32.v  v4, (a1)
  bne      s3, t6, skip_vchk
  vadd.vv  v8, v8, v0
  vadd.vv  v8, v8, v4
skip_vchk:
  addi     a0, a0, 256
  addi     t1, t1, -1
  bnez     t1, vec_stream_loop
  fence
#endif

do_scalar_pass:
  // Traverse all 512 hot cache lines (8 KiB) in coprime pseudo-random order (step +137 mod 512)
  li       t0, 0                // t0 = current line index k
  li       t1, 512              // t1 = loop count
scalar_hot_loop:
  slli     t2, t0, 4            // byte offset = k * 16 (1 word per 16 B cache line)
  add      t3, s0, t2
  lwu      t4, 0(t3)
  addw     s1, s1, t4
  addi     t0, t0, 137
  andi     t0, t0, 511
  addi     t1, t1, -1
  bnez     t1, scalar_hot_loop

  addi     s3, s3, 1
  blt      s3, s2, outer_pass

  // =========================================================================
  // Self-check 1: Exact scalar hot-table checksum across all 4 passes
  //   hot_tbl[k] = k*13 + 7 (k=0..511) -> sum/pass = 1,704,192
  //   4 passes -> expected s1 = 6,816,768 = 0x00680400
  // =========================================================================
  li       t0, 6816768
  bne      s1, t0, fail_scalar

#if THRASH_MODE == 1
  // =========================================================================
  // Self-check 2: Exact 32-bit checksum of all 10,240 updated stream_buf words
  //   init[i] = i*5 + 3; after 3 passes final[i] = i*5 + 6 (i=0..10239)
  //   sum = 5 * (10239 * 10240 / 2) + 6 * 10240 = 262,179,840 = 0x0FA08000
  // =========================================================================
  li       t0, 32
  vsetvli  t0, t0, e32, m2, ta, ma
  la       a2, vchk_scratch
  vse32.v  v8, (a2)
  fence
  li       t1, 0
  li       t2, 32
vchk_sum:
  lwu      t3, 0(a2)
  addw     t1, t1, t3
  addi     a2, a2, 4
  addi     t2, t2, -1
  bnez     t2, vchk_sum

  li       t4, 262179840
  bne      t1, t4, fail_vec
#endif

  li       a0, 0
  ret

fail_scalar:
  li       a0, 1
  ret

fail_vec:
  li       a0, 2
  ret

  .section .data
  .align 6
vchk_scratch:
  .space 128

  // 8 KiB hot scalar table (512 x 16 B cache lines, 4 KiB-aligned)
  .align 12
hot_tbl:
  .set k, 0
  .rept 512
    .word (k * 13 + 7), 0, 0, 0
    .set k, k + 1
  .endr

#if THRASH_MODE == 1
  // 40 KiB vector streaming buffer (10240 x int32 = 2560 cache lines = 1.25x 32 KiB L1D)
  .align 12
stream_buf:
  .set i, 0
  .rept 10240
    .word (i * 5 + 3)
    .set i, i + 1
  .endr
#endif
