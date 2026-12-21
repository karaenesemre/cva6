// Copyright 2026
// Bare-Metal Full-CVA6 Hardware Coherence Torture Test (ZERO explicit fences!)
//   Tests Option-A coherence (HPDCache WT + scalar store snoop + glitch-free
//   host_stbuf_empty + deadlock-free scalar load stall + 16 B CMO_INVAL_NLINE)
//   across both MEM_BACKEND=0 (Shared HPDCache) and MEM_BACKEND=1 (Private RO-vL1D).
//
//   Test 1: Pre-warm vL1D -> Scalar sw -> Immediate vle32.v (0 fences)
//   Test 2: Pre-warm HPDCache -> vse32.v + unaligned vse8.v -> Immediate scalar lwu/lbu (0 fences)
//   Test 3: 256-iteration tight same-64B-line Scalar <-> Vector ping-pong (0 fences)
//
//   Self-checking: returns a0 = 0 (tohost = 0) on 100% bit-exact PASS, non-zero on FAIL.

  .section .text
  .globl main
main:
  // =========================================================================
  // TEST 1: Pre-warm vL1D -> Scalar Write -> Immediate vle32.v (ZERO fences)
  // =========================================================================
  li       t0, 16
  vsetvli  t0, t0, e32, m1, ta, ma

  // Warm 4 x 64 B lines (64 words) of buf_s2v into private vL1D
  la       a0, buf_s2v
  vle32.v  v0, (a0)
  addi     a0, a0, 64
  vle32.v  v1, (a0)
  addi     a0, a0, 64
  vle32.v  v2, (a0)
  addi     a0, a0, 64
  vle32.v  v3, (a0)

  // Scalar overwrites all 64 words of buf_s2v with new pattern: i*17 + 0x1234
  la       a0, buf_s2v
  li       t0, 0
  li       t1, 64
  li       t2, 0x1234
t1_scalar_wr:
  sw       t2, 0(a0)
  addi     a0, a0, 4
  addi     t2, t2, 17
  addi     t0, t0, 1
  blt      t0, t1, t1_scalar_wr

  // IMMEDIATELY (ZERO fences!) vector reads buf_s2v, adds +1, stores to buf_s2v_out
  la       a0, buf_s2v
  la       a1, buf_s2v_out
  li       t0, 4
t1_vec_rd:
  vle32.v  v4, (a0)
  vadd.vi  v4, v4, 1
  vse32.v  v4, (a1)
  addi     a0, a0, 64
  addi     a1, a1, 64
  addi     t0, t0, -1
  bnez     t0, t1_vec_rd

  // IMMEDIATELY (ZERO fences!) scalar verifies all 64 output words == i*17 + 0x1235
  la       a1, buf_s2v_out
  li       t0, 0
  li       t1, 64
  li       t2, 0x1235
t1_chk:
  lwu      t3, 0(a1)
  bne      t3, t2, fail_t1
  addi     a1, a1, 4
  addi     t2, t2, 17
  addi     t0, t0, 1
  blt      t0, t1, t1_chk

  // =========================================================================
  // TEST 2: Pre-warm HPDCache -> vse32.v & unaligned vse8.v -> Immediate Scalar
  // =========================================================================
  // Scalar reads all 16 x 16 B lines (256 B) of buf_v2s so HPDCache is HOT!
  la       a0, buf_v2s
  li       t0, 0
  li       t1, 16
  li       s0, 0
t2_warm_hpd:
  lwu      t2, 0(a0)
  addw     s0, s0, t2
  addi     a0, a0, 16
  addi     t0, t0, 1
  blt      t0, t1, t2_warm_hpd

  // Load new 64 B word pattern from pat_v2s into v5, store aligned 64 B to buf_v2s+0
  li       t0, 16
  vsetvli  t0, t0, e32, m1, ta, ma
  la       a2, pat_v2s
  vle32.v  v5, (a2)
  la       a0, buf_v2s
  vse32.v  v5, (a0)

  // Unaligned partial byte store: 19 bytes to buf_v2s + 64 + 5 (crosses 16 B boundary!)
  li       t0, 19
  vsetvli  t0, t0, e8, m1, ta, ma
  la       a3, pat_bytes
  vle8.v   v6, (a3)
  la       a0, buf_v2s
  addi     a0, a0, 69            // offset 64 + 5 -> touches bytes 69..87 (sublines +64 and +80)
  vse8.v   v6, (a0)

  // IMMEDIATELY (ZERO fences!) scalar reads hot HPDCache lines back and checks bit-exact!
  la       a0, buf_v2s
  la       a2, pat_v2s
  li       t0, 0
  li       t1, 16
t2_chk_aligned:
  lwu      t2, 0(a0)
  lwu      t3, 0(a2)
  bne      t2, t3, fail_t2_aligned
  addi     a0, a0, 4
  addi     a2, a2, 4
  addi     t0, t0, 1
  blt      t0, t1, t2_chk_aligned

  // Check bytes 64..68 untouched (0x5A), bytes 69..87 == pat_bytes[0..18], bytes 88..95 untouched (0x5A)
  la       a0, buf_v2s
  addi     a0, a0, 64
  li       t0, 0
  li       t1, 5
  li       t4, 0x5A
t2_chk_pre:
  lbu      t2, 0(a0)
  bne      t2, t4, fail_t2_unaligned
  addi     a0, a0, 1
  addi     t0, t0, 1
  blt      t0, t1, t2_chk_pre

  la       a3, pat_bytes
  li       t0, 0
  li       t1, 19
t2_chk_mid:
  lbu      t2, 0(a0)
  lbu      t3, 0(a3)
  bne      t2, t3, fail_t2_unaligned
  addi     a0, a0, 1
  addi     a3, a3, 1
  addi     t0, t0, 1
  blt      t0, t1, t2_chk_mid

  li       t0, 0
  li       t1, 8
t2_chk_post:
  lbu      t2, 0(a0)
  bne      t2, t4, fail_t2_unaligned
  addi     a0, a0, 1
  addi     t0, t0, 1
  blt      t0, t1, t2_chk_post

  // =========================================================================
  // TEST 3: 256-Iteration Same-64B-Line Scalar <-> Vector Ping-Pong (0 fences)
  // =========================================================================
  li       t0, 16
  vsetvli  t0, t0, e32, m1, ta, ma
  la       s0, pingpong_line     // single 64 B line (16 x int32)
  li       s1, 0                 // iter = 0..255
  li       s2, 256
  li       s3, 0                 // golden word[0] tracker? Track exact idx + shadow check

  // Initialize golden shadow array on separate line (never touched by vector)
  la       s4, shadow_line
  li       t0, 0
  li       t1, 16
t3_init:
  slli     t2, t0, 2
  add      t3, s0, t2
  add      t4, s4, t2
  li       t5, 100
  add      t5, t5, t0
  sw       t5, 0(t3)
  sw       t5, 0(t4)
  addi     t0, t0, 1
  blt      t0, t1, t3_init

t3_pingpong_loop:
  // idx = (iter * 5) & 15
  slli     t0, s1, 2
  add      t0, t0, s1
  andi     t0, t0, 15            // word index 0..15
  slli     t1, t0, 2             // byte offset 0..60

  // new_val = iter * 29 + 7
  slli     t2, s1, 5             // iter * 32
  sub      t2, t2, s1            // iter * 31
  sub      t2, t2, s1            // iter * 30
  sub      t2, t2, s1            // iter * 29
  addi     t2, t2, 7

  // Scalar writes pingpong_line[idx] = new_val (and updates shadow_line[idx] = new_val)
  add      t3, s0, t1
  sw       t2, 0(t3)
  add      t4, s4, t1
  sw       t2, 0(t4)

  // IMMEDIATELY (ZERO fences!) Vector reads entire 64 B line, adds +3 to all 16 words, stores back
  vle32.v  v0, (s0)
  vadd.vi  v0, v0, 3
  vse32.v  v0, (s0)

  // Update shadow_line[0..15] += 3 in scalar (runs concurrently with/right after vse!)
  // First IMMEDIATELY read back pingpong_line[idx] and neighbor [(idx+7)&15] via scalar!
  lwu      t5, 0(t3)
  addi     t6, t2, 3
  bne      t5, t6, fail_t3

  addi     a4, t0, 7
  andi     a4, a4, 15
  slli     a4, a4, 2
  add      a5, s0, a4
  add      a6, s4, a4
  lwu      t5, 0(a5)
  lwu      t6, 0(a6)
  addi     t6, t6, 3
  bne      t5, t6, fail_t3_neighbor

  // Advance all 16 shadow entries by +3 so shadow_line stays exact
  li       t0, 0
  li       t1, 16
t3_upd_shadow:
  slli     a4, t0, 2
  add      a6, s4, a4
  lwu      t6, 0(a6)
  addi     t6, t6, 3
  sw       t6, 0(a6)
  addi     t0, t0, 1
  blt      t0, t1, t3_upd_shadow

  addi     s1, s1, 1
  blt      s1, s2, t3_pingpong_loop

  // Final full 16-word check of pingpong_line vs shadow_line
  li       t0, 0
  li       t1, 16
t3_final_chk:
  slli     a4, t0, 2
  add      a5, s0, a4
  add      a6, s4, a4
  lwu      t5, 0(a5)
  lwu      t6, 0(a6)
  bne      t5, t6, fail_t3_final
  addi     t0, t0, 1
  blt      t0, t1, t3_final_chk

  li       a0, 0
  ret

fail_t1:
  li       a0, 1
  ret
fail_t2_aligned:
  li       a0, 2
  ret
fail_t2_unaligned:
  li       a0, 3
  ret
fail_t3:
  li       a0, 4
  ret
fail_t3_neighbor:
  li       a0, 5
  ret
fail_t3_final:
  li       a0, 6
  ret

  .section .data
  .align 6
buf_s2v:
  .set i, 0
  .rept 64
    .word (0xAAAA0000 + i)
    .set i, i + 1
  .endr

  .align 6
buf_s2v_out:
  .space 256

  .align 6
buf_v2s:
  .rept 256
    .byte 0x5A
  .endr

  .align 6
pat_v2s:
  .set i, 0
  .rept 16
    .word (0x55551000 + i * 37)
    .set i, i + 1
  .endr

  .align 6
pat_bytes:
  .set i, 0
  .rept 32
    .byte ((0xC1 + i * 11) & 0xFF)
    .set i, i + 1
  .endr

  .align 6
pingpong_line:
  .space 64

  .align 6
shadow_line:
  .space 64
