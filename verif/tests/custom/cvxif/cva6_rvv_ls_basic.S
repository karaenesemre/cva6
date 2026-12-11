// Copyright 2026
// Comprehensive RISC-V "V" Extension v1.0 Load/Store & Config Verification (Phase 2D)
//
// Tests:
//   1. vsetvli / vsetivli / vsetvl (e8/e16/e32/e64, mf8..m8, keep-vl, vill, vl=0)
//   2. vmv.s.x / vmv.x.s (sign-extension for negative e8/e16/e32, 64-bit e64, vl=0 undisturbed)
//   3. vle / vse (8/16/32/64, LMUL=1/2/4, aligned + unaligned offsets +1/+3/+5)
//   4. v0.t masked vle32.v & vse32.v (undisturbed inactive lanes + zero inactive store writes)
//   5. vlse / vsse (positive, negative, 0 stride + interleaved 2x vlse32 & 2x vlse16 coalescing)
//   6. vlm.v / vsm.v (vl=13 -> evl=2 bytes transferred, remaining bytes untouched)
//   7. Whole-register vl{1,2,4}re* / vs{1,2,4}r under vill=1 and vl=0

  .section .text
  .globl main
main:
  // =========================================================================
  // TEST 1: vsetvli / vsetivli / vsetvl (e8/16/32/64, mf8..m8, keep-vl, vill, vl=0)
  // =========================================================================
  vsetvli  t0, x0, e8,  m1,  ta, ma
  li       t1, 64
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e8,  mf8, ta, ma
  li       t1, 8
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e8,  m8,  ta, ma
  li       t1, 512
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e16, mf4, ta, ma
  li       t1, 8
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e16, m4,  ta, ma
  li       t1, 128
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e32, mf2, ta, ma
  li       t1, 8
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e32, m2,  ta, ma
  li       t1, 32
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e64, m1,  ta, ma
  li       t1, 8
  bne      t0, t1, fail_t1

  vsetvli  t0, x0, e64, m8,  ta, ma
  li       t1, 64
  bne      t0, t1, fail_t1

  // vsetivli normal and clamped to VLMAX
  vsetivli t0, 13, e8,  m1,  ta, ma
  li       t1, 13
  bne      t0, t1, fail_t1

  vsetivli t0, 31, e64, m1,  ta, ma
  li       t1, 8
  bne      t0, t1, fail_t1

  // vsetvl: avl=10, vtype=(e32=2<<3 | m2=1) = 0x11 -> VLMAX=32, vl=10
  li       a0, 10
  li       a1, 0x11
  vsetvl   t0, a0, a1
  li       t1, 10
  bne      t0, t1, fail_t1

  // keep-vl (rd=x0, rs1=x0) with same VLMAX=32 (e16, m1) -> legal, vl stays 10
  vsetvli  x0, x0, e16, m1,  ta, ma
  li       t2, 0x1234
  vmv.s.x  v1, t2
  vmv.x.s  t3, v1
  bne      t2, t3, fail_t1

  // keep-vl with mismatched VLMAX (e64, m1 -> VLMAX=8 != 32) -> sets vill=1, vl=0
  vsetvli  x0, x0, e64, m1,  ta, ma

  // Explicit illegal vtype (e64, mf2 -> 0x1F) via vsetvl -> returns vl=0, sets vill=1
  li       a0, 4
  li       a1, 0x1F
  vsetvl   t0, a0, a1
  bnez     t0, fail_t1

  // Explicit vl=0 safety: vmv.s.x and vle32 must leave v2 undisturbed
  vsetivli t0, 1, e64, m1, ta, ma
  li       s0, 0x1122334455667788
  vmv.s.x  v2, s0
  vsetivli t0, 0, e64, m1, ta, ma
  bnez     t0, fail_t1
  la       a0, src_bytes
  vle64.v  v2, (a0)
  vmv.s.x  v2, zero
  vmv.x.s  t1, v2
  bne      t1, s0, fail_t1

  // =========================================================================
  // TEST 2: vmv.s.x / vmv.x.s (sign-extension for e8/e16/e32 & full 64-bit e64)
  // =========================================================================
  vsetivli x0, 1, e8, m1, ta, ma
  li       t0, 0x85
  vmv.s.x  v1, t0
  vmv.x.s  t1, v1
  li       t2, -123                  // sign-extended 0x85 = -123
  bne      t1, t2, fail_t2

  vsetivli x0, 1, e16, m1, ta, ma
  li       t0, 0x8123
  vmv.s.x  v1, t0
  vmv.x.s  t1, v1
  li       t2, -32477                // sign-extended 0x8123
  bne      t1, t2, fail_t2

  vsetivli x0, 1, e32, m1, ta, ma
  li       t0, 0x80001234
  vmv.s.x  v1, t0
  vmv.x.s  t1, v1
  li       t2, 0xFFFFFFFF80001234
  bne      t1, t2, fail_t2

  vsetivli x0, 1, e64, m1, ta, ma
  li       t0, 0xCAFEBABE12345678
  vmv.s.x  v1, t0
  vmv.x.s  t1, v1
  bne      t1, t0, fail_t2

  // =========================================================================
  // TEST 3A: Aligned vle/vse across EEW=8/16/32/64 & LMUL=1/2/4
  // =========================================================================
  // e8, m1 (vl=64 -> 64 B)
  vsetvli  t0, x0, e8, m1, ta, ma
  la       a0, src_bytes
  la       a1, dst_aligned
  vle8.v   v4, (a0)
  vse8.v   v4, (a1)
  li       a2, 64
  jal      ra, verify_bytes
  bnez     a0, fail_t3a_e8

  // e16, m2 (vl=64 -> 128 B = v4, v5)
  li       t0, 64
  vsetvli  x0, t0, e16, m2, ta, ma
  la       a0, src_bytes
  la       a1, dst_aligned
  vle16.v  v4, (a0)
  vse16.v  v4, (a1)
  li       a2, 128
  jal      ra, verify_bytes
  bnez     a0, fail_t3a_e16

  // e32, m4 (vl=64 -> 256 B = v8..v11)
  li       t0, 64
  vsetvli  x0, t0, e32, m4, ta, ma
  la       a0, src_bytes
  la       a1, dst_aligned
  vle32.v  v8, (a0)
  vse32.v  v8, (a1)
  li       a2, 256
  jal      ra, verify_bytes
  bnez     a0, fail_t3a_e32

  // e64, m2 (vl=16 -> 128 B = v12, v13)
  vsetivli x0, 16, e64, m2, ta, ma
  la       a0, src_bytes
  la       a1, dst_aligned
  vle64.v  v12, (a0)
  vse64.v  v12, (a1)
  li       a2, 128
  jal      ra, verify_bytes
  bnez     a0, fail_t3a_e64

  // =========================================================================
  // TEST 3B: Unaligned vle/vse (+1 for e16, +3 for e32, +5 for e64)
  // =========================================================================
  // Unaligned e16: load src_bytes+1 (vl=16 -> 32 B), store dst_unalign+3
  vsetivli x0, 16, e16, m1, ta, ma
  la       a0, src_bytes
  addi     a0, a0, 1
  la       a1, dst_unalign
  addi     a1, a1, 3
  vle16.v  v4, (a0)
  vse16.v  v4, (a1)
  li       a2, 32
  jal      ra, verify_bytes
  bnez     a0, fail_t3b_e16
  // Verify guard bytes before (+2) and after (+35) are untouched (0xCC)
  la       t0, dst_unalign
  lbu      t1, 2(t0)
  li       t2, 0xCC
  bne      t1, t2, fail_t3b_e16
  lbu      t1, 35(t0)
  bne      t1, t2, fail_t3b_e16

  // Unaligned e32: load src_bytes+3 (vl=8 -> 32 B), store dst_unalign2+5
  vsetivli x0, 8, e32, m1, ta, ma
  la       a0, src_bytes
  addi     a0, a0, 3
  la       a1, dst_unalign2
  addi     a1, a1, 5
  vle32.v  v5, (a0)
  vse32.v  v5, (a1)
  li       a2, 32
  jal      ra, verify_bytes
  bnez     a0, fail_t3b_e32
  la       t0, dst_unalign2
  lbu      t1, 4(t0)
  li       t2, 0xCC
  bne      t1, t2, fail_t3b_e32
  lbu      t1, 37(t0)
  bne      t1, t2, fail_t3b_e32

  // Unaligned e64: load src_bytes+5 (vl=8 -> 64 B), store dst_unalign3+3
  vsetivli x0, 8, e64, m1, ta, ma
  la       a0, src_bytes
  addi     a0, a0, 5
  la       a1, dst_unalign3
  addi     a1, a1, 3
  vle64.v  v6, (a0)
  vse64.v  v6, (a1)
  li       a2, 64
  jal      ra, verify_bytes
  bnez     a0, fail_t3b_e64
  la       t0, dst_unalign3
  lbu      t1, 2(t0)
  li       t2, 0xCC
  bne      t1, t2, fail_t3b_e64
  lbu      t1, 67(t0)
  bne      t1, t2, fail_t3b_e64

  // =========================================================================
  // TEST 4: v0.t Masked vle32.v & vse32.v (undisturbed inactive lanes)
  // =========================================================================
  vsetivli x0, 16, e32, m1, ta, ma
  la       a0, mask_pat_a55a
  vlm.v    v0, (a0)                  // mask bits = 0xA55A for 16 elements
  la       a0, sentinel_aa_words
  vle32.v  v6, (a0)                  // prefill v6 with 0xAAAAAAAA
  la       a0, src_words
  vle32.v  v6, (a0), v0.t            // masked load -> active=src_words, inactive=0xAAAAAAAA
  la       a1, dst_mask_ld
  vse32.v  v6, (a1)                  // unmasked dump of v6 to verify undisturbed lanes

  // Masked store into dst_mask_st (prefilled with 0x55555555)
  la       a2, dst_mask_st
  vse32.v  v6, (a2), v0.t
  fence                              // order scalar readback after CV-X-IF vector store

  // Scalar check of both dst_mask_ld and dst_mask_st across all 16 words
  li       s1, 0xA55A
  li       t0, 0
  li       t1, 16
  la       s2, src_words
  la       s3, dst_mask_ld
  la       s4, dst_mask_st
  li       s5, 0xAAAAAAAA
  li       s6, 0x55555555
mask_chk_loop:
  lwu      t2, 0(s2)
  lwu      t3, 0(s3)
  lwu      t4, 0(s4)
  andi     t5, s1, 1
  bnez     t5, mask_chk_active
  // Inactive lane: dst_mask_ld must be 0xAAAAAAAA, dst_mask_st must be 0x55555555
  bne      t3, s5, fail_t4_ld
  bne      t4, s6, fail_t4_st
  j        mask_chk_next
mask_chk_active:
  bne      t3, t2, fail_t4_ld
  bne      t4, t2, fail_t4_st
mask_chk_next:
  srli     s1, s1, 1
  addi     s2, s2, 4
  addi     s3, s3, 4
  addi     s4, s4, 4
  addi     t0, t0, 1
  blt      t0, t1, mask_chk_loop

  // =========================================================================
  // TEST 5: vlse / vsse (interleaved 2x vlse32, 2x vlse16, neg stride, 0 stride)
  // =========================================================================
  // 5A: Interleaved 2x vlse32 (4 iterations x 2 x 16 = 128 elems, stride=8)
  //     Back-to-back base+0 & base+4 merge inter-instruction in WarpPool CQ!
  vsetivli x0, 16, e32, m1, ta, ma
  la       s0, stride_src
  la       s1, dst_stride32
  li       s2, 4
  li       s3, 8                     // stride = 8 B
str32_loop:
  addi     t0, s0, 4
  vlse32.v v14, (s0), s3             // even 32-bit words (0,2,4,...,30)
  vlse32.v v15, (t0), s3             // odd  32-bit words (1,3,5,...,31)
  addi     t1, s1, 4
  vsse32.v v14, (s1), s3
  vsse32.v v15, (t1), s3
  addi     s0, s0, 128
  addi     s1, s1, 128
  addi     s2, s2, -1
  bnez     s2, str32_loop

  la       a0, stride_src
  la       a1, dst_stride32
  li       a2, 512
  jal      ra, verify_bytes
  bnez     a0, fail_t5a

  // 5B: Interleaved 2x vlse16 (2 iterations x 2 x 32 = 128 elems, stride=4)
  //     Both intra-instruction AND inter-instruction coalescing (4 elems/8B word)!
  li       t0, 32
  vsetvli  x0, t0, e16, m1, ta, ma
  la       s0, stride_src
  la       s1, dst_stride16
  li       s2, 2
  li       s3, 4                     // stride = 4 B
str16_loop:
  addi     t0, s0, 2
  vlse16.v v14, (s0), s3             // even 16-bit halfwords
  vlse16.v v15, (t0), s3             // odd  16-bit halfwords
  addi     t1, s1, 2
  vsse16.v v14, (s1), s3
  vsse16.v v15, (t1), s3
  addi     s0, s0, 128
  addi     s1, s1, 128
  addi     s2, s2, -1
  bnez     s2, str16_loop

  la       a0, stride_src
  la       a1, dst_stride16
  li       a2, 256
  jal      ra, verify_bytes
  bnez     a0, fail_t5b

  // 5C: Negative stride (stride = -4) reverses 8 words, then neg-stride store restores them!
  vsetivli x0, 8, e32, m1, ta, ma
  la       a0, src_words
  addi     a0, a0, 28                // point to element 7
  li       a1, -4
  vlse32.v v16, (a0), a1             // v16 = [w7, w6, w5, w4, w3, w2, w1, w0]
  la       a2, dst_neg_rev
  vse32.v  v16, (a2)                 // dump reversed array
  la       a3, dst_neg_rest
  addi     a3, a3, 28
  vsse32.v v16, (a3), a1             // store reversed with -4 -> forward order!
  fence                              // order scalar readback after CV-X-IF vector store

  // Verify dst_neg_rev[k] == src_words[7-k] and dst_neg_rest[k] == src_words[k]
  la       s0, src_words
  la       s1, dst_neg_rev
  la       s2, dst_neg_rest
  li       t0, 0
  li       t1, 8
neg_chk_loop:
  slli     t2, t0, 2
  add      t3, s0, t2
  lwu      t4, 0(t3)                 // src_words[k]
  add      t3, s2, t2
  lwu      t5, 0(t3)                 // dst_neg_rest[k]
  bne      t4, t5, fail_t5c
  li       t6, 7
  sub      t6, t6, t0
  slli     t6, t6, 2
  add      t3, s1, t6
  lwu      t5, 0(t3)                 // dst_neg_rev[7-k]
  bne      t4, t5, fail_t5c
  addi     t0, t0, 1
  blt      t0, t1, neg_chk_loop

  // 5D: Zero stride (stride = 0) -> all 8 elements broadcast src_words[0]
  vsetivli x0, 8, e32, m1, ta, ma
  la       a0, src_words
  vlse32.v v17, (a0), zero
  la       a1, dst_zero_str
  vse32.v  v17, (a1)
  fence                              // order scalar readback after CV-X-IF vector store
  lwu      s0, 0(a0)
  li       t0, 0
  li       t1, 8
zstr_chk_loop:
  lwu      t2, 0(a1)
  bne      t2, s0, fail_t5d
  addi     a1, a1, 4
  addi     t0, t0, 1
  blt      t0, t1, zstr_chk_loop

  // =========================================================================
  // TEST 6: vlm.v / vsm.v (vl=13 -> evl = ceil(13/8) = 2 bytes)
  // =========================================================================
  vsetivli x0, 13, e8, m1, ta, ma
  la       a0, src_vlm
  la       a1, dst_vsm
  vlm.v    v20, (a0)
  vsm.v    v20, (a1)
  fence                              // order scalar readback after CV-X-IF vector store
  lbu      t0, 0(a0)
  lbu      t1, 0(a1)
  bne      t0, t1, fail_t6
  lbu      t0, 1(a0)
  lbu      t1, 1(a1)
  bne      t0, t1, fail_t6
  // Remaining bytes 2..7 must remain untouched sentinel 0xDD
  li       t2, 0xDD
  lbu      t1, 2(a1)
  bne      t1, t2, fail_t6
  lbu      t1, 3(a1)
  bne      t1, t2, fail_t6
  lbu      t1, 7(a1)
  bne      t1, t2, fail_t6

  // =========================================================================
  // TEST 7: Whole-Register vl{1,2,4}re* / vs{1,2,4}r under vill=1 AND vl=0
  // =========================================================================
  // Force vill = 1 via illegal vsetvl
  li       a0, 4
  li       a1, 0x1F
  vsetvl   t0, a0, a1
  bnez     t0, fail_t7

  // vl1re32.v / vs1r.v while vill == 1 (64 B)
  la       a0, src_bytes
  la       a1, dst_whole1
  vl1re32.v v21, (a0)
  vs1r.v    v21, (a1)
  li       a2, 64
  jal      ra, verify_bytes
  bnez     a0, fail_t7

  // vl2re64.v / vs2r.v while vill == 1 (128 B = v22, v23)
  la       a0, src_bytes
  la       a1, dst_whole2
  vl2re64.v v22, (a0)
  vs2r.v    v22, (a1)
  li       a2, 128
  jal      ra, verify_bytes
  bnez     a0, fail_t7

  // Set vl = 0 (legal vtype, vl=0), then run vl4re8.v / vs4r.v (256 B = v24..v27)
  vsetivli x0, 0, e8, m1, ta, ma
  la       a0, src_bytes
  la       a1, dst_whole4
  vl4re8.v v24, (a0)
  vs4r.v   v24, (a1)
  li       a2, 256
  jal      ra, verify_bytes
  bnez     a0, fail_t7

  // ALL TESTS PASSED!
  li       a0, 0
  jal      exit

// Helper: verify_bytes(a0=src, a1=dst, a2=len) -> returns a0=0 if equal, 1 on mismatch
verify_bytes:
  fence                              // ensure preceding CV-X-IF vector stores have retired to HPDcache
  li       t0, 0
vb_loop:
  lbu      t1, 0(a0)
  lbu      t2, 0(a1)
  bne      t1, t2, vb_fail
  addi     a0, a0, 1
  addi     a1, a1, 1
  addi     t0, t0, 1
  blt      t0, a2, vb_loop
  li       a0, 0
  ret
vb_fail:
  li       a0, 1
  ret

fail_t1:
  li       a0, 2
  jal      exit
fail_t2:
  li       a0, 3
  jal      exit
fail_t3a_e8:
  li       a0, 4
  jal      exit
fail_t3a_e16:
  li       a0, 5
  jal      exit
fail_t3a_e32:
  li       a0, 6
  jal      exit
fail_t3a_e64:
  li       a0, 7
  jal      exit
fail_t3b_e16:
  li       a0, 8
  jal      exit
fail_t3b_e32:
  li       a0, 9
  jal      exit
fail_t3b_e64:
  li       a0, 10
  jal      exit
fail_t4_ld:
  li       a0, 11
  jal      exit
fail_t4_st:
  li       a0, 12
  jal      exit
fail_t5a:
  li       a0, 13
  jal      exit
fail_t5b:
  li       a0, 14
  jal      exit
fail_t5c:
  li       a0, 15
  jal      exit
fail_t5d:
  li       a0, 16
  jal      exit
fail_t6:
  li       a0, 17
  jal      exit
fail_t7:
  li       a0, 18
  jal      exit

  .section .data
  .balign 4096
src_bytes:
  .set idx, 0
  .rept 256
    .byte ((idx * 37 + 19) & 0xFF)
    .set idx, idx + 1
  .endr

  .balign 64
src_words:
  .word 0x10010001, 0x10020002, 0x10030003, 0x10040004
  .word 0x10050005, 0x10060006, 0x10070007, 0x10080008
  .word 0x10090009, 0x100A000A, 0x100B000B, 0x100C000C
  .word 0x100D000D, 0x100E000E, 0x100F000F, 0x10100010

  .balign 64
sentinel_aa_words:
  .rept 16
    .word 0xAAAAAAAA
  .endr

  .balign 64
mask_pat_a55a:
  .byte 0x5A, 0xA5, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00

  .balign 64
src_vlm:
  .byte 0xB7, 0x19, 0xFE, 0xED, 0xCA, 0xFE, 0xBA, 0xBE

  .balign 64
dst_vsm:
  .rept 8
    .byte 0xDD
  .endr

  .balign 64
stride_src:
  .set sidx, 0
  .rept 128
    .word (0x70000000 + sidx)
    .set sidx, sidx + 1
  .endr

  .balign 64
dst_aligned:
  .rept 256
    .byte 0xEE
  .endr

  .balign 64
dst_unalign:
  .rept 64
    .byte 0xCC
  .endr

  .balign 64
dst_unalign2:
  .rept 64
    .byte 0xCC
  .endr

  .balign 64
dst_unalign3:
  .rept 80
    .byte 0xCC
  .endr

  .balign 64
dst_mask_ld:
  .rept 16
    .word 0x33333333
  .endr

  .balign 64
dst_mask_st:
  .rept 16
    .word 0x55555555
  .endr

  .balign 64
dst_stride32:
  .rept 128
    .word 0xDEADBEEF
  .endr

  .balign 64
dst_stride16:
  .rept 64
    .word 0xDEADBEEF
  .endr

  .balign 64
dst_neg_rev:
  .rept 8
    .word 0xBAD00001
  .endr

  .balign 64
dst_neg_rest:
  .rept 8
    .word 0xBAD00002
  .endr

  .balign 64
dst_zero_str:
  .rept 8
    .word 0xBAD00003
  .endr

  .balign 64
dst_whole1:
  .rept 64
    .byte 0x77
  .endr

  .balign 64
dst_whole2:
  .rept 128
    .byte 0x77
  .endr

  .balign 64
dst_whole4:
  .rept 256
    .byte 0x77
  .endr
