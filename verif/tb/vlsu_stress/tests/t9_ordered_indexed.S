// Scenario 9: RVV 1.0 Ordered Indexed Loads & Stores (vsoxei32/64 & vloxei32/64)
//   9A: vsoxei32.v & vsoxei64.v across distinct 8B words (st_waw_inflight does NOT serialize them)
//   9B: vsoxei32.v & vsoxei64.v across duplicate/aliased offsets (higher element index MUST win)
//   9C: vsoxei32.v & vsoxei64.v across unaligned 8B-boundary-crossing split-beat offsets
//   9D: Masked vsoxei32.v (v0.t) with inactive elements skipped cleanly
//   9E: vloxei32.v & vloxei64.v across distinct 8B words (strict per-element serialization)
//   9F: vloxei32.v & vloxei64.v across duplicate/same-word offsets (MUST NOT cross-element coalesce)
//   9G: vloxei32.v & vloxei64.v across unaligned 8B-boundary-crossing split-beat offsets
//   9H: Back-to-back vsoxei32.v -> vloxei32.v -> vmacc.vv chaining + masked unaligned vloxei32.v

  .section .text
  .globl _start
_start:
  li       a0, 0x80010040         // Buf A (256 B) - source data
  li       a1, 0x80010180         // Buf B (256 B) - distinct & unaligned e32 target
  li       a2, 0x800102C0         // Buf C (256 B) - aliased, masked, chained e32 target
  li       a3, 0x80010400         // Buf D (512 B) - e64 targets
  li       a4, 0x80010640         // Buf E (256 B) - index table scratchpad

  addi     s0, a0, 64             // Buf A + 64 (e64 source data)
  addi     s1, a1, 128            // Buf B + 128 (e32 unaligned split-beat target)
  addi     s2, a2, 64             // Buf C + 64  (e32 masked ordered store target)
  addi     s3, a2, 128            // Buf C + 128 (e32 chained vsoxei->vloxei target)
  addi     s4, a3, 160            // Buf D + 160 (e64 aliased target)
  addi     s5, a3, 256            // Buf D + 256 (e64 unaligned split-beat target)

  // =========================================================================
  // Build 32-bit index vectors in Buf E using Phase 3A vmv.s.x + vse32.v (vl=1)
  // =========================================================================
  vsetivli t0, 1, e32, m1, tu, ma

  // v2 (Buf E + 0): distinct 8B words [0, 8, 16, 24, 32, 40, 48, 56]
  addi     t6, a4, 0
  li       t1, 0
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 8
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 16
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 24
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 32
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 40
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 48
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 56
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)

  // v4 (Buf E + 32): duplicate/same-word offsets [0, 4, 0, 4, 8, 12, 8, 12]
  addi     t6, a4, 32
  li       t1, 0
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 4
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 0
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 4
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 8
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 12
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 8
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 12
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)

  // v6 (Buf E + 64): unaligned split-beat offsets [6, 14, 22, 30, 38, 46, 54, 62]
  addi     t6, a4, 64
  li       t1, 6
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 14
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 22
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 30
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 38
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 46
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 54
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)
  addi     t6, t6, 4
  li       t1, 62
  vmv.s.x  v1, t1
  vse32.v  v1, (t6)

  // Load 32-bit index vectors v2, v4, v6 + source data v10, v12 (vl=8, e32)
  vsetivli t0, 8, e32, m1, tu, ma
  addi     s6, a4, 0
  vle32.v  v2, (s6)               // distinct 8B words [0,8,16,24,32,40,48,56]
  addi     s6, a4, 32
  vle32.v  v4, (s6)               // aliased same-word [0,4,0,4,8,12,8,12]
  addi     s6, a4, 64
  vle32.v  v6, (s6)               // unaligned split   [6,14,22,30,38,46,54,62]
  vle32.v  v10, (a0)              // 8 distinct e32 values from Buf A
  li       t2, 3
  vmul.vx  v12, v10, t2
  vadd.vi  v12, v12, 7            // distinct values for aliased/masked stores

  // =========================================================================
  // Build 64-bit index vectors v3, v5, v7 using Buf E + 96 (64B reused cleanly)
  // =========================================================================
  vsetivli t0, 1, e64, m1, tu, ma

  // v3: distinct 64-bit offsets [0, 16, 32, 48, 64, 80, 96, 112]
  addi     t6, a4, 96
  li       t1, 0
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 16
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 32
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 48
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 64
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 80
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 96
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 112
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  vsetivli t0, 8, e64, m1, tu, ma
  addi     s7, a4, 96
  vle64.v  v3, (s7)

  // v5: aliased 64-bit offsets [0, 8, 0, 8, 16, 16, 24, 24]
  vsetivli t0, 1, e64, m1, tu, ma
  addi     t6, a4, 96
  li       t1, 0
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 8
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 0
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 8
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 16
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 16
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 24
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 24
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  vsetivli t0, 8, e64, m1, tu, ma
  vle64.v  v5, (s7)

  // v7: unaligned 64-bit split-beat offsets [5, 13, 21, 29, 37, 45, 53, 61]
  vsetivli t0, 1, e64, m1, tu, ma
  addi     t6, a4, 96
  li       t1, 5
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 13
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 21
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 29
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 37
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 45
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 53
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  addi     t6, t6, 8
  li       t1, 61
  vmv.s.x  v1, t1
  vse64.v  v1, (t6)
  vsetivli t0, 8, e64, m1, tu, ma
  vle64.v  v7, (s7)
  vle64.v  v11, (s0)              // 8 distinct e64 source values from Buf A + 64

  // Load non-trivial mask into v0: 0xA5 = 0b1010_0101 (active elems: 0, 2, 5, 7)
  vsetivli t0, 8, e32, m1, tu, ma
  li       t3, 0xA5
  vmv.v.x  v0, t3
  // Seed v21 with sentinel pattern so masked vloxei32.v verifies inactive elems stay untouched
  li       t4, 0x13572468
  vmv.v.x  v21, t4

  // =========================================================================
  // 9A: Ordered indexed stores across distinct 8B words (vsoxei32 & vsoxei64)
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vsoxei32.v v10, (a1), v2        // 8 distinct 8B words in Buf B
  vsetivli t0, 8, e64, m1, tu, ma
  vsoxei64.v v11, (a3), v3        // 8 distinct 8B words in Buf D

  // =========================================================================
  // 9B: Ordered indexed stores across duplicate/aliased offsets (higher elem wins)
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vsoxei32.v v12, (a2), v4        // [0,4,0,4,8,12,8,12] in Buf C
  vsetivli t0, 8, e64, m1, tu, ma
  vsoxei64.v v11, (s4), v5        // [0,8,0,8,16,16,24,24] in Buf D + 160

  // =========================================================================
  // 9C: Ordered indexed stores across unaligned 8B-crossing split-beat offsets
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vsoxei32.v v10, (s1), v6        // [6,14,22,30,38,46,54,62] in Buf B + 128
  vsetivli t0, 8, e64, m1, tu, ma
  vsoxei64.v v11, (s5), v7        // [5,13,21,29,37,45,53,61] in Buf D + 256

  // =========================================================================
  // 9D: Masked ordered indexed store (v0.t, active elems {0,2,5,7} only)
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vsoxei32.v v12, (s2), v2, v0.t  // Buf C + 64, only elems 0,2,5,7 written

  // =========================================================================
  // 9E: Ordered indexed loads across distinct 8B words (vloxei32 & vloxei64)
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vloxei32.v v14, (a1), v2        // strict element-ordered read of Buf B
  vsetivli t0, 8, e64, m1, tu, ma
  vloxei64.v v15, (a3), v3        // strict element-ordered read of Buf D

  // =========================================================================
  // 9F: Ordered indexed loads across duplicate/same-word offsets (NO CQ coalesce!)
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vloxei32.v v16, (a2), v4        // [0,4,0,4,8,12,8,12] -> MUST issue 8 separate reads!
  vsetivli t0, 8, e64, m1, tu, ma
  vloxei64.v v17, (s4), v5        // [0,8,0,8,16,16,24,24] -> MUST issue 8 separate reads!

  // =========================================================================
  // 9G: Ordered indexed loads across unaligned 8B-crossing split-beat offsets
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vloxei32.v v18, (s1), v6        // 8 elems x 2 split beats = 16 ordered reads
  vsetivli t0, 8, e64, m1, tu, ma
  vloxei64.v v19, (s5), v7        // 8 elems x 2 split beats = 16 ordered reads

  // =========================================================================
  // 9H: Back-to-back vsoxei32.v -> vloxei32.v -> vmacc.vv + masked vloxei32.v
  // =========================================================================
  vsetivli t0, 8, e32, m1, tu, ma
  vsoxei32.v v14, (s3), v2        // ordered scatter to Buf C + 128
  vloxei32.v v20, (s3), v2        // immediate RAW ordered gather from Buf C + 128
  vmacc.vv   v20, v14, v16        // VALU chaining right after vloxei32.v
  vloxei32.v v21, (s1), v6, v0.t  // masked unaligned ordered gather (4 active elems x 2 beats = 8)

  ecall
