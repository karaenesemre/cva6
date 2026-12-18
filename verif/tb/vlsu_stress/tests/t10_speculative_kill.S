// Scenario 10: Speculative Cancellation (commit_kill == 1) Torture Suite
// Labels matching kill_d<N>_* inject CV-X-IF commit_valid=1, commit_kill=1 with <N>-cycle delay.
//   10A: Killed unaligned & coalesced loads (vle32.v / vlse32.v) at d0, d5, d15
//   10B: Killed stores (vse32.v, vsse32.v, vsoxei32.v) at d0, d1, d5, d15 -> ZERO memory writes
//   10C: Killed masked load/store (v0.t) & killed vmv.v.i v0 / vmv.s.x v0 -> no sb_q lock leak
//   10D: Killed vsetvli / vsetivli (d0 & d5) -> architectural vl/vtype must stay undisturbed
//   10E: Burst of 14 killed vector ops (> 8-slot sb_q & 4-slot iq_q) followed by legal wave

  .section .text
  .globl _start
_start:
  li       a0, 0x80010040         // Buf A (256 B) - clean source data
  li       a1, 0x80010180         // Buf B (256 B) - alternate data for killed loads
  li       a2, 0x800102C0         // Buf C (256 B) - killed store target (must stay untouched!)
  li       a3, 0x80010400         // Buf D (512 B) - legal output target
  li       a4, 0x80010640         // Buf E (256 B) - index vector scratchpad

  addi     s0, a1, 3              // Buf B + 3 (unaligned)
  addi     s1, a1, 5              // Buf B + 5 (unaligned)
  addi     s2, a1, 7              // Buf B + 7 (unaligned split-beat)
  addi     s3, a2, 3              // Buf C + 3 (killed unaligned store target)
  addi     s4, a2, 64             // Buf C + 64 (killed strided store target)
  addi     s5, a2, 128            // Buf C + 128 (killed masked store target)
  li       s7, 4                  // stride = 4 (coalescable strided load/store)

  // Build index vector v8 = [0, 8, 16, 24, 32, 40, 48, 56] in Buf E
  vsetivli t0, 1, e32, m1, tu, ma
  addi     t6, a4, 0
  li       t1, 0
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)
  addi     t6, t6, 4
  li       t1, 8
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)
  addi     t6, t6, 4
  li       t1, 16
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)
  addi     t6, t6, 4
  li       t1, 24
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)
  addi     t6, t6, 4
  li       t1, 32
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)
  addi     t6, t6, 4
  li       t1, 40
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)
  addi     t6, t6, 4
  li       t1, 48
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)
  addi     t6, t6, 4
  li       t1, 56
  vmv.s.x  v8, t1
  vse32.v  v8, (t6)

  // Architectural baseline setup: vl = 8, e32, m1
  vsetivli t0, 8, e32, m1, tu, ma
  vle32.v  v8, (a4)               // index vector
  vle32.v  v1, (a0)               // known architectural values in v1..v4
  addi     t5, a0, 32
  vle32.v  v2, (t5)
  addi     t5, a0, 64
  vle32.v  v3, (t5)
  addi     t5, a0, 96
  vle32.v  v4, (t5)

  // =========================================================================
  // 10A: Killed unaligned & coalesced loads (0, 5, 15 cycle kill delays)
  // =========================================================================
kill_d0_ld1:
  vle32.v  v1, (s0)               // same-cycle kill (d=0) -> v1 must stay untouched
kill_d5_ld2:
  vle32.v  v2, (s1)               // late 5-cycle kill while inflight -> v2 must stay untouched
kill_d15_ld3:
  vlse32.v v3, (s2), s7           // very late 15-cycle kill while coalesced/inflight -> v3 untouched

  // Immediately consume v1..v3 legally to catch VRF corruption or sb_q lock leaks
  vadd.vi  v1, v1, 1
  vadd.vi  v2, v2, 2
  vadd.vi  v3, v3, 3

  // =========================================================================
  // 10B: Killed stores (vse32, vsse32, vsoxei32) -> MUST emit ZERO mem writes
  // =========================================================================
kill_d0_st1:
  vse32.v  v1, (a2)               // same-cycle kill -> ZERO writes
kill_d1_st2:
  vse32.v  v2, (s3)               // 1-cycle kill -> ZERO writes
kill_d5_st3:
  vsse32.v v3, (s4), s7           // 5-cycle kill -> ZERO writes
kill_d15_st4:
  vsoxei32.v v1, (a3), v8         // 15-cycle kill ordered store -> ZERO writes

  // =========================================================================
  // 10C: Killed masked load/store (v0.t) & killed vmv.v.i v0 / vmv.s.x v0
  // =========================================================================
  li       t3, 0x55               // architectural mask v0 = 0x55 (active elems 0,2,4,6)
  vmv.v.x  v0, t3
  vmv.v.i  v5, 11                 // known sentinel in v5
kill_d5_mld:
  vle32.v  v5, (s0), v0.t         // killed masked load
kill_d5_mst:
  vse32.v  v5, (s5), v0.t         // killed masked store -> ZERO writes
kill_d1_vmv_v0:
  vmv.v.i  v0, 0                  // killed VALU overwrite of v0 (d=1)!
  li       t4, 0xFF
kill_d1_vmvsx_v0:
  vmv.s.x  v0, t4                 // killed local sequencer overwrite of v0 (d=1)!

  // Legal dependent masked ops immediately reading v0 & writing v6 -> Buf D + 64
  vmv.v.i  v6, 7
  vle32.v  v6, (a0), v0.t
  addi     s6, a3, 64
  vse32.v  v6, (s6), v0.t

  // =========================================================================
  // 10D: Killed vsetvli / vsetivli (d=0 and d=5) -> vl=8, e32, m1 must hold!
  // =========================================================================
kill_d0_vset1:
  vsetivli t1, 2, e16, m2, ta, ma // same-cycle killed vsetivli
kill_d5_vset2:
  vsetvli  t2, x0, e64, m4, ta, ma // deferred killed vsetvli (d=5)

  // Legal ops using architectural vl=8, e32, m1
  addi     t5, a0, 64
  vle32.v  v9, (t5)
  vadd.vi  v9, v9, 5
  addi     s6, a3, 128
  vse32.v  v9, (s6)

  // =========================================================================
  // 10E: Burst of 14 killed vector ops (> 8-slot sb_q & 4-slot iq_q)
  //      followed by a full legal vle32 -> vmacc -> vse32 wave
  // =========================================================================
kill_d0_b01:
  vle32.v  v10, (s0)
kill_d1_b02:
  vle32.v  v11, (s1)
kill_d5_b03:
  vlse32.v v12, (s2), s7
kill_d15_b04:
  vle32.v  v13, (a1)
kill_d0_b05:
  vse32.v  v1, (a2)
kill_d1_b06:
  vse32.v  v2, (s3)
kill_d5_b07:
  vsse32.v v3, (s4), s7
kill_d5_b08:
  vmacc.vv v10, v1, v2
kill_d0_b09:
  vle32.v  v14, (s0)
kill_d1_b10:
  vle32.v  v15, (s1)
kill_d5_b11:
  vle32.v  v16, (s2)
kill_d15_b12:
  vle32.v  v17, (a1)
kill_d1_b13:
  vse32.v  v4, (a2)
kill_d5_b14:
  vmacc.vv v14, v3, v4

  // Full legal wave after 14-op kill burst (catches any leaked sb_q/iq_q/cq_q/sq_q slot!)
  vle32.v  v18, (a0)
  addi     t5, a0, 64
  vle32.v  v19, (t5)
  vmv.v.i  v20, 3
  vmacc.vv v20, v18, v19
  addi     s6, a3, 192
  vse32.v  v20, (s6)

  ecall
