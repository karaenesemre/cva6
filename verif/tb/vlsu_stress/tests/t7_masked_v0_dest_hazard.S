// Scenario 7: RVV 1.0 Section 5.3 Illegal Masked vd==v0 Rejection Verification
// Verifies that masked (vm=0) non-mask-producing loads and VALU targeting vd==v0
// are REJECTED with cvxif_resp.issue_resp.accept == 0 (ILLEGAL_INSTR) even when
// LMUL<=1 (nregs==1), leaving v0 and memory completely untouched:
//   - vle32.v   v0, (a0), v0.t      -> MUST reject (accept == 0)
//   - vlse32.v  v0, (a3), s0, v0.t  -> MUST reject (accept == 0)
//   - vluxei32.v v0, (a0), v1, v0.t -> MUST reject (accept == 0)
//   - vadd.vv   v0, v1, v2, v0.t    -> MUST reject (accept == 0)

  .section .text
  .globl _start
_start:
  li       a0, 0x80010040         // Buf A
  li       a1, 0x80010180         // Buf B
  li       a2, 0x800102C0         // Buf C (storeback verifying v0 untouched)
  li       a3, 0x80010400         // Buf D
  li       s0, 5                  // odd stride = 5
  li       s1, 0x00005555         // known non-zero v0 pattern

  vsetvli  t0, x0, e32, m1, tu, ma
  vmv.v.x  v0, s1                 // pre-fill v0 with 0x00005555
  vmv.v.i  v1, 4                  // valid small byte offsets & ALU source
  vmv.v.i  v2, 9                  // ALU source

  // All 4 illegal masked vd==v0 ops MUST be rejected (accept == 0) with zero side effects
  vle32.v    v0, (a0), v0.t
  vlse32.v   v0, (a3), s0, v0.t
  vluxei32.v v0, (a0), v1, v0.t
  vadd.vv    v0, v1, v2, v0.t

  // Store v0 to Buf C to verify neither VRF nor memory was altered
  vse32.v  v0, (a2)

  ecall
