// Scenario 1: Unaligned Memory Aliasing + RMW Chaining
// - Pre/post 64B guard bands surround every buffer (Buf A=0x80010040, Buf B=0x80010180,
//   Buf C=0x800102C0, Buf D=0x80010400, Buf E=0x80010640).
// - Zero NOPs / zero bubbles between dependent vse32 -> vle32 -> vmacc.vv chains.
// - Uses ONLY Phase 3A VALU subset + VLSU + vsetvli/vsetivli.

  .section .text
  .globl _start
_start:
  // Pre-compute all buffer addresses before vector chains (zero scalar bubbles inside chains)
  li       a0, 0x80010040         // Buf A (256 B, 64B-aligned)
  addi     a1, a0, 64             // Buf A + 64
  addi     a2, a0, 128            // Buf A + 128
  addi     a3, a0, 192            // Buf A + 192

  li       s0, 0x80010180         // Buf B (256 B, 64B-aligned)
  addi     s1, s0, 1              // base+1  (unaligned, crosses 8B/16B/64B boundaries)
  addi     s2, s0, 3              // base+3  (partial byte overlap with base+1)
  addi     s3, s0, 5              // base+5  (partial byte overlap)
  addi     s4, s0, 7              // base+7  (elem 0 crosses 8B boundary)
  addi     s5, s0, 61             // base+61 (elem 0 crosses 64B cache-line boundary!)
  addi     s6, s0, 63             // base+63 (elem 0 crosses 64B boundary + overlaps base+61!)
  addi     s7, s0, 2              // base+2

  li       s8, 0x80010400         // Buf D (512 B, 64B-aligned)
  addi     s9, s8, 1              // Buf D + 1 (LMUL=2 128B unaligned)
  addi     s10, s8, 3             // Buf D + 3 (LMUL=2 partial overlap)
  addi     s11, s8, 5             // Buf D + 5

  // Initialize source & accumulator registers from Buf A
  vsetvli  t0, x0, e32, m1, tu, ma
  vle32.v  v1, (a0)
  vle32.v  v3, (a1)
  vle32.v  v5, (a2)
  vle32.v  v7, (a3)

  // --- Chain 1A: Mandatory vse32(base+1) -> vle32(base+3) -> vmacc.vv (ZERO GAP) ---
  vse32.v  v1, (s1)               // unaligned store to base+1 (spans base+1..base+64)
  vle32.v  v2, (s2)               // immediate overlapping load from base+3
  vmacc.vv v3, v2, v1             // immediate zero-gap RMW accumulation

  // --- Chain 1B: 64B cache-line crossing + WAR/RAW back-to-back unaligned chain ---
  vse32.v  v3, (s5)               // base+61 (elem 0 crosses 64B line boundary)
  vle32.v  v4, (s6)               // base+63 (partial byte overlap across 64B line)
  vmacc.vv v5, v4, v2             // zero-gap RMW
  vse32.v  v5, (s3)               // base+5 (overlaps Chain 1A bytes -> WAR/WAW)
  vle32.v  v6, (s4)               // base+7 (partial overlap -> RAW)
  vmacc.vv v6, v4, v3             // vd == vs2 self-accumulating RMW
  vse32.v  v6, (s7)               // base+2 (overlaps earlier reads/writes)

  // --- Chain 1C: LMUL=2 (128 B) unaligned aliasing + RMW chaining in Buf D ---
  vsetvli  t0, x0, e32, m2, tu, ma
  vle32.v  v8, (a0)
  vle32.v  v10, (a2)
  vse32.v  v8, (s9)               // Buf D + 1 (128B, crosses two 64B lines)
  vle32.v  v12, (s10)             // Buf D + 3 (partial byte overlap across v12..v13)
  vmacc.vv v10, v12, v8           // zero-gap LMUL=2 vmacc.vv
  vse32.v  v10, (s11)             // Buf D + 5 (overlaps v12 load -> WAR)
  vle32.v  v14, (s9)              // Buf D + 1 (read back aliased mix -> RAW)
  vmacc.vv v14, v12, v10          // zero-gap final RMW

  ecall
