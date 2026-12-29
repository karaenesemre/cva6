// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Single-hart memory ordering between scalar and vector accesses (RVWMO: every load returns the
// youngest older store, stores to one address reach memory in program order), and precise vector
// execution behind traps, fences and mispredicted branches.
//
// Every pattern is swept over the distance between the two accesses and over what is in front of
// them: nothing, a vector load miss, or a div that holds the ROB head.
// Exit code: number of the first failing pattern (T10..T97 below), 0 if all are correct.
#include <stdint.h>
asm(".option arch, +v");
#define AL __attribute__((aligned(64)))
static uint8_t A[512] AL, B[512] AL, O[64] AL, Z[4096] AL;
static const uint64_t K[8] AL = {0x1111222233334444, 0x5555666677778888, 0x9999aaaabbbbcccc, 0xddddeeeeffff0123, 1, 2, 3, 4};
static volatile uint64_t resume, cause, fail;
static int zz;

// A trap resumes at `resume` if it is set, else behind the trapping instruction
uintptr_t handle_trap(uintptr_t c, uintptr_t e, uintptr_t *r) { cause = c; return resume ? resume : e + 4; }
static void __attribute__((noinline)) rep(uint64_t id, uint64_t k, uint64_t got, uint64_t exp) {
  if (got != exp && !fail) fail = id;
}
static void init(uint8_t *p, uint8_t v) {
  for (int i = 0; i < 64; i += 8) *(volatile uint64_t *)(p + i) = 0x0101010101010101ull * v;
}
static void settle(void) { for (volatile int w = 0; w < 60; w++); }

#define VS "vsetivli x0, 8, e64, m1, ta, ma\n"
#define PRE0 ""
#define PREL "vle64.v v8, (%[z])\n"        /* vector load miss in front */
#define PRED "div t3, %[big], %[three]\n"  /* long scalar operation at the ROB head */
#define N(k) ".rept " #k "\n nop\n .endr\n"
#define R64(p) (*(volatile uint64_t *)(p))
#define SD "sd %[d], 0(%[a])\n"
#define ARGS [a] "r"(A), [b] "r"(B), [o] "r"(O), [z] "r"(Z + (zz & 31) * 64), [k] "r"(K), \
             [big] "r"(0x7123456789abcdefl), [three] "r"(3l), [d] "r"(0xAAAAAAAAAAAAAAAAul)
#define ONE(id,k,PRE,BODY,got,exp) do{ init(A,0x11); init(B,0x55); init(O,0); asm volatile("fence":::"memory"); \
  asm volatile(VS "vle64.v v1,(%[a])\n vle64.v v2,(%[b])\n vse64.v v1,(%[o])" :: ARGS:"memory"); settle(); zz++; uint64_t x=0; \
  asm volatile(".balign 64\n" PRE BODY : [x]"=&r"(x) : ARGS : "t3","t4","memory"); settle(); asm volatile("fence":::"memory"); settle(); rep(id,k,got,exp);}while(0)
#define SW(id,PRE,B1,B2,got,exp) ONE(id,0,PRE,B1 B2,got,exp); ONE(id,1,PRE,B1 N(1) B2,got,exp); ONE(id,2,PRE,B1 N(2) B2,got,exp); ONE(id,3,PRE,B1 N(3) B2,got,exp); \
  ONE(id,4,PRE,B1 N(4) B2,got,exp); ONE(id,6,PRE,B1 N(6) B2,got,exp); ONE(id,8,PRE,B1 N(8) B2,got,exp); ONE(id,12,PRE,B1 N(12) B2,got,exp); ONE(id,16,PRE,B1 N(16) B2,got,exp); ONE(id,32,PRE,B1 N(32) B2,got,exp)
#define ALL3(id,B1,B2,got,exp) SW(id+0,PRE0,B1,B2,got,exp); SW(id+1,PREL,B1,B2,got,exp); SW(id+2,PRED,B1,B2,got,exp)

// scalar store -> vector load (T10-12), vector store (T20-22)
static void __attribute__((noinline)) scalar_then_vector(void) {
  ALL3(10, SD, "vle64.v v3,(%[a])\n vse64.v v3,(%[o])\n", R64(O), 0xAAAAAAAAAAAAAAAAul);      /* RAW s->v  */
  ALL3(20, SD, "vse64.v v2,(%[a])\n", R64(A), 0x5555555555555555ul);                          /* WAW s->v  */
}

// vector store -> scalar load (T30-32), scalar store (T40-42); vector load -> scalar store (T50-52)
static void __attribute__((noinline)) vector_then_scalar(void) {
  ALL3(30, "vse64.v v2,(%[a])\n", "ld %[x],0(%[a])\n", x, 0x5555555555555555ul);              /* RAW v->s  */
  ALL3(40, "vse64.v v2,(%[a])\n", SD, R64(A), 0xAAAAAAAAAAAAAAAAul);                          /* WAW v->s  */
  ALL3(50, "vle64.v v3,(%[a])\n", SD "vse64.v v3,(%[o])\n", R64(O), 0x1111111111111111ul);    /* WAR v->s  */
}
#define TR(id,k,T,G,g,e) do{ init(A,0x11); init(B,0x55); asm volatile("fence\n" VS "vle64.v v2,(%[b])\n":: ARGS:"memory"); settle(); zz++; cause=0; uint64_t x; \
  asm volatile("la t3, 9f\n sd t3, 0(%[r])\n fence\n .balign 64\n" T N(k) "vse64.v v2,(%[a])\n nop\n nop\n 9: ld %[x],8(%[k])\n" :[x]"=&r"(x): [r]"r"(&resume), ARGS:"t3","t4","memory"); \
  resume=0; settle(); asm volatile("fence":::"memory"); settle(); rep(id,k,g,e); }while(0)
#define TA(id,T,g,e) TR(id,0,T,"",g,e); TR(id,1,T,"",g,e); TR(id,2,T,"",g,e); TR(id,4,T,"",g,e); TR(id,6,T,"",g,e)

// fence (T60-62), trapping instruction in front of vector code (T70-75)
static void __attribute__((noinline)) fence_and_trap(void) {
  /* fence, then younger vector op + scalar ld of a constant */
  SW(60, "vse64.v v2,(%[b])\n fence\n", "vsetivli t4, 8, e64, m1, ta, ma\n vse64.v v2,(%[a])\n", "ld %[x],8(%[k])\n", x, K[1]);
  SW(61, PRED "fence\n vsetivli t4, 8, e64, m1, ta, ma\n vse64.v v2,(%[a])\n", "", "ld %[x],8(%[k])\n", x, K[1]);
  SW(62, PRED "fence\n vsetivli t4, 8, e64, m1, ta, ma\n vle64.v v5,(%[z])\n", "", "ld %[x],8(%[k])\n", x, K[1]);
  /* a trapping instruction, then a younger vector store that must never happen */
  TA(70, "ecall\n", R64(A), 0x1111111111111111ul);
  TA(71, PRED "ecall\n", R64(A), 0x1111111111111111ul);
  TA(72, PREL "csrwi 0xc00, 2\n", R64(A), 0x1111111111111111ul);
  TA(73, PRED "csrwi 0xc00, 2\n", R64(A), 0x1111111111111111ul);
  TA(74, PRED "ld t4, 1(x0)\n", R64(A), 0x1111111111111111ul);
  TA(75, PREL "csrwi 0xc00, 2\n", x, K[1]);
}
#define BR(id,k,PRE,G) do{ init(A,0x11); init(B,0x55); asm volatile("fence\n" VS "vle64.v v2,(%[b])\n":: ARGS:"memory"); settle(); zz++; \
  asm volatile(".balign 64\n" PRE G "bnez %[big], 1f\n vse64.v v2,(%[a])\n nop\n nop\n 1:\n" :: ARGS:"t3","t4","memory"); settle(); asm volatile("fence":::"memory"); settle(); rep(id,k,R64(A),0x1111111111111111ul); }while(0)
#define BD(id,k,G) do{ init(A,0x11); init(B,0x55); asm volatile("fence\n" VS "vle64.v v2,(%[b])\n":: ARGS:"memory"); settle(); zz++; \
  asm volatile(".balign 64\n" PRED "or t3,t3,%[three]\n" G "bnez t3, 1f\n vse64.v v2,(%[a])\n nop\n nop\n 1:\n" :: ARGS:"t3","t4","memory"); settle(); asm volatile("fence":::"memory"); settle(); rep(id,k,R64(A),0x1111111111111111ul); }while(0)

// mispredicted branch over a vector store (T80-82)
static void __attribute__((noinline)) wrong_path(void) {
  /* wrong path: slow-resolving taken branch (predicted not taken when fresh) over a vector store */
  BR(80,0,"",""); BR(80,1,"","nop\n"); BR(80,2,"","nop\n nop\n"); BR(80,3,"","nop\n nop\n nop\n");
  BR(81,0,PRED,""); BR(81,1,PRED,"nop\n"); BR(81,2,PRED,"nop\n nop\n"); BR(81,3,PRED,"nop\n nop\n nop\n");
  BD(82,0,""); BD(82,1,"nop\n"); BD(82,2,"nop\n nop\n"); BD(82,3,"nop\n nop\n nop\n");
}

// scalar load held in the LSU -> vector store (T90-T94); vector operation that must execute once (T95-T97)
static void __attribute__((noinline)) held_load(void) {
  /* WAR scalar load (held in LSU by an older partially overlapping store) -> younger vector store */
  SW(90, "sb %[d],0(%[a])\n", "ld %[x],0(%[a])\n", "vse64.v v2,(%[a])\n", x, 0x11111111111111AAul);
  SW(91, PRED "sb %[d],0(%[a])\n", "ld %[x],0(%[a])\n", "vse64.v v2,(%[a])\n", x, 0x11111111111111AAul);
  /* scalar load right behind a load miss -> vector store: the store makes the load wait while the D$ takes its request */
  for (int i = 0; i < 4; i++) {
    SW(92, PRE0, "ld t4,(%[z])\n ld %[x],0(%[a])\n", "vse64.v v2,(%[b])\n vredsum.vs v3,v1,v1\n", x, 0x1111111111111111ul);
    SW(93, PRE0, "ld t4,(%[z])\n", "ld %[x],0(%[a])\n vse64.v v2,(%[b])\n vredsum.vs v3,v1,v1\n", x, 0x1111111111111111ul);
    SW(94, PRE0, "vse64.v v2,(%[b])\n", "ld t4,(%[z])\n ld %[x],0(%[a])\n vse64.v v1,(%[o])\n vredsum.vs v3,v1,v1\n", x, 0x1111111111111111ul);
  }
  /* younger non-idempotent vector op behind a fence: must execute once: 0x11.. + 0x11.. = 0x22.. */
  SW(95, PRED "fence\n", "vadd.vv v1,v1,v1\n", "vse64.v v1,(%[o])\n", R64(O), 0x2222222222222222ul);
  /* the vs1 field names v28, not x28 (t3), which the div still has to write: no dependency, and one execution */
  asm volatile(VS "vmv.v.x v28,%0" ::"r"(0x0202020202020202ul));
  SW(96, PRED, "vadd.vv v1,v1,v28\n", "vse64.v v1,(%[o])\n", R64(O), 0x1313131313131313ul);
  /* the same for the vs2 field, which is the rs2 field of a scalar instruction */
  SW(97, PRED, "vadd.vv v1,v28,v1\n", "vse64.v v1,(%[o])\n", R64(O), 0x1313131313131313ul);
}

// AMOs and partial cache lines (T45-49)
static void __attribute__((noinline)) partial_line_and_amo(void) {
  /* vector store -> younger AMO on the same address (RAW) */
  SW(45, PRE0, "vse64.v v2,(%[a])\n", "amoadd.d %[x],%[d],(%[a])\n", x, 0x5555555555555555ul);
  /* vector store -> two younger scalar stores, partial WAW, checked by scalar and by memory */
  SW(46, PRED, "vse64.v v2,(%[a])\n", "sb %[d],0(%[a])\n sb %[d],7(%[a])\n", R64(A), 0xAA555555555555AAul);
  /* partial line parks in the WCB (32 of 64 bytes) -> younger scalar store / AMO, WAW */
  SW(48, PRE0, "vsetivli x0, 4, e64, m1, ta, ma\n vse64.v v2,(%[a])\n", SD, R64(A), 0xAAAAAAAAAAAAAAAAul);
  SW(49, PRE0, "vsetivli x0, 4, e64, m1, ta, ma\n vse64.v v2,(%[a])\n", "amoadd.d %[x],%[d],(%[a])\n", x, 0x5555555555555555ul);
  /* AMO -> younger vector load / store */
  SW(47, PREL "amoswap.d %[x],%[d],(%[a])\n", "vle64.v v3,(%[a])\n vse64.v v3,(%[o])\n", "", R64(O), 0xAAAAAAAAAAAAAAAAul);
}

int main(void) {
  scalar_then_vector();
  vector_then_scalar();
  fence_and_trap();
  wrong_path();
  held_load();
  partial_line_and_amo();
  return fail;
}
