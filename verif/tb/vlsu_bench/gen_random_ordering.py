#!/usr/bin/env python3
"""
Random single-hart memory-ordering test for the CVA6 + VLSU SoC.

Emits a self-checking C program: blocks of random scalar and vector loads, stores and AMOs on a few
cache lines, mixed with fences, long scalar operations, mispredicted branches over wrong-path code,
traps and (optionally) timer interrupts. The program is executed here first, one instruction at a
time in program order. RVWMO makes that the only legal outcome for a single hart, so every loaded
value, vector register and memory byte must match bit by bit, whatever the memory latency.

Exit code of the program: 0 = correct, n = the first n-1 blocks were correct,
200 = unexpected trap, 201 = interrupts were enabled but none was taken.
"""

import argparse
import random
from pathlib import Path

LINES, VLENB, M64 = 4, 64, (1 << 64) - 1
SIZE = LINES * 64
XREGS = ["s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9"]  # data; s10 = arena, s11 = big constant
VREGS = list(range(1, 9))
SUFFIX = {1: "b", 2: "h", 4: "w", 8: "d"}


def sext(v, n):
    v &= (1 << (8 * n)) - 1
    return (v - (1 << (8 * n)) if v >> (8 * n - 1) else v) & M64


class Model:
    def __init__(self, rng):
        self.mem = bytearray(rng.randbytes(SIZE))
        self.x = {r: rng.getrandbits(64) for r in XREGS}
        self.v = {r: bytearray(rng.randbytes(VLENB)) for r in VREGS}
        self.sew, self.vl = 8, 8

    def load(self, a, n):
        return int.from_bytes(self.mem[a:a + n], "little")

    def store(self, a, n, v):
        self.mem[a:a + n] = (v & ((1 << (8 * n)) - 1)).to_bytes(n, "little")

    def velem(self, r, i):
        return int.from_bytes(self.v[r][i * self.sew:(i + 1) * self.sew], "little")

    def vset(self, r, i, val):
        s = self.sew
        self.v[r][i * s:(i + 1) * s] = (val & ((1 << (8 * s)) - 1)).to_bytes(s, "little")


class Gen:
    """Each method returns the instructions of one operation; with run=False only as wrong-path code."""

    def __init__(self, seed):
        self.r = random.Random(seed)
        self.m = Model(self.r)
        self.hot = 0

    def addr(self, n):
        # Mostly one hot line that moves now and then, so that conflicts are the common case
        if self.r.random() < 0.05:
            self.hot = self.r.randrange(LINES)
        line = self.hot if self.r.random() < 0.8 else self.r.randrange(LINES)
        return line * 64 + self.r.randrange(64 // n) * n

    def scalar_load(self, run):
        n, u, rd = self.r.choice([1, 2, 4, 8, 8]), self.r.random() < 0.5, self.r.choice(XREGS)
        a = self.addr(n)
        u = u and n < 8
        if run:
            v = self.m.load(a, n)
            self.m.x[rd] = v if u else sext(v, n)
        return [f"l{SUFFIX[n]}{'u' if u else ''} {rd}, {a}(s10)"]

    def scalar_store(self, run):
        n, rs = self.r.choice([1, 2, 4, 8, 8]), self.r.choice(XREGS)
        a = self.addr(n)
        if run:
            self.m.store(a, n, self.m.x[rs])
        return [f"s{SUFFIX[n]} {rs}, {a}(s10)"]

    def amo(self, run):
        n, rd, rs = self.r.choice([4, 8]), self.r.choice(XREGS), self.r.choice(XREGS)
        op, a = self.r.choice(["add", "swap", "xor", "or", "and"]), self.addr(n)
        if run:
            old, b = self.m.load(a, n), self.m.x[rs]
            new = {"add": old + b, "swap": b, "xor": old ^ b, "or": old | b, "and": old & b}[op]
            self.m.store(a, n, new)
            self.m.x[rd] = sext(old, n)
        return [f"addi t0, s10, {a}", f"amo{op}.{SUFFIX[n]} {rd}, {rs}, (t0)"]

    def vector_mem(self, run, store):
        m, s = self.m, self.m.sew
        v = self.r.choice(VREGS)
        if self.r.random() < 0.7:
            span, a = m.vl * s, None
            stride, name, tail = s, "e", ""
            pre = []
        else:
            stride = s * self.r.choice([-2, -1, 1, 2, 3])
            span, name, tail = (m.vl - 1) * abs(stride) + s, "se", ", t1"
            pre = [f"li t1, {stride}"]
            if span > SIZE:
                stride, span, name, tail, pre = s, m.vl * s, "e", "", []
        a = self.addr(s)
        a = min(a, SIZE - span) // s * s
        if stride < 0:
            a += (m.vl - 1) * -stride
        if run:
            for i in range(m.vl):
                if store:
                    m.store(a + i * stride, s, m.velem(v, i))
                else:
                    m.vset(v, i, m.load(a + i * stride, s))
        return pre + [f"addi t0, s10, {a}", f"v{'s' if store else 'l'}{name}{8 * s}.v v{v}, (t0){tail}"]

    def vector_alu(self, run):
        m = self.m
        d, a, b, x = (self.r.choice(VREGS) for _ in range(3)), None, None, self.r.choice(XREGS)
        d, a, b = d
        kind = self.r.randrange(4)
        res = None
        if kind == 0:
            txt = f"vadd.vv v{d}, v{a}, v{b}"
            res = [m.velem(a, i) + m.velem(b, i) for i in range(m.vl)]
        elif kind == 1:
            txt = f"vadd.vx v{d}, v{a}, {x}"
            res = [m.velem(a, i) + m.x[x] for i in range(m.vl)]
        elif kind == 2:
            txt = f"vmv.v.x v{d}, {x}"
            res = [m.x[x]] * m.vl
        else:
            txt = f"vredsum.vs v{d}, v{a}, v{b}"
            res = [m.velem(b, 0) + sum(m.velem(a, i) for i in range(m.vl))]
        if run:
            for i, val in enumerate(res):
                m.vset(d, i, val)
        return [txt]

    def vector_scalar_move(self, run):
        m, v, x = self.m, self.r.choice(VREGS), self.r.choice(XREGS)
        if self.r.random() < 0.5:
            if run:
                m.x[x] = sext(m.velem(v, 0), m.sew)
            return [f"vmv.x.s {x}, v{v}"]
        if run:
            m.vset(v, 0, m.x[x])
        return [f"vmv.s.x v{v}, {x}"]

    def vsetvl(self, run):
        s = self.r.choice([1, 2, 4, 8, 8])
        vl = self.r.randint(1, min(31, 64 // s))
        if run:
            self.m.sew, self.m.vl = s, vl
        return [f"vsetivli x0, {vl}, e{8 * s}, m1, tu, mu"]

    def slow(self, run):
        return self.r.choice([["div t2, s11, t3"], ["div t2, s11, t3", "add t3, t2, t3", "ori t3, t3, 5"],
                              ["fence"], ["nop"] * self.r.randint(1, 12)])

    def trap(self, run):
        # The handler returns behind the instruction
        return [self.r.choice(["ecall", ".insn r 0x57, 0, 0x7f, x0, x0, x0", "ld t2, 1(x0)", "csrwi 0xc00, 2"])]

    def access(self, run):
        k = self.r.choices(["sl", "ss", "vl", "vs", "amo", "alu", "mv"], [18, 22, 18, 22, 5, 9, 6])[0]
        return {"sl": self.scalar_load, "ss": self.scalar_store, "amo": self.amo,
                "alu": self.vector_alu, "mv": self.vector_scalar_move,
                "vl": lambda r: self.vector_mem(r, False), "vs": lambda r: self.vector_mem(r, True)}[k](run)

    def branch(self, run):
        # Executed once: forward branches are predicted not taken, so a taken one runs wrong-path code
        taken, x = self.r.random() < 0.6, self.r.choice(XREGS)
        cond = [f"mv t4, {x}"] if self.r.random() < 0.5 else ["div t4, s11, t3", f"add t4, t4, {x}", "sub t4, t4, t4",
                                                               f"add t4, t4, {x}"]
        op = "beq" if taken else "bne"
        body = []
        for _ in range(self.r.randint(1, 3)):
            body += (self.vsetvl if self.r.random() < 0.15 else self.access)(run and not taken)
        return cond + [f"{op} t4, {x}, 1f"] + body + ["1:"]

    def op(self):
        k = self.r.choices(["mem", "vset", "slow", "trap", "branch"], [80, 6, 7, 2, 5])[0]
        return {"mem": self.access, "vset": self.vsetvl, "slow": self.slow, "trap": self.trap,
                "branch": self.branch}[k](True)


def words(b):
    return ", ".join(f"0x{int.from_bytes(b[i:i + 8], 'little'):x}" for i in range(0, len(b), 8))


def program(seed, blocks, ops, irq):
    g = Gen(seed)
    m = g.m
    init = (words(m.mem), ", ".join(f"0x{m.x[r]:x}" for r in XREGS), words(b"".join(bytes(m.v[r]) for r in VREGS)))
    code, exp = [], []
    for b in range(blocks):
        body = []
        for _ in range(ops):
            body += g.op()
        # The scalar dump is the first thing behind the block, without a fence: the arena check in C
        # reads through the scalar port what vector stores have just written
        body += [f"sd {r}, {i * 8}(t6)" for i, r in enumerate(XREGS)]
        body += ["addi t6, t6, 64", "vsetvli t0, x0, e8, m1, tu, mu"]
        for r in VREGS:
            body += [f"vse8.v v{r}, (t6)", "addi t6, t6, 64"]
        body += [f"vsetivli x0, {m.vl}, e{8 * m.sew}, m1, tu, mu"]
        text = "\n".join(f'    "{line}\\n"' for line in body)
        code.append(f"""static void __attribute__((noinline)) block{b}(void) {{
  asm volatile(PROLOGUE
{text}
    EPILOGUE);
}}
""")
        exp.append("  {{" + words(m.mem) + "},\n   {" + ", ".join(f"0x{m.x[r]:x}" for r in XREGS) + "},\n   {"
                   + words(b"".join(bytes(m.v[r]) for r in VREGS)) + "}},")
    nv = len(VREGS)
    return f"""// Generated by gen_random_ordering.py --seed {seed} --blocks {blocks} --ops {ops}{' --irq' if irq else ''}
#include <stdint.h>
asm(".option arch, +v");
#define AL __attribute__((aligned(64), used))
#define MTIME    (*(volatile uint64_t *)0x0200bff8)
#define MTIMECMP (*(volatile uint64_t *)0x02004000)
typedef struct {{ uint64_t mem[{SIZE // 8}], x[{len(XREGS)}], v[{nv * 8}]; }} state_t;
static uint64_t arena[{SIZE // 8}] AL = {{{init[0]}}};
static uint64_t xs[{len(XREGS)}] AL = {{{init[1]}}};
static const uint64_t vs[{nv * 8}] AL = {{{init[2]}}};
static uint64_t dump[{len(XREGS) + nv * 8}] AL;
static const state_t expected[{blocks}] = {{
{chr(10).join(exp)}
}};
static volatile uint64_t n_irq, unexpected, rnd = {seed * 2 + 1};

uintptr_t handle_trap(uintptr_t cause, uintptr_t epc, uintptr_t *regs) {{
  if (cause == ((1ul << 63) | 7)) {{
    n_irq++;
    rnd = rnd * 6364136223846793005ul + 1442695040888963407ul;
    MTIMECMP = MTIME + 200 + (rnd >> 58) * 8;  // leaves room to make progress at any latency
    return epc;
  }}
  if (cause != 2 && cause != 4 && cause != 5 && cause != 11) unexpected = cause;
  return epc + 4;
}}

// The data registers live in xs[] between blocks; the vector registers stay where they are
#define PROLOGUE ".option push\\n .option norvc\\n" \\
  "la t6, xs\\n la s10, arena\\n li s11, 0x7123456789abcdef\\n li t3, 7\\n" \\
  {' '.join(f'"ld {r}, {i * 8}(t6)' + chr(92) + 'n"' for i, r in enumerate(XREGS))} \\
  "la t6, dump\\n"
#define EPILOGUE ".option pop\\n" ::: "t0", "t1", "t2", "t3", "t4", "t6", \\
  {', '.join(f'"{r}"' for r in XREGS)}, "s10", "s11", "memory"

{chr(10).join(code)}
static int check(int b) {{
  const state_t *e = &expected[b];
  int bad = 0;
  for (int i = 0; i < {SIZE // 8}; i++) bad |= ((volatile uint64_t *)arena)[i] != e->mem[i];
  for (int i = 0; i < {len(XREGS)}; i++) {{ bad |= dump[i] != e->x[i]; xs[i] = dump[i]; }}
  for (int i = 0; i < {nv * 8}; i++) bad |= dump[{len(XREGS)} + i] != e->v[i];
  return bad;
}}

int main(void) {{
  asm volatile("vsetvli t0, x0, e8, m1, tu, mu" ::: "t0");
{chr(10).join(f'  asm volatile("vle8.v v{r}, (%0)" ::"r"(vs + {i * 8}));' for i, r in enumerate(VREGS))}
  asm volatile("vsetivli x0, 8, e64, m1, tu, mu");
  if ({int(irq)}) {{
    MTIMECMP = MTIME + 20;
    asm volatile("csrs mie, %0\\n csrsi mstatus, 8" ::"r"(1ul << 7));
  }}
{chr(10).join(f'  block{b}(); if (check({b})) return {b + 1};' for b in range(blocks))}
  asm volatile("csrci mstatus, 8");
  if (unexpected) return 200;
  if ({int(irq)} && n_irq == 0) return 201;
  return 0;
}}
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--blocks", type=int, default=40)
    ap.add_argument("--ops", type=int, default=50)
    ap.add_argument("--irq", action="store_true", help="run under timer interrupts at random distances")
    ap.add_argument("-o", type=Path, required=True)
    a = ap.parse_args()
    a.o.write_text(program(a.seed, a.blocks, a.ops, a.irq))


if __name__ == "__main__":
    main()
