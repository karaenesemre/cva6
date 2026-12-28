#!/usr/bin/env python3
"""
Standalone Pure-Python RVV 1.0 Architectural Golden Reference Model.

Implements the RISC-V "V" Vector Extension v1.0 specification (VLEN=512, ELEN=64,
VLENB=64, 32 x 64-byte VRF) plus RV64I scalar setup instructions so assembled
RV64GCV ELF binaries can be executed directly with zero dependence on RTL.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

VLEN = 512
ELEN = 64
VLENB = VLEN // 8  # 64 bytes
NUM_VREGS = 32
MASK64 = (1 << 64) - 1


def sext(val: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    return ((val & ((1 << bits) - 1)) ^ sign) - sign


def u64(val: int) -> int:
    return val & MASK64


def s64(val: int) -> int:
    v = val & MASK64
    return v - (1 << 64) if (v & (1 << 63)) else v


@dataclass
class VType:
    vill: bool = True
    vma: int = 0
    vta: int = 0
    vsew: int = 0   # 0:8, 1:16, 2:32, 3:64
    vlmul: int = 0  # 0:m1, 1:m2, 2:m4, 3:m8, 5:mf8, 6:mf4, 7:mf2

    @property
    def sew_bits(self) -> int:
        return 8 << self.vsew

    @property
    def sew_bytes(self) -> int:
        return 1 << self.vsew

    @property
    def lmul_log2(self) -> int:
        mapping = {0: 0, 1: 1, 2: 2, 3: 3, 5: -3, 6: -2, 7: -1}
        return mapping[self.vlmul]

    @property
    def vlmax(self) -> int:
        if self.vill:
            return 0
        base = VLEN // self.sew_bits
        lm = self.lmul_log2
        return (base << lm) if lm >= 0 else (base >> (-lm))

    @property
    def nregs(self) -> int:
        lm = self.lmul_log2
        return (1 << lm) if lm >= 0 else 1


@dataclass
class VectorOpRecord:
    """One RVV instruction issued to the VLSU/VPU CV-X-IF interface."""
    seq_idx: int
    pc: int
    instr: int
    rs1_val: int
    rs2_val: int
    rs1_valid: int
    rs2_valid: int
    expect_rd_wb: int
    rd_idx: int
    expect_rd_val: int
    expect_zero_mem_txns: int
    expect_illegal: int = 0
    expect_ordered: int = 0
    is_store: int = 0
    expect_kill: int = 0
    kill_delay: int = 0
    expect_ff_exc: int = 0
    expect_ff_trunc: int = 0
    exp_beats: List[Tuple[int, ...]] = field(default_factory=list)  # (elem_idx, paddr[, byte enables])
    # Architectural snapshots AFTER this vector instruction retires
    post_vrf_crc: int = 0
    post_vl: int = 0
    post_vstart: int = 0
    desc: str = ""


class RVV10GoldenModel:
    """Independent RVV 1.0 + RV64I architectural reference model."""

    def __init__(
        self,
        mem_base: int,
        mem_size: int,
        init_mem: Optional[bytes] = None,
        fault_base: Optional[int] = None,
        fault_size: int = 0x400,
    ):
        self.mem_base = mem_base
        self.mem_size = mem_size
        self.fault_base = fault_base
        self.fault_size = fault_size
        self.mem = bytearray(mem_size)
        if init_mem is not None:
            if len(init_mem) > mem_size:
                raise ValueError("init_mem exceeds mem_size")
            self.mem[: len(init_mem)] = init_mem

        self.x = [0] * 32
        self.v = [bytearray(VLENB) for _ in range(NUM_VREGS)]
        self.vtype = VType(vill=True)
        self.vl = 0
        self.vstart = 0
        self.pc = 0
        self.ff_trunc_cnt = 0
        self.ff_exc_cnt = 0
        self.vec_ops: List[VectorOpRecord] = []
        self.mem_access_log: List[Tuple[int, str, int, int]] = []  # (pc, rw, addr, nbytes)
        self.touched_vregs: set[int] = set()

    def _in_fault_region(self, addr: int, nbytes: int) -> bool:
        if self.fault_base is None:
            return False
        f_lo = self.fault_base
        f_hi = self.fault_base + self.fault_size
        return not ((addr + nbytes) <= f_lo or addr >= f_hi)

    # ------------------------------------------------------------------
    # Memory Helpers (strict bounds checking; vl=0 never calls these)
    # ------------------------------------------------------------------
    def _check_mem_range(self, addr: int, nbytes: int) -> int:
        off = addr - self.mem_base
        if off < 0 or (off + nbytes) > self.mem_size:
            raise MemoryError(
                f"Golden model out-of-bounds memory access at PC=0x{self.pc:08x}: "
                f"addr=0x{addr:016x} nbytes={nbytes} (valid=[0x{self.mem_base:08x}, "
                f"0x{self.mem_base + self.mem_size:08x}))"
            )
        return off

    def mem_read_bytes(self, addr: int, nbytes: int) -> bytes:
        off = self._check_mem_range(addr, nbytes)
        self.mem_access_log.append((self.pc, "R", addr, nbytes))
        return bytes(self.mem[off : off + nbytes])

    def mem_write_bytes(self, addr: int, data: bytes) -> None:
        off = self._check_mem_range(addr, len(data))
        self.mem_access_log.append((self.pc, "W", addr, len(data)))
        self.mem[off : off + len(data)] = data

    # ------------------------------------------------------------------
    # VRF Element Accessors
    # ------------------------------------------------------------------
    def vreg_get_elem(self, base_reg: int, elem_idx: int, eew_bytes: int) -> int:
        byte_off = elem_idx * eew_bytes
        reg = base_reg + (byte_off // VLENB)
        off = byte_off % VLENB
        assert 0 <= reg < NUM_VREGS, f"vreg out of range: {reg}"
        return int.from_bytes(self.v[reg][off : off + eew_bytes], "little")

    def vreg_set_elem(self, base_reg: int, elem_idx: int, eew_bytes: int, val: int) -> None:
        byte_off = elem_idx * eew_bytes
        reg = base_reg + (byte_off // VLENB)
        off = byte_off % VLENB
        assert 0 <= reg < NUM_VREGS, f"vreg out of range: {reg}"
        mask = (1 << (eew_bytes * 8)) - 1
        self.v[reg][off : off + eew_bytes] = (val & mask).to_bytes(eew_bytes, "little")
        self.touched_vregs.add(reg)

    def v0_mask_bit(self, elem_idx: int) -> int:
        return (self.v[0][elem_idx // 8] >> (elem_idx % 8)) & 1

    # ------------------------------------------------------------------
    # vtype / vset* Helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _is_vtype_legal(raw: int) -> bool:
        if (raw >> 8) != 0:
            return False
        sew = (raw >> 3) & 0x7
        lmul = raw & 0x7
        if sew >= 4:  # SEW > 64 unsupported for ELEN=64
            return False
        if lmul == 4:  # reserved
            return False
        if sew == 1 and lmul == 5:  # e16, mf8
            return False
        if sew == 2 and lmul in (5, 6):  # e32, mf8/mf4
            return False
        if sew == 3 and (lmul & 4):  # e64, fractional
            return False
        return True

    def _exec_vset(self, rd: int, rs1: int, raw_vtype: int, is_vsetivli: bool) -> Tuple[int, int]:
        old_vlmax = self.vtype.vlmax
        keep_vl = (not is_vsetivli) and (rs1 == 0) and (rd == 0)

        if not self._is_vtype_legal(raw_vtype):
            self.vtype = VType(vill=True)
            self.vl = 0
            self.vstart = 0
            if rd != 0:
                self.x[rd] = 0
            return (1 if rd != 0 else 0), 0

        new_vt = VType(
            vill=False,
            vma=(raw_vtype >> 7) & 1,
            vta=(raw_vtype >> 6) & 1,
            vsew=(raw_vtype >> 3) & 7,
            vlmul=raw_vtype & 7,
        )
        new_vlmax = new_vt.vlmax
        if keep_vl and (self.vtype.vill or new_vlmax != old_vlmax):
            self.vtype = VType(vill=True)
            self.vl = 0
            self.vstart = 0
            return 0, 0

        self.vtype = new_vt
        if keep_vl:
            pass
        else:
            if is_vsetivli:
                avl = rs1  # 5-bit uimm
            elif rs1 != 0:
                avl = u64(self.x[rs1])
            else:
                avl = MASK64  # rd != x0, rs1 == x0 -> VLMAX
            self.vl = avl if avl <= new_vlmax else new_vlmax

        self.vstart = 0
        if rd != 0:
            self.x[rd] = self.vl
        return (1 if rd != 0 else 0), self.vl

    # ------------------------------------------------------------------
    # Instruction Execution
    # ------------------------------------------------------------------
    def _decode_ls_eew_bytes(self, funct3: int) -> int:
        m = {0b000: 1, 0b101: 2, 0b110: 4, 0b111: 8}
        if funct3 not in m:
            raise ValueError(f"Unsupported vector load/store width funct3={funct3:#b}")
        return m[funct3]

    def _exec_vls(self, instr: int, is_store: bool) -> Tuple[int, int, int, int, int, int, int, List[Tuple[int, int]]]:
        """Execute RVV 1.0 LOAD-FP / STORE-FP.
        Returns (rs1_used, rs2_used, zero_mem_expected, is_illegal, is_ordered, is_ff_exc, is_ff_trunc, exp_beats).
        exp_beats is the ordered list of 8B-word-split (elem_idx, paddr) beats for active elements.
        """
        vd_vs3 = (instr >> 7) & 0x1F
        funct3 = (instr >> 12) & 0x7
        rs1 = (instr >> 15) & 0x1F
        rs2_lumop = (instr >> 20) & 0x1F
        vm = (instr >> 25) & 1
        mop = (instr >> 26) & 0x3
        mew = (instr >> 28) & 1
        nf = (instr >> 29) & 0x7
        assert mew == 0, "mew=1 not supported in RVV 1.0"

        eew_bytes = self._decode_ls_eew_bytes(funct3)
        base_addr = u64(self.x[rs1])
        rs1_used = 1
        rs2_used = 1 if mop == 0b10 else 0
        exp_beats: List[Tuple[int, int]] = []

        # Single-field contiguous stores issue one request per non-empty 8 B word
        word_beats = is_store and mop == 0b00 and (rs2_lumop != 0 or nf == 0)

        def record_beats(elem_i: int, faddr: int, nbytes: int) -> None:
            if word_beats:
                for a in range(faddr, faddr + nbytes):
                    if exp_beats and exp_beats[-1][1] == (a & ~7):
                        e, w, be = exp_beats[-1]
                        exp_beats[-1] = (e, w, be | 1 << (a & 7))
                    else:
                        exp_beats.append((elem_i, a & ~7, 1 << (a & 7)))
                return
            boff = faddr & 7
            avail0 = 8 - boff
            exp_beats.append((elem_i, faddr))
            if nbytes > avail0:
                exp_beats.append((elem_i, (faddr & ~7) + 8))

        # Whole-register load/store (mop=00, lumop/sumop=01000) — RVV 1.0 Sec 7.9
        # Ignores vl/vill; vstart is in units of encoded EEW (loads) or bytes (stores).
        if mop == 0b00 and rs2_lumop == 0b01000:
            nregs = nf + 1
            elem_b = 1 if is_store else eew_bytes
            evl = (nregs * VLENB) // elem_b
            if self.vstart >= evl:
                self.vstart = 0
                return rs1_used, 0, 1, 0, 0, 0, 0, exp_beats
            for i in range(self.vstart, evl):
                addr = u64(base_addr + i * elem_b)
                if is_store:
                    val = self.vreg_get_elem(vd_vs3, i, elem_b)
                    self.mem_write_bytes(addr, val.to_bytes(elem_b, "little"))
                else:
                    raw = self.mem_read_bytes(addr, elem_b)
                    val = int.from_bytes(raw, "little")
                    self.vreg_set_elem(vd_vs3, i, elem_b, val)
            # RTL whole-register moves NREGS * 8 x 8B chunks when vstart == 0
            if self.vstart == 0:
                for chk in range(nregs * 8):
                    record_beats(chk, u64(base_addr + chk * 8), 8)
            else:
                for i in range(self.vstart, evl):
                    record_beats(i, u64(base_addr + i * elem_b), elem_b)
            self.vstart = 0
            return rs1_used, 0, 0, 0, 0, 0, 0, exp_beats

        # Mask load/store (mop=00, lumop/sumop=01011)
        if mop == 0b00 and rs2_lumop == 0b01011:
            assert not self.vtype.vill
            evl = (self.vl + 7) // 8
            if evl == 0 or self.vstart >= evl:
                self.vstart = 0
                return rs1_used, 0, 1, 0, 0, 0, 0, exp_beats
            for i in range(self.vstart, evl):
                addr = u64(base_addr + i)
                if is_store:
                    self.mem_write_bytes(addr, bytes([self.v[vd_vs3][i]]))
                else:
                    self.v[vd_vs3][i] = self.mem_read_bytes(addr, 1)[0]
                    self.touched_vregs.add(vd_vs3)
                record_beats(i, addr, 1)
            self.vstart = 0
            return rs1_used, 0, 0, 0, 0, 0, 0, exp_beats

        assert not self.vtype.vill, f"Illegal vector LS with vill=1 at PC=0x{self.pc:08x}"

        # RVV 1.0 Section 5.3: masked load destination group cannot overlap v0 (even for EMUL<=1)
        # Illegal instruction MUST preserve vstart unchanged.
        if (not is_store) and (vm == 0) and (vd_vs3 == 0):
            return rs1_used, rs2_used, 1, 1, 0, 0, 0, exp_beats

        # vl == 0 or vstart >= vl safety: NO memory transactions, NO exceptions, VRF undisturbed, vstart -> 0
        if self.vl == 0 or self.vstart >= self.vl:
            self.vstart = 0
            return rs1_used, rs2_used, 1, 0, 0, 0, 0, exp_beats

        is_ordered = 1 if mop == 0b11 else 0
        is_ff = (not is_store) and (mop == 0b00) and (rs2_lumop == 0b10000)
        nfields = nf + 1
        # Compute EMUL for field spacing
        if mop in (0b01, 0b11):  # Indexed: data EEW = SEW, index EEW = funct3
            data_bytes = self.vtype.sew_bytes
            idx_bytes = eew_bytes
            rpf = self.vtype.nregs
            # Snapshot index vector before writes in case vd overlaps vs2
            idx_vals = [self.vreg_get_elem(rs2_lumop, i, idx_bytes) for i in range(self.vl)]
        else:
            data_bytes = eew_bytes
            log2_eew = {1: 0, 2: 1, 4: 2, 8: 3}[eew_bytes]
            log2_emul = self.vtype.lmul_log2 + log2_eew - self.vtype.vsew
            assert -3 <= log2_emul <= 3, f"Illegal EMUL log2={log2_emul}"
            rpf = (1 << log2_emul) if log2_emul >= 0 else 1

        # Record all touched destination registers (even tail regs in group)
        if not is_store:
            for f in range(nfields):
                for r in range(rpf):
                    self.touched_vregs.add(vd_vs3 + f * rpf + r)

        stride = s64(self.x[rs2_lumop]) if mop == 0b10 else (nfields * data_bytes)
        # Snapshot v0 mask atomically before any destination register updates
        v0_snap = bytes(self.v[0])
        ff_exc = 0
        ff_trunc = 0

        for i in range(self.vstart, self.vl):
            if vm == 0 and ((v0_snap[i // 8] >> (i % 8)) & 1) == 0:
                continue
            if mop in (0b01, 0b11):
                elem_base = u64(base_addr + idx_vals[i])
            else:
                elem_base = u64(base_addr + i * stride)

            if is_ff:
                # Check if any field of element i touches the fault window (atomic per element/segment)
                elem_faults = False
                for f in range(nfields):
                    faddr = u64(elem_base + f * data_bytes)
                    if self._in_fault_region(faddr, data_bytes):
                        elem_faults = True
                        break
                if elem_faults:
                    if i == 0:
                        ff_exc = 1
                        self.ff_exc_cnt += 1
                    else:
                        ff_trunc = 1
                        self.vl = i
                        self.ff_trunc_cnt += 1
                    break

            for f in range(nfields):
                faddr = u64(elem_base + f * data_bytes)
                vreg_base = vd_vs3 + f * rpf
                if is_store:
                    val = self.vreg_get_elem(vreg_base, i, data_bytes)
                    self.mem_write_bytes(faddr, val.to_bytes(data_bytes, "little"))
                else:
                    raw = self.mem_read_bytes(faddr, data_bytes)
                    val = int.from_bytes(raw, "little")
                    self.vreg_set_elem(vreg_base, i, data_bytes, val)
                record_beats(i, faddr, data_bytes)

        if not ff_exc:
            self.vstart = 0
        return rs1_used, rs2_used, 0, 0, is_ordered, ff_exc, ff_trunc, exp_beats

    def _exec_valu(self, instr: int) -> Tuple[int, int, int, int, int, int]:
        """Execute RVV 1.0 OP-V (config / Phase 3A VALU / vmv.x.s / vmv.s.x).
        Returns (rs1_used, rs2_used, rd_wb, rd_val, zero_mem_expected, is_illegal).
        """
        rd = (instr >> 7) & 0x1F
        funct3 = (instr >> 12) & 0x7
        rs1 = (instr >> 15) & 0x1F
        rs2 = (instr >> 20) & 0x1F
        vm = (instr >> 25) & 1
        funct6 = (instr >> 26) & 0x3F

        # Configuration instructions
        if funct3 == 0b111:
            if (instr >> 31) == 0:  # vsetvli
                raw_vt = (instr >> 20) & 0x7FF
                wb, val = self._exec_vset(rd, rs1, raw_vt, is_vsetivli=False)
                return (1 if rs1 != 0 else 0), 0, wb, val, 1, 0
            elif ((instr >> 30) & 0x3) == 0b11:  # vsetivli
                raw_vt = (instr >> 20) & 0x3FF
                wb, val = self._exec_vset(rd, rs1, raw_vt, is_vsetivli=True)
                return 0, 0, wb, val, 1, 0
            elif ((instr >> 25) & 0x7F) == 0b1000000:  # vsetvl
                raw_vt = u64(self.x[rs2])
                wb, val = self._exec_vset(rd, rs1, raw_vt, is_vsetivli=False)
                return (1 if rs1 != 0 else 0), 1, wb, val, 1, 0
            raise ValueError(f"Unknown vset instruction 0x{instr:08x}")

        assert not self.vtype.vill, f"OP-V with vill=1 at PC=0x{self.pc:08x}"

        # vmv.x.s / vmv.s.x
        if funct6 == 0b010000 and vm == 1:
            sew_b = self.vtype.sew_bytes
            sew_bits = self.vtype.sew_bits
            if funct3 == 0b010 and rs1 == 0:  # vmv.x.s
                elem0 = self.vreg_get_elem(rs2, 0, sew_b)
                val = u64(sext(elem0, sew_bits))
                if rd != 0:
                    self.x[rd] = val
                self.vstart = 0
                return 0, 0, (1 if rd != 0 else 0), val, 1, 0
            if funct3 == 0b110 and rs2 == 0:  # vmv.s.x
                if self.vl > 0:
                    self.vreg_set_elem(rd, 0, sew_b, u64(self.x[rs1]))
                self.vstart = 0
                return 1, 0, 0, 0, 1, 0

        # Phase 3A VALU subset
        sew_b = self.vtype.sew_bytes
        sew_bits = self.vtype.sew_bits
        sew_mask = (1 << sew_bits) - 1
        shamt_mask = sew_bits - 1
        rs1_used = 1 if funct3 in (0b100, 0b110) else 0

        # RVV 1.0 Section 5.3: masked non-mask-producing VALU destination cannot overlap v0
        if (vm == 0) and (rd == 0):
            return rs1_used, 0, 0, 0, 1, 1

        if self.vl == 0 or self.vstart >= self.vl:
            self.vstart = 0
            return rs1_used, 0, 0, 0, 1, 0

        # Mark destination register group touched
        for r in range(self.vtype.nregs):
            self.touched_vregs.add(rd + r)

        # Snapshot only the vector source operands actually read by this instruction
        reads_vs2 = not (funct6 == 0b010111 and vm == 1 and rs2 == 0)
        reads_vs1 = funct3 in (0b000, 0b010)
        vs2_elems = [self.vreg_get_elem(rs2, i, sew_b) for i in range(self.vl)] if reads_vs2 else [0] * self.vl
        vs1_elems = [self.vreg_get_elem(rs1, i, sew_b) for i in range(self.vl)] if reads_vs1 else [0] * self.vl
        vd_elems = [self.vreg_get_elem(rd, i, sew_b) for i in range(self.vl)]
        scalar_x = u64(self.x[rs1]) & sew_mask
        simm5 = sext(rs1, 5) & sew_mask
        uimm5 = rs1 & 0x1F

        for i in range(self.vstart, self.vl):
            if vm == 0 and self.v0_mask_bit(i) == 0:
                continue
            a = vs2_elems[i]
            c = vd_elems[i]

            if funct3 == 0b000:  # OPIVV
                b = vs1_elems[i]
                if funct6 == 0b000000:
                    res = a + b
                elif funct6 == 0b000010:
                    res = a - b
                elif funct6 == 0b001001:
                    res = a & b
                elif funct6 == 0b001010:
                    res = a | b
                elif funct6 == 0b010111 and vm == 1 and rs2 == 0:
                    res = b
                else:
                    raise ValueError(f"Unsupported OPIVV instr 0x{instr:08x}")
            elif funct3 == 0b100:  # OPIVX
                b = scalar_x
                if funct6 == 0b000000:
                    res = a + b
                elif funct6 == 0b000010:
                    res = a - b
                elif funct6 == 0b001001:
                    res = a & b
                elif funct6 == 0b001010:
                    res = a | b
                elif funct6 == 0b100101:
                    res = a << (b & shamt_mask)
                elif funct6 == 0b101000:
                    res = a >> (b & shamt_mask)
                elif funct6 == 0b010111 and vm == 1 and rs2 == 0:
                    res = b
                else:
                    raise ValueError(f"Unsupported OPIVX instr 0x{instr:08x}")
            elif funct3 == 0b011:  # OPIVI
                if funct6 == 0b000000:
                    res = a + simm5
                elif funct6 == 0b100101:
                    res = a << (uimm5 & shamt_mask)
                elif funct6 == 0b101000:
                    res = a >> (uimm5 & shamt_mask)
                elif funct6 == 0b010111 and vm == 1 and rs2 == 0:
                    res = simm5
                else:
                    raise ValueError(f"Unsupported OPIVI instr 0x{instr:08x}")
            elif funct3 == 0b010:  # OPMVV
                b = vs1_elems[i]
                if funct6 == 0b100101:  # vmul.vv
                    res = a * b
                elif funct6 == 0b101101:  # vmacc.vv
                    res = c + (a * b)
                else:
                    raise ValueError(f"Unsupported OPMVV instr 0x{instr:08x}")
            elif funct3 == 0b110:  # OPMVX
                b = scalar_x
                if funct6 == 0b100101:  # vmul.vx
                    res = a * b
                elif funct6 == 0b101101:  # vmacc.vx
                    res = c + (a * b)
                else:
                    raise ValueError(f"Unsupported OPMVX instr 0x{instr:08x}")
            else:
                raise ValueError(f"Unsupported OP-V funct3={funct3:#b} instr=0x{instr:08x}")

            self.vreg_set_elem(rd, i, sew_b, res & sew_mask)

        self.vstart = 0
        return rs1_used, 0, 0, 0, 1, 0

    def _exec_vcsr(self, instr: int) -> Tuple[int, int, int, int]:
        """Execute Zicsr access to RVV 1.0 vector CSRs (vstart=0x008, vl=0xC20, vtype=0xC21, vlenb=0xC22).
        Returns (rs1_used, rd_wb, rd_val, is_illegal).
        """
        rd = (instr >> 7) & 0x1F
        funct3 = (instr >> 12) & 0x7
        rs1 = (instr >> 15) & 0x1F
        csr = (instr >> 20) & 0xFFF

        if csr == 0x008:  # vstart
            old_val = self.vstart
        elif csr == 0xC20:  # vl (read-only)
            old_val = self.vl
        elif csr == 0xC21:  # vtype (read-only)
            old_val = (
                ((1 << 63) if self.vtype.vill else 0)
                | (self.vtype.vma << 7)
                | (self.vtype.vta << 6)
                | (self.vtype.vsew << 3)
                | self.vtype.vlmul
            )
        elif csr == 0xC22:  # vlenb (read-only)
            old_val = VLENB
        else:
            raise ValueError(f"Unsupported CSR 0x{csr:03x} at PC=0x{self.pc:08x}")

        is_imm = funct3 in (5, 6, 7)
        src_val = rs1 if is_imm else u64(self.x[rs1])
        rs1_used = 0 if is_imm else 1
        do_write = (funct3 in (1, 5)) or (rs1 != 0)

        if do_write:
            if csr != 0x008:
                return rs1_used, 0, 0, 1  # read-only CSR write is illegal
            if funct3 in (1, 5):  # CSRRW / CSRRWI
                new_val = src_val
            elif funct3 in (2, 6):  # CSRRS / CSRRSI
                new_val = old_val | src_val
            elif funct3 in (3, 7):  # CSRRC / CSRRCI
                new_val = old_val & ~src_val
            else:
                raise ValueError(f"Unsupported CSR funct3={funct3}")
            self.vstart = new_val & 0x3FF

        if rd != 0:
            self.x[rd] = u64(old_val)
        return rs1_used, (1 if rd != 0 else 0), u64(old_val), 0

    def step_program(
        self,
        text_base: int,
        instrs: List[int],
        disasm_map: Optional[Dict[int, str]] = None,
        kill_pc_map: Optional[Dict[int, int]] = None,
    ) -> List[VectorOpRecord]:
        """Execute a straight-line RV64I + RVV 1.0 program until ecall/ebreak/end."""
        self.pc = text_base
        end_pc = text_base + len(instrs) * 4
        seq_idx = 0
        kill_map = kill_pc_map or {}

        while text_base <= self.pc < end_pc:
            idx = (self.pc - text_base) // 4
            instr = instrs[idx]
            opcode = instr & 0x7F
            rd = (instr >> 7) & 0x1F
            funct3 = (instr >> 12) & 0x7
            rs1 = (instr >> 15) & 0x1F
            rs2 = (instr >> 20) & 0x1F
            funct7 = (instr >> 25) & 0x7F

            # Stop on ecall / ebreak / ret (jalr x0, ra, 0 when ra==0)
            if instr in (0x00000073, 0x00100073):
                break

            next_pc = self.pc + 4

            # ---- RVV 1.0 instructions + Vector CSRs (offloaded to CV-X-IF VLSU/VPU) ----
            is_vcsr = (opcode == 0x73) and (funct3 in (1, 2, 3, 5, 6, 7)) and (((instr >> 20) & 0xFFF) in (0x008, 0xC20, 0xC21, 0xC22))
            if opcode in (0x07, 0x27, 0x57) or is_vcsr:
                rs1_val = u64(self.x[rs1])
                rs2_val = u64(self.x[rs2])
                is_killed = self.pc in kill_map
                k_delay = kill_map.get(self.pc, 0)

                if is_killed:
                    # Snapshot architectural state so a speculatively killed op leaves ZERO side effects
                    snap_x = list(self.x)
                    snap_v = [bytearray(r) for r in self.v]
                    snap_mem = bytearray(self.mem)
                    snap_vt = VType(
                        vill=self.vtype.vill,
                        vma=self.vtype.vma,
                        vta=self.vtype.vta,
                        vsew=self.vtype.vsew,
                        vlmul=self.vtype.vlmul,
                    )
                    snap_vl = self.vl
                    snap_vstart = self.vstart
                    snap_ff_t = self.ff_trunc_cnt
                    snap_ff_e = self.ff_exc_cnt
                    snap_log_len = len(self.mem_access_log)

                if opcode == 0x07:
                    r1u, r2u, zmem, is_ill, is_ord, ff_exc, ff_trunc, beats = self._exec_vls(instr, is_store=False)
                    wb, wb_val = 0, 0
                    is_st = 0
                elif opcode == 0x27:
                    r1u, r2u, zmem, is_ill, is_ord, ff_exc, ff_trunc, beats = self._exec_vls(instr, is_store=True)
                    wb, wb_val = 0, 0
                    is_st = 1
                elif is_vcsr:
                    r1u, wb, wb_val, is_ill = self._exec_vcsr(instr)
                    r2u, zmem, is_ord, is_st, ff_exc, ff_trunc, beats = 0, 1, 0, 0, 0, 0, []
                else:
                    r1u, r2u, wb, wb_val, zmem, is_ill = self._exec_valu(instr)
                    is_ord, is_st, ff_exc, ff_trunc, beats = 0, 0, 0, 0, []

                if is_killed:
                    # Restore full architectural state: killed op commits NOTHING
                    self.x = snap_x
                    self.v = snap_v
                    self.mem = snap_mem
                    self.vtype = snap_vt
                    self.vl = snap_vl
                    self.vstart = snap_vstart
                    self.ff_trunc_cnt = snap_ff_t
                    self.ff_exc_cnt = snap_ff_e
                    del self.mem_access_log[snap_log_len:]
                    wb, wb_val = 0, 0
                    ff_exc, ff_trunc = 0, 0
                    beats = []

                self.vec_ops.append(
                    VectorOpRecord(
                        seq_idx=seq_idx,
                        pc=self.pc,
                        instr=instr,
                        rs1_val=rs1_val,
                        rs2_val=rs2_val,
                        rs1_valid=r1u,
                        rs2_valid=r2u,
                        expect_rd_wb=wb,
                        rd_idx=rd,
                        expect_rd_val=u64(wb_val),
                        expect_zero_mem_txns=(1 if (is_killed and is_st) else zmem),
                        expect_illegal=is_ill,
                        expect_ordered=(0 if is_killed else is_ord),
                        is_store=is_st,
                        expect_kill=(1 if is_killed else 0),
                        kill_delay=k_delay,
                        expect_ff_exc=ff_exc,
                        expect_ff_trunc=ff_trunc,
                        exp_beats=beats,
                        post_vl=self.vl,
                        post_vstart=self.vstart,
                        desc=(disasm_map or {}).get(self.pc, f"0x{instr:08x}"),
                    )
                )
                seq_idx += 1

            # ---- RV64I scalar setup instructions ----
            elif opcode == 0x37:  # LUI
                imm = sext(instr & 0xFFFFF000, 32)
                if rd != 0:
                    self.x[rd] = u64(imm)
            elif opcode == 0x17:  # AUIPC
                imm = sext(instr & 0xFFFFF000, 32)
                if rd != 0:
                    self.x[rd] = u64(self.pc + imm)
            elif opcode == 0x13:  # OP-IMM
                imm = sext(instr >> 20, 12)
                shamt = (instr >> 20) & 0x3F
                a = u64(self.x[rs1])
                if funct3 == 0:  # ADDI
                    res = u64(a + imm)
                elif funct3 == 1:  # SLLI
                    res = u64(a << shamt)
                elif funct3 == 4:  # XORI
                    res = u64(a ^ u64(imm))
                elif funct3 == 5:  # SRLI / SRAI
                    res = u64(s64(a) >> shamt) if (instr >> 30) & 1 else u64(a >> shamt)
                elif funct3 == 6:  # ORI
                    res = u64(a | u64(imm))
                elif funct3 == 7:  # ANDI
                    res = u64(a & u64(imm))
                else:
                    raise ValueError(f"Unsupported OP-IMM funct3={funct3} at PC=0x{self.pc:08x}")
                if rd != 0:
                    self.x[rd] = res
            elif opcode == 0x1B:  # OP-IMM-32 (ADDIW, SLLIW, etc.)
                imm = sext(instr >> 20, 12)
                shamt = (instr >> 20) & 0x1F
                a32 = self.x[rs1] & 0xFFFFFFFF
                if funct3 == 0:  # ADDIW
                    res = u64(sext((a32 + imm) & 0xFFFFFFFF, 32))
                elif funct3 == 1:  # SLLIW
                    res = u64(sext((a32 << shamt) & 0xFFFFFFFF, 32))
                elif funct3 == 5:  # SRLIW / SRAIW
                    if (instr >> 30) & 1:
                        res = u64(sext(sext(a32, 32) >> shamt, 32))
                    else:
                        res = u64(sext(a32 >> shamt, 32))
                else:
                    raise ValueError(f"Unsupported OP-IMM-32 funct3={funct3} at PC=0x{self.pc:08x}")
                if rd != 0:
                    self.x[rd] = res
            elif opcode == 0x33:  # OP
                a = u64(self.x[rs1])
                b = u64(self.x[rs2])
                if funct3 == 0 and funct7 == 0:
                    res = u64(a + b)
                elif funct3 == 0 and funct7 == 0x20:
                    res = u64(a - b)
                elif funct3 == 4 and funct7 == 0:
                    res = u64(a ^ b)
                elif funct3 == 6 and funct7 == 0:
                    res = u64(a | b)
                elif funct3 == 7 and funct7 == 0:
                    res = u64(a & b)
                else:
                    raise ValueError(f"Unsupported OP instr 0x{instr:08x} at PC=0x{self.pc:08x}")
                if rd != 0:
                    self.x[rd] = res
            elif opcode == 0x67 and funct3 == 0:  # JALR (ret)
                target = u64((self.x[rs1] + sext(instr >> 20, 12)) & ~1)
                if rd != 0:
                    self.x[rd] = next_pc
                if target == 0:
                    break
                next_pc = target
            else:
                raise ValueError(
                    f"Unsupported scalar instruction 0x{instr:08x} (opcode=0x{opcode:02x}) at PC=0x{self.pc:08x}"
                )

            self.x[0] = 0
            self.pc = next_pc

        return self.vec_ops

    def dump_vrf_bytes(self) -> bytes:
        return b"".join(bytes(reg) for reg in self.v)


def parse_elf64_sections(elf_path: str) -> Tuple[int, List[int], Dict[str, int]]:
    """Minimal ELF64 little-endian parser: returns (.text vaddr, instr words, symbol table)."""
    with open(elf_path, "rb") as f:
        data = f.read()

    if data[:4] != b"\x7fELF" or data[4] != 2 or data[5] != 1:
        raise ValueError(f"{elf_path} is not a 64-bit little-endian ELF")

    e_shoff = struct.unpack_from("<Q", data, 40)[0]
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", data, 58)

    shdrs = []
    for i in range(e_shnum):
        off = e_shoff + i * e_shentsize
        shdrs.append(struct.unpack_from("<IIQQQQIIQQ", data, off))

    shstr_off = shdrs[e_shstrndx][4]
    shstr_sz = shdrs[e_shstrndx][5]
    shstr = data[shstr_off : shstr_off + shstr_sz]

    def get_name(blob: bytes, idx: int) -> str:
        end = blob.find(b"\x00", idx)
        return blob[idx:end].decode("ascii", errors="replace")

    text_addr = 0
    text_instrs: List[int] = []
    symbols: Dict[str, int] = {}

    for sh in shdrs:
        sh_name, sh_type, _flags, sh_addr, sh_offset, sh_size, sh_link, _info, _align, sh_entsize = sh
        name = get_name(shstr, sh_name)
        if name == ".text":
            text_addr = sh_addr
            raw = data[sh_offset : sh_offset + sh_size]
            text_instrs = [struct.unpack_from("<I", raw, i)[0] for i in range(0, len(raw), 4)]
        elif sh_type == 2:  # SHT_SYMTAB
            str_sh = shdrs[sh_link]
            strtab = data[str_sh[4] : str_sh[4] + str_sh[5]]
            for off in range(sh_offset, sh_offset + sh_size, sh_entsize):
                st_name, _st_info, _st_other, _st_shndx, st_value, _st_size = struct.unpack_from("<IBBHQQ", data, off)
                sname = get_name(strtab, st_name)
                if sname:
                    symbols[sname] = st_value

    if not text_instrs:
        raise ValueError(f"No .text section found in {elf_path}")
    return text_addr, text_instrs, symbols
