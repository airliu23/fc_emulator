"""Complete MOS 6502 CPU emulation for NES - optimized with dispatch table."""

# Pre-compute ZN flag table: for value 0..255, return flags byte (Z and N bits only)
_ZN_TABLE = bytearray(256)
for _i in range(256):
    _ZN_TABLE[_i] = (0x02 if _i == 0 else 0) | (_i & 0x80)


class CPU6502:
    FLAG_C = 0x01
    FLAG_Z = 0x02
    FLAG_I = 0x04
    FLAG_D = 0x08
    FLAG_B = 0x10
    FLAG_U = 0x20
    FLAG_V = 0x40
    FLAG_N = 0x80

    def __init__(self, bus):
        self.bus = bus
        self.a = 0
        self.x = 0
        self.y = 0
        self.sp = 0xFD
        self.pc = 0
        self.p = 0x24  # U | I
        self.running = True
        self.total_cycles = 0
        self.stall = 0
        self.nmi_pending = False
        self.nmi_delay = 0  # Delay NMI by 1 instruction (6502 edge detection latency)
        self.irq_line = False  # IRQ input (active when True, level-triggered)
        self._build_dispatch()

    def _build_dispatch(self):
        """Build opcode dispatch table: list of (handler, cycles) tuples."""
        # Default: NOP for unknown opcodes
        nop = self._nop
        self._ops = [nop] * 256
        self._cycles_table = bytearray(b'\x02' * 256)  # default 2 cycles

        # Register all opcodes
        o = self._reg_op

        # --- LDA ---
        o(0xA9, self._lda_imm, 2); o(0xA5, self._lda_zp, 3)
        o(0xB5, self._lda_zpx, 4); o(0xAD, self._lda_abs, 4)
        o(0xBD, self._lda_abx, 4); o(0xB9, self._lda_aby, 4)
        o(0xA1, self._lda_izx, 6); o(0xB1, self._lda_izy, 5)
        # --- LDX ---
        o(0xA2, self._ldx_imm, 2); o(0xA6, self._ldx_zp, 3)
        o(0xB6, self._ldx_zpy, 4); o(0xAE, self._ldx_abs, 4)
        o(0xBE, self._ldx_aby, 4)
        # --- LDY ---
        o(0xA0, self._ldy_imm, 2); o(0xA4, self._ldy_zp, 3)
        o(0xB4, self._ldy_zpx, 4); o(0xAC, self._ldy_abs, 4)
        o(0xBC, self._ldy_abx, 4)
        # --- STA ---
        o(0x85, self._sta_zp, 3); o(0x95, self._sta_zpx, 4)
        o(0x8D, self._sta_abs, 4); o(0x9D, self._sta_abx, 5)
        o(0x99, self._sta_aby, 5); o(0x81, self._sta_izx, 6)
        o(0x91, self._sta_izy, 6)
        # --- STX ---
        o(0x86, self._stx_zp, 3); o(0x96, self._stx_zpy, 4)
        o(0x8E, self._stx_abs, 4)
        # --- STY ---
        o(0x84, self._sty_zp, 3); o(0x94, self._sty_zpx, 4)
        o(0x8C, self._sty_abs, 4)
        # --- Transfer ---
        o(0xAA, self._tax, 2); o(0xA8, self._tay, 2)
        o(0x8A, self._txa, 2); o(0x98, self._tya, 2)
        o(0xBA, self._tsx, 2); o(0x9A, self._txs, 2)
        # --- ADC ---
        o(0x69, self._adc_imm, 2); o(0x65, self._adc_zp, 3)
        o(0x75, self._adc_zpx, 4); o(0x6D, self._adc_abs, 4)
        o(0x7D, self._adc_abx, 4); o(0x79, self._adc_aby, 4)
        o(0x61, self._adc_izx, 6); o(0x71, self._adc_izy, 5)
        # --- SBC ---
        o(0xE9, self._sbc_imm, 2); o(0xE5, self._sbc_zp, 3)
        o(0xF5, self._sbc_zpx, 4); o(0xED, self._sbc_abs, 4)
        o(0xFD, self._sbc_abx, 4); o(0xF9, self._sbc_aby, 4)
        o(0xE1, self._sbc_izx, 6); o(0xF1, self._sbc_izy, 5)
        # --- AND ---
        o(0x29, self._and_imm, 2); o(0x25, self._and_zp, 3)
        o(0x35, self._and_zpx, 4); o(0x2D, self._and_abs, 4)
        o(0x3D, self._and_abx, 4); o(0x39, self._and_aby, 4)
        o(0x21, self._and_izx, 6); o(0x31, self._and_izy, 5)
        # --- ORA ---
        o(0x09, self._ora_imm, 2); o(0x05, self._ora_zp, 3)
        o(0x15, self._ora_zpx, 4); o(0x0D, self._ora_abs, 4)
        o(0x1D, self._ora_abx, 4); o(0x19, self._ora_aby, 4)
        o(0x01, self._ora_izx, 6); o(0x11, self._ora_izy, 5)
        # --- EOR ---
        o(0x49, self._eor_imm, 2); o(0x45, self._eor_zp, 3)
        o(0x55, self._eor_zpx, 4); o(0x4D, self._eor_abs, 4)
        o(0x5D, self._eor_abx, 4); o(0x59, self._eor_aby, 4)
        o(0x41, self._eor_izx, 6); o(0x51, self._eor_izy, 5)
        # --- CMP ---
        o(0xC9, self._cmp_imm, 2); o(0xC5, self._cmp_zp, 3)
        o(0xD5, self._cmp_zpx, 4); o(0xCD, self._cmp_abs, 4)
        o(0xDD, self._cmp_abx, 4); o(0xD9, self._cmp_aby, 4)
        o(0xC1, self._cmp_izx, 6); o(0xD1, self._cmp_izy, 5)
        # --- CPX ---
        o(0xE0, self._cpx_imm, 2); o(0xE4, self._cpx_zp, 3)
        o(0xEC, self._cpx_abs, 4)
        # --- CPY ---
        o(0xC0, self._cpy_imm, 2); o(0xC4, self._cpy_zp, 3)
        o(0xCC, self._cpy_abs, 4)
        # --- INC/DEC ---
        o(0xE6, self._inc_zp, 5); o(0xF6, self._inc_zpx, 6)
        o(0xEE, self._inc_abs, 6); o(0xFE, self._inc_abx, 7)
        o(0xC6, self._dec_zp, 5); o(0xD6, self._dec_zpx, 6)
        o(0xCE, self._dec_abs, 6); o(0xDE, self._dec_abx, 7)
        o(0xE8, self._inx, 2); o(0xC8, self._iny, 2)
        o(0xCA, self._dex, 2); o(0x88, self._dey, 2)
        # --- ASL ---
        o(0x0A, self._asl_a, 2); o(0x06, self._asl_zp, 5)
        o(0x16, self._asl_zpx, 6); o(0x0E, self._asl_abs, 6)
        o(0x1E, self._asl_abx, 7)
        # --- LSR ---
        o(0x4A, self._lsr_a, 2); o(0x46, self._lsr_zp, 5)
        o(0x56, self._lsr_zpx, 6); o(0x4E, self._lsr_abs, 6)
        o(0x5E, self._lsr_abx, 7)
        # --- ROL ---
        o(0x2A, self._rol_a, 2); o(0x26, self._rol_zp, 5)
        o(0x36, self._rol_zpx, 6); o(0x2E, self._rol_abs, 6)
        o(0x3E, self._rol_abx, 7)
        # --- ROR ---
        o(0x6A, self._ror_a, 2); o(0x66, self._ror_zp, 5)
        o(0x76, self._ror_zpx, 6); o(0x6E, self._ror_abs, 6)
        o(0x7E, self._ror_abx, 7)
        # --- BIT ---
        o(0x24, self._bit_zp, 3); o(0x2C, self._bit_abs, 4)
        # --- JMP ---
        o(0x4C, self._jmp_abs, 3); o(0x6C, self._jmp_ind, 5)
        # --- JSR/RTS/RTI ---
        o(0x20, self._jsr, 6); o(0x60, self._rts, 6); o(0x40, self._rti, 6)
        # --- Branches ---
        o(0x10, self._bpl, 2); o(0x30, self._bmi, 2)
        o(0x50, self._bvc, 2); o(0x70, self._bvs, 2)
        o(0x90, self._bcc, 2); o(0xB0, self._bcs, 2)
        o(0xD0, self._bne, 2); o(0xF0, self._beq, 2)
        # --- Flags ---
        o(0x18, self._clc, 2); o(0x38, self._sec, 2)
        o(0x58, self._cli, 2); o(0x78, self._sei, 2)
        o(0xD8, self._cld, 2); o(0xF8, self._sed, 2)
        o(0xB8, self._clv, 2)
        # --- Stack ---
        o(0x48, self._pha, 3); o(0x68, self._pla, 4)
        o(0x08, self._php, 3); o(0x28, self._plp, 4)
        # --- NOP/BRK ---
        o(0xEA, self._nop, 2); o(0x00, self._brk, 7)
        # --- Unofficial NOPs ---
        for op in (0x04, 0x44, 0x64):
            o(op, self._nop_zp, 3)
        for op in (0x14, 0x34, 0x54, 0x74, 0xD4, 0xF4):
            o(op, self._nop_zpx, 4)
        for op in (0x80, 0x82, 0x89, 0xC2, 0xE2):
            o(op, self._nop_imm, 2)
        o(0x0C, self._nop_abs, 4)
        for op in (0x1C, 0x3C, 0x5C, 0x7C, 0xDC, 0xFC):
            o(op, self._nop_abx, 4)
        for op in (0x1A, 0x3A, 0x5A, 0x7A, 0xDA, 0xFA):
            o(op, self._nop, 2)
        o(0xEB, self._sbc_imm, 2)  # Unofficial SBC mirror
        # --- LAX ---
        o(0xA7, self._lax_zp, 3); o(0xB7, self._lax_zpy, 4)
        o(0xAF, self._lax_abs, 4); o(0xBF, self._lax_aby, 4)
        o(0xA3, self._lax_izx, 6); o(0xB3, self._lax_izy, 5)
        # --- SAX ---
        o(0x87, self._sax_zp, 3); o(0x97, self._sax_zpy, 4)
        o(0x8F, self._sax_abs, 4); o(0x83, self._sax_izx, 6)
        # --- DCP ---
        o(0xC7, self._dcp_zp, 5); o(0xD7, self._dcp_zpx, 6)
        o(0xCF, self._dcp_abs, 6); o(0xDF, self._dcp_abx, 7)
        o(0xDB, self._dcp_aby, 7); o(0xC3, self._dcp_izx, 8)
        o(0xD3, self._dcp_izy, 8)
        # --- ISB ---
        o(0xE7, self._isb_zp, 5); o(0xF7, self._isb_zpx, 6)
        o(0xEF, self._isb_abs, 6); o(0xFF, self._isb_abx, 7)
        o(0xFB, self._isb_aby, 7); o(0xE3, self._isb_izx, 8)
        o(0xF3, self._isb_izy, 8)
        # --- SLO ---
        o(0x07, self._slo_zp, 5); o(0x17, self._slo_zpx, 6)
        o(0x0F, self._slo_abs, 6); o(0x1F, self._slo_abx, 7)
        o(0x1B, self._slo_aby, 7); o(0x03, self._slo_izx, 8)
        o(0x13, self._slo_izy, 8)
        # --- RLA ---
        o(0x27, self._rla_zp, 5); o(0x37, self._rla_zpx, 6)
        o(0x2F, self._rla_abs, 6); o(0x3F, self._rla_abx, 7)
        o(0x3B, self._rla_aby, 7); o(0x23, self._rla_izx, 8)
        o(0x33, self._rla_izy, 8)
        # --- SRE ---
        o(0x47, self._sre_zp, 5); o(0x57, self._sre_zpx, 6)
        o(0x4F, self._sre_abs, 6); o(0x5F, self._sre_abx, 7)
        o(0x5B, self._sre_aby, 7); o(0x43, self._sre_izx, 8)
        o(0x53, self._sre_izy, 8)
        # --- RRA ---
        o(0x67, self._rra_zp, 5); o(0x77, self._rra_zpx, 6)
        o(0x6F, self._rra_abs, 6); o(0x7F, self._rra_abx, 7)
        o(0x7B, self._rra_aby, 7); o(0x63, self._rra_izx, 8)
        o(0x73, self._rra_izy, 8)

    def _reg_op(self, opcode, handler, cycles):
        self._ops[opcode] = handler
        self._cycles_table[opcode] = cycles

    def reset(self):
        lo = self.bus.read(0xFFFC)
        hi = self.bus.read(0xFFFD)
        self.pc = (hi << 8) | lo
        self.sp = 0xFD
        self.p = 0x24
        self.a = self.x = self.y = 0
        self.stall = 0

    # --- Inline helpers (no method call overhead in hot path) ---
    def step(self):
        stall = self.stall
        if stall > 0:
            self.stall = stall - 1
            self.total_cycles += 1
            return 1

        # Read opcode and dispatch - minimize attribute lookups
        pc = self.pc
        opcode = self.bus.read(pc)
        self.pc = (pc + 1) & 0xFFFF

        c = self._cycles_table[opcode]
        self.total_cycles += c
        self._ops[opcode]()  # None check removed - all 256 opcodes covered

        # NMI edge detection: pending -> delay -> fire (models 6502 NMI latency)
        if self.nmi_delay > 0:
            self.nmi_delay -= 1
            if self.nmi_delay == 0:
                self.nmi()
        if self.nmi_pending:
            self.nmi_pending = False
            self.nmi_delay = 1  # Fire after next instruction

        # IRQ: level-triggered, fires if I flag clear
        if self.irq_line and not (self.p & 0x04):
            self.irq()

        return c

    # --- Memory helpers ---
    def _rd(self, addr):
        return self.bus.read(addr & 0xFFFF)

    def _wr(self, addr, val):
        self.bus.write(addr & 0xFFFF, val & 0xFF)

    def _fetch(self):
        pc = self.pc
        v = self.bus.read(pc)
        self.pc = (pc + 1) & 0xFFFF
        return v

    def _fetch_word(self):
        pc = self.pc
        rd = self.bus.read
        lo = rd(pc)
        hi = rd((pc + 1) & 0xFFFF)
        self.pc = (pc + 2) & 0xFFFF
        return (hi << 8) | lo

    def _push(self, v):
        sp = self.sp
        self.bus.write(0x0100 | sp, v & 0xFF)
        self.sp = (sp - 1) & 0xFF

    def _pop(self):
        sp = (self.sp + 1) & 0xFF
        self.sp = sp
        return self.bus.read(0x0100 | sp)

    # --- Addressing modes ---
    def _am_zp(self):
        return self._fetch()

    def _am_zpx(self):
        return (self._fetch() + self.x) & 0xFF

    def _am_zpy(self):
        return (self._fetch() + self.y) & 0xFF

    def _am_abs(self):
        return self._fetch_word()

    def _am_abx(self):
        base = self._fetch_word()
        addr = (base + self.x) & 0xFFFF
        if (base ^ addr) & 0xFF00:
            self.total_cycles += 1
        return addr

    def _am_abx_npc(self):
        return (self._fetch_word() + self.x) & 0xFFFF

    def _am_aby(self):
        base = self._fetch_word()
        addr = (base + self.y) & 0xFFFF
        if (base ^ addr) & 0xFF00:
            self.total_cycles += 1
        return addr

    def _am_aby_npc(self):
        return (self._fetch_word() + self.y) & 0xFFFF

    def _am_izx(self):
        ptr = (self._fetch() + self.x) & 0xFF
        rd = self.bus.read
        return rd(ptr) | (rd((ptr + 1) & 0xFF) << 8)

    def _am_izy(self):
        ptr = self._fetch()
        rd = self.bus.read
        base = rd(ptr) | (rd((ptr + 1) & 0xFF) << 8)
        addr = (base + self.y) & 0xFFFF
        if (base ^ addr) & 0xFF00:
            self.total_cycles += 1
        return addr

    def _am_izy_npc(self):
        ptr = self._fetch()
        rd = self.bus.read
        base = rd(ptr) | (rd((ptr + 1) & 0xFF) << 8)
        return (base + self.y) & 0xFFFF

    # --- ZN update (inline for speed) ---
    def _uzn(self, v):
        v &= 0xFF
        self.p = (self.p & 0x7D) | _ZN_TABLE[v]
        return v

    # --- ALU ---
    def _do_adc(self, val):
        a = self.a
        c = self.p & 1
        s = a + val + c
        self.p = (self.p & 0x3C) | _ZN_TABLE[s & 0xFF] | (1 if s > 0xFF else 0) | (0x40 if (~(a ^ val) & (a ^ s)) & 0x80 else 0)
        self.a = s & 0xFF

    def _do_sbc(self, val):
        self._do_adc(val ^ 0xFF)

    def _do_cmp(self, reg, val):
        r = reg - val
        self.p = (self.p & 0x7C) | _ZN_TABLE[r & 0xFF] | (1 if reg >= val else 0)

    def _do_asl(self, v):
        self.p = (self.p & 0x7C) | _ZN_TABLE[(v << 1) & 0xFF] | ((v >> 7) & 1)
        return (v << 1) & 0xFF

    def _do_lsr(self, v):
        self.p = (self.p & 0x7C) | _ZN_TABLE[v >> 1] | (v & 1)
        return v >> 1

    def _do_rol(self, v):
        c = self.p & 1
        r = ((v << 1) | c) & 0xFF
        self.p = (self.p & 0x7C) | _ZN_TABLE[r] | ((v >> 7) & 1)
        return r

    def _do_ror(self, v):
        c = self.p & 1
        r = (v >> 1) | (c << 7)
        self.p = (self.p & 0x7C) | _ZN_TABLE[r] | (v & 1)
        return r

    def _do_branch(self, cond):
        off = self._fetch()
        if cond:
            if off & 0x80:
                off -= 0x100
            old = self.pc
            self.pc = (self.pc + off) & 0xFFFF
            self.total_cycles += 1
            if (old ^ self.pc) & 0xFF00:
                self.total_cycles += 1

    # --- Interrupts ---
    def nmi(self):
        pc = self.pc
        self._push((pc >> 8) & 0xFF)
        self._push(pc & 0xFF)
        self._push(self.p | 0x20)
        self.p |= 0x04
        rd = self.bus.read
        self.pc = rd(0xFFFA) | (rd(0xFFFB) << 8)
        self.total_cycles += 7

    def irq(self):
        if not (self.p & 0x04):
            pc = self.pc
            self._push((pc >> 8) & 0xFF)
            self._push(pc & 0xFF)
            self._push(self.p | 0x20)
            self.p |= 0x04
            rd = self.bus.read
            self.pc = rd(0xFFFE) | (rd(0xFFFF) << 8)
            self.total_cycles += 7

    # ====================================================================
    # Opcode implementations - each is a zero-arg method for dispatch speed
    # ====================================================================

    # --- LDA ---
    def _lda_imm(self): self.a = self._uzn(self._fetch())
    def _lda_zp(self): self.a = self._uzn(self._rd(self._am_zp()))
    def _lda_zpx(self): self.a = self._uzn(self._rd(self._am_zpx()))
    def _lda_abs(self): self.a = self._uzn(self._rd(self._am_abs()))
    def _lda_abx(self): self.a = self._uzn(self._rd(self._am_abx()))
    def _lda_aby(self): self.a = self._uzn(self._rd(self._am_aby()))
    def _lda_izx(self): self.a = self._uzn(self._rd(self._am_izx()))
    def _lda_izy(self): self.a = self._uzn(self._rd(self._am_izy()))

    # --- LDX ---
    def _ldx_imm(self): self.x = self._uzn(self._fetch())
    def _ldx_zp(self): self.x = self._uzn(self._rd(self._am_zp()))
    def _ldx_zpy(self): self.x = self._uzn(self._rd(self._am_zpy()))
    def _ldx_abs(self): self.x = self._uzn(self._rd(self._am_abs()))
    def _ldx_aby(self): self.x = self._uzn(self._rd(self._am_aby()))

    # --- LDY ---
    def _ldy_imm(self): self.y = self._uzn(self._fetch())
    def _ldy_zp(self): self.y = self._uzn(self._rd(self._am_zp()))
    def _ldy_zpx(self): self.y = self._uzn(self._rd(self._am_zpx()))
    def _ldy_abs(self): self.y = self._uzn(self._rd(self._am_abs()))
    def _ldy_abx(self): self.y = self._uzn(self._rd(self._am_abx()))

    # --- STA ---
    def _sta_zp(self): self._wr(self._am_zp(), self.a)
    def _sta_zpx(self): self._wr(self._am_zpx(), self.a)
    def _sta_abs(self): self._wr(self._am_abs(), self.a)
    def _sta_abx(self): self._wr(self._am_abx_npc(), self.a)
    def _sta_aby(self): self._wr(self._am_aby_npc(), self.a)
    def _sta_izx(self): self._wr(self._am_izx(), self.a)
    def _sta_izy(self): self._wr(self._am_izy_npc(), self.a)

    # --- STX ---
    def _stx_zp(self): self._wr(self._am_zp(), self.x)
    def _stx_zpy(self): self._wr(self._am_zpy(), self.x)
    def _stx_abs(self): self._wr(self._am_abs(), self.x)

    # --- STY ---
    def _sty_zp(self): self._wr(self._am_zp(), self.y)
    def _sty_zpx(self): self._wr(self._am_zpx(), self.y)
    def _sty_abs(self): self._wr(self._am_abs(), self.y)

    # --- Transfer ---
    def _tax(self): self.x = self._uzn(self.a)
    def _tay(self): self.y = self._uzn(self.a)
    def _txa(self): self.a = self._uzn(self.x)
    def _tya(self): self.a = self._uzn(self.y)
    def _tsx(self): self.x = self._uzn(self.sp)
    def _txs(self): self.sp = self.x

    # --- ADC ---
    def _adc_imm(self): self._do_adc(self._fetch())
    def _adc_zp(self): self._do_adc(self._rd(self._am_zp()))
    def _adc_zpx(self): self._do_adc(self._rd(self._am_zpx()))
    def _adc_abs(self): self._do_adc(self._rd(self._am_abs()))
    def _adc_abx(self): self._do_adc(self._rd(self._am_abx()))
    def _adc_aby(self): self._do_adc(self._rd(self._am_aby()))
    def _adc_izx(self): self._do_adc(self._rd(self._am_izx()))
    def _adc_izy(self): self._do_adc(self._rd(self._am_izy()))

    # --- SBC ---
    def _sbc_imm(self): self._do_sbc(self._fetch())
    def _sbc_zp(self): self._do_sbc(self._rd(self._am_zp()))
    def _sbc_zpx(self): self._do_sbc(self._rd(self._am_zpx()))
    def _sbc_abs(self): self._do_sbc(self._rd(self._am_abs()))
    def _sbc_abx(self): self._do_sbc(self._rd(self._am_abx()))
    def _sbc_aby(self): self._do_sbc(self._rd(self._am_aby()))
    def _sbc_izx(self): self._do_sbc(self._rd(self._am_izx()))
    def _sbc_izy(self): self._do_sbc(self._rd(self._am_izy()))

    # --- AND ---
    def _and_imm(self): self.a = self._uzn(self.a & self._fetch())
    def _and_zp(self): self.a = self._uzn(self.a & self._rd(self._am_zp()))
    def _and_zpx(self): self.a = self._uzn(self.a & self._rd(self._am_zpx()))
    def _and_abs(self): self.a = self._uzn(self.a & self._rd(self._am_abs()))
    def _and_abx(self): self.a = self._uzn(self.a & self._rd(self._am_abx()))
    def _and_aby(self): self.a = self._uzn(self.a & self._rd(self._am_aby()))
    def _and_izx(self): self.a = self._uzn(self.a & self._rd(self._am_izx()))
    def _and_izy(self): self.a = self._uzn(self.a & self._rd(self._am_izy()))

    # --- ORA ---
    def _ora_imm(self): self.a = self._uzn(self.a | self._fetch())
    def _ora_zp(self): self.a = self._uzn(self.a | self._rd(self._am_zp()))
    def _ora_zpx(self): self.a = self._uzn(self.a | self._rd(self._am_zpx()))
    def _ora_abs(self): self.a = self._uzn(self.a | self._rd(self._am_abs()))
    def _ora_abx(self): self.a = self._uzn(self.a | self._rd(self._am_abx()))
    def _ora_aby(self): self.a = self._uzn(self.a | self._rd(self._am_aby()))
    def _ora_izx(self): self.a = self._uzn(self.a | self._rd(self._am_izx()))
    def _ora_izy(self): self.a = self._uzn(self.a | self._rd(self._am_izy()))

    # --- EOR ---
    def _eor_imm(self): self.a = self._uzn(self.a ^ self._fetch())
    def _eor_zp(self): self.a = self._uzn(self.a ^ self._rd(self._am_zp()))
    def _eor_zpx(self): self.a = self._uzn(self.a ^ self._rd(self._am_zpx()))
    def _eor_abs(self): self.a = self._uzn(self.a ^ self._rd(self._am_abs()))
    def _eor_abx(self): self.a = self._uzn(self.a ^ self._rd(self._am_abx()))
    def _eor_aby(self): self.a = self._uzn(self.a ^ self._rd(self._am_aby()))
    def _eor_izx(self): self.a = self._uzn(self.a ^ self._rd(self._am_izx()))
    def _eor_izy(self): self.a = self._uzn(self.a ^ self._rd(self._am_izy()))

    # --- CMP ---
    def _cmp_imm(self): self._do_cmp(self.a, self._fetch())
    def _cmp_zp(self): self._do_cmp(self.a, self._rd(self._am_zp()))
    def _cmp_zpx(self): self._do_cmp(self.a, self._rd(self._am_zpx()))
    def _cmp_abs(self): self._do_cmp(self.a, self._rd(self._am_abs()))
    def _cmp_abx(self): self._do_cmp(self.a, self._rd(self._am_abx()))
    def _cmp_aby(self): self._do_cmp(self.a, self._rd(self._am_aby()))
    def _cmp_izx(self): self._do_cmp(self.a, self._rd(self._am_izx()))
    def _cmp_izy(self): self._do_cmp(self.a, self._rd(self._am_izy()))

    # --- CPX ---
    def _cpx_imm(self): self._do_cmp(self.x, self._fetch())
    def _cpx_zp(self): self._do_cmp(self.x, self._rd(self._am_zp()))
    def _cpx_abs(self): self._do_cmp(self.x, self._rd(self._am_abs()))

    # --- CPY ---
    def _cpy_imm(self): self._do_cmp(self.y, self._fetch())
    def _cpy_zp(self): self._do_cmp(self.y, self._rd(self._am_zp()))
    def _cpy_abs(self): self._do_cmp(self.y, self._rd(self._am_abs()))

    # --- INC/DEC memory ---
    def _inc_zp(self):
        a = self._am_zp(); self._wr(a, self._uzn(self._rd(a) + 1))
    def _inc_zpx(self):
        a = self._am_zpx(); self._wr(a, self._uzn(self._rd(a) + 1))
    def _inc_abs(self):
        a = self._am_abs(); self._wr(a, self._uzn(self._rd(a) + 1))
    def _inc_abx(self):
        a = self._am_abx_npc(); self._wr(a, self._uzn(self._rd(a) + 1))
    def _dec_zp(self):
        a = self._am_zp(); self._wr(a, self._uzn(self._rd(a) - 1))
    def _dec_zpx(self):
        a = self._am_zpx(); self._wr(a, self._uzn(self._rd(a) - 1))
    def _dec_abs(self):
        a = self._am_abs(); self._wr(a, self._uzn(self._rd(a) - 1))
    def _dec_abx(self):
        a = self._am_abx_npc(); self._wr(a, self._uzn(self._rd(a) - 1))

    # --- INX/INY/DEX/DEY ---
    def _inx(self): self.x = self._uzn(self.x + 1)
    def _iny(self): self.y = self._uzn(self.y + 1)
    def _dex(self): self.x = self._uzn(self.x - 1)
    def _dey(self): self.y = self._uzn(self.y - 1)

    # --- Shift/Rotate accumulator ---
    def _asl_a(self): self.a = self._do_asl(self.a)
    def _lsr_a(self): self.a = self._do_lsr(self.a)
    def _rol_a(self): self.a = self._do_rol(self.a)
    def _ror_a(self): self.a = self._do_ror(self.a)

    # --- Shift/Rotate memory ---
    def _asl_zp(self):
        a = self._am_zp(); self._wr(a, self._do_asl(self._rd(a)))
    def _asl_zpx(self):
        a = self._am_zpx(); self._wr(a, self._do_asl(self._rd(a)))
    def _asl_abs(self):
        a = self._am_abs(); self._wr(a, self._do_asl(self._rd(a)))
    def _asl_abx(self):
        a = self._am_abx_npc(); self._wr(a, self._do_asl(self._rd(a)))

    def _lsr_zp(self):
        a = self._am_zp(); self._wr(a, self._do_lsr(self._rd(a)))
    def _lsr_zpx(self):
        a = self._am_zpx(); self._wr(a, self._do_lsr(self._rd(a)))
    def _lsr_abs(self):
        a = self._am_abs(); self._wr(a, self._do_lsr(self._rd(a)))
    def _lsr_abx(self):
        a = self._am_abx_npc(); self._wr(a, self._do_lsr(self._rd(a)))

    def _rol_zp(self):
        a = self._am_zp(); self._wr(a, self._do_rol(self._rd(a)))
    def _rol_zpx(self):
        a = self._am_zpx(); self._wr(a, self._do_rol(self._rd(a)))
    def _rol_abs(self):
        a = self._am_abs(); self._wr(a, self._do_rol(self._rd(a)))
    def _rol_abx(self):
        a = self._am_abx_npc(); self._wr(a, self._do_rol(self._rd(a)))

    def _ror_zp(self):
        a = self._am_zp(); self._wr(a, self._do_ror(self._rd(a)))
    def _ror_zpx(self):
        a = self._am_zpx(); self._wr(a, self._do_ror(self._rd(a)))
    def _ror_abs(self):
        a = self._am_abs(); self._wr(a, self._do_ror(self._rd(a)))
    def _ror_abx(self):
        a = self._am_abx_npc(); self._wr(a, self._do_ror(self._rd(a)))

    # --- BIT ---
    def _bit_zp(self):
        v = self._rd(self._am_zp())
        self.p = (self.p & 0x3D) | (0x02 if not (self.a & v) else 0) | (v & 0xC0)
    def _bit_abs(self):
        v = self._rd(self._am_abs())
        self.p = (self.p & 0x3D) | (0x02 if not (self.a & v) else 0) | (v & 0xC0)

    # --- JMP ---
    def _jmp_abs(self):
        self.pc = self._fetch_word()
    def _jmp_ind(self):
        addr = self._fetch_word()
        rd = self.bus.read
        lo = rd(addr)
        hi = rd((addr & 0xFF00) | ((addr + 1) & 0xFF))
        self.pc = (hi << 8) | lo

    # --- JSR/RTS/RTI ---
    def _jsr(self):
        addr = self._fetch_word()
        ret = (self.pc - 1) & 0xFFFF
        self._push((ret >> 8) & 0xFF)
        self._push(ret & 0xFF)
        self.pc = addr

    def _rts(self):
        lo = self._pop()
        hi = self._pop()
        self.pc = (((hi << 8) | lo) + 1) & 0xFFFF

    def _rti(self):
        self.p = (self._pop() & ~0x10) | 0x20
        lo = self._pop()
        hi = self._pop()
        self.pc = (hi << 8) | lo

    # --- Branches ---
    def _bpl(self): self._do_branch(not (self.p & 0x80))
    def _bmi(self): self._do_branch(bool(self.p & 0x80))
    def _bvc(self): self._do_branch(not (self.p & 0x40))
    def _bvs(self): self._do_branch(bool(self.p & 0x40))
    def _bcc(self): self._do_branch(not (self.p & 0x01))
    def _bcs(self): self._do_branch(bool(self.p & 0x01))
    def _bne(self): self._do_branch(not (self.p & 0x02))
    def _beq(self): self._do_branch(bool(self.p & 0x02))

    # --- Flag ops ---
    def _clc(self): self.p &= ~0x01
    def _sec(self): self.p |= 0x01
    def _cli(self): self.p &= ~0x04
    def _sei(self): self.p |= 0x04
    def _cld(self): self.p &= ~0x08
    def _sed(self): self.p |= 0x08
    def _clv(self): self.p &= ~0x40

    # --- Stack ---
    def _pha(self): self._push(self.a)
    def _pla(self): self.a = self._uzn(self._pop())
    def _php(self): self._push(self.p | 0x30)
    def _plp(self): self.p = (self._pop() & ~0x10) | 0x20

    # --- NOP ---
    def _nop(self): pass
    def _nop_imm(self): self._fetch()
    def _nop_zp(self): self._fetch()
    def _nop_zpx(self): self._fetch()
    def _nop_abs(self): self._fetch_word()
    def _nop_abx(self): self._am_abx()

    # --- BRK ---
    def _brk(self):
        self.pc = (self.pc + 1) & 0xFFFF
        pc = self.pc
        self._push((pc >> 8) & 0xFF)
        self._push(pc & 0xFF)
        self._push(self.p | 0x30)
        self.p |= 0x04
        rd = self.bus.read
        self.pc = rd(0xFFFE) | (rd(0xFFFF) << 8)

    # --- Unofficial: LAX ---
    def _lax_zp(self):
        v = self._uzn(self._rd(self._am_zp())); self.a = self.x = v
    def _lax_zpy(self):
        v = self._uzn(self._rd(self._am_zpy())); self.a = self.x = v
    def _lax_abs(self):
        v = self._uzn(self._rd(self._am_abs())); self.a = self.x = v
    def _lax_aby(self):
        v = self._uzn(self._rd(self._am_aby())); self.a = self.x = v
    def _lax_izx(self):
        v = self._uzn(self._rd(self._am_izx())); self.a = self.x = v
    def _lax_izy(self):
        v = self._uzn(self._rd(self._am_izy())); self.a = self.x = v

    # --- Unofficial: SAX ---
    def _sax_zp(self): self._wr(self._am_zp(), self.a & self.x)
    def _sax_zpy(self): self._wr(self._am_zpy(), self.a & self.x)
    def _sax_abs(self): self._wr(self._am_abs(), self.a & self.x)
    def _sax_izx(self): self._wr(self._am_izx(), self.a & self.x)

    # --- Unofficial: DCP (DEC + CMP) ---
    def _dcp_zp(self):
        a = self._am_zp(); v = (self._rd(a) - 1) & 0xFF; self._wr(a, v); self._do_cmp(self.a, v)
    def _dcp_zpx(self):
        a = self._am_zpx(); v = (self._rd(a) - 1) & 0xFF; self._wr(a, v); self._do_cmp(self.a, v)
    def _dcp_abs(self):
        a = self._am_abs(); v = (self._rd(a) - 1) & 0xFF; self._wr(a, v); self._do_cmp(self.a, v)
    def _dcp_abx(self):
        a = self._am_abx_npc(); v = (self._rd(a) - 1) & 0xFF; self._wr(a, v); self._do_cmp(self.a, v)
    def _dcp_aby(self):
        a = self._am_aby_npc(); v = (self._rd(a) - 1) & 0xFF; self._wr(a, v); self._do_cmp(self.a, v)
    def _dcp_izx(self):
        a = self._am_izx(); v = (self._rd(a) - 1) & 0xFF; self._wr(a, v); self._do_cmp(self.a, v)
    def _dcp_izy(self):
        a = self._am_izy_npc(); v = (self._rd(a) - 1) & 0xFF; self._wr(a, v); self._do_cmp(self.a, v)

    # --- Unofficial: ISB (INC + SBC) ---
    def _isb_zp(self):
        a = self._am_zp(); v = (self._rd(a) + 1) & 0xFF; self._wr(a, v); self._do_sbc(v)
    def _isb_zpx(self):
        a = self._am_zpx(); v = (self._rd(a) + 1) & 0xFF; self._wr(a, v); self._do_sbc(v)
    def _isb_abs(self):
        a = self._am_abs(); v = (self._rd(a) + 1) & 0xFF; self._wr(a, v); self._do_sbc(v)
    def _isb_abx(self):
        a = self._am_abx_npc(); v = (self._rd(a) + 1) & 0xFF; self._wr(a, v); self._do_sbc(v)
    def _isb_aby(self):
        a = self._am_aby_npc(); v = (self._rd(a) + 1) & 0xFF; self._wr(a, v); self._do_sbc(v)
    def _isb_izx(self):
        a = self._am_izx(); v = (self._rd(a) + 1) & 0xFF; self._wr(a, v); self._do_sbc(v)
    def _isb_izy(self):
        a = self._am_izy_npc(); v = (self._rd(a) + 1) & 0xFF; self._wr(a, v); self._do_sbc(v)

    # --- Unofficial: SLO (ASL + ORA) ---
    def _slo_zp(self):
        a = self._am_zp(); v = self._do_asl(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a | v)
    def _slo_zpx(self):
        a = self._am_zpx(); v = self._do_asl(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a | v)
    def _slo_abs(self):
        a = self._am_abs(); v = self._do_asl(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a | v)
    def _slo_abx(self):
        a = self._am_abx_npc(); v = self._do_asl(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a | v)
    def _slo_aby(self):
        a = self._am_aby_npc(); v = self._do_asl(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a | v)
    def _slo_izx(self):
        a = self._am_izx(); v = self._do_asl(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a | v)
    def _slo_izy(self):
        a = self._am_izy_npc(); v = self._do_asl(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a | v)

    # --- Unofficial: RLA (ROL + AND) ---
    def _rla_zp(self):
        a = self._am_zp(); v = self._do_rol(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a & v)
    def _rla_zpx(self):
        a = self._am_zpx(); v = self._do_rol(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a & v)
    def _rla_abs(self):
        a = self._am_abs(); v = self._do_rol(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a & v)
    def _rla_abx(self):
        a = self._am_abx_npc(); v = self._do_rol(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a & v)
    def _rla_aby(self):
        a = self._am_aby_npc(); v = self._do_rol(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a & v)
    def _rla_izx(self):
        a = self._am_izx(); v = self._do_rol(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a & v)
    def _rla_izy(self):
        a = self._am_izy_npc(); v = self._do_rol(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a & v)

    # --- Unofficial: SRE (LSR + EOR) ---
    def _sre_zp(self):
        a = self._am_zp(); v = self._do_lsr(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a ^ v)
    def _sre_zpx(self):
        a = self._am_zpx(); v = self._do_lsr(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a ^ v)
    def _sre_abs(self):
        a = self._am_abs(); v = self._do_lsr(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a ^ v)
    def _sre_abx(self):
        a = self._am_abx_npc(); v = self._do_lsr(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a ^ v)
    def _sre_aby(self):
        a = self._am_aby_npc(); v = self._do_lsr(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a ^ v)
    def _sre_izx(self):
        a = self._am_izx(); v = self._do_lsr(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a ^ v)
    def _sre_izy(self):
        a = self._am_izy_npc(); v = self._do_lsr(self._rd(a)); self._wr(a, v); self.a = self._uzn(self.a ^ v)

    # --- Unofficial: RRA (ROR + ADC) ---
    def _rra_zp(self):
        a = self._am_zp(); v = self._do_ror(self._rd(a)); self._wr(a, v); self._do_adc(v)
    def _rra_zpx(self):
        a = self._am_zpx(); v = self._do_ror(self._rd(a)); self._wr(a, v); self._do_adc(v)
    def _rra_abs(self):
        a = self._am_abs(); v = self._do_ror(self._rd(a)); self._wr(a, v); self._do_adc(v)
    def _rra_abx(self):
        a = self._am_abx_npc(); v = self._do_ror(self._rd(a)); self._wr(a, v); self._do_adc(v)
    def _rra_aby(self):
        a = self._am_aby_npc(); v = self._do_ror(self._rd(a)); self._wr(a, v); self._do_adc(v)
    def _rra_izx(self):
        a = self._am_izx(); v = self._do_ror(self._rd(a)); self._wr(a, v); self._do_adc(v)
    def _rra_izy(self):
        a = self._am_izy_npc(); v = self._do_ror(self._rd(a)); self._wr(a, v); self._do_adc(v)
