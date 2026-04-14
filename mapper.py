"""NES Mapper implementations."""


class Mapper:
    """Base mapper class."""
    def __init__(self, cartridge):
        self.cart = cartridge
        self.irq_pending = False
        self.chr_offsets = [i * 0x400 for i in range(8)]
        self.prg_ram = bytearray(0x2000)
        self.has_prg_ram = False

    def cpu_read(self, addr):
        if 0x6000 <= addr < 0x8000 and self.has_prg_ram:
            return self.prg_ram[addr - 0x6000]
        return 0

    def cpu_write(self, addr, value):
        if 0x6000 <= addr < 0x8000 and self.has_prg_ram:
            self.prg_ram[addr - 0x6000] = value

    def ppu_read(self, addr):
        if addr < 0x2000:
            bank = addr >> 10
            return self.cart.chr_rom[self.chr_offsets[bank] + (addr & 0x3FF)]
        return 0

    def ppu_write(self, addr, value):
        if addr < 0x2000 and self.cart.chr_banks == 0:
            self.cart.chr_rom[addr] = value

    def mirror_mode(self):
        return self.cart.mirror_mode

    def get_prg_banks(self):
        raise NotImplementedError

    def scanline_tick(self):
        pass

    # --- Helpers ---
    def _set_chr_8k(self, bank):
        """Set CHR as a single 8KB bank."""
        sz = len(self.cart.chr_rom)
        if sz == 0:
            return
        base = (bank * 0x2000) % sz
        for i in range(8):
            self.chr_offsets[i] = (base + i * 0x400) % sz

    def _set_prg_32k(self, bank):
        """Return 4 offsets for a 32KB PRG bank."""
        n = len(self.cart.prg_rom)
        base = (bank * 0x8000) % n
        return (base, base + 0x2000, base + 0x4000, base + 0x6000)


class Mapper0(Mapper):
    """NROM - No mapper."""
    def get_prg_banks(self):
        if self.cart.prg_banks == 1:
            return 0, 0x2000, 0, 0x2000
        return 0, 0x2000, 0x4000, 0x6000


class Mapper2(Mapper):
    """UxROM - Switchable 16KB PRG bank."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._bank0 = (value % self.cart.prg_banks) * 0x4000

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0 + 0x2000, b1, b1 + 0x2000




class Mapper1(Mapper):
    """MMC1/SxROM - Serial-load mapper."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        self._shift = 0x10
        self._ctrl = 0x0C
        self._chr0 = 0
        self._chr1 = 0
        self._prg = 0
        self._prg_pages = cartridge.prg_banks
        self._chr_size = len(cartridge.chr_rom)
        self._chr_is_ram = (cartridge.chr_banks == 0)
        self._update_banks()

    def _update_banks(self):
        prg_mode = (self._ctrl >> 2) & 3
        chr_mode = (self._ctrl >> 4) & 1
        n = self._prg_pages
        b = self._prg % n
        last = n - 1
        if prg_mode <= 1:
            b0 = (b & 0xFE) % n
            b1 = (b0 + 1) % n
            self._prg_offsets = (b0*0x4000, b0*0x4000+0x2000, b1*0x4000, b1*0x4000+0x2000)
        elif prg_mode == 2:
            self._prg_offsets = (0, 0x2000, b*0x4000, b*0x4000+0x2000)
        else:
            self._prg_offsets = (b*0x4000, b*0x4000+0x2000, last*0x4000, last*0x4000+0x2000)
        sz = self._chr_size
        if sz == 0:
            return
        if chr_mode == 0:
            base = (self._chr0 & 0xFE) * 0x1000 % sz
            for i in range(8):
                self.chr_offsets[i] = (base + i * 0x400) % sz
        else:
            b0 = self._chr0 * 0x1000 % sz
            b1 = self._chr1 * 0x1000 % sz
            for i in range(4):
                self.chr_offsets[i] = (b0 + i * 0x400) % sz
                self.chr_offsets[i + 4] = (b1 + i * 0x400) % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000:
            super().cpu_write(addr, value)
            return
        if value & 0x80:
            self._shift = 0x10
            self._ctrl |= 0x0C
            self._update_banks()
            return
        complete = self._shift & 1
        self._shift = (self._shift >> 1) | ((value & 1) << 4)
        if complete:
            v = self._shift
            self._shift = 0x10
            if addr < 0xA000: self._ctrl = v
            elif addr < 0xC000: self._chr0 = v
            elif addr < 0xE000: self._chr1 = v
            else: self._prg = v & 0x0F
            self._update_banks()

    def mirror_mode(self):
        m = self._ctrl & 3
        if m == 2: return 1
        if m == 3: return 0
        return 2

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper4(Mapper):
    """MMC3."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        self._prg_pages = cartridge.prg_banks * 2
        self._chr_size = len(cartridge.chr_rom)
        self._regs = [0] * 8
        self._bank_select = 0
        self._prg_mode = 0
        self._chr_mode = 0
        self._mirror_reg = 0
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_reload = False
        self._irq_enabled = False
        self._update_banks()

    def _update_banks(self):
        r = self._regs
        n = self._prg_pages
        last = n - 1
        r6 = r[6] % n
        r7 = r[7] % n
        if self._prg_mode == 0:
            self._prg_offsets = (r6*0x2000, r7*0x2000, (n-2)*0x2000, last*0x2000)
        else:
            self._prg_offsets = ((n-2)*0x2000, r7*0x2000, r6*0x2000, last*0x2000)
        sz = self._chr_size
        if sz == 0:
            return
        if self._chr_mode == 0:
            c0 = (r[0] & 0xFE) * 0x400 % sz
            c1 = (r[1] & 0xFE) * 0x400 % sz
            self.chr_offsets[0] = c0; self.chr_offsets[1] = (c0+0x400)%sz
            self.chr_offsets[2] = c1; self.chr_offsets[3] = (c1+0x400)%sz
            self.chr_offsets[4] = r[2]*0x400%sz; self.chr_offsets[5] = r[3]*0x400%sz
            self.chr_offsets[6] = r[4]*0x400%sz; self.chr_offsets[7] = r[5]*0x400%sz
        else:
            self.chr_offsets[0] = r[2]*0x400%sz; self.chr_offsets[1] = r[3]*0x400%sz
            self.chr_offsets[2] = r[4]*0x400%sz; self.chr_offsets[3] = r[5]*0x400%sz
            c0 = (r[0] & 0xFE) * 0x400 % sz
            c1 = (r[1] & 0xFE) * 0x400 % sz
            self.chr_offsets[4] = c0; self.chr_offsets[5] = (c0+0x400)%sz
            self.chr_offsets[6] = c1; self.chr_offsets[7] = (c1+0x400)%sz

    def cpu_write(self, addr, value):
        if addr < 0x8000:
            super().cpu_write(addr, value)
            return
        even = not (addr & 1)
        if addr < 0xA000:
            if even:
                self._bank_select = value & 0x07
                self._prg_mode = (value >> 6) & 1
                self._chr_mode = (value >> 7) & 1
                self._update_banks()
            else:
                self._regs[self._bank_select] = value
                self._update_banks()
        elif addr < 0xC000:
            if even: self._mirror_reg = value & 1
        elif addr < 0xE000:
            if even: self._irq_latch = value
            else: self._irq_counter = 0; self._irq_reload = True
        else:
            if even: self._irq_enabled = False; self.irq_pending = False
            else: self._irq_enabled = True

    def mirror_mode(self):
        return 1 - self._mirror_reg

    def get_prg_banks(self):
        return self._prg_offsets

    def scanline_tick(self):
        if self._irq_counter == 0 or self._irq_reload:
            self._irq_counter = self._irq_latch
            self._irq_reload = False
        else:
            self._irq_counter -= 1
        if self._irq_counter == 0 and self._irq_enabled:
            self.irq_pending = True


# ============================================================
# Task 1: Simple PRG/CHR Switchers
# ============================================================

class Mapper3(Mapper):
    """CNROM - CHR bank switching."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg = Mapper0.get_prg_banks(self)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._set_chr_8k(value)

    def get_prg_banks(self):
        return self._prg


class Mapper7(Mapper):
    """AxROM - 32KB PRG + single-screen mirror."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)
        self._mirror = 2

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._prg_offsets = self._set_prg_32k(value & 0x07)
            self._mirror = 2 + ((value >> 4) & 1)  # 2=lower, 3=upper

    def mirror_mode(self):
        return self._mirror

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper11(Mapper):
    """Color Dreams."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._prg_offsets = self._set_prg_32k(value & 0x03)
            self._set_chr_8k((value >> 4) & 0x0F)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper66(Mapper):
    """GxROM."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._prg_offsets = self._set_prg_32k((value >> 4) & 0x03)
            self._set_chr_8k(value & 0x03)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper71(Mapper):
    """Camerica/Codemasters."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000

    def cpu_write(self, addr, value):
        if 0xC000 <= addr <= 0xFFFF:
            self._bank0 = (value % self.cart.prg_banks) * 0x4000

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0 + 0x2000, b1, b1 + 0x2000


class Mapper87(Mapper):
    """CHR bit swap at $6000."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg = Mapper0.get_prg_banks(self)

    def cpu_write(self, addr, value):
        if 0x6000 <= addr < 0x8000:
            bank = ((value & 0x02) >> 1) | ((value & 0x01) << 1)
            self._set_chr_8k(bank)

    def get_prg_banks(self):
        return self._prg


class Mapper94(Mapper):
    """UN1ROM - like UxROM with shifted bits."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._bank0 = ((value >> 2) % self.cart.prg_banks) * 0x4000

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0 + 0x2000, b1, b1 + 0x2000


class Mapper140(Mapper):
    """Jaleco - write to $6000."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if 0x6000 <= addr < 0x8000:
            self._prg_offsets = self._set_prg_32k((value >> 4) & 0x03)
            self._set_chr_8k(value & 0x0F)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper177(Mapper):
    """32KB PRG switching."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._prg_offsets = self._set_prg_32k(value)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper226(Mapper):
    """Multi-cart 76-in-1."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._reg0 = 0
        self._reg1 = 0
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            if not (addr & 1):
                self._reg0 = value
            else:
                self._reg1 = value
            bank = ((self._reg0 >> 1) & 0x0F) | ((self._reg1 & 0x01) << 4)
            if self._reg0 & 0x20:  # 16KB mode
                b = bank * 2 + ((self._reg0 >> 5) & 1)
                off = (b * 0x4000) % len(self.cart.prg_rom)
                self._prg_offsets = (off, off+0x2000, off, off+0x2000)
            else:  # 32KB mode
                self._prg_offsets = self._set_prg_32k(bank)

    def mirror_mode(self):
        return 1 if (self._reg0 & 1) else 0

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper227(Mapper):
    """Multi-cart."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)
        self._mirror_v = True

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            p = ((addr >> 2) & 0x1F) | ((addr >> 3) & 0x20)
            n = len(self.cart.prg_rom)
            if addr & 0x01:  # 32KB
                self._prg_offsets = self._set_prg_32k(p >> 1)
            else:  # 16KB mirrored
                off = (p * 0x4000) % n
                self._prg_offsets = (off, off+0x2000, off, off+0x2000)
            self._mirror_v = bool(addr & 0x02)

    def mirror_mode(self):
        return 1 if self._mirror_v else 0

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper240(Mapper):
    """Write $4020-$5FFF for PRG/CHR."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if 0x4020 <= addr < 0x6000:
            self._prg_offsets = self._set_prg_32k((value >> 4) & 0x0F)
            self._set_chr_8k(value & 0x0F)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper241(Mapper):
    """32KB PRG switching."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._prg_offsets = self._set_prg_32k(value)

    def get_prg_banks(self):
        return self._prg_offsets


# ============================================================
# Task 2: Medium PRG/CHR Switchers
# ============================================================

class Mapper10(Mapper):
    """MMC4 - latch-based CHR switching."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000
        self._chr_fd = [0, 0]
        self._chr_fe = [0, 0]
        self._latch = [0xFE, 0xFE]
        self._chr_size = len(cartridge.chr_rom)
        self._update_chr()

    def _update_chr(self):
        sz = self._chr_size
        if sz == 0: return
        for half in range(2):
            bank = self._chr_fd[half] if self._latch[half] == 0xFD else self._chr_fe[half]
            base = (bank * 0x1000) % sz
            for i in range(4):
                self.chr_offsets[half * 4 + i] = (base + i * 0x400) % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000:
            super().cpu_write(addr, value)
            return
        reg = (addr >> 12) & 0x0F
        if reg == 0xA:
            self._bank0 = (value % self.cart.prg_banks) * 0x4000
        elif reg == 0xB:
            self._chr_fd[0] = value; self._update_chr()
        elif reg == 0xC:
            self._chr_fe[0] = value; self._update_chr()
        elif reg == 0xD:
            self._chr_fd[1] = value; self._update_chr()
        elif reg == 0xE:
            self._chr_fe[1] = value; self._update_chr()
        elif reg == 0xF:
            pass  # mirroring handled elsewhere

    def ppu_read(self, addr):
        val = super().ppu_read(addr)
        if addr < 0x2000:
            half = (addr >> 12) & 1
            tile = (addr >> 4) & 0xFF
            if tile == 0xFD or tile == 0xFE:
                self._latch[half] = tile
                self._update_chr()
        return val

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0+0x2000, b1, b1+0x2000


class Mapper65(Mapper):
    """Irem H3001."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._irq_enabled = False
        self._irq_counter = 0
        self._irq_latch = 0
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        r = (addr >> 12) & 0xF
        lo = addr & 0xFFF
        if r == 0x8:
            self._prg[0] = value; self._update()
        elif r == 0xA:
            self._prg[1] = value; self._update()
        elif r == 0xC:
            self._prg[2] = value; self._update()
        elif r == 0x9:
            if lo == 1: self._irq_enabled = bool(value & 0x80); self.irq_pending = False
            elif lo == 3: self._irq_counter = self._irq_latch
            elif lo == 4: self._irq_latch = (self._irq_latch & 0x00FF) | (value << 8)
            elif lo == 5: self._irq_latch = (self._irq_latch & 0xFF00) | value
        elif r == 0xB:
            idx = lo & 7
            self._chr[idx] = value; self._update()

    def scanline_tick(self):
        if self._irq_enabled:
            self._irq_counter -= 114  # approx cycles per scanline
            if self._irq_counter <= 0:
                self._irq_counter = 0
                self.irq_pending = True
                self._irq_enabled = False

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper70(Mapper):
    """Bandai - 16KB PRG + 8KB CHR."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._bank0 = ((value >> 4) % self.cart.prg_banks) * 0x4000
            self._set_chr_8k(value & 0x0F)

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0+0x2000, b1, b1+0x2000


class Mapper73(Mapper):
    """VRC3 - 16KB PRG + IRQ timer."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_enabled = False
        self._irq_mode = 0

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        r = (addr >> 12) & 0xF
        if r == 0x8: self._irq_latch = (self._irq_latch & 0xFFF0) | (value & 0x0F)
        elif r == 0x9: self._irq_latch = (self._irq_latch & 0xFF0F) | ((value & 0x0F) << 4)
        elif r == 0xA: self._irq_latch = (self._irq_latch & 0xF0FF) | ((value & 0x0F) << 8)
        elif r == 0xB: self._irq_latch = (self._irq_latch & 0x0FFF) | ((value & 0x0F) << 12)
        elif r == 0xC:
            self._irq_enabled = bool(value & 0x02)
            self._irq_mode = value & 0x04
            if self._irq_enabled:
                self._irq_counter = self._irq_latch
            self.irq_pending = False
        elif r == 0xD:
            self.irq_pending = False
            self._irq_enabled = bool(value & 0x01) if hasattr(self, '_irq_ack') else False
        elif r == 0xF:
            self._bank0 = (value % self.cart.prg_banks) * 0x4000

    def scanline_tick(self):
        if not self._irq_enabled: return
        self._irq_counter += 114
        if self._irq_counter >= 0xFFFF:
            self._irq_counter = self._irq_latch
            self.irq_pending = True

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0+0x2000, b1, b1+0x2000


class Mapper80(Mapper):
    """Taito X1-005."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if 0x7EF0 <= addr <= 0x7EFF:
            r = addr & 0x0F
            if r <= 1:
                self._chr[r*2] = value & 0xFE
                self._chr[r*2+1] = value | 1
                self._update()
            elif r <= 5:
                self._chr[r + 2] = value
                self._update()
            elif r == 6: self._prg[0] = value; self._update()
            elif r == 7: self._prg[1] = value; self._update()
            elif r == 8: self._prg[2] = value; self._update()

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper85(Mapper):
    """VRC7."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_enabled = False
        self._irq_mode = 0
        self._irq_prescaler = 0
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000:
            super().cpu_write(addr, value)
            return
        a = addr & 0xF038
        if a == 0x8000: self._prg[0] = value & 0x3F; self._update()
        elif a == 0x8008 or a == 0x8010: self._prg[1] = value & 0x3F; self._update()
        elif a == 0x9000 or a == 0x9008: self._prg[2] = value & 0x3F; self._update()
        elif 0xA000 <= a <= 0xD010:
            idx = ((a - 0xA000) >> 11) & 0x07
            if a & 0x08 or a & 0x10: idx += 1
            if idx < 8:
                self._chr[idx] = value; self._update()
        elif a == 0xE000:
            self._irq_latch = value
        elif a == 0xE008 or a == 0xE010:
            self._irq_enabled = bool(value & 0x02)
            self._irq_mode = value & 0x04
            if self._irq_enabled:
                self._irq_counter = self._irq_latch
                self._irq_prescaler = 0
            self.irq_pending = False
        elif a == 0xF000:
            self.irq_pending = False

    def scanline_tick(self):
        if not self._irq_enabled: return
        if self._irq_mode:  # cycle mode
            self._irq_prescaler += 114
            while self._irq_prescaler >= 341:
                self._irq_prescaler -= 341
                if self._irq_counter == 0xFF:
                    self._irq_counter = self._irq_latch
                    self.irq_pending = True
                else:
                    self._irq_counter += 1
        else:
            if self._irq_counter == 0xFF:
                self._irq_counter = self._irq_latch
                self.irq_pending = True
            else:
                self._irq_counter += 1

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper88(Mapper):
    """Namco 108 variant."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._cmd = 0
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            if not (addr & 1):
                self._cmd = value & 0x07
            else:
                c = self._cmd
                if c == 0: self._chr[0] = value & 0xFE; self._chr[1] = value | 1
                elif c == 1: self._chr[2] = value & 0xFE; self._chr[3] = value | 1
                elif c == 2: self._chr[4] = value + 0x40
                elif c == 3: self._chr[5] = value + 0x40
                elif c == 4: self._chr[6] = value + 0x40
                elif c == 5: self._chr[7] = value + 0x40
                elif c == 6: self._prg[0] = value
                elif c == 7: self._prg[1] = value
                self._update()

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper112(Mapper):
    """NTDEC/Asder - MMC3-like subset."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._cmd = 0
        self._mirror_v = True
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            r = addr & 0xE001
            if r == 0x8000: self._cmd = value & 0x07
            elif r == 0xA000:
                c = self._cmd
                if c == 0: self._chr[0] = value & 0xFE; self._chr[1] = value | 1
                elif c == 1: self._chr[2] = value & 0xFE; self._chr[3] = value | 1
                elif c == 2: self._chr[4] = value
                elif c == 3: self._chr[5] = value
                elif c == 4: self._chr[6] = value
                elif c == 5: self._chr[7] = value
                elif c == 6: self._prg[0] = value
                elif c == 7: self._prg[1] = value
                self._update()
            elif r == 0xE000:
                self._mirror_v = bool(value & 1)

    def mirror_mode(self):
        return 1 if self._mirror_v else 0

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper113(Mapper):
    """NINA-03/06 - write $4100."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if 0x4100 <= addr < 0x6000:
            self._prg_offsets = self._set_prg_32k((value >> 3) & 0x07)
            self._set_chr_8k((value & 0x07) | ((value >> 3) & 0x08))

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper242(Mapper):
    """32KB PRG + mirror."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)
        self._mirror_v = True

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._prg_offsets = self._set_prg_32k((addr >> 3) & 0x0F)
            self._mirror_v = bool(addr & 0x02)

    def mirror_mode(self):
        return 1 if self._mirror_v else 0

    def get_prg_banks(self):
        return self._prg_offsets


# ============================================================
# Task 3: MMC3 Variants
# ============================================================

class Mapper74(Mapper4):
    """MMC3 + CHR RAM at banks 0x08/0x09."""
    def __init__(self, cartridge):
        self._chr_ram = bytearray(0x2000)
        super().__init__(cartridge)

    def ppu_read(self, addr):
        if addr < 0x2000:
            bank = addr >> 10
            off = self.chr_offsets[bank]
            # Banks 0x08/0x09 (offsets 0x2000-0x27FF) use CHR RAM
            if 0x2000 <= off < 0x2800:
                return self._chr_ram[(off - 0x2000) + (addr & 0x3FF)]
            return self.cart.chr_rom[off + (addr & 0x3FF)]
        return 0

    def ppu_write(self, addr, value):
        if addr < 0x2000:
            bank = addr >> 10
            off = self.chr_offsets[bank]
            if 0x2000 <= off < 0x2800:
                self._chr_ram[(off - 0x2000) + (addr & 0x3FF)] = value


class Mapper115(Mapper4):
    """MMC3 + extra PRG/CHR at $6000/$6001."""
    def __init__(self, cartridge):
        self._ext_prg = 0
        self._ext_chr = 0
        super().__init__(cartridge)

    def _update_banks(self):
        super()._update_banks()
        if self._ext_prg & 0x80:
            bank = (self._ext_prg & 0x0F)
            n = len(self.cart.prg_rom)
            base = (bank * 0x8000) % n
            self._prg_offsets = (base, base+0x2000, base+0x4000, base+0x6000)
        sz = self._chr_size
        if sz and self._ext_chr:
            off = self._ext_chr * 0x2000
            for i in range(8):
                self.chr_offsets[i] = (self.chr_offsets[i] + off) % sz

    def cpu_write(self, addr, value):
        if 0x6000 <= addr < 0x8000:
            if addr == 0x6000:
                self._ext_prg = value
                self._update_banks()
            elif addr == 0x6001:
                self._ext_chr = value
                self._update_banks()
            return
        super().cpu_write(addr, value)


class Mapper116(Mapper):
    """Composite VRC2/MMC3/MMC1 mode switcher."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        self._mode = 0
        self._mmc3 = Mapper4(cartridge)
        self._mmc1 = Mapper1(cartridge)
        self._vrc_chr = [0] * 8
        self._vrc_prg = [0, (cartridge.prg_banks * 2 - 1)]
        self._active = self._mmc3
        self._update_vrc()

    def _update_vrc(self):
        n = self.cart.prg_banks * 2
        p0 = self._vrc_prg[0] % n
        last = n - 1
        self._vrc_prg_offsets = (p0*0x2000, (n-2)*0x2000, (n-1)*0x2000-0x2000, last*0x2000)
        # actually simplified: just map first and last
        p = self._vrc_prg[0] % n
        self._vrc_prg_offsets = (p*0x2000, (p+1)%n*0x2000, (n-2)*0x2000, last*0x2000)
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._vrc_chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if 0x4100 <= addr <= 0x4103:
            self._mode = (value >> 1) & 3
            if self._mode == 1: self._active = self._mmc3
            return
        if self._mode == 0:
            # VRC2 mode
            if 0x8000 <= addr < 0x9000:
                self._vrc_prg[0] = value; self._update_vrc()
            elif 0xB000 <= addr <= 0xE003:
                idx = ((addr - 0xB000) >> 11) * 2 + ((addr & 1))
                if idx < 8:
                    if addr & 2:
                        self._vrc_chr[idx] = (self._vrc_chr[idx] & 0x0F) | ((value & 0x0F) << 4)
                    else:
                        self._vrc_chr[idx] = (self._vrc_chr[idx] & 0xF0) | (value & 0x0F)
                    self._update_vrc()
        elif self._mode == 1:
            self._mmc3.cpu_write(addr, value)
            self.chr_offsets[:] = self._mmc3.chr_offsets
        elif self._mode == 2:
            self._mmc1.cpu_write(addr, value)
            self.chr_offsets[:] = self._mmc1.chr_offsets

    def get_prg_banks(self):
        if self._mode == 0: return self._vrc_prg_offsets
        if self._mode == 1: return self._mmc3.get_prg_banks()
        return self._mmc1.get_prg_banks()

    def scanline_tick(self):
        if self._mode == 1: self._mmc3.scanline_tick(); self.irq_pending = self._mmc3.irq_pending


class Mapper117(Mapper):
    """Different register layout + IRQ."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_enabled = False
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        r = addr & 0xFFFF
        if 0x8000 <= r <= 0x8003:
            self._prg[r & 3] = value; self._update()
        elif 0xA000 <= r <= 0xA007:
            self._chr[r & 7] = value; self._update()
        elif r == 0xC001: self._irq_latch = value
        elif r == 0xC002: self.irq_pending = False
        elif r == 0xC003: self._irq_counter = self._irq_latch; self._irq_enabled = True
        elif r == 0xE000: self._irq_enabled = False; self.irq_pending = False

    def scanline_tick(self):
        if not self._irq_enabled: return
        if self._irq_counter > 0:
            self._irq_counter -= 1
            if self._irq_counter == 0:
                self.irq_pending = True

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper165(Mapper4):
    """MMC3 + CHR latch (like MMC2)."""
    def __init__(self, cartridge):
        self._chr_ram = bytearray(0x1000)
        self._latch = [0xFD, 0xFE]
        super().__init__(cartridge)

    def ppu_read(self, addr):
        val = super().ppu_read(addr)
        if addr < 0x2000:
            half = (addr >> 12) & 1
            tile = (addr >> 4) & 0xFF
            if tile == 0xFD or tile == 0xFE:
                if self._latch[half] != tile:
                    self._latch[half] = tile
                    self._update_banks()
        return val

    def ppu_write(self, addr, value):
        if addr < 0x1000:
            self._chr_ram[addr] = value


class Mapper187(Mapper4):
    """MMC3 + security register."""
    def __init__(self, cartridge):
        self._ext_reg = 0
        super().__init__(cartridge)

    def cpu_read(self, addr):
        if 0x5000 <= addr < 0x6000:
            return (self._ext_reg & 0x03) | 0x40  # Security response
        return super().cpu_read(addr)

    def cpu_write(self, addr, value):
        if 0x5000 <= addr < 0x6000:
            self._ext_reg = value
            return
        super().cpu_write(addr, value)


class Mapper189(Mapper4):
    """MMC3 variant - PRG from $4120."""
    def __init__(self, cartridge):
        self._ext_prg = 0
        super().__init__(cartridge)

    def _update_banks(self):
        super()._update_banks()
        if self._ext_prg:
            bank = (self._ext_prg & 0x0F) | (self._ext_prg >> 4)
            n = len(self.cart.prg_rom)
            base = (bank * 0x8000) % n
            self._prg_offsets = (base, base+0x2000, base+0x4000, base+0x6000)

    def cpu_write(self, addr, value):
        if 0x4120 <= addr < 0x6000:
            self._ext_prg = value
            self._update_banks()
            return
        super().cpu_write(addr, value)


class Mapper245(Mapper4):
    """MMC3 + PRG bit from CHR reg 0."""
    def _update_banks(self):
        super()._update_banks()
        # Use bit 1 of CHR reg 0 as high PRG bit
        if self._regs[0] & 0x02:
            n = len(self.cart.prg_rom)
            off = 0x40000  # 256KB offset
            self._prg_offsets = tuple((p + off) % n for p in self._prg_offsets)


# ============================================================
# Task 4: Chinese/Pirate Mappers
# ============================================================

class Mapper91(Mapper):
    """Simple: $6000-$6003=CHR, $7000-$7001=PRG."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if 0x6000 <= addr < 0x7000:
            r = addr & 3
            base = r * 2
            self._chr[base] = (value * 2) & 0xFF
            self._chr[base + 1] = (value * 2 + 1) & 0xFF
            self._update()
        elif 0x7000 <= addr < 0x8000:
            r = addr & 1
            self._prg[r] = value
            self._update()

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper162(Mapper):
    """Nanjing - registers at $5000-$5300."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._regs = [0, 0, 0, 0]
        self._prg_offsets = self._set_prg_32k(0)

    def _update(self):
        r = self._regs
        bank = ((r[0] & 0xF0) >> 4) | ((r[3] & 0x04) << 2)
        self._prg_offsets = self._set_prg_32k(bank)

    def cpu_write(self, addr, value):
        if addr == 0x5000: self._regs[0] = value; self._update()
        elif addr == 0x5100: self._regs[1] = value; self._update()
        elif addr == 0x5200: self._regs[2] = value; self._update()
        elif addr == 0x5300: self._regs[3] = value; self._update()

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper163(Mapper):
    """Nanjing - serial protocol, 32KB PRG + auto CHR."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._regs = [0, 0, 0, 0, 0]
        self._strobe = 0
        self._trigger = 0
        self._prg_offsets = self._set_prg_32k(0)
        self._chr_swap = False

    def _update(self):
        r = self._regs
        bank = r[0] | (r[2] << 4)
        self._prg_offsets = self._set_prg_32k(bank)

    def cpu_read(self, addr):
        if 0x5000 <= addr < 0x6000:
            if addr == 0x5100:
                return self._regs[4]
            if addr == 0x5500:
                return self._trigger if self._strobe else 0
            return 4
        return super().cpu_read(addr)

    def cpu_write(self, addr, value):
        if addr == 0x5000:
            self._regs[0] = value
            self._update()
        elif addr == 0x5100:
            if value == 6: self._regs[4] = 0
            self._regs[1] = value
            self._update()
        elif addr == 0x5200:
            self._regs[2] = value
            self._update()
        elif addr == 0x5300:
            self._regs[3] = value
        elif 0x6000 <= addr < 0x8000:
            super().cpu_write(addr, value)

    def scanline_tick(self):
        # Auto CHR bank swap at scanline 128 (approximation)
        pass

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper164(Mapper):
    """Nanjing variant."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._reg5000 = 0
        self._regD000 = 0
        self._prg_offsets = self._calc()

    def _calc(self):
        bank = self._reg5000 | (self._regD000 << 4)
        return self._set_prg_32k(bank)

    def cpu_write(self, addr, value):
        if addr == 0x5000 or addr == 0xD000:
            if addr == 0x5000: self._reg5000 = value & 0x0F
            else: self._regD000 = (value >> 4) & 0x0F
            self._prg_offsets = self._calc()

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper176(Mapper4):
    """MMC3 + extra register for extended PRG."""
    def __init__(self, cartridge):
        self._ext_prg = 0
        super().__init__(cartridge)

    def _update_banks(self):
        super()._update_banks()
        if self._ext_prg & 0x20:
            bank = self._ext_prg & 0x1F
            n = len(self.cart.prg_rom)
            base = (bank * 0x8000) % n
            self._prg_offsets = (base, base+0x2000, base+0x4000, base+0x6000)

    def cpu_write(self, addr, value):
        if addr == 0x5FF1:
            self._ext_prg = value
            self._update_banks()
            return
        if addr == 0x5FF2:
            self._set_chr_8k(value)
            return
        super().cpu_write(addr, value)


class Mapper178(Mapper):
    """Simple PRG 32KB via $4800-$4803."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._regs = [0, 0, 0, 0]
        self._prg_offsets = self._set_prg_32k(0)
        self._mirror_m = 0

    def _update(self):
        bank = (self._regs[1] << 1) | ((self._regs[2] >> 1) & 1)
        self._prg_offsets = self._set_prg_32k(bank)
        self._mirror_m = 1 if (self._regs[0] & 1) else 0

    def cpu_write(self, addr, value):
        if 0x4800 <= addr <= 0x4803:
            self._regs[addr - 0x4800] = value
            self._update()

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper243(Mapper):
    """CHR + mirror via $4100 latch."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._addr_latch = 0
        self._chr_regs = [0, 0, 0]
        self._prg = Mapper0.get_prg_banks(self)
        self._mirror_m = 0

    def cpu_write(self, addr, value):
        if addr == 0x4100:
            self._addr_latch = value & 7
        elif addr == 0x4101:
            r = self._addr_latch
            if r == 0: self._mirror_m = 1 if (value & 1) else 0
            elif r == 2: self._chr_regs[0] = value & 1
            elif r == 4: self._chr_regs[1] = value & 1
            elif r == 5: self._prg = self._set_prg_32k(value & 7)
            elif r == 6: self._chr_regs[2] = value & 3
            elif r == 7:
                bank = (self._chr_regs[2] << 2) | (self._chr_regs[1] << 1) | self._chr_regs[0]
                self._set_chr_8k(bank)

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg


class Mapper244(Mapper):
    """Simple PRG via address lookup."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if 0x8065 <= addr <= 0x80A4:
            idx = addr - 0x8065
            self._prg_offsets = self._set_prg_32k(idx & 0x03)
        elif 0x80A5 <= addr <= 0x80E4:
            idx = addr - 0x80A5
            self._set_chr_8k(idx & 0x07)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper246(Mapper):
    """Registers at $6000-$6007."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 4  # 2KB banks
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(4):
                base = self._chr[i] * 0x800 % sz
                self.chr_offsets[i * 2] = base
                self.chr_offsets[i * 2 + 1] = (base + 0x400) % sz

    def cpu_write(self, addr, value):
        if 0x6000 <= addr <= 0x6007:
            r = addr & 7
            if r < 4: self._prg[r] = value
            else: self._chr[r - 4] = value
            self._update()

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper249(Mapper4):
    """MMC3 with XOR scramble."""
    def __init__(self, cartridge):
        self._scramble = False
        super().__init__(cartridge)

    def _update_banks(self):
        super()._update_banks()
        if self._scramble:
            n = len(self.cart.prg_rom)
            self._prg_offsets = tuple((p ^ 0x2000) % n for p in self._prg_offsets)

    def cpu_write(self, addr, value):
        if addr == 0x5000:
            self._scramble = (value == 0x02)
            self._update_banks()
            return
        super().cpu_write(addr, value)


class Mapper253(Mapper):
    """VRC4 variant with CHR RAM."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._chr_ram = bytearray(0x2000)
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_enabled = False
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000:
            super().cpu_write(addr, value)
            return
        a = addr & 0xF00C
        if a == 0x8000 or a == 0x8004 or a == 0x8008 or a == 0x800C:
            self._prg[0] = value; self._update()
        elif a == 0xA000 or a == 0xA004 or a == 0xA008 or a == 0xA00C:
            self._prg[1] = value; self._update()
        elif a == 0x9000 or a == 0x9004:
            m = value & 3
            if m == 0: self._mirror_m = 1
            elif m == 1: self._mirror_m = 0
            else: self._mirror_m = 2
        elif 0xB000 <= addr < 0xF000:
            idx = ((addr - 0xB000) >> 11) * 2 + ((addr >> 2) & 1)
            if idx < 8:
                if addr & 0x0004:
                    self._chr[idx] = (self._chr[idx] & 0x0F) | ((value & 0x0F) << 4)
                else:
                    self._chr[idx] = (self._chr[idx] & 0xF0) | (value & 0x0F)
                self._update()
        elif a == 0xF000:
            self._irq_latch = (self._irq_latch & 0xF0) | (value & 0x0F)
        elif a == 0xF004:
            self._irq_latch = (self._irq_latch & 0x0F) | ((value & 0x0F) << 4)
        elif a == 0xF008:
            self._irq_enabled = bool(value & 0x02)
            if self._irq_enabled:
                self._irq_counter = self._irq_latch
            self.irq_pending = False
        elif a == 0xF00C:
            self.irq_pending = False

    def ppu_read(self, addr):
        if addr < 0x2000:
            bank = addr >> 10
            b = self._chr[bank]
            if b >= 0x04 and b <= 0x07:  # Use CHR RAM for these banks
                return self._chr_ram[(b - 0x04) * 0x400 + (addr & 0x3FF)]
        return super().ppu_read(addr)

    def ppu_write(self, addr, value):
        if addr < 0x2000:
            bank = addr >> 10
            b = self._chr[bank]
            if b >= 0x04 and b <= 0x07:
                self._chr_ram[(b - 0x04) * 0x400 + (addr & 0x3FF)] = value

    def scanline_tick(self):
        if not self._irq_enabled: return
        self._irq_counter += 1
        if self._irq_counter >= 0xFF:
            self._irq_counter = self._irq_latch
            self.irq_pending = True

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


# ============================================================
# Task 5: Complex Mappers
# ============================================================

class Mapper64(Mapper):
    """RAMBO-1 (Tengen)."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._regs = [0] * 16
        self._cmd = 0
        self._prg_mode = 0
        self._chr_mode = 0
        self._mirror_reg = 0
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_reload = False
        self._irq_enabled = False
        self._irq_mode = 0
        self._update()

    def _update(self):
        n = self._np
        r = self._regs
        last = n - 1
        if self._prg_mode == 0:
            self._prg_offsets = (r[6]%n*0x2000, r[7]%n*0x2000, (n-2)*0x2000, last*0x2000)
        else:
            self._prg_offsets = (r[15]%n*0x2000, r[6]%n*0x2000, r[7]%n*0x2000, last*0x2000)
        sz = len(self.cart.chr_rom)
        if sz == 0: return
        if self._chr_mode == 0:
            c0 = (r[0]&0xFE)*0x400%sz; c1 = (r[1]&0xFE)*0x400%sz
            self.chr_offsets[0]=c0; self.chr_offsets[1]=(c0+0x400)%sz
            self.chr_offsets[2]=c1; self.chr_offsets[3]=(c1+0x400)%sz
            for i in range(4): self.chr_offsets[4+i]=r[2+i]*0x400%sz
        else:
            for i in range(4): self.chr_offsets[i]=r[2+i]*0x400%sz
            c0 = (r[0]&0xFE)*0x400%sz; c1 = (r[1]&0xFE)*0x400%sz
            self.chr_offsets[4]=c0; self.chr_offsets[5]=(c0+0x400)%sz
            self.chr_offsets[6]=c1; self.chr_offsets[7]=(c1+0x400)%sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        even = not (addr & 1)
        if addr < 0xA000:
            if even:
                self._cmd = value & 0x0F
                self._prg_mode = (value >> 6) & 1
                self._chr_mode = (value >> 7) & 1
                self._update()
            else:
                self._regs[self._cmd] = value
                self._update()
        elif addr < 0xC000:
            if even: self._mirror_reg = value & 1
        elif addr < 0xE000:
            if even: self._irq_latch = value
            else: self._irq_reload = True; self._irq_mode = value & 1
        else:
            if even: self._irq_enabled = False; self.irq_pending = False
            else: self._irq_enabled = True

    def mirror_mode(self):
        return 1 - self._mirror_reg

    def scanline_tick(self):
        if self._irq_counter == 0 or self._irq_reload:
            self._irq_counter = self._irq_latch
            self._irq_reload = False
        else:
            self._irq_counter -= 1
        if self._irq_counter == 0 and self._irq_enabled:
            self.irq_pending = True

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper67(Mapper):
    """Sunsoft 3."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000
        self._chr = [0] * 4
        self._irq_enabled = False
        self._irq_counter = 0
        self._irq_toggle = False
        self._update_chr()

    def _update_chr(self):
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(4):
                base = self._chr[i] * 0x800 % sz
                self.chr_offsets[i*2] = base
                self.chr_offsets[i*2+1] = (base + 0x400) % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        r = (addr >> 12) & 0xF
        if r == 0x8: self._chr[0] = value; self._update_chr()
        elif r == 0x9: self._chr[1] = value; self._update_chr()
        elif r == 0xA: self._chr[2] = value; self._update_chr()
        elif r == 0xB: self._chr[3] = value; self._update_chr()
        elif r == 0xC:
            if self._irq_toggle:
                self._irq_counter = (self._irq_counter & 0xFF00) | value
            else:
                self._irq_counter = (self._irq_counter & 0x00FF) | (value << 8)
            self._irq_toggle = not self._irq_toggle
        elif r == 0xD:
            self._irq_toggle = False
            self._irq_enabled = bool(value & 0x10)
            self.irq_pending = False
        elif r == 0xF:
            self._bank0 = (value % self.cart.prg_banks) * 0x4000

    def scanline_tick(self):
        if self._irq_enabled:
            self._irq_counter -= 114
            if self._irq_counter <= 0:
                self._irq_counter = 0
                self.irq_pending = True
                self._irq_enabled = False

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0+0x2000, b1, b1+0x2000


class Mapper69(Mapper):
    """Sunsoft FME-7."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        n = cartridge.prg_banks * 2
        self._np = n
        self._cmd = 0
        self._prg = [0, 0, 0, n - 1]
        self._chr = [0] * 8
        self._prg_ram_enabled = False
        self._prg_ram_bank = 0
        self._irq_enabled = False
        self._irq_counter_enabled = False
        self._irq_counter = 0
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_read(self, addr):
        if 0x6000 <= addr < 0x8000 and self._prg_ram_enabled:
            return self.prg_ram[addr - 0x6000]
        return super().cpu_read(addr)

    def cpu_write(self, addr, value):
        if addr == 0x8000:
            self._cmd = value & 0x0F
        elif addr == 0xA000:
            c = self._cmd
            if c <= 7:
                self._chr[c] = value; self._update()
            elif c == 8:
                self._prg_ram_enabled = bool(value & 0x80)
                if not (value & 0x40):  # ROM mode
                    self._prg[0] = value & 0x3F
                    self._update()
            elif c == 9: self._prg[1] = value & 0x3F; self._update()
            elif c == 10: self._prg[2] = value & 0x3F; self._update()
            elif c == 11: self._prg[3] = value & 0x3F; self._update()
            elif c == 12:
                m = value & 3
                if m == 0: self._mirror_m = 1
                elif m == 1: self._mirror_m = 0
                else: self._mirror_m = 2
            elif c == 13:
                self._irq_enabled = bool(value & 0x01)
                self._irq_counter_enabled = bool(value & 0x80)
                self.irq_pending = False
            elif c == 14:
                self._irq_counter = (self._irq_counter & 0xFF00) | value
            elif c == 15:
                self._irq_counter = (self._irq_counter & 0x00FF) | (value << 8)
        elif 0x6000 <= addr < 0x8000 and self._prg_ram_enabled:
            self.prg_ram[addr - 0x6000] = value

    def scanline_tick(self):
        if self._irq_counter_enabled:
            self._irq_counter -= 114
            if self._irq_counter <= 0:
                self._irq_counter = 0
                if self._irq_enabled:
                    self.irq_pending = True

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper83(Mapper):
    """Cony/Yoko."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        n = cartridge.prg_banks * 2
        self._np = n
        self._regs = [0] * 16
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._mode = 0
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000:
            super().cpu_write(addr, value)
            return
        if addr == 0x8000:
            self._mode = value
            bank = (value & 0x3F)
            self._prg[0] = bank * 2
            self._prg[1] = bank * 2 + 1
            self._update()
        elif 0x8100 <= addr <= 0x8103:
            r = addr & 3
            if r == 0: pass  # bank mode
            elif r == 1:
                m = value & 3
                if m == 0: self._mirror_m = 1
                elif m == 1: self._mirror_m = 0
                else: self._mirror_m = 2
            elif r == 2: self._prg[0] = value; self._update()
            elif r == 3: self._prg[1] = value; self._update()
        elif 0x8300 <= addr <= 0x8307:
            self._chr[addr & 7] = value | ((self._mode & 0x30) << 4)
            self._update()

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper90(Mapper):
    """J.Y. Company - multi-mode PRG/CHR + IRQ."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg_regs = [0, 0, 0, n - 1]
        self._chr_regs = [0] * 8
        self._prg_mode = 0
        self._chr_mode = 0
        self._mirror_m = self.cart.mirror_mode
        self._irq_enabled = False
        self._irq_counter = 0
        self._irq_latch = 0
        self._irq_prescaler = 0
        self._irq_mode = 0
        self._mul_a = 0
        self._mul_b = 0
        self._update()

    def _update(self):
        n = self._np
        r = self._prg_regs
        last = n - 1
        pm = self._prg_mode & 3
        if pm == 0:  # 32KB
            b = (r[3] & 0x3F) * 4
            self._prg_offsets = tuple((b+i) % n * 0x2000 for i in range(4))
        elif pm == 1:  # 16KB + 16KB
            b0 = (r[1] & 0x3F) * 2
            self._prg_offsets = (b0%n*0x2000, (b0+1)%n*0x2000, (n-2)*0x2000, last*0x2000)
        elif pm == 2:  # 8+8+16
            self._prg_offsets = (r[0]%n*0x2000, r[1]%n*0x2000, (n-2)*0x2000, last*0x2000)
        else:  # 4x8KB
            self._prg_offsets = tuple(r[i]%n*0x2000 for i in range(4))

        sz = len(self.cart.chr_rom)
        if sz == 0: return
        cm = self._chr_mode & 3
        cr = self._chr_regs
        if cm == 0:  # 8KB
            base = cr[0] * 0x2000 % sz
            for i in range(8): self.chr_offsets[i] = (base + i*0x400) % sz
        elif cm == 1:  # 4KB + 4KB
            for half in range(2):
                base = cr[half*4] * 0x1000 % sz
                for i in range(4): self.chr_offsets[half*4+i] = (base+i*0x400) % sz
        elif cm == 2:  # 2KB x4
            for q in range(4):
                base = cr[q*2] * 0x800 % sz
                self.chr_offsets[q*2] = base
                self.chr_offsets[q*2+1] = (base+0x400) % sz
        else:  # 1KB x8
            for i in range(8): self.chr_offsets[i] = cr[i] * 0x400 % sz

    def cpu_read(self, addr):
        if addr == 0x5800: return (self._mul_a * self._mul_b) & 0xFF
        if addr == 0x5801: return ((self._mul_a * self._mul_b) >> 8) & 0xFF
        return super().cpu_read(addr)

    def cpu_write(self, addr, value):
        if addr == 0x5800: self._mul_a = value; return
        if addr == 0x5801: self._mul_b = value; return
        if addr < 0x8000: return
        r = (addr >> 12) & 0xF
        lo = addr & 3
        if r == 0x8:
            self._prg_regs[lo] = value; self._update()
        elif r == 0x9:
            self._chr_regs[lo] = value; self._update()
        elif r == 0xA:
            self._chr_regs[4 + lo] = value; self._update()
        elif r == 0xC:
            if lo == 0: self._irq_enabled = bool(value & 1); self.irq_pending = False
            elif lo == 1: self._irq_mode = value
            elif lo == 2: self._irq_enabled = False; self.irq_pending = False
            elif lo == 3: self._irq_enabled = True
        elif r == 0xD:
            if lo == 0: self._prg_mode = value
            elif lo == 1: self._chr_mode = value
            elif lo == 3:
                m = value & 3
                if m == 0: self._mirror_m = 1
                elif m == 1: self._mirror_m = 0
                else: self._mirror_m = 2
            self._update()

    def scanline_tick(self):
        if not self._irq_enabled: return
        self._irq_counter += 1
        if self._irq_counter >= 0xFF:
            self._irq_counter = 0
            self.irq_pending = True

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


# Mapper 130 - stub (rare, minimal documentation)
class Mapper130(Mapper0):
    pass


# ============================================================
# Additional Mappers (15, 16, 17, 18, 19, 21-25, 33, 34, 41, 45, 48)
# ============================================================

class Mapper15(Mapper):
    """100-in-1 Contra Function 16."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._base = 0
        self._mode = 0
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            n = len(self.cart.prg_rom)
            base = (value & 0x3F) * 2
            mode = (addr & 3)
            total = n // 0x2000
            if mode == 0:  # 32KB
                b = base
                self._prg_offsets = tuple((b + i) % total * 0x2000 for i in range(4))
            elif mode == 1:  # 128KB fixed last
                self._prg_offsets = (base % total * 0x2000, (base+1) % total * 0x2000, (total-2) * 0x2000, (total-1) * 0x2000)
            elif mode == 2:  # 16KB x 2 same
                b0 = base % total
                self._prg_offsets = (b0 * 0x2000, (b0+1) % total * 0x2000, b0 * 0x2000, (b0+1) % total * 0x2000)
            else:  # 16KB switch + fixed last
                self._prg_offsets = (base % total * 0x2000, (base+1) % total * 0x2000, (total-2) * 0x2000, (total-1) * 0x2000)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper16(Mapper):
    """Bandai FCG."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._bank0 = 0
        self._last = (cartridge.prg_banks - 1) * 0x4000
        self._chr = [0] * 8
        self._irq_enabled = False
        self._irq_counter = 0
        self._irq_latch = 0
        self._mirror_m = self.cart.mirror_mode
        self._update_chr()

    def _update_chr(self):
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x6000: return
        r = addr & 0x000F
        if r <= 7:
            self._chr[r] = value; self._update_chr()
        elif r == 8:
            self._bank0 = (value % self.cart.prg_banks) * 0x4000
        elif r == 9:
            m = value & 3
            if m == 0: self._mirror_m = 1
            elif m == 1: self._mirror_m = 0
            elif m == 2: self._mirror_m = 2
            else: self._mirror_m = 3
        elif r == 0xA:
            self._irq_enabled = bool(value & 1)
            self.irq_pending = False
        elif r == 0xB:
            self._irq_latch = (self._irq_latch & 0xFF00) | value
            self._irq_counter = self._irq_latch
        elif r == 0xC:
            self._irq_latch = (self._irq_latch & 0x00FF) | (value << 8)
            self._irq_counter = self._irq_latch

    def scanline_tick(self):
        if self._irq_enabled:
            self._irq_counter -= 114
            if self._irq_counter <= 0:
                self._irq_counter = 0
                self.irq_pending = True
                self._irq_enabled = False

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        b0, b1 = self._bank0, self._last
        return b0, b0 + 0x2000, b1, b1 + 0x2000


class Mapper17(Mapper):
    """FFE F8xxx - regs at $42xx/$43xx."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._irq_enabled = False
        self._irq_counter = 0
        self._irq_latch = 0
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr == 0x4501:
            self._irq_enabled = False; self.irq_pending = False
        elif addr == 0x4502:
            self._irq_latch = (self._irq_latch & 0xFF00) | value
        elif addr == 0x4503:
            self._irq_latch = (self._irq_latch & 0x00FF) | (value << 8)
            self._irq_counter = self._irq_latch
            self._irq_enabled = True
        elif 0x4504 <= addr <= 0x4507:
            self._prg[addr - 0x4504] = value; self._update()
        elif 0x4510 <= addr <= 0x4517:
            self._chr[addr - 0x4510] = value; self._update()

    def scanline_tick(self):
        if self._irq_enabled:
            self._irq_counter += 114
            if self._irq_counter >= 0xFFFF:
                self._irq_counter = 0
                self.irq_pending = True
                self._irq_enabled = False

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper18(Mapper):
    """Jaleco SS88006."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._irq_enabled = False
        self._irq_counter = 0
        self._irq_latch = 0
        self._irq_mask = 0xFFFF
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        r = addr & 0xF003
        v4 = value & 0x0F
        if r == 0x8000: self._prg[0] = (self._prg[0] & 0xF0) | v4
        elif r == 0x8001: self._prg[0] = (self._prg[0] & 0x0F) | (v4 << 4)
        elif r == 0x8002: self._prg[1] = (self._prg[1] & 0xF0) | v4
        elif r == 0x8003: self._prg[1] = (self._prg[1] & 0x0F) | (v4 << 4)
        elif r == 0x9000: self._prg[2] = (self._prg[2] & 0xF0) | v4
        elif r == 0x9001: self._prg[2] = (self._prg[2] & 0x0F) | (v4 << 4)
        elif 0xA000 <= r <= 0xD003:
            idx = ((r - 0xA000) >> 11) * 2 + ((r & 2) >> 1)
            if idx < 8:
                if r & 1:
                    self._chr[idx] = (self._chr[idx] & 0x0F) | (v4 << 4)
                else:
                    self._chr[idx] = (self._chr[idx] & 0xF0) | v4
        elif r == 0xE000: self._irq_latch = (self._irq_latch & 0xFFF0) | v4
        elif r == 0xE001: self._irq_latch = (self._irq_latch & 0xFF0F) | (v4 << 4)
        elif r == 0xE002: self._irq_latch = (self._irq_latch & 0xF0FF) | (v4 << 8)
        elif r == 0xE003: self._irq_latch = (self._irq_latch & 0x0FFF) | (v4 << 12)
        elif r == 0xF000:
            self._irq_counter = self._irq_latch; self.irq_pending = False
        elif r == 0xF001:
            self._irq_enabled = bool(value & 1)
            if value & 8: self._irq_mask = 0x000F
            elif value & 4: self._irq_mask = 0x00FF
            elif value & 2: self._irq_mask = 0x0FFF
            else: self._irq_mask = 0xFFFF
            self.irq_pending = False
        elif r == 0xF002:
            m = value & 3
            if m == 0: self._mirror_m = 0
            elif m == 1: self._mirror_m = 1
            else: self._mirror_m = 2
        self._update()

    def scanline_tick(self):
        if self._irq_enabled:
            c = self._irq_counter & self._irq_mask
            if c == 0:
                self.irq_pending = True
                self._irq_enabled = False
            else:
                self._irq_counter = (self._irq_counter & ~self._irq_mask) | ((c - 1) & self._irq_mask)

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper19(Mapper):
    """Namco 163."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._irq_enabled = False
        self._irq_counter = 0
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_read(self, addr):
        if addr == 0x5000:
            lo = self._irq_counter & 0xFF
            return lo
        if addr == 0x5800:
            return (self._irq_counter >> 8) & 0x7F
        return super().cpu_read(addr)

    def cpu_write(self, addr, value):
        if addr == 0x5000:
            self._irq_counter = (self._irq_counter & 0xFF00) | value
            self.irq_pending = False
        elif addr == 0x5800:
            self._irq_counter = (self._irq_counter & 0x00FF) | ((value & 0x7F) << 8)
            self._irq_enabled = bool(value & 0x80)
            self.irq_pending = False
        elif 0x8000 <= addr < 0xA000:
            self._chr[(addr >> 11) & 7] = value; self._update()
        elif 0xE000 <= addr < 0xE800:
            self._prg[0] = value & 0x3F; self._update()
        elif 0xE800 <= addr < 0xF000:
            self._prg[1] = value & 0x3F; self._update()
        elif 0xF000 <= addr < 0xF800:
            self._prg[2] = value & 0x3F; self._update()

    def scanline_tick(self):
        if self._irq_enabled:
            self._irq_counter += 114
            if self._irq_counter >= 0x7FFF:
                self._irq_counter = 0x7FFF
                self.irq_pending = True

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class _VRC_Base(Mapper):
    """Base for VRC2/VRC4 mappers (21, 22, 23, 25)."""
    _A0 = 0  # address line for A0
    _A1 = 0  # address line for A1
    _has_irq = False

    def __init__(self, cartridge):
        super().__init__(cartridge)
        self.has_prg_ram = True
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 8
        self._prg_swap = 0
        self._mirror_m = self.cart.mirror_mode
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_enabled = False
        self._irq_prescaler = 0
        self._irq_mode = 0
        self._update()

    def _update(self):
        n = self._np
        last = n - 1
        if self._prg_swap == 0:
            self._prg_offsets = (self._prg[0]%n*0x2000, self._prg[1]%n*0x2000, (n-2)*0x2000, last*0x2000)
        else:
            self._prg_offsets = ((n-2)*0x2000, self._prg[1]%n*0x2000, self._prg[0]%n*0x2000, last*0x2000)
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def _decode(self, addr):
        a0 = (addr >> self._A0) & 1 if self._A0 else 0
        a1 = (addr >> self._A1) & 1 if self._A1 else 0
        return (addr & 0xF000) | (a1 << 1) | a0

    def cpu_write(self, addr, value):
        if addr < 0x8000:
            super().cpu_write(addr, value)
            return
        a = self._decode(addr)
        if 0x8000 <= a <= 0x8003:
            self._prg[0] = value & 0x1F; self._update()
        elif a == 0x9002 or a == 0x9003:
            self._prg_swap = (value >> 1) & 1; self._update()
        elif a == 0x9000 or a == 0x9001:
            m = value & 3
            if m == 0: self._mirror_m = 1
            elif m == 1: self._mirror_m = 0
            elif m == 2: self._mirror_m = 2
            else: self._mirror_m = 3
        elif 0xA000 <= a <= 0xA003:
            self._prg[1] = value & 0x1F; self._update()
        elif 0xB000 <= a <= 0xE003:
            idx = ((a - 0xB000) >> 11) * 2 + ((a >> 1) & 1)
            if idx < 8:
                if a & 1:
                    self._chr[idx] = (self._chr[idx] & 0x0F) | ((value & 0x0F) << 4)
                else:
                    self._chr[idx] = (self._chr[idx] & 0xF0) | (value & 0x0F)
                self._update()
        elif self._has_irq:
            if a == 0xF000:
                self._irq_latch = (self._irq_latch & 0xF0) | (value & 0x0F)
            elif a == 0xF001:
                self._irq_latch = (self._irq_latch & 0x0F) | ((value & 0x0F) << 4)
            elif a == 0xF002:
                self._irq_enabled = bool(value & 0x02)
                self._irq_mode = value & 0x04
                if self._irq_enabled:
                    self._irq_counter = self._irq_latch
                    self._irq_prescaler = 0
                self.irq_pending = False
            elif a == 0xF003:
                self.irq_pending = False

    def scanline_tick(self):
        if not self._has_irq or not self._irq_enabled:
            return
        if self._irq_mode:  # cycle mode
            self._irq_prescaler += 114
            while self._irq_prescaler >= 341:
                self._irq_prescaler -= 341
                if self._irq_counter == 0xFF:
                    self._irq_counter = self._irq_latch
                    self.irq_pending = True
                else:
                    self._irq_counter += 1
        else:
            if self._irq_counter == 0xFF:
                self._irq_counter = self._irq_latch
                self.irq_pending = True
            else:
                self._irq_counter += 1

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper21(_VRC_Base):
    """VRC4a (A1=bit1, A0=bit6) / VRC4c (A1=bit2, A0=bit6)."""
    _A0 = 1
    _A1 = 2
    _has_irq = True


class Mapper22(_VRC_Base):
    """VRC2a (A0=bit0, A1=bit1), CHR shift right 1."""
    _A0 = 0
    _A1 = 1
    _has_irq = False

    def _update(self):
        n = self._np
        last = n - 1
        self._prg_offsets = (self._prg[0]%n*0x2000, self._prg[1]%n*0x2000, (n-2)*0x2000, last*0x2000)
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = (self._chr[i] >> 1) * 0x400 % sz


class Mapper23(_VRC_Base):
    """VRC2b/VRC4e (A0=bit0, A1=bit1 or A0=bit2, A1=bit3)."""
    _A0 = 0
    _A1 = 1
    _has_irq = True

    def _decode(self, addr):
        # VRC2b/VRC4e: supports both pin configurations
        a0 = (addr & 1) | ((addr >> 2) & 1)
        a1 = ((addr >> 1) & 1) | ((addr >> 3) & 1)
        return (addr & 0xF000) | (a1 << 1) | a0


class Mapper24(Mapper):
    """VRC6a."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg16 = [0, n - 2]
        self._prg8 = n - 1
        self._chr = [0] * 8
        self._irq_latch = 0
        self._irq_counter = 0
        self._irq_enabled = False
        self._irq_prescaler = 0
        self._irq_mode = 0
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        p0 = self._prg16[0] % (n // 2) if n > 1 else 0
        self._prg_offsets = (p0*2*0x2000, (p0*2+1)*0x2000, (self._prg8 % n)*0x2000, (n-1)*0x2000)
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                self.chr_offsets[i] = self._chr[i] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        a = addr & 0xF003
        if a == 0x8000 or a == 0x8001 or a == 0x8002 or a == 0x8003:
            self._prg16[0] = value & 0x0F; self._update()
        elif a == 0xC000 or a == 0xC001 or a == 0xC002 or a == 0xC003:
            self._prg8 = value & 0x1F; self._update()
        elif 0xD000 <= a <= 0xE003:
            idx = ((a - 0xD000) >> 10) + (a & 3)
            if idx < 8:
                self._chr[idx] = value; self._update()
        elif a == 0x9003:
            m = value & 0x0C
            if m == 0 or m == 4: self._mirror_m = 1
            elif m == 8: self._mirror_m = 0
            else: self._mirror_m = 2
        elif a == 0xF000:
            self._irq_latch = value
        elif a == 0xF001:
            self._irq_enabled = bool(value & 0x02)
            self._irq_mode = value & 0x04
            if self._irq_enabled:
                self._irq_counter = self._irq_latch
                self._irq_prescaler = 0
            self.irq_pending = False
        elif a == 0xF002:
            self.irq_pending = False

    def scanline_tick(self):
        if not self._irq_enabled: return
        if self._irq_mode:
            self._irq_prescaler += 114
            while self._irq_prescaler >= 341:
                self._irq_prescaler -= 341
                if self._irq_counter == 0xFF:
                    self._irq_counter = self._irq_latch
                    self.irq_pending = True
                else:
                    self._irq_counter += 1
        else:
            if self._irq_counter == 0xFF:
                self._irq_counter = self._irq_latch
                self.irq_pending = True
            else:
                self._irq_counter += 1

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper25(_VRC_Base):
    """VRC4b/VRC4d (A0=bit1, A1=bit0 or swapped)."""
    _A0 = 1
    _A1 = 0
    _has_irq = True

    def _decode(self, addr):
        a0 = ((addr >> 1) & 1) | ((addr >> 3) & 1)
        a1 = (addr & 1) | ((addr >> 2) & 1)
        return (addr & 0xF000) | (a1 << 1) | a0


class Mapper33(Mapper):
    """Taito TC0190."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 6
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            c0 = self._chr[0] * 0x800 % sz
            c1 = self._chr[1] * 0x800 % sz
            self.chr_offsets[0] = c0; self.chr_offsets[1] = (c0+0x400)%sz
            self.chr_offsets[2] = c1; self.chr_offsets[3] = (c1+0x400)%sz
            self.chr_offsets[4] = self._chr[2] * 0x400 % sz
            self.chr_offsets[5] = self._chr[3] * 0x400 % sz
            self.chr_offsets[6] = self._chr[4] * 0x400 % sz
            self.chr_offsets[7] = self._chr[5] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        r = addr & 0xA003
        if r == 0x8000:
            self._prg[0] = value & 0x3F
            self._mirror_m = 1 if (value & 0x40) else 0
            self._update()
        elif r == 0x8001: self._prg[1] = value & 0x3F; self._update()
        elif r == 0x8002: self._chr[0] = value; self._update()
        elif r == 0x8003: self._chr[1] = value; self._update()
        elif r == 0xA000: self._chr[2] = value; self._update()
        elif r == 0xA001: self._chr[3] = value; self._update()
        elif r == 0xA002: self._chr[4] = value; self._update()
        elif r == 0xA003: self._chr[5] = value; self._update()

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper34(Mapper):
    """BNROM / NINA-001."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if addr >= 0x8000:
            self._prg_offsets = self._set_prg_32k(value)
        elif addr == 0x7FFD:
            self._prg_offsets = self._set_prg_32k(value)
        elif addr == 0x7FFE:
            sz = len(self.cart.chr_rom)
            if sz:
                base = (value * 0x1000) % sz
                for i in range(4): self.chr_offsets[i] = (base + i * 0x400) % sz
        elif addr == 0x7FFF:
            sz = len(self.cart.chr_rom)
            if sz:
                base = (value * 0x1000) % sz
                for i in range(4): self.chr_offsets[4 + i] = (base + i * 0x400) % sz

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper41(Mapper):
    """Caltron 6-in-1."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        self._prg_bank = 0
        self._chr_bank = 0
        self._prg_offsets = self._set_prg_32k(0)

    def cpu_write(self, addr, value):
        if 0x6000 <= addr <= 0x67FF:
            self._prg_bank = addr & 0x07
            self._prg_offsets = self._set_prg_32k(self._prg_bank)
            self._chr_bank = (self._chr_bank & 0x03) | ((addr >> 1) & 0x0C)
            self._set_chr_8k(self._chr_bank)
        elif addr >= 0x8000:
            self._chr_bank = (self._chr_bank & 0x0C) | (value & 0x03)
            self._set_chr_8k(self._chr_bank)

    def get_prg_banks(self):
        return self._prg_offsets


class Mapper45(Mapper4):
    """MMC3 multicart."""
    def __init__(self, cartridge):
        self._outer_regs = [0, 0, 0, 0]
        self._outer_idx = 0
        super().__init__(cartridge)

    def _update_banks(self):
        super()._update_banks()
        r = self._outer_regs
        prg_mask = ~r[3] & 0x3F
        prg_base = r[1]
        chr_mask = (1 << ((r[2] >> 4) + 1)) - 1
        chr_base = r[0] | ((r[2] & 0x0F) << 8)
        n = len(self.cart.prg_rom)
        for i in range(4):
            orig = self._prg_offsets[i] // 0x2000
            mapped = ((orig & prg_mask) | prg_base) * 0x2000 % n
            self._prg_offsets = (*self._prg_offsets[:i], mapped, *self._prg_offsets[i+1:])
        sz = len(self.cart.chr_rom)
        if sz:
            for i in range(8):
                orig = self.chr_offsets[i] // 0x400
                self.chr_offsets[i] = ((orig & chr_mask) | chr_base) * 0x400 % sz

    def cpu_write(self, addr, value):
        if 0x6000 <= addr < 0x8000:
            if not (self._outer_regs[3] & 0x40):
                self._outer_regs[self._outer_idx] = value
                self._outer_idx = (self._outer_idx + 1) & 3
                self._update_banks()
            return
        super().cpu_write(addr, value)


class Mapper48(Mapper):
    """Taito TC0690."""
    def __init__(self, cartridge):
        super().__init__(cartridge)
        n = cartridge.prg_banks * 2
        self._np = n
        self._prg = [0, 1, n - 2, n - 1]
        self._chr = [0] * 6
        self._irq_enabled = False
        self._irq_counter = 0
        self._irq_latch = 0
        self._irq_reload = False
        self._mirror_m = self.cart.mirror_mode
        self._update()

    def _update(self):
        n = self._np
        self._prg_offsets = tuple(self._prg[i] % n * 0x2000 for i in range(4))
        sz = len(self.cart.chr_rom)
        if sz:
            c0 = self._chr[0] * 0x800 % sz
            c1 = self._chr[1] * 0x800 % sz
            self.chr_offsets[0] = c0; self.chr_offsets[1] = (c0+0x400) % sz
            self.chr_offsets[2] = c1; self.chr_offsets[3] = (c1+0x400) % sz
            self.chr_offsets[4] = self._chr[2] * 0x400 % sz
            self.chr_offsets[5] = self._chr[3] * 0x400 % sz
            self.chr_offsets[6] = self._chr[4] * 0x400 % sz
            self.chr_offsets[7] = self._chr[5] * 0x400 % sz

    def cpu_write(self, addr, value):
        if addr < 0x8000: return
        r = addr & 0xE003
        if r == 0x8000: self._prg[0] = value & 0x3F; self._update()
        elif r == 0x8001: self._prg[1] = value & 0x3F; self._update()
        elif r == 0x8002: self._chr[0] = value; self._update()
        elif r == 0x8003: self._chr[1] = value; self._update()
        elif r == 0xA000: self._chr[2] = value; self._update()
        elif r == 0xA001: self._chr[3] = value; self._update()
        elif r == 0xA002: self._chr[4] = value; self._update()
        elif r == 0xA003: self._chr[5] = value; self._update()
        elif r == 0xC000: self._irq_latch = value ^ 0xFF
        elif r == 0xC001: self._irq_counter = 0; self._irq_reload = True
        elif r == 0xE000: self._irq_enabled = False; self.irq_pending = False
        elif r == 0xE001: self._irq_enabled = True
        elif r == 0xE002: self._mirror_m = 1 if (value & 0x40) else 0

    def scanline_tick(self):
        if self._irq_counter == 0 or self._irq_reload:
            self._irq_counter = self._irq_latch
            self._irq_reload = False
        else:
            self._irq_counter -= 1
        if self._irq_counter == 0 and self._irq_enabled:
            self.irq_pending = True

    def mirror_mode(self):
        return self._mirror_m

    def get_prg_banks(self):
        return self._prg_offsets


# ============================================================
# Factory
# ============================================================

_MAPPER_TABLE = {
    0: Mapper0, 1: Mapper1, 2: Mapper2, 3: Mapper3, 4: Mapper4,
    7: Mapper7, 10: Mapper10, 11: Mapper11, 15: Mapper15, 16: Mapper16,
    17: Mapper17, 18: Mapper18, 19: Mapper19, 21: Mapper21, 22: Mapper22,
    23: Mapper23, 24: Mapper24, 25: Mapper25, 33: Mapper33, 34: Mapper34,
    41: Mapper41, 45: Mapper45, 48: Mapper48, 64: Mapper64, 65: Mapper65,
    66: Mapper66, 67: Mapper67, 69: Mapper69, 70: Mapper70, 71: Mapper71,
    73: Mapper73, 74: Mapper74, 80: Mapper80, 83: Mapper83, 85: Mapper85,
    87: Mapper87, 88: Mapper88, 90: Mapper90, 91: Mapper91, 94: Mapper94,
    112: Mapper112, 113: Mapper113, 115: Mapper115, 116: Mapper116,
    117: Mapper117, 130: Mapper130, 140: Mapper140, 162: Mapper162,
    163: Mapper163, 164: Mapper164, 165: Mapper165, 176: Mapper176,
    177: Mapper177, 178: Mapper178, 187: Mapper187, 189: Mapper189,
    226: Mapper226, 227: Mapper227, 240: Mapper240, 241: Mapper241,
    242: Mapper242, 243: Mapper243, 244: Mapper244, 245: Mapper245,
    246: Mapper246, 249: Mapper249, 253: Mapper253,
}


def create_mapper(cartridge):
    mapper_id = cartridge.mapper_id
    cls = _MAPPER_TABLE.get(mapper_id)
    if cls:
        return cls(cartridge)
    print(f"Warning: Mapper {mapper_id} not implemented, falling back to Mapper 0")
    return Mapper0(cartridge)
