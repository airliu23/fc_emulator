"""NES Bus - connects CPU, PPU, APU, cartridge mapper, and controllers."""


class Bus:
    def __init__(self, mapper, ppu):
        self.mapper = mapper
        self.ppu = ppu
        self.ram = bytearray(0x800)  # 2KB internal RAM
        self.controller = [0, 0]
        self.controller_shift = [0, 0]
        self.controller_strobe = 0
        self.dma_callback = None
        # Cache PRG ROM for fast inline access
        self._prg_rom = mapper.cart.prg_rom
        self._update_prg_cache()

    def _update_prg_cache(self):
        """Update cached PRG bank offsets from mapper (4 x 8KB)."""
        b0, b1, b2, b3 = self.mapper.get_prg_banks()
        self._prg_b0 = b0
        self._prg_b1 = b1
        self._prg_b2 = b2
        self._prg_b3 = b3

    def read(self, addr):
        # Most common path first: ROM reads (>= 0x8000)
        if addr >= 0x8000:
            if addr >= 0xE000:
                return self._prg_rom[self._prg_b3 + (addr & 0x1FFF)]
            if addr >= 0xC000:
                return self._prg_rom[self._prg_b2 + (addr & 0x1FFF)]
            if addr >= 0xA000:
                return self._prg_rom[self._prg_b1 + (addr & 0x1FFF)]
            return self._prg_rom[self._prg_b0 + (addr & 0x1FFF)]

        if addr < 0x2000:
            return self.ram[addr & 0x7FF]

        if addr < 0x4000:
            return self.ppu.cpu_read(addr)

        if addr == 0x4016:
            val = self.controller_shift[0] & 1
            self.controller_shift[0] >>= 1
            return val | 0x40

        if addr == 0x4017:
            val = self.controller_shift[1] & 1
            self.controller_shift[1] >>= 1
            return val | 0x40

        if 0x6000 <= addr < 0x8000:
            return self.mapper.cpu_read(addr)

        if 0x4020 <= addr < 0x6000:
            return self.mapper.cpu_read(addr)

        return 0

    def write(self, addr, value):
        addr &= 0xFFFF
        value &= 0xFF

        if addr < 0x2000:
            self.ram[addr & 0x7FF] = value

        elif addr < 0x4000:
            self.ppu.cpu_write(addr, value)

        elif addr == 0x4014:
            # OAM DMA
            page = value << 8
            data = bytearray(256)
            for i in range(256):
                data[i] = self.read(page + i)
            self.ppu.oam_dma(data)
            if self.dma_callback:
                self.dma_callback()

        elif addr == 0x4016:
            self.controller_strobe = value & 1
            if self.controller_strobe:
                self.controller_shift[0] = self.controller[0]
                self.controller_shift[1] = self.controller[1]

        elif addr < 0x4020:
            # APU registers (stub)
            pass

        elif addr < 0x6000:
            # $4020-$5FFF: mapper expansion area
            self.mapper.cpu_write(addr, value)
            self._update_prg_cache()

        elif addr < 0x8000:
            # $6000-$7FFF: PRG RAM or mapper registers
            self.mapper.cpu_write(addr, value)
            self._update_prg_cache()

        elif addr >= 0x8000:
            self.mapper.cpu_write(addr, value)
            self._update_prg_cache()
