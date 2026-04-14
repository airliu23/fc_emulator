"""iNES ROM parser and cartridge representation."""
from pathlib import Path


class Cartridge:
    def __init__(self, rom_path):
        self.prg_rom = b""
        self.chr_rom = b""
        self.prg_banks = 0
        self.chr_banks = 0
        self.mapper_id = 0
        self.mirror_mode = 0  # 0=horizontal, 1=vertical
        self.battery = False
        self._load(rom_path)

    def _load(self, rom_path):
        raw = Path(rom_path).read_bytes()
        if len(raw) < 16 or raw[:4] != b"NES\x1a":
            raise ValueError(f"{rom_path} is not a valid iNES file")

        self.prg_banks = raw[4]
        self.chr_banks = raw[5]
        flags6 = raw[6]
        flags7 = raw[7]

        self.mapper_id = (flags6 >> 4) | (flags7 & 0xF0)
        self.mirror_mode = 1 if (flags6 & 0x01) else 0
        self.battery = bool(flags6 & 0x02)
        has_trainer = bool(flags6 & 0x04)

        offset = 16
        if has_trainer:
            offset += 512

        prg_size = self.prg_banks * 0x4000  # 16KB per bank
        self.prg_rom = raw[offset:offset + prg_size]
        offset += prg_size

        chr_size = self.chr_banks * 0x2000  # 8KB per bank
        if chr_size > 0:
            self.chr_rom = raw[offset:offset + chr_size]
        else:
            # CHR RAM - 8KB
            self.chr_rom = bytearray(0x2000)

        print(f"ROM: PRG={self.prg_banks}x16KB, CHR={self.chr_banks}x8KB, "
              f"Mapper={self.mapper_id}, Mirror={'V' if self.mirror_mode else 'H'}")
