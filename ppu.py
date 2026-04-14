"""NES PPU - Scanline-based rendering, optimized with precomputed tables."""

# NES system palette - 64 colors
NES_PALETTE = [
    (84, 84, 84),    (0, 30, 116),    (8, 16, 144),    (48, 0, 136),
    (68, 0, 100),    (92, 0, 48),     (84, 4, 0),      (60, 24, 0),
    (32, 42, 0),     (8, 58, 0),      (0, 64, 0),      (0, 60, 0),
    (0, 50, 60),     (0, 0, 0),       (0, 0, 0),       (0, 0, 0),
    (152, 150, 152), (8, 76, 196),    (48, 50, 236),   (92, 30, 228),
    (136, 20, 176),  (160, 20, 100),  (152, 34, 32),   (120, 60, 0),
    (84, 90, 0),     (40, 114, 0),    (8, 124, 0),     (0, 118, 40),
    (0, 102, 120),   (0, 0, 0),       (0, 0, 0),       (0, 0, 0),
    (236, 238, 236), (76, 154, 236),  (120, 124, 236), (176, 98, 236),
    (228, 84, 236),  (236, 88, 180),  (236, 106, 100), (212, 136, 32),
    (160, 170, 0),   (116, 196, 0),   (76, 208, 32),   (56, 204, 108),
    (56, 180, 204),  (60, 60, 60),    (0, 0, 0),       (0, 0, 0),
    (236, 238, 236), (168, 204, 236), (188, 188, 236), (212, 178, 236),
    (236, 174, 236), (236, 174, 212), (236, 180, 176), (228, 196, 144),
    (204, 210, 120), (180, 222, 120), (168, 226, 144), (152, 226, 180),
    (160, 214, 228), (160, 162, 160), (0, 0, 0),       (0, 0, 0),
]

# Pre-compute: for each byte value (0-255), expand 8 bits into a tuple of 8 pixel values (0 or 1)
_BIT_EXPAND = []
for _b in range(256):
    _BIT_EXPAND.append(tuple((_b >> (7 - i)) & 1 for i in range(8)))

# Pre-compute: reversed bit expand (for horizontally flipped sprites)
_BIT_EXPAND_FLIP = []
for _b in range(256):
    _BIT_EXPAND_FLIP.append(tuple((_b >> i) & 1 for i in range(8)))


class PPU:
    CYCLES_PER_SCANLINE = 114  # ~341 PPU dots / 3

    def __init__(self, mapper):
        self.mapper = mapper
        self.vram = bytearray(0x800)
        self.palette = bytearray(32)
        self.oam = bytearray(256)

        self.ctrl = 0
        self.mask = 0
        self.status = 0
        self.oam_addr = 0

        self.v = 0
        self.t = 0
        self.x_fine = 0
        self.w = 0

        self.data_buffer = 0
        self.scanline = 0
        self.frame_count = 0
        self.nmi_occurred = False
        self.nmi_output = False

        self.framebuffer = bytearray(256 * 240)

        # Pre-allocated scanline buffers (avoid alloc per scanline)
        self._bg_pixels = bytearray(256)
        self._bg_pals = bytearray(256)
        self._sp_pixels = bytearray(256)
        self._sp_colors = bytearray(256)
        self._sp_pris = bytearray(256)
        self._sp_zero = bytearray(256)

        # Pre-build palette mirror lookup
        self._pal_mirror = list(range(32))
        for a in (0x10, 0x14, 0x18, 0x1C):
            self._pal_mirror[a] = a - 0x10

    # --- PPU memory access ---
    def _mirror_nt(self, addr):
        addr &= 0x0FFF
        m = self.mapper.mirror_mode()
        if m == 1:  # Vertical
            return addr & 0x07FF
        elif m == 0:  # Horizontal
            return (addr & 0x03FF) if addr < 0x0800 else (0x0400 + (addr & 0x03FF))
        else:  # One-screen (mirror mode 2)
            return addr & 0x03FF

    def ppu_read(self, addr):
        addr &= 0x3FFF
        if addr < 0x2000:
            return self.mapper.ppu_read(addr)
        elif addr < 0x3F00:
            return self.vram[self._mirror_nt(addr - 0x2000)]
        else:
            return self.palette[self._pal_mirror[addr & 0x1F]]

    def ppu_write(self, addr, value):
        addr &= 0x3FFF
        value &= 0xFF
        if addr < 0x2000:
            self.mapper.ppu_write(addr, value)
        elif addr < 0x3F00:
            self.vram[self._mirror_nt(addr - 0x2000)] = value
        else:
            self.palette[self._pal_mirror[addr & 0x1F]] = value

    # --- CPU register interface ---
    def cpu_read(self, reg):
        reg &= 7
        if reg == 2:  # PPUSTATUS
            val = (self.status & 0xE0) | (self.data_buffer & 0x1F)
            self.status &= ~0x80
            self.nmi_occurred = False
            self.w = 0
            return val
        elif reg == 4:  # OAMDATA
            return self.oam[self.oam_addr]
        elif reg == 7:  # PPUDATA
            data = self.data_buffer
            self.data_buffer = self.ppu_read(self.v)
            if (self.v & 0x3FFF) >= 0x3F00:
                data = self.data_buffer
                self.data_buffer = self.ppu_read(self.v - 0x1000)
            self.v = (self.v + (32 if (self.ctrl & 0x04) else 1)) & 0x7FFF
            return data
        return 0

    def cpu_write(self, reg, value):
        reg &= 7
        value &= 0xFF
        if reg == 0:  # PPUCTRL
            self.ctrl = value
            self.nmi_output = bool(value & 0x80)
            self.t = (self.t & 0xF3FF) | ((value & 0x03) << 10)
        elif reg == 1:
            self.mask = value
        elif reg == 3:
            self.oam_addr = value
        elif reg == 4:
            self.oam[self.oam_addr] = value
            self.oam_addr = (self.oam_addr + 1) & 0xFF
        elif reg == 5:  # PPUSCROLL
            if self.w == 0:
                self.t = (self.t & 0xFFE0) | (value >> 3)
                self.x_fine = value & 0x07
                self.w = 1
            else:
                self.t = (self.t & 0x8C1F) | ((value & 0x07) << 12) | ((value & 0xF8) << 2)
                self.w = 0
        elif reg == 6:  # PPUADDR
            if self.w == 0:
                self.t = (self.t & 0x00FF) | ((value & 0x3F) << 8)
                self.w = 1
            else:
                self.t = (self.t & 0xFF00) | value
                self.v = self.t
                self.w = 0
        elif reg == 7:  # PPUDATA
            self.ppu_write(self.v, value)
            self.v = (self.v + (32 if (self.ctrl & 0x04) else 1)) & 0x7FFF

    def oam_dma(self, data):
        oam = self.oam
        oa = self.oam_addr
        for i in range(256):
            oam[(oa + i) & 0xFF] = data[i]

    # --- Rendering ---
    def _render_scanline(self, y):
        """Render one visible scanline - heavily optimized."""
        fb = self.framebuffer
        base_idx = y << 8  # y * 256
        mask = self.mask
        show_bg = mask & 0x08
        show_sp = mask & 0x10

        # Fast path: if nothing to render, fill with bg color
        if not (show_bg or show_sp):
            bg = self.palette[0]
            fb[base_idx:base_idx + 256] = bytes([bg]) * 256
            return

        pal = self.palette
        pal_mirror = self._pal_mirror
        ppu_read = self.ppu_read

        # --- Background --- (use pre-allocated buffers)
        bg_pixels = self._bg_pixels
        bg_pals = self._bg_pals
        z256 = b'\x00' * 256
        bg_pixels[:] = z256
        bg_pals[:] = z256

        if show_bg:
            v = self.v
            fine_x = self.x_fine
            bg_table = 0x1000 if (self.ctrl & 0x10) else 0
            bg_left = mask & 0x02
            fine_y = (v >> 12) & 0x07
            vram = self.vram
            # CHR ROM access via bank offsets (supports MMC3 etc.)
            chr_rom = self.mapper.cart.chr_rom
            chr_offsets = self.mapper.chr_offsets
            # Pre-determine mirror mode
            mirror_m = self.mapper.mirror_mode()

            for tile_col in range(33):
                # Inline nametable mirroring
                raw_addr = v & 0x0FFF
                if mirror_m == 1:      # Vertical
                    nt_idx = raw_addr & 0x07FF
                elif mirror_m == 0:    # Horizontal
                    nt_idx = (raw_addr & 0x03FF) if raw_addr < 0x0800 else (0x0400 + (raw_addr & 0x03FF))
                else:                  # One-screen
                    nt_idx = raw_addr & 0x03FF
                tile_id = vram[nt_idx]

                # Attribute - inline mirror
                raw_attr = 0x03C0 | (v & 0x0C00) | ((v >> 4) & 0x38) | ((v >> 2) & 0x07)
                raw_attr &= 0x0FFF
                if mirror_m == 1:
                    attr_idx = raw_attr & 0x07FF
                elif mirror_m == 0:
                    attr_idx = (raw_attr & 0x03FF) if raw_attr < 0x0800 else (0x0400 + (raw_attr & 0x03FF))
                else:
                    attr_idx = raw_attr & 0x03FF
                ab = vram[attr_idx]
                if (v >> 5) & 0x02:
                    ab >>= 4
                if v & 0x02:
                    ab >>= 2
                pb = (ab & 0x03) << 2

                # Pattern table - CHR ROM access via bank offsets
                pa = bg_table + (tile_id << 4) + fine_y
                pa_bank = pa >> 10
                pa_off = pa & 0x3FF
                chr_base = chr_offsets[pa_bank]
                lo_bits = _BIT_EXPAND[chr_rom[chr_base + pa_off]]
                hi_bits = _BIT_EXPAND[chr_rom[chr_base + pa_off + 8]]

                start_x = tile_col * 8 - fine_x
                for px in range(8):
                    sx = start_x + px
                    if sx < 0 or sx >= 256:
                        continue
                    if not bg_left and sx < 8:
                        continue
                    p = lo_bits[px] | (hi_bits[px] << 1)
                    if p:
                        bg_pixels[sx] = p
                        bg_pals[sx] = pb

                # Increment coarse X
                if (v & 0x001F) == 31:
                    v = (v & ~0x001F) ^ 0x0400
                else:
                    v += 1

        # --- Sprites --- (use pre-allocated buffers)
        sp_pixels = self._sp_pixels
        sp_colors = self._sp_colors
        sp_pris = self._sp_pris
        sp_zero_bits = self._sp_zero
        sp_pixels[:] = z256
        has_sprites = False

        if show_sp:
            oam = self.oam
            sp_table = 0x1000 if (self.ctrl & 0x08) else 0
            sp_height = 16 if (self.ctrl & 0x20) else 8
            sp_left = bool(mask & 0x04)
            chr_rom = self.mapper.cart.chr_rom
            chr_offsets = self.mapper.chr_offsets
            sprite_count = 0

            sp_colors[:] = z256
            sp_pris[:] = z256
            sp_zero_bits[:] = z256

            for i in range(64):
                oi = i << 2
                sy = oam[oi]
                diff = y - sy
                if diff < 0 or diff >= sp_height:
                    continue
                sprite_count += 1
                if sprite_count > 8:
                    self.status |= 0x20
                    break

                has_sprites = True
                tile = oam[oi + 1]
                attr = oam[oi + 2]
                sx = oam[oi + 3]

                flip_h = attr & 0x40
                flip_v = attr & 0x80
                priority = (attr >> 5) & 1
                sp_pal = ((attr & 0x03) + 4) << 2

                row = diff
                if sp_height == 16:
                    tbl = (tile & 0x01) * 0x1000
                    tn = tile & 0xFE
                    if flip_v:
                        row = 15 - row
                    if row >= 8:
                        tn += 1
                        row -= 8
                else:
                    tbl = sp_table
                    tn = tile
                    if flip_v:
                        row = 7 - row

                addr = tbl + (tn << 4) + row
                a_bank = addr >> 10
                a_off = addr & 0x3FF
                c_base = chr_offsets[a_bank]
                lo = chr_rom[c_base + a_off]
                hi = chr_rom[c_base + a_off + 8]

                if flip_h:
                    lo_bits = _BIT_EXPAND_FLIP[lo]
                    hi_bits = _BIT_EXPAND_FLIP[hi]
                else:
                    lo_bits = _BIT_EXPAND[lo]
                    hi_bits = _BIT_EXPAND[hi]

                is_zero = 1 if i == 0 else 0

                for px in range(8):
                    screen_x = sx + px
                    if screen_x >= 256:
                        break
                    if not sp_left and screen_x < 8:
                        continue
                    p = lo_bits[px] | (hi_bits[px] << 1)
                    if p and not sp_pixels[screen_x]:
                        sp_pixels[screen_x] = p
                        sp_colors[screen_x] = sp_pal
                        sp_pris[screen_x] = priority
                        sp_zero_bits[screen_x] = is_zero

        # --- Compose final pixels ---
        bg0 = pal[0]
        if not has_sprites:
            # Fast path: BG only
            for x in range(256):
                bp = bg_pixels[x]
                if bp:
                    fb[base_idx + x] = pal[pal_mirror[bg_pals[x] + bp]]
                else:
                    fb[base_idx + x] = bg0
        else:
            rendering_on = bool(mask & 0x18)
            for x in range(256):
                bp = bg_pixels[x]
                sp = sp_pixels[x]
                if bp == 0 and sp == 0:
                    fb[base_idx + x] = bg0
                elif bp == 0:
                    fb[base_idx + x] = pal[pal_mirror[sp_colors[x] + sp]]
                elif sp == 0:
                    fb[base_idx + x] = pal[pal_mirror[bg_pals[x] + bp]]
                else:
                    if sp_zero_bits[x] and x < 255 and rendering_on:
                        self.status |= 0x40
                    if sp_pris[x] == 0:
                        fb[base_idx + x] = pal[pal_mirror[sp_colors[x] + sp]]
                    else:
                        fb[base_idx + x] = pal[pal_mirror[bg_pals[x] + bp]]

    def _inc_y(self):
        v = self.v
        if (v & 0x7000) != 0x7000:
            self.v = v + 0x1000
        else:
            v &= ~0x7000
            cy = (v & 0x03E0) >> 5
            if cy == 29:
                cy = 0
                v ^= 0x0800
            elif cy == 31:
                cy = 0
            else:
                cy += 1
            self.v = (v & ~0x03E0) | (cy << 5)

    def step_scanline(self):
        """Advance PPU by one scanline. Returns True if NMI should fire."""
        nmi = False
        sl = self.scanline

        if sl < 240:
            if self.mask & 0x18:
                self._render_scanline(sl)
                self._inc_y()
                self.v = (self.v & ~0x041F) | (self.t & 0x041F)
                # Clock mapper scanline counter (for MMC3 IRQ)
                self.mapper.scanline_tick()
            else:
                bg = self.palette[0]
                fb = self.framebuffer
                base = sl << 8
                fb[base:base + 256] = bytes([bg]) * 256

        elif sl == 241:
            self.status |= 0x80
            self.nmi_occurred = True
            if self.nmi_output:
                nmi = True

        elif sl == 261:
            self.status &= ~0xE0
            self.nmi_occurred = False
            if self.mask & 0x18:
                self.v = (self.v & ~0x7BE0) | (self.t & 0x7BE0)
                self.v = (self.v & ~0x041F) | (self.t & 0x041F)

        self.scanline += 1
        if self.scanline > 261:
            self.scanline = 0
            self.frame_count += 1

        return nmi
