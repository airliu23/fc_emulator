"""NES Emulator - Main entry point with ROM selector and game loop."""
import argparse
import os
import sys
import time
from pathlib import Path

import pygame

from cartridge import Cartridge
from mapper import create_mapper
from ppu import PPU
from bus import Bus
from cpu import CPU6502
from display import Display


# NES controller button mapping
KEYMAP = {
    pygame.K_z: 0,       # A
    pygame.K_x: 1,       # B
    pygame.K_RSHIFT: 2,  # Select
    pygame.K_RETURN: 3,  # Start
    pygame.K_UP: 4,
    pygame.K_DOWN: 5,
    pygame.K_LEFT: 6,
    pygame.K_RIGHT: 7,
}


class Emulator:
    def __init__(self, rom_path, frame_skip=1):
        self.cart = Cartridge(rom_path)
        self.mapper = create_mapper(self.cart)
        self.ppu = PPU(self.mapper)
        self.bus = Bus(self.mapper, self.ppu)
        self.cpu = CPU6502(self.bus)
        self.display = Display()
        self.frame_skip = max(1, frame_skip)

        self.bus.dma_callback = self._on_dma
        self.cpu.reset()
        print(f"CPU reset to PC=${self.cpu.pc:04X}")

    def _on_dma(self):
        self.cpu.stall += 513
        if self.cpu.total_cycles & 1:
            self.cpu.stall += 1

    def _poll_input(self):
        controller = 0
        keys = pygame.key.get_pressed()
        for key, bit in KEYMAP.items():
            if keys[key]:
                controller |= (1 << bit)
        self.bus.controller[0] = controller

    def run_frame(self):
        """Run one full frame (262 scanlines) - locals-optimized."""
        cpu_step = self.cpu.step
        cpu_tc = self.cpu
        ppu_step = self.ppu.step_scanline
        mapper = self.mapper
        cps = 114  # PPU.CYCLES_PER_SCANLINE inlined

        for _ in range(262):
            # PPU first: set vblank flag before CPU polls $2002
            if ppu_step():
                cpu_tc.nmi_pending = True  # NMI fires at next instruction boundary
            # Mapper IRQ (MMC3 scanline counter)
            cpu_tc.irq_line = mapper.irq_pending
            target = cpu_tc.total_cycles + cps
            while cpu_tc.total_cycles < target:
                cpu_step()

    def run(self):
        clock = pygame.time.Clock()
        running = True
        frame_count = 0
        fps_timer = time.time()
        fps_display = 0.0

        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        return  # Return to ROM selector

            self._poll_input()

            # Run frame(s)
            for _ in range(self.frame_skip):
                self.run_frame()

            # Render only the last frame
            self.display.draw_fast(self.ppu.framebuffer)

            frame_count += self.frame_skip
            now = time.time()
            elapsed = now - fps_timer
            if elapsed >= 1.0:
                fps_display = frame_count / elapsed
                frame_count = 0
                fps_timer = now
                pygame.display.set_caption(f"FC Emulator - {fps_display:.1f} FPS")

            clock.tick(60)



# ============================================================
# ROM Selector UI
# ============================================================

class RomSelector:
    """Pygame-based ROM file browser for the demo/ directory."""
    BG_COLOR = (24, 24, 48)
    TEXT_COLOR = (200, 200, 200)
    HIGHLIGHT_COLOR = (60, 60, 140)
    SELECTED_TEXT = (255, 255, 100)
    TITLE_COLOR = (100, 180, 255)
    MAPPER_COLOR = (120, 120, 120)
    BORDER_COLOR = (80, 80, 160)

    def __init__(self, demo_dir="demo"):
        self.demo_dir = demo_dir
        self.roms = self._scan_roms()
        self.selected = 0
        self.scroll_offset = 0
        self.visible_rows = 16
        self.search_text = ""
        self.filtered_roms = list(self.roms)

    def _scan_roms(self):
        """Scan demo/ for .nes files and read mapper IDs."""
        roms = []
        if not os.path.isdir(self.demo_dir):
            return roms
        for fname in sorted(os.listdir(self.demo_dir)):
            if not fname.lower().endswith(".nes"):
                continue
            path = os.path.join(self.demo_dir, fname)
            try:
                with open(path, "rb") as f:
                    header = f.read(16)
                if header[:4] != b"NES\x1a":
                    continue
                mapper_id = (header[6] >> 4) | (header[7] & 0xF0)
                prg_banks = header[4]
                chr_banks = header[5]
                name = fname[:-4]  # strip .nes
                roms.append({
                    "path": path,
                    "name": name,
                    "mapper": mapper_id,
                    "prg": prg_banks,
                    "chr": chr_banks,
                })
            except Exception:
                continue
        return roms

    def _filter(self):
        """Filter ROM list by search text."""
        if not self.search_text:
            self.filtered_roms = list(self.roms)
        else:
            q = self.search_text.lower()
            self.filtered_roms = [r for r in self.roms if q in r["name"].lower()]
        self.selected = min(self.selected, max(0, len(self.filtered_roms) - 1))
        self.scroll_offset = 0

    def run(self, screen):
        """Show ROM selector. Returns selected ROM path or None to quit."""
        w, h = screen.get_size()
        cjk_path = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
        try:
            font = pygame.font.Font(cjk_path, 18)
            title_font = pygame.font.Font(cjk_path, 28)
            small_font = pygame.font.Font(cjk_path, 14)
        except Exception:
            font = pygame.font.Font(None, 22)
            title_font = pygame.font.Font(None, 36)
            small_font = pygame.font.Font(None, 18)

        row_h = 30
        self.visible_rows = max(1, (h - 140) // row_h)
        clock = pygame.time.Clock()

        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return None
                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        if self.search_text:
                            self.search_text = ""
                            self._filter()
                        else:
                            return None
                    elif event.key == pygame.K_RETURN:
                        if self.filtered_roms:
                            return self.filtered_roms[self.selected]["path"]
                    elif event.key == pygame.K_UP:
                        self.selected = max(0, self.selected - 1)
                    elif event.key == pygame.K_DOWN:
                        self.selected = min(len(self.filtered_roms) - 1, self.selected + 1)
                    elif event.key == pygame.K_PAGEUP:
                        self.selected = max(0, self.selected - self.visible_rows)
                    elif event.key == pygame.K_PAGEDOWN:
                        self.selected = min(len(self.filtered_roms) - 1, self.selected + self.visible_rows)
                    elif event.key == pygame.K_HOME:
                        self.selected = 0
                    elif event.key == pygame.K_END:
                        self.selected = max(0, len(self.filtered_roms) - 1)
                    elif event.key == pygame.K_BACKSPACE:
                        if self.search_text:
                            self.search_text = self.search_text[:-1]
                            self._filter()
                    else:
                        ch = event.unicode
                        if ch and ch.isprintable():
                            self.search_text += ch
                            self._filter()
                if event.type == pygame.MOUSEWHEEL:
                    if event.y > 0:  # scroll up
                        self.selected = max(0, self.selected - 3)
                    elif event.y < 0:  # scroll down
                        self.selected = min(len(self.filtered_roms) - 1, self.selected + 3)

            # Auto-scroll to keep selected visible
            if self.selected < self.scroll_offset:
                self.scroll_offset = self.selected
            elif self.selected >= self.scroll_offset + self.visible_rows:
                self.scroll_offset = self.selected - self.visible_rows + 1

            # Draw
            screen.fill(self.BG_COLOR)

            # Title
            title_surf = title_font.render("FC Emulator - ROM 选择", True, self.TITLE_COLOR)
            screen.blit(title_surf, (w // 2 - title_surf.get_width() // 2, 10))

            # Search bar
            search_y = 50
            search_label = f"搜索: {self.search_text}_" if self.search_text else "输入文字搜索..."
            search_color = self.TEXT_COLOR if self.search_text else self.MAPPER_COLOR
            search_surf = font.render(search_label, True, search_color)
            pygame.draw.rect(screen, self.BORDER_COLOR, (20, search_y, w - 40, 28), 1)
            screen.blit(search_surf, (28, search_y + 4))

            # Column header
            header_y = 88
            col_name_x = 30
            col_mapper_x = w - 150
            col_info_x = w - 80
            hdr = small_font.render("游戏名称", True, self.MAPPER_COLOR)
            screen.blit(hdr, (col_name_x, header_y))
            hdr2 = small_font.render("Mapper", True, self.MAPPER_COLOR)
            screen.blit(hdr2, (col_mapper_x, header_y))
            hdr3 = small_font.render("PRG/CHR", True, self.MAPPER_COLOR)
            screen.blit(hdr3, (col_info_x, header_y))

            # ROM list
            list_y = 108
            for i in range(self.visible_rows):
                idx = self.scroll_offset + i
                if idx >= len(self.filtered_roms):
                    break
                rom = self.filtered_roms[idx]
                y = list_y + i * row_h

                if idx == self.selected:
                    pygame.draw.rect(screen, self.HIGHLIGHT_COLOR, (20, y, w - 40, row_h - 2), border_radius=4)
                    text_color = self.SELECTED_TEXT
                else:
                    text_color = self.TEXT_COLOR

                # Name (truncate if too long)
                name = rom["name"]
                name_surf = font.render(name, True, text_color)
                max_name_w = col_mapper_x - col_name_x - 10
                if name_surf.get_width() > max_name_w:
                    # Truncate with ellipsis
                    while name_surf.get_width() > max_name_w and len(name) > 3:
                        name = name[:-1]
                        name_surf = font.render(name + "…", True, text_color)
                screen.blit(name_surf, (col_name_x, y + 4))

                # Mapper
                mapper_surf = small_font.render(str(rom["mapper"]), True, self.MAPPER_COLOR)
                screen.blit(mapper_surf, (col_mapper_x + 15, y + 6))

                # PRG/CHR
                info_surf = small_font.render(f"{rom['prg']}/{rom['chr']}", True, self.MAPPER_COLOR)
                screen.blit(info_surf, (col_info_x, y + 6))

            # Scrollbar
            total = len(self.filtered_roms)
            if total > self.visible_rows:
                sb_x = w - 18
                sb_y = list_y
                sb_h = self.visible_rows * row_h
                thumb_h = max(20, int(sb_h * self.visible_rows / total))
                thumb_y = sb_y + int((sb_h - thumb_h) * self.scroll_offset / (total - self.visible_rows))
                pygame.draw.rect(screen, self.BORDER_COLOR, (sb_x, sb_y, 8, sb_h), 1)
                pygame.draw.rect(screen, self.TITLE_COLOR, (sb_x, thumb_y, 8, thumb_h), border_radius=3)

            # Status bar
            status_y = h - 28
            count_text = f"共 {total} 个游戏"
            status_surf = small_font.render(count_text, True, self.MAPPER_COLOR)
            screen.blit(status_surf, (25, status_y))
            help_text = "↑↓选择  Enter确认  ESC退出  PgUp/PgDn翻页"
            help_surf = small_font.render(help_text, True, self.MAPPER_COLOR)
            screen.blit(help_surf, (w - help_surf.get_width() - 25, status_y))

            pygame.display.flip()
            clock.tick(30)


def main():
    parser = argparse.ArgumentParser(description="FC/NES Emulator")
    parser.add_argument("--rom", required=False, default=None, help="Path to .nes ROM file")
    parser.add_argument("--frameskip", type=int, default=1,
                        help="Emulate N frames per display frame (default: 1)")
    args = parser.parse_args()

    pygame.init()
    screen_w, screen_h = 512, 480

    if args.rom:
        rom_path = Path(args.rom)
        if not rom_path.exists():
            print(f"Error: ROM file not found: {rom_path}")
            sys.exit(1)
        emu = Emulator(str(rom_path), frame_skip=args.frameskip)
        emu.run()
    else:
        # ROM selector mode
        screen = pygame.display.set_mode((screen_w, screen_h))
        pygame.display.set_caption("FC Emulator")
        selector = RomSelector("demo")

        while True:
            rom_path = selector.run(screen)
            if rom_path is None:
                break
            # Launch emulator with selected ROM
            try:
                print(f"Loading: {rom_path}")
                emu = Emulator(rom_path, frame_skip=args.frameskip)
                emu.run()
            except Exception as e:
                print(f"Error running ROM: {e}")
            # After game exits (ESC), re-show selector
            screen = pygame.display.set_mode((screen_w, screen_h))
            pygame.display.set_caption("FC Emulator")

        pygame.quit()


if __name__ == "__main__":
    main()
