"""NES display using Pygame - renders PPU framebuffer at 256x240."""
import pygame

try:
    import numpy as np
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False

from ppu import NES_PALETTE

# Pre-compute palette lookup as flat RGB bytes
_PALETTE_R = [c[0] for c in NES_PALETTE]
_PALETTE_G = [c[1] for c in NES_PALETTE]
_PALETTE_B = [c[2] for c in NES_PALETTE]


class Display:
    WIDTH = 256
    HEIGHT = 240
    SCALE = 2

    def __init__(self):
        pygame.init()
        self.screen = pygame.display.set_mode(
            (self.WIDTH * self.SCALE, self.HEIGHT * self.SCALE)
        )
        pygame.display.set_caption("FC Emulator")

        if HAS_NUMPY:
            # Pre-build numpy palette lookup table
            self._pal_r = np.array(_PALETTE_R, dtype=np.uint8)
            self._pal_g = np.array(_PALETTE_G, dtype=np.uint8)
            self._pal_b = np.array(_PALETTE_B, dtype=np.uint8)

    def draw_fast(self, framebuffer):
        """Render framebuffer to screen."""
        if HAS_NUMPY:
            self._draw_numpy(framebuffer)
        else:
            self._draw_pure(framebuffer)

    def _draw_numpy(self, framebuffer):
        indices = np.frombuffer(framebuffer, dtype=np.uint8) & 0x3F
        r = self._pal_r[indices].reshape(self.HEIGHT, self.WIDTH)
        g = self._pal_g[indices].reshape(self.HEIGHT, self.WIDTH)
        b = self._pal_b[indices].reshape(self.HEIGHT, self.WIDTH)
        # pygame surfarray expects (width, height, 3) so transpose
        rgb = np.stack([r, g, b], axis=2)  # (H, W, 3)
        rgb = np.transpose(rgb, (1, 0, 2))  # (W, H, 3)

        surface = pygame.surfarray.make_surface(rgb)
        scaled = pygame.transform.scale(surface,
                                         (self.WIDTH * self.SCALE, self.HEIGHT * self.SCALE))
        self.screen.blit(scaled, (0, 0))
        pygame.display.flip()

    def _draw_pure(self, framebuffer):
        buf = bytearray(self.WIDTH * self.HEIGHT * 3)
        for i in range(self.WIDTH * self.HEIGHT):
            ci = framebuffer[i] & 0x3F
            offset = i * 3
            buf[offset] = _PALETTE_R[ci]
            buf[offset + 1] = _PALETTE_G[ci]
            buf[offset + 2] = _PALETTE_B[ci]

        img = pygame.image.frombuffer(buf, (self.WIDTH, self.HEIGHT), "RGB")
        scaled = pygame.transform.scale(img,
                                         (self.WIDTH * self.SCALE, self.HEIGHT * self.SCALE))
        self.screen.blit(scaled, (0, 0))
        pygame.display.flip()
