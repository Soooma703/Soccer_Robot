"""Write assets/turf_field.jpg: one artificial-turf texture for the whole carpet.

The earlier version made a 2 m tile that repeated across the field, and the
repetition was visible from the overview camera. This version paints the whole
carpet (MSL 22 x 14 m plus a 1.5 m margin = 25 x 17 m) as one image, so nothing
repeats. Base colour sampled from the team's field photo (sRGB 97,172,68).

Layers, all random (no period):
  grain   fibre-scale speckle, one value per pixel (about 6 mm)
  small   clumps of a few centimetres
  mottle  soft patches around 0.3 m
  wear    large, faint light/dark areas of several metres, like a used carpet
  hue     slight yellow/blue shift in large patches
Usage: python make_turf_texture.py [length_m width_m]  (default 25 17)
"""
import pathlib
import sys

import numpy as np
from PIL import Image

LX, LY = (float(sys.argv[1]), float(sys.argv[2])) if len(sys.argv) > 2 else (25.0, 17.0)
NX = 4096                         # about 6 mm per pixel over 25 m
NY = int(round(NX * LY / LX))
PX_M = LX / NX
BASE = np.array([97, 172, 68], float)
rng = np.random.default_rng(7)


def blur(a, sigma_m):
    """Gaussian blur via FFT on a padded array, so the edges do not wrap (no period)."""
    s = sigma_m / PX_M
    pad = int(min(3 * s, max(a.shape)))
    b = np.pad(a, pad, mode='reflect')
    fy = np.fft.fftfreq(b.shape[0])[:, None]
    fx = np.fft.rfftfreq(b.shape[1])[None, :]
    k = np.exp(-2 * (np.pi * s) ** 2 * (fx ** 2 + fy ** 2))
    out = np.fft.irfft2(np.fft.rfft2(b) * k, s=b.shape)
    return out[pad:pad + a.shape[0], pad:pad + a.shape[1]]


def noise(sigma_m=None):
    a = rng.standard_normal((NY, NX)).astype(np.float32)
    if sigma_m:
        a = blur(a, sigma_m)
    return (a - a.mean()) / (a.std() + 1e-9)


shade = (1.0 + 0.05 * noise() + 0.04 * noise(0.02) + 0.05 * noise(0.3)
         + 0.035 * noise(2.5))
hue = 0.03 * noise(1.5)
img = BASE[None, None, :] * shade[..., None]
img[..., 0] *= 1 + hue
img[..., 2] *= 1 - hue
out = pathlib.Path(__file__).resolve().parent / 'assets' / 'turf_field.jpg'
Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).save(out, quality=90)
print(out, f'{NX}x{NY}', 'mean', img.reshape(-1, 3).mean(0).round(1),
      f'{LX}x{LY} m, {PX_M * 1000:.1f} mm/px')
