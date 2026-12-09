"""Write assets/turf.png: tileable artificial-turf colour with noise.

Base colour sampled from the team's field photo (sRGB 97,172,68). Fine grain
noise plus soft mottling at two scales; all noise is periodic so the tile repeats
without seams. One tile covers TILE_M metres of field.
"""
import pathlib

import numpy as np
from PIL import Image

N = 1024
TILE_M = 2.0
BASE = np.array([97, 172, 68], float)
rng = np.random.default_rng(7)


def periodic_blur(a, sigma_px):
    f = np.fft.fftfreq(N)
    k = np.exp(-2 * (np.pi * sigma_px) ** 2 * (f[:, None] ** 2 + f[None, :] ** 2))
    return np.real(np.fft.ifft2(np.fft.fft2(a) * k))


def norm(a):
    return (a - a.mean()) / (a.std() + 1e-9)


grain = norm(rng.standard_normal((N, N)))                  # individual fibres
small = norm(periodic_blur(rng.standard_normal((N, N)), 3))
mottle = norm(periodic_blur(rng.standard_normal((N, N)), 40))
shade = 1.0 + 0.05 * grain + 0.04 * small + 0.06 * mottle   # brightness variation
hue = 0.03 * norm(periodic_blur(rng.standard_normal((N, N)), 25))  # slight yellow/blue shift
img = BASE[None, None, :] * shade[..., None]
img[..., 0] *= 1 + hue
img[..., 2] *= 1 - hue
out = pathlib.Path(__file__).resolve().parent / 'assets' / 'turf.png'
Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).save(out)
print(out, 'mean', img.reshape(-1, 3).mean(0).round(1), 'tile', TILE_M, 'm')
