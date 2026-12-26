"""Procedural PBR texture generator and Filament lighting setup for the R4 Skatepark."""

from __future__ import annotations

import pathlib
import mujoco
import numpy as np
from PIL import Image


def _periodic_value_noise(h: int, w: int, gh: int, gw: int, rng: np.random.Generator) -> np.ndarray:
  """Generate smooth, seamlessly tileable 2D value noise of shape (h, w) in [0, 1]."""
  grid = rng.random((gh, gw), dtype=np.float32)
  # Smooth cubic interpolation (bilinear with Hermite smoothstep)
  ys = np.linspace(0.0, gh, h, endpoint=False, dtype=np.float32)
  xs = np.linspace(0.0, gw, w, endpoint=False, dtype=np.float32)
  y0 = np.floor(ys).astype(np.int32)
  x0 = np.floor(xs).astype(np.int32)
  y1 = (y0 + 1) % gh
  x1 = (x0 + 1) % gw
  fy = ys - y0
  fx = xs - x0
  sy = fy * fy * (3.0 - 2.0 * fy)
  sx = fx * fx * (3.0 - 2.0 * fx)

  g00 = grid[np.ix_(y0, x0)]
  g10 = grid[np.ix_(y1, x0)]
  g01 = grid[np.ix_(y0, x1)]
  g11 = grid[np.ix_(y1, x1)]

  top = g00 * (1.0 - sx[None, :]) + g01 * sx[None, :]
  bot = g10 * (1.0 - sx[None, :]) + g11 * sx[None, :]
  return top * (1.0 - sy[:, None]) + bot * sy[:, None]


def _fbm(
    h: int,
    w: int,
    base_gh: int,
    base_gw: int,
    octaves: int,
    rng: np.random.Generator,
    persistence: float = 0.5,
) -> np.ndarray:
  """Tileable multi-octave fBm noise normalized to [0, 1]."""
  acc = np.zeros((h, w), dtype=np.float32)
  amp = 1.0
  amp_sum = 0.0
  gh, gw = base_gh, base_gw
  for _ in range(octaves):
    acc += amp * _periodic_value_noise(h, w, min(gh, h), min(gw, w), rng)
    amp_sum += amp
    amp *= persistence
    gh *= 2
    gw *= 2
  acc /= max(amp_sum, 1e-6)
  lo, hi = float(acc.min()), float(acc.max())
  if hi - lo > 1e-6:
    acc = (acc - lo) / (hi - lo)
  return acc


def _height_to_normal(height: np.ndarray, strength: float = 2.0) -> np.ndarray:
  """Convert a tileable height map in [0, 1] to a tangent-space RGB normal map [0, 1]."""
  # Periodic Sobel derivatives
  hp = np.roll(height, -1, axis=1)
  hm = np.roll(height, 1, axis=1)
  vp = np.roll(height, -1, axis=0)
  vm = np.roll(height, 1, axis=0)

  dx = (
      (np.roll(hp, -1, axis=0) + 2.0 * hp + np.roll(hp, 1, axis=0))
      - (np.roll(hm, -1, axis=0) + 2.0 * hm + np.roll(hm, 1, axis=0))
  ) * 0.25
  dy = (
      (np.roll(vp, -1, axis=1) + 2.0 * vp + np.roll(vp, 1, axis=1))
      - (np.roll(vm, -1, axis=1) + 2.0 * vm + np.roll(vm, 1, axis=1))
  ) * 0.25

  nx = -dx * strength
  ny = dy * strength
  nz = np.ones_like(height)
  inv_len = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
  rgb = np.stack(
      [nx * inv_len * 0.5 + 0.5, ny * inv_len * 0.5 + 0.5, nz * inv_len * 0.5 + 0.5],
      axis=-1,
  )
  return np.clip(rgb, 0.0, 1.0)


def _save_rgb(path: pathlib.Path, arr: np.ndarray) -> None:
  Image.fromarray(np.clip(arr * 255.0 + 0.5, 0, 255).astype(np.uint8), mode='RGB').save(path)


def _save_gray(path: pathlib.Path, arr: np.ndarray) -> None:
  Image.fromarray(np.clip(arr * 255.0 + 0.5, 0, 255).astype(np.uint8), mode='L').save(path)


def _gen_concrete_plaza(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(101)
  n_macro = _fbm(size, size, 4, 4, 4, rng, 0.55)
  n_fine = _fbm(size, size, 32, 32, 3, rng, 0.5)
  n_speck = rng.random((size, size), dtype=np.float32)
  speck = ((n_speck > 0.96).astype(np.float32) - (n_speck < 0.03).astype(np.float32)) * 0.08

  # Subtle trowel swirl
  y, x = np.mgrid[0:size, 0:size].astype(np.float32) / size
  swirl = 0.5 + 0.5 * np.sin(2.0 * np.pi * (x * 2.0 + 0.18 * n_macro) + 2.0 * np.pi * (y * 2.0 - 0.15 * n_macro))

  # 2x2 expansion joint grooves
  joint_w = 0.008
  dx = np.minimum(np.abs(x - 0.0), np.minimum(np.abs(x - 0.5), np.abs(x - 1.0)))
  dy = np.minimum(np.abs(y - 0.0), np.minimum(np.abs(y - 0.5), np.abs(y - 1.0)))
  joint = np.clip(1.0 - np.minimum(dx, dy) / joint_w, 0.0, 1.0) ** 1.4

  # Slight per-slab tonal variation
  slab_id = (x >= 0.5).astype(np.int32) + 2 * (y >= 0.5).astype(np.int32)
  slab_tint = np.array([0.0, -0.025, 0.02, -0.012], dtype=np.float32)[slab_id]

  # Faint dark urethane wheel scuff streaks
  scuff = _fbm(size, size, 6, 24, 3, rng, 0.5)
  scuff_mask = np.clip((scuff - 0.68) * 3.5, 0.0, 1.0) * 0.12

  base = np.array([0.74, 0.71, 0.66], dtype=np.float32)[None, None, :]
  tone = (0.88 + 0.14 * n_macro + 0.05 * n_fine + 0.03 * swirl + slab_tint + speck - scuff_mask)
  rgb = base * tone[:, :, None]
  # Darken expansion joints
  rgb = rgb * (1.0 - 0.58 * joint[:, :, None]) + np.array([0.24, 0.22, 0.20])[None, None, :] * (0.3 * joint[:, :, None])

  height = 0.65 + 0.18 * n_macro + 0.10 * n_fine + 0.04 * swirl - 0.55 * joint
  normal = _height_to_normal(height, strength=3.0)
  rough = np.clip(0.56 + 0.20 * n_fine + 0.10 * (1.0 - n_macro) - 0.12 * scuff_mask + 0.24 * joint, 0.45, 0.92)

  _save_rgb(tex_dir / 'concrete_plaza_rgb.png', rgb)
  _save_rgb(tex_dir / 'concrete_plaza_normal.png', normal)
  _save_gray(tex_dir / 'concrete_plaza_roughness.png', rough)


def _gen_concrete_bowl(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(102)
  n_macro = _fbm(size, size, 4, 4, 4, rng, 0.5)
  n_fine = _fbm(size, size, 16, 16, 3, rng, 0.45)
  y, x = np.mgrid[0:size, 0:size].astype(np.float32) / size

  # Smooth light warm-grey troweled concrete with subtle wax band near top
  wax_band = np.exp(-((y - 0.88) / 0.09) ** 2) * (0.4 + 0.6 * n_macro)
  base = np.array([0.78, 0.76, 0.72], dtype=np.float32)[None, None, :]
  tone = 0.91 + 0.10 * n_macro + 0.04 * n_fine - 0.18 * wax_band
  rgb = base * tone[:, :, None]

  height = 0.5 + 0.25 * n_macro + 0.12 * n_fine - 0.08 * wax_band
  normal = _height_to_normal(height, strength=1.8)
  rough = np.clip(0.42 + 0.14 * n_fine + 0.08 * n_macro - 0.12 * wax_band, 0.30, 0.68)

  _save_rgb(tex_dir / 'concrete_bowl_rgb.png', rgb)
  _save_rgb(tex_dir / 'concrete_bowl_normal.png', normal)
  _save_gray(tex_dir / 'concrete_bowl_roughness.png', rough)


def _gen_pool_tile(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(103)
  y, x = np.mgrid[0:size, 0:size].astype(np.float32) / size
  nx_tiles, ny_tiles = 8, 4
  tx = (x * nx_tiles) % 1.0
  ty = (y * ny_tiles) % 1.0
  ix = np.floor(x * nx_tiles).astype(np.int32)
  iy = np.floor(y * ny_tiles).astype(np.int32)

  grout_x = np.minimum(tx, 1.0 - tx) < 0.045
  grout_y = np.minimum(ty, 1.0 - ty) < 0.075
  grout = (grout_x | grout_y).astype(np.float32)

  # Subtle per-tile glaze variation
  tile_hash = rng.uniform(-0.07, 0.07, size=(ny_tiles, nx_tiles)).astype(np.float32)
  variation = tile_hash[iy, ix]
  n_glaze = _fbm(size, size, 8, 8, 3, rng, 0.5)

  tile_rgb = np.array([0.08, 0.44, 0.72], dtype=np.float32)[None, None, :] * (0.90 + 0.18 * n_glaze[:, :, None] + variation[:, :, None])
  grout_rgb = np.array([0.80, 0.79, 0.75], dtype=np.float32)[None, None, :] * (0.92 + 0.08 * n_glaze[:, :, None])
  rgb = tile_rgb * (1.0 - grout[:, :, None]) + grout_rgb * grout[:, :, None]

  # Slight bevel around each tile edge
  edge_d = np.minimum(np.minimum(tx, 1.0 - tx) / 0.08, np.minimum(ty, 1.0 - ty) / 0.12)
  height = np.clip(edge_d, 0.0, 1.0) * 0.8 + 0.05 * n_glaze - 0.5 * grout
  normal = _height_to_normal(height, strength=3.5)
  rough = np.clip(0.20 + 0.08 * n_glaze, 0.16, 0.30) * (1.0 - grout) + 0.85 * grout

  _save_rgb(tex_dir / 'pool_tile_rgb.png', rgb)
  _save_rgb(tex_dir / 'pool_tile_normal.png', normal)
  _save_gray(tex_dir / 'pool_tile_roughness.png', rough)


def _gen_graffiti_wall(tex_dir: pathlib.Path, h: int = 512, w: int = 1024) -> None:
  rng = np.random.default_rng(104)
  n_conc = _fbm(h, w, 4, 8, 4, rng, 0.55)
  n_fine = _fbm(h, w, 16, 32, 3, rng, 0.5)
  y, x = np.mgrid[0:h, 0:w].astype(np.float32)
  yn = y / h
  xn = x / w

  # Base weathered concrete wall
  rgb = np.array([0.64, 0.62, 0.59], dtype=np.float32)[None, None, :] * (0.85 + 0.22 * n_conc[:, :, None])

  # Sun-bleached geometric street-art mural bands
  palette = [
      (0.11, 0.55, 0.58),  # teal
      (0.91, 0.41, 0.28),  # coral
      (0.94, 0.72, 0.20),  # ochre
      (0.18, 0.34, 0.68),  # cobalt
      (0.93, 0.89, 0.80),  # cream
  ]
  # Sweeping arcs and stripes
  for idx, col in enumerate(palette):
    cx = (idx + 0.5) / len(palette)
    wave = 0.52 + 0.16 * np.sin(2.0 * np.pi * (xn * 2.0 + idx * 0.37))
    dist = np.abs(yn - wave)
    band = np.clip(1.0 - dist / 0.11, 0.0, 1.0)
    band = np.clip((band - 0.15) * 4.0, 0.0, 1.0)
    alpha = band * (0.68 + 0.22 * n_fine)
    rgb = rgb * (1.0 - alpha[:, :, None]) + np.array(col, dtype=np.float32)[None, None, :] * alpha[:, :, None]

    # Stylized spray circles
    r = np.hypot((xn - cx) * 2.0, yn - (0.38 + 0.18 * (idx % 2)))
    disc = np.clip(1.0 - (r - 0.12) / 0.03, 0.0, 1.0) * 0.55
    rgb = rgb * (1.0 - disc[:, :, None]) + np.array(col, dtype=np.float32)[None, None, :] * disc[:, :, None]

  # Concrete top cap & grime near bottom
  top_cap = (yn < 0.09).astype(np.float32)
  bot_grime = np.clip((yn - 0.78) / 0.22, 0.0, 1.0) * (0.45 + 0.4 * n_conc)
  rgb = rgb * (1.0 - 0.45 * bot_grime[:, :, None])
  rgb = rgb * (1.0 - top_cap[:, :, None]) + (np.array([0.70, 0.68, 0.64])[None, None, :] * (0.9 + 0.1 * n_fine[:, :, None])) * top_cap[:, :, None]

  # Subtle spray speckle
  sp = (rng.random((h, w), dtype=np.float32) > 0.992).astype(np.float32) * 0.3
  rgb = np.clip(rgb + sp[:, :, None], 0.0, 1.0)

  height = 0.5 + 0.30 * n_conc + 0.15 * n_fine + 0.15 * top_cap
  normal = _height_to_normal(height, strength=2.6)
  rough = np.clip(0.68 + 0.20 * n_fine + 0.08 * n_conc - 0.06 * top_cap, 0.52, 0.95)

  _save_rgb(tex_dir / 'graffiti_wall_rgb.png', rgb)
  _save_rgb(tex_dir / 'graffiti_wall_normal.png', normal)
  _save_gray(tex_dir / 'graffiti_wall_roughness.png', rough)


def _gen_steel_coping(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(105)
  # Longitudinal brushed steel streaks
  n_streak = _fbm(size, size, 4, 64, 3, rng, 0.55)
  n_scratch = _fbm(size, size, 8, 96, 2, rng, 0.5)
  n_blotch = _fbm(size, size, 6, 6, 3, rng, 0.5)

  base = np.array([0.74, 0.76, 0.78], dtype=np.float32)[None, None, :]
  tone = 0.80 + 0.20 * n_streak + 0.10 * n_scratch - 0.08 * n_blotch
  rgb = np.clip(base * tone[:, :, None], 0.0, 1.0)

  height = 0.5 + 0.35 * n_streak + 0.20 * n_scratch
  normal = _height_to_normal(height, strength=1.5)
  rough = np.clip(0.20 + 0.18 * n_scratch + 0.06 * n_blotch, 0.18, 0.44)

  _save_rgb(tex_dir / 'steel_coping_rgb.png', rgb)
  _save_rgb(tex_dir / 'steel_coping_normal.png', normal)
  _save_gray(tex_dir / 'steel_coping_roughness.png', rough)


def _gen_curb_yellow(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(106)
  n_macro = _fbm(size, size, 6, 6, 4, rng, 0.55)
  n_chip = _fbm(size, size, 16, 16, 3, rng, 0.6)
  chip_mask = np.clip((n_chip - 0.64) * 5.0, 0.0, 1.0)

  yellow = np.array([0.92, 0.72, 0.12], dtype=np.float32)[None, None, :] * (0.86 + 0.20 * n_macro[:, :, None])
  concrete = np.array([0.62, 0.60, 0.56], dtype=np.float32)[None, None, :] * (0.88 + 0.18 * n_macro[:, :, None])
  scuff = np.clip((_fbm(size, size, 8, 24, 2, rng) - 0.70) * 3.5, 0.0, 1.0) * 0.45

  rgb = yellow * (1.0 - chip_mask[:, :, None]) + concrete * chip_mask[:, :, None]
  rgb = rgb * (1.0 - scuff[:, :, None])

  height = 0.6 + 0.20 * n_macro - 0.25 * chip_mask
  normal = _height_to_normal(height, strength=2.8)
  rough = np.clip(0.45 + 0.22 * n_macro + 0.22 * chip_mask - 0.12 * scuff, 0.35, 0.88)

  _save_rgb(tex_dir / 'curb_yellow_rgb.png', rgb)
  _save_rgb(tex_dir / 'curb_yellow_normal.png', normal)
  _save_gray(tex_dir / 'curb_yellow_roughness.png', rough)


def _gen_asphalt(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(107)
  n_macro = _fbm(size, size, 6, 6, 4, rng, 0.55)
  n_grit = rng.random((size, size), dtype=np.float32)
  n_fine = _fbm(size, size, 32, 32, 3, rng, 0.5)

  base = np.array([0.21, 0.21, 0.22], dtype=np.float32)[None, None, :]
  tone = 0.78 + 0.28 * n_macro + 0.22 * n_grit + 0.12 * n_fine
  rgb = np.clip(base * tone[:, :, None], 0.0, 1.0)

  height = 0.5 * n_grit + 0.3 * n_fine + 0.2 * n_macro
  normal = _height_to_normal(height, strength=3.4)
  rough = np.clip(0.78 + 0.16 * n_fine, 0.74, 0.96)

  _save_rgb(tex_dir / 'asphalt_rgb.png', rgb)
  _save_rgb(tex_dir / 'asphalt_normal.png', normal)
  _save_gray(tex_dir / 'asphalt_roughness.png', rough)


def _gen_grass(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(108)
  n_macro = _fbm(size, size, 4, 4, 4, rng, 0.55)
  n_blade = _fbm(size, size, 32, 32, 3, rng, 0.55)
  n_speck = rng.random((size, size), dtype=np.float32)

  warm_green = np.array([0.28, 0.42, 0.18], dtype=np.float32)[None, None, :]
  dry_olive = np.array([0.42, 0.44, 0.21], dtype=np.float32)[None, None, :]
  rgb = warm_green * (1.0 - 0.45 * n_macro[:, :, None]) + dry_olive * (0.45 * n_macro[:, :, None])
  rgb = rgb * (0.78 + 0.32 * n_blade[:, :, None] + 0.12 * n_speck[:, :, None])

  height = 0.5 * n_blade + 0.3 * n_speck + 0.2 * n_macro
  normal = _height_to_normal(height, strength=2.6)
  rough = np.clip(0.84 + 0.12 * n_blade, 0.80, 0.96)

  _save_rgb(tex_dir / 'grass_rgb.png', rgb)
  _save_rgb(tex_dir / 'grass_normal.png', normal)
  _save_gray(tex_dir / 'grass_roughness.png', rough)


def _gen_wood_bench(tex_dir: pathlib.Path, size: int = 512) -> None:
  rng = np.random.default_rng(109)
  y, x = np.mgrid[0:size, 0:size].astype(np.float32) / size
  n_warp = _fbm(size, size, 4, 8, 3, rng, 0.5)
  grain = 0.5 + 0.5 * np.sin(2.0 * np.pi * (y * 18.0 + 0.8 * n_warp))
  n_fine = _fbm(size, size, 32, 8, 2, rng, 0.5)

  dark_cedar = np.array([0.40, 0.24, 0.13], dtype=np.float32)[None, None, :]
  warm_cedar = np.array([0.62, 0.41, 0.23], dtype=np.float32)[None, None, :]
  rgb = dark_cedar * (1.0 - grain[:, :, None]) + warm_cedar * grain[:, :, None]
  rgb *= (0.88 + 0.20 * n_fine[:, :, None])

  height = 0.5 * grain + 0.3 * n_fine + 0.2 * n_warp
  normal = _height_to_normal(height, strength=2.2)
  rough = np.clip(0.58 + 0.22 * (1.0 - grain) + 0.08 * n_fine, 0.48, 0.88)

  _save_rgb(tex_dir / 'wood_bench_rgb.png', rgb)
  _save_rgb(tex_dir / 'wood_bench_normal.png', normal)
  _save_gray(tex_dir / 'wood_bench_roughness.png', rough)


MATERIAL_SPECS = [
    # (name, tex_repeat, metallic, reflectance, specular, shininess)
    ('concrete_plaza', (9.0, 6.0), 0.0, 0.03, 0.18, 0.25),
    ('concrete_bowl', (2.0, 2.0), 0.0, 0.05, 0.28, 0.40),
    ('pool_tile', (4.0, 1.0), 0.0, 0.18, 0.65, 0.78),
    ('graffiti_wall', (1.0, 1.0), 0.0, 0.02, 0.12, 0.15),
    ('steel_coping', (2.0, 1.0), 0.88, 0.20, 0.85, 0.75),
    ('curb_yellow', (2.0, 1.0), 0.0, 0.03, 0.22, 0.32),
    ('asphalt', (12.0, 12.0), 0.0, 0.01, 0.10, 0.10),
    ('grass', (28.0, 28.0), 0.0, 0.0, 0.05, 0.05),
    ('wood_bench', (2.0, 1.0), 0.0, 0.02, 0.16, 0.22),
]


def ensure_textures(tex_dir: pathlib.Path) -> pathlib.Path:
  """Generate any missing PBR texture sets into tex_dir and return tex_dir."""
  tex_dir.mkdir(parents=True, exist_ok=True)
  generators = {
      'concrete_plaza': _gen_concrete_plaza,
      'concrete_bowl': _gen_concrete_bowl,
      'pool_tile': _gen_pool_tile,
      'graffiti_wall': _gen_graffiti_wall,
      'steel_coping': _gen_steel_coping,
      'curb_yellow': _gen_curb_yellow,
      'asphalt': _gen_asphalt,
      'grass': _gen_grass,
      'wood_bench': _gen_wood_bench,
  }
  for name, fn in generators.items():
    rgb_p = tex_dir / f'{name}_rgb.png'
    nrm_p = tex_dir / f'{name}_normal.png'
    rgh_p = tex_dir / f'{name}_roughness.png'
    if not (rgb_p.exists() and nrm_p.exists() and rgh_p.exists()):
      fn(tex_dir)
    elif name == 'concrete_plaza':
      # Regenerate if legacy 1024x1024 cache exists for faster WebGL upload
      with Image.open(rgb_p) as im:
        if im.size[0] > 512:
          fn(tex_dir)
  return tex_dir


def register_pbr_materials(spec: mujoco.MjSpec, tex_dir: pathlib.Path) -> None:
  """Register golden-hour skybox, lights, and all skatepark PBR materials on spec."""
  ensure_textures(tex_dir)

  # Visual atmosphere: golden-hour California skatepark
  spec.visual.quality.shadowsize = 2048
  spec.visual.map.znear = 0.05
  spec.visual.map.zfar = 120.0
  spec.visual.map.fogstart = 26.0
  spec.visual.map.fogend = 85.0
  spec.visual.headlight.ambient = [0.24, 0.25, 0.28]
  spec.visual.headlight.diffuse = [0.30, 0.29, 0.27]
  spec.visual.headlight.specular = [0.10, 0.10, 0.10]
  spec.visual.rgba.haze = [0.78, 0.72, 0.64, 1.0]
  spec.visual.rgba.fog = [0.78, 0.72, 0.64, 1.0]
  spec.visual.global_.azimuth = -132.0
  spec.visual.global_.elevation = -27.0
  spec.visual.global_.offwidth = 1280
  spec.visual.global_.offheight = 720

  # Skybox gradient (sunlit azure zenith -> warm golden-peach horizon)
  spec.add_texture(
      name='sky_golden',
      type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
      builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
      rgb1=[0.24, 0.48, 0.80],
      rgb2=[0.95, 0.78, 0.60],
      width=512,
      height=3072,
  )

  # Key directional golden-hour sun with crisp shadows
  spec.worldbody.add_light(
      name='sun_key',
      pos=[14.0, -11.0, 12.0],
      dir=[-0.62, 0.46, -0.63],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
      diffuse=[0.98, 0.87, 0.72],
      specular=[0.45, 0.40, 0.34],
      ambient=[0.08, 0.09, 0.12],
      castshadow=True,
  )
  # Cool sky fill (no shadow)
  spec.worldbody.add_light(
      name='sky_fill',
      pos=[-10.0, 12.0, 14.0],
      dir=[0.45, -0.55, -0.70],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
      diffuse=[0.26, 0.34, 0.48],
      specular=[0.05, 0.06, 0.08],
      ambient=[0.0, 0.0, 0.0],
      castshadow=False,
  )
  # Subtle warm concrete bounce fill (no shadow)
  spec.worldbody.add_light(
      name='ground_bounce',
      pos=[0.0, 0.0, -4.0],
      dir=[0.0, 0.2, 1.0],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
      diffuse=[0.16, 0.13, 0.10],
      specular=[0.0, 0.0, 0.0],
      ambient=[0.0, 0.0, 0.0],
      castshadow=False,
  )

  srgb = mujoco.mjtColorSpace.mjCOLORSPACE_SRGB
  linear = mujoco.mjtColorSpace.mjCOLORSPACE_LINEAR

  for name, (rx, ry), metallic, reflectance, specular, shininess in MATERIAL_SPECS:
    rgb_file = f'{name}_rgb.png'
    nrm_file = f'{name}_normal.png'
    rgh_file = f'{name}_roughness.png'
    spec.add_texture(
        name=f'{name}_rgb',
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        file=rgb_file,
        colorspace=srgb,
    )
    spec.add_texture(
        name=f'{name}_normal',
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        file=nrm_file,
        colorspace=linear,
    )
    spec.add_texture(
        name=f'{name}_roughness',
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        file=rgh_file,
        colorspace=linear,
    )
    # CRITICAL Filament PBR rule: roughness=1.0 when roughness texture is attached
    mat = spec.add_material(
        name=name,
        texrepeat=[rx, ry],
        texuniform=False,
        metallic=metallic,
        roughness=1.0,
        reflectance=reflectance,
        specular=specular,
        shininess=shininess,
    )
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = f'{name}_rgb'
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_NORMAL] = f'{name}_normal'
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_ROUGHNESS] = f'{name}_roughness'

  # Simple clean PBR materials for park props & foliage
  prop_mats = [
      ('park_metal_dark', [0.16, 0.17, 0.19, 1.0], 0.72, 0.38, 0.45),
      ('planter_concrete', [0.58, 0.56, 0.52, 1.0], 0.0, 0.80, 0.12),
      ('tree_bark', [0.32, 0.23, 0.16, 1.0], 0.0, 0.92, 0.06),
      ('foliage_a', [0.22, 0.42, 0.19, 1.0], 0.0, 0.82, 0.10),
      ('foliage_b', [0.29, 0.49, 0.22, 1.0], 0.0, 0.80, 0.10),
      ('foliage_c', [0.18, 0.36, 0.17, 1.0], 0.0, 0.84, 0.08),
      ('cone_orange', [0.95, 0.34, 0.08, 1.0], 0.0, 0.48, 0.35),
      ('skate_deck_a', [0.85, 0.24, 0.22, 1.0], 0.0, 0.45, 0.40),
      ('skate_deck_b', [0.16, 0.58, 0.78, 1.0], 0.0, 0.45, 0.40),
      ('lamp_glow', [1.0, 0.94, 0.80, 1.0], 0.0, 0.15, 0.80),
  ]
  for name, rgba, metallic, roughness, specular in prop_mats:
    m = spec.add_material(
        name=name,
        rgba=rgba,
        metallic=metallic,
        roughness=roughness,
        specular=specular,
    )
    if name == 'lamp_glow':
      m.emission = 0.85
