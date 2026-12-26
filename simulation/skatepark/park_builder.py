"""Procedural photorealistic-ish skatepark geometry and walkable navigation layout."""

from __future__ import annotations

import math
import pathlib
import mujoco
import numpy as np


# Skatepark half-extents (plaza slab spans x in [-9, 9], y in [-6, 6], physics top z = 0)
PLAZA_HX = 9.0
PLAZA_HY = 6.0

# Hero feature constants shared by geometry generation and SkateparkLayout queries
PYR_CX, PYR_CY = 0.0, -0.3
PYR_DX, PYR_DY = 1.20, 0.90  # flat deck half-extents -> 2.4m x 1.8m
PYR_H = 0.36
PYR_RUN = 1.60  # slope = atan(0.36 / 1.60) = 12.68 deg (easily walkable by R4!)

# Twin curved quarter-pipes
EAST_QP_X0 = 5.45  # transition toe x (faces -X toward plaza)
EAST_QP_Y0, EAST_QP_Y1 = -2.4, 2.4
EAST_QP_H = 1.15
EAST_QP_R = 1.35
EAST_QP_DECK = 1.05

WEST_QP_X0 = -5.45  # transition toe x (faces +X toward plaza)
WEST_QP_Y0, WEST_QP_Y1 = -4.4, 0.0
WEST_QP_H = 1.05
WEST_QP_R = 1.25
WEST_QP_DECK = 1.05

# North-West recessed mini-bowl (south side has a gentle 12-deg roll-in ramp)
BOWL_X0, BOWL_X1 = -7.8, -2.6
BOWL_Y0, BOWL_Y1 = 0.8, 5.0
BOWL_H = 0.48
BOWL_FLOOR_Z = 0.0
BOWL_R = 0.58
BOWL_ROLLIN_X0, BOWL_ROLLIN_X1 = -6.0, -4.4
BOWL_ROLLIN_Y_TOP = 0.80
BOWL_ROLLIN_RUN = 2.15  # 0.48 / 2.15 -> 12.58 deg

# South-Central manual pad & two-tier grind ledge
MPAD_X0, MPAD_X1 = -3.3, -1.0
MPAD_Y0, MPAD_Y1 = -4.7, -3.4
MPAD_H = 0.16
MPAD_RAMP_RUN = 0.78  # 0.16 / 0.78 -> 11.6 deg on +X side
LEDGE_Y0, LEDGE_Y1 = -4.7, -4.25
LEDGE_H = 0.34

# North-East 3-step skate stair set & roll-up bank
STAIR_X0, STAIR_X1 = 2.2, 5.1
STAIR_Y0, STAIR_Y1 = 2.3, 4.4
STAIR_H = 0.42
STAIR_DECK_X0, STAIR_DECK_X1 = 3.6, 4.2

# South-East mellow pump rollers
ROLL_X0, ROLL_X1 = 2.2, 5.4
ROLL_Y0, ROLL_Y1 = -4.6, -2.6
ROLL_H = 0.21

# Plaza street furniture
CURB_POS = (-3.75, -0.55)
CURB_HSIZE = (0.18, 0.95, 0.07)
RAIL_POS = (3.55, -0.55)
RAIL_HALF_LEN = 0.95
RAIL_H = 0.24

# Shared contact parameters (solref[0] >= 2.5 * dt for dt=0.004)
COL_SOLREF = [0.010, 1.0]
COL_SOLIMP = [0.95, 0.99, 0.001, 0.5, 2.0]
COL_FRICTION = [0.88, 0.008, 0.001]


def _write_obj(path: pathlib.Path, verts: np.ndarray, uvs: np.ndarray, faces: np.ndarray) -> None:
  """Write a triangle mesh OBJ with smooth vertex normals and UVs."""
  normals = np.zeros_like(verts, dtype=np.float64)
  v0 = verts[faces[:, 0]]
  v1 = verts[faces[:, 1]]
  v2 = verts[faces[:, 2]]
  fn = np.cross(v1 - v0, v2 - v0)
  for k in range(3):
    np.add.at(normals, faces[:, k], fn)
  lens = np.linalg.norm(normals, axis=1, keepdims=True)
  normals = normals / np.maximum(lens, 1e-8)

  lines = ['# Procedural skatepark mesh']
  for v in verts:
    lines.append(f'v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}')
  for uv in uvs:
    lines.append(f'vt {uv[0]:.5f} {uv[1]:.5f}')
  for n in normals:
    lines.append(f'vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}')
  for f in faces + 1:
    lines.append(f'f {f[0]}/{f[0]}/{f[0]} {f[1]}/{f[1]}/{f[1]} {f[2]}/{f[2]}/{f[2]}')
  path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def _write_convex_obj(path: pathlib.Path, verts: np.ndarray, faces: np.ndarray) -> None:
  """Write a closed convex collision mesh OBJ (vertices + faces only)."""
  lines = ['# Solid convex collision mesh']
  for v in verts:
    lines.append(f'v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}')
  for f in faces + 1:
    lines.append(f'f {f[0]} {f[1]} {f[2]}')
  path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def _add_convex_col_mesh(
    spec: mujoco.MjSpec,
    parent,
    name: str,
    obj_path: pathlib.Path,
    rgba=(0.25, 0.55, 0.90, 0.45),
) -> None:
  spec.add_mesh(
      name=f'{name}_mesh',
      file=obj_path.name,
      inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX,
      maxhullvert=64,
  )
  parent.add_geom(
      name=f'{name}_col',
      type=mujoco.mjtGeom.mjGEOM_MESH,
      meshname=f'{name}_mesh',
      group=3,
      contype=1,
      conaffinity=1,
      rgba=rgba,
      friction=COL_FRICTION,
      solref=COL_SOLREF,
      solimp=COL_SOLIMP,
  )


def _write_wedge_x_col(path: pathlib.Path, x_low: float, x_high: float, y0: float, y1: float, z_bot: float, z_top: float) -> None:
  """Solid closed convex ramp wedge rising from z_bot at x_low to z_top at x_high."""
  verts = np.array([
      [x_low, y0, z_bot],
      [x_high, y0, z_bot],
      [x_high, y0, z_top],
      [x_low, y1, z_bot],
      [x_high, y1, z_bot],
      [x_high, y1, z_top],
  ], dtype=np.float64)
  faces = np.array([
      [0, 1, 2],
      [3, 5, 4],
      [0, 3, 4], [0, 4, 1],
      [1, 4, 5], [1, 5, 2],
      [0, 2, 5], [0, 5, 3],
  ], dtype=np.int32)
  _write_convex_obj(path, verts, faces)


def _write_trapezoid_x_col(path: pathlib.Path, x0: float, x1: float, y0: float, y1: float, z_bot: float, z0: float, z1: float) -> None:
  """Solid closed convex segment prism from z_bot up to sloped top z0->z1 along X."""
  verts = np.array([
      [x0, y0, z_bot], [x1, y0, z_bot], [x1, y0, z1], [x0, y0, z0],
      [x0, y1, z_bot], [x1, y1, z_bot], [x1, y1, z1], [x0, y1, z0],
  ], dtype=np.float64)
  faces = np.array([
      [0, 1, 2], [0, 2, 3],  # -Y side
      [4, 6, 5], [4, 7, 6],  # +Y side
      [0, 5, 1], [0, 4, 5],  # bottom
      [3, 2, 6], [3, 6, 7],  # top slope
      [0, 3, 7], [0, 7, 4],  # x0 side
      [1, 5, 6], [1, 6, 2],  # x1 side
  ], dtype=np.int32)
  _write_convex_obj(path, verts, faces)


def _build_quarter_pipe_mesh(
    path: pathlib.Path,
    width: float,
    height: float,
    radius: float,
    n_seg: int = 16,
) -> list[tuple[float, float]]:
  """Build a quarter-pipe curved ramp mesh along local +X (toe at x=0, curving up)."""
  theta_max = math.acos(max(-1.0, min(1.0, 1.0 - height / radius)))
  profile: list[tuple[float, float]] = []
  for i in range(n_seg + 1):
    th = theta_max * (i / n_seg)
    profile.append((radius * math.sin(th), radius * (1.0 - math.cos(th))))

  verts = []
  uvs = []
  faces = []
  arc = 0.0
  hw = width * 0.5
  for i, (px, pz) in enumerate(profile):
    if i > 0:
      arc += math.hypot(px - profile[i - 1][0], pz - profile[i - 1][1])
    verts.append([px, -hw, pz])
    verts.append([px, hw, pz])
    uvs.append([0.0, arc * 0.55])
    uvs.append([width * 0.55, arc * 0.55])
  for i in range(n_seg):
    a = 2 * i
    b = 2 * i + 1
    c = 2 * i + 2
    d = 2 * i + 3
    faces.append([a, c, d])
    faces.append([a, d, b])

  _write_obj(path, np.array(verts, dtype=np.float64), np.array(uvs, dtype=np.float64), np.array(faces, dtype=np.int32))
  return profile


def _build_pump_rollers_mesh(path: pathlib.Path, lx: float, ly: float, height: float, nx: int = 40, ny: int = 8) -> None:
  """Build a smooth two-hump concrete pump roller mesh centered at origin."""
  xs = np.linspace(-lx * 0.5, lx * 0.5, nx)
  ys = np.linspace(-ly * 0.5, ly * 0.5, ny)
  verts = []
  uvs = []
  for j, y in enumerate(ys):
    for i, x in enumerate(xs):
      u = (x + lx * 0.5) / lx
      z = height * (0.5 - 0.5 * math.cos(4.0 * math.pi * u)) * (0.85 + 0.15 * math.sin(math.pi * u))
      verts.append([x, y, z])
      uvs.append([(x + lx * 0.5) * 0.5, (y + ly * 0.5) * 0.5])
  faces = []
  for j in range(ny - 1):
    for i in range(nx - 1):
      a = j * nx + i
      b = a + 1
      c = a + nx
      d = c + 1
      faces.append([a, b, d])
      faces.append([a, d, c])
  _write_obj(path, np.array(verts, dtype=np.float64), np.array(uvs, dtype=np.float64), np.array(faces, dtype=np.int32))


def _build_pyramid_meshes(vis_path: pathlib.Path, col_path: pathlib.Path, dx: float, dy: float, run: float, height: float) -> None:
  """Build seamless mitered hip pyramid visual mesh + ONE solid closed convex frustum collider."""
  ox, oy = dx + run, dy + run
  verts = np.array([
      [-dx, -dy, height],
      [dx, -dy, height],
      [dx, dy, height],
      [-dx, dy, height],
      [-ox, -oy, 0.0],
      [ox, -oy, 0.0],
      [ox, oy, 0.0],
      [-ox, oy, 0.0],
  ], dtype=np.float64)
  uvs = np.column_stack([verts[:, 0] * 0.35 + 0.5, verts[:, 1] * 0.35 + 0.5])
  faces = np.array([
      [0, 1, 2], [0, 2, 3],
      [4, 5, 1], [4, 1, 0],
      [5, 6, 2], [5, 2, 1],
      [6, 7, 3], [6, 3, 2],
      [7, 4, 0], [7, 0, 3],
  ], dtype=np.int32)
  # Flat-shaded visual mesh
  flat_v = []
  flat_uv = []
  flat_f = []
  for tri in faces:
    base_i = len(flat_v)
    for vi in tri:
      flat_v.append(verts[vi])
      flat_uv.append(uvs[vi])
    flat_f.append([base_i, base_i + 1, base_i + 2])
  _write_obj(vis_path, np.array(flat_v), np.array(flat_uv), np.array(flat_f, dtype=np.int32))

  # Closed solid convex frustum collider extending solidly down to z=-0.02
  cverts = verts.copy()
  cverts[4:8, 2] = -0.02
  cfaces = np.vstack([faces, [[4, 7, 6], [4, 6, 5]]]).astype(np.int32)
  _write_convex_obj(col_path, cverts, cfaces)


def _pyramid_height(x: float, y: float) -> float:
  dx = max(0.0, abs(x - PYR_CX) - PYR_DX)
  dy = max(0.0, abs(y - PYR_CY) - PYR_DY)
  d = max(dx, dy)
  if d <= 0.0:
    return PYR_H
  if d >= PYR_RUN:
    return 0.0
  return PYR_H * (1.0 - d / PYR_RUN)


def _roller_height(x: float, y: float) -> float:
  if not (ROLL_X0 <= x <= ROLL_X1 and ROLL_Y0 <= y <= ROLL_Y1):
    return 0.0
  u = (x - ROLL_X0) / (ROLL_X1 - ROLL_X0)
  return ROLL_H * (0.5 - 0.5 * math.cos(4.0 * math.pi * u)) * (0.85 + 0.15 * math.sin(math.pi * u))


class SkateparkLayout:
  """Walkable surface height, spawn sampling, waypoint generation, and repulsion queries."""

  def surface_height(self, x: float, y: float) -> float:
    pz = _pyramid_height(x, y)
    if pz > 0.0:
      return pz
    rz = _roller_height(x, y)
    if rz > 0.0:
      return rz
    if MPAD_X0 <= x <= MPAD_X1 and MPAD_Y0 <= y <= MPAD_Y1:
      if y <= LEDGE_Y1:
        return LEDGE_H
      return MPAD_H
    if MPAD_X1 < x <= MPAD_X1 + MPAD_RAMP_RUN and LEDGE_Y1 < y <= MPAD_Y1:
      return MPAD_H * (1.0 - (x - MPAD_X1) / MPAD_RAMP_RUN)
    return 0.0

  def is_walkable_spawn(self, x: float, y: float) -> bool:
    if abs(x) > 7.4 or abs(y) > 4.9:
      return False
    if x > EAST_QP_X0 - 0.55 and (EAST_QP_Y0 - 0.45) <= y <= (EAST_QP_Y1 + 0.45):
      return False
    if x < WEST_QP_X0 + 0.55 and (WEST_QP_Y0 - 0.45) <= y <= (WEST_QP_Y1 + 0.45):
      return False
    if BOWL_X0 - 0.35 <= x <= BOWL_X1 + 0.35 and BOWL_Y0 - 0.35 <= y <= BOWL_Y1 + 0.35:
      if not (BOWL_X0 + 1.05 <= x <= BOWL_X1 - 1.05 and BOWL_Y0 + 0.7 <= y <= BOWL_Y1 - 1.05):
        return False
    if STAIR_X0 - 0.45 <= x <= STAIR_X1 + 0.45 and STAIR_Y0 - 0.45 <= y <= STAIR_Y1 + 0.45:
      return False
    if MPAD_X0 - 0.38 <= x <= MPAD_X1 + 0.38 and MPAD_Y0 - 0.38 <= y <= MPAD_Y1 + 0.38:
      return False
    if abs(x - CURB_POS[0]) < CURB_HSIZE[0] + 0.45 and abs(y - CURB_POS[1]) < CURB_HSIZE[1] + 0.45:
      return False
    if abs(x - RAIL_POS[0]) < RAIL_HALF_LEN + 0.48 and abs(y - RAIL_POS[1]) < 0.48:
      return False
    if (PYR_CX + 0.1) <= x <= (PYR_CX + PYR_DX + 0.25) and (PYR_CY + 0.35) <= y <= (PYR_CY + PYR_DY + 0.25):
      return False
    return True

  def sample_spawn_poses(self, n: int, rng: np.random.Generator) -> list[tuple[float, float, float, float]]:
    """Rejection-sample n well-separated (x, y, z_surface, yaw) walkable spawn poses."""
    poses: list[tuple[float, float, float, float]] = []
    min_dist = 0.90 if n <= 20 else 0.72
    for attempt in range(25000):
      if len(poses) >= n:
        break
      if attempt == 6000:
        min_dist = 0.62
      elif attempt == 12000:
        min_dist = 0.54
      x = float(rng.uniform(-7.0, 5.0))
      y = float(rng.uniform(-4.6, 4.5))
      if not self.is_walkable_spawn(x, y):
        continue
      ok = True
      for px, py, _, _ in poses:
        if math.hypot(x - px, y - py) < min_dist:
          ok = False
          break
      if ok:
        z = self.surface_height(x, y)
        yaw = float(rng.uniform(-math.pi, math.pi))
        poses.append((x, y, z, yaw))
    idx = 0
    while len(poses) < n:
      gx = -4.5 + (idx % 10) * 0.9
      gy = -2.2 + (idx // 10) * 0.9
      poses.append((gx, gy, self.surface_height(gx, gy), float(rng.uniform(-math.pi, math.pi))))
      idx += 1
    return poses

  def sample_waypoint(self, rng: np.random.Generator) -> np.ndarray:
    """Return a random walkable (x, y) waypoint across the skatepark."""
    for _ in range(200):
      x = float(rng.uniform(-6.8, 4.8))
      y = float(rng.uniform(-4.5, 4.4))
      if self.is_walkable_spawn(x, y):
        return np.array([x, y], dtype=np.float64)
    return np.array([0.0, -2.0], dtype=np.float64)

  def sample_far_waypoint(
      self,
      origin_xy: np.ndarray,
      rng: np.random.Generator,
      min_dist: float = 4.0,
      prefer_dir: np.ndarray | None = None,
  ) -> np.ndarray:
    """Sample a walkable waypoint at least min_dist away so robots hold heading longer."""
    ox, oy = float(origin_xy[0]), float(origin_xy[1])
    best = None
    best_dist = -1.0
    for _ in range(180):
      x = float(rng.uniform(-6.8, 4.8))
      y = float(rng.uniform(-4.5, 4.4))
      if not self.is_walkable_spawn(x, y):
        continue
      dx, dy = x - ox, y - oy
      d = math.hypot(dx, dy)
      if prefer_dir is not None and d > 0.5:
        if (dx * float(prefer_dir[0]) + dy * float(prefer_dir[1])) / d < 0.15:
          continue
      if d >= min_dist:
        return np.array([x, y], dtype=np.float64)
      if d > best_dist:
        best_dist = d
        best = np.array([x, y], dtype=np.float64)
    return best if best is not None else self.sample_waypoint(rng)

  def obstacle_repulsion(self, xy: np.ndarray) -> np.ndarray:
    """Vectorized (N, 2) repulsive steering vectors away from walls & steep obstacles."""
    x = xy[:, 0]
    y = xy[:, 1]
    fx = np.zeros_like(x)
    fy = np.zeros_like(y)

    def _repel_box(x0: float, x1: float, y0: float, y1: float, margin: float, strength: float) -> None:
      cx = np.clip(x, x0, x1)
      cy = np.clip(y, y0, y1)
      dx = x - cx
      dy = y - cy
      dist = np.hypot(dx, dy)
      mask = (dist < margin) & (dist > 1e-4)
      push = np.where(mask, strength * (1.0 - dist / margin) / np.maximum(dist, 1e-4), 0.0)
      fx[:] += dx * push
      fy[:] += dy * push
      inside = dist <= 1e-4
      if np.any(inside):
        dl = np.abs(x - x0)
        dr = np.abs(x1 - x)
        db = np.abs(y - y0)
        dt = np.abs(y1 - y)
        m = np.minimum(np.minimum(dl, dr), np.minimum(db, dt))
        fx[inside & (m == dl)] -= strength
        fx[inside & (m == dr)] += strength
        fy[inside & (m == db)] -= strength
        fy[inside & (m == dt)] += strength

    # Soft perimeter wall keep-in
    fx += np.where(x < -6.8, 1.8 * (-6.8 - x), 0.0)
    fx -= np.where(x > 4.8, 1.8 * (x - 4.8), 0.0)
    fy += np.where(y < -4.6, 1.8 * (-4.6 - y), 0.0)
    fy -= np.where(y > 4.5, 1.8 * (y - 4.5), 0.0)

    # Quarter pipes
    _repel_box(EAST_QP_X0 - 0.15, PLAZA_HX, EAST_QP_Y0 - 0.1, EAST_QP_Y1 + 0.1, 0.85, 2.2)
    _repel_box(-PLAZA_HX, WEST_QP_X0 + 0.15, WEST_QP_Y0 - 0.1, WEST_QP_Y1 + 0.1, 0.85, 2.2)

    # Bowl curved walls
    _repel_box(BOWL_X0 - 0.2, BOWL_X0 + 0.85, BOWL_Y0 - 0.2, BOWL_Y1 + 0.2, 0.65, 2.0)
    _repel_box(BOWL_X0 - 0.2, BOWL_X1 + 0.2, BOWL_Y1 - 0.85, BOWL_Y1 + 0.2, 0.65, 2.0)
    _repel_box(BOWL_X1 - 0.85, BOWL_X1 + 0.2, BOWL_Y0 - 0.2, BOWL_Y1 + 0.2, 0.65, 2.0)
    _repel_box(BOWL_X0 - 0.2, BOWL_ROLLIN_X0 - 0.05, BOWL_Y0 - 0.2, BOWL_Y0 + 0.6, 0.55, 1.8)
    _repel_box(BOWL_ROLLIN_X1 + 0.05, BOWL_X1 + 0.2, BOWL_Y0 - 0.2, BOWL_Y0 + 0.6, 0.55, 1.8)

    # Stair set & manual pad
    _repel_box(STAIR_X0 - 0.1, STAIR_X1 + 0.1, STAIR_Y0 - 0.1, STAIR_Y1 + 0.1, 0.70, 2.0)
    _repel_box(MPAD_X0 - 0.1, MPAD_X1 + 0.1, MPAD_Y0 - 0.1, MPAD_Y1 + 0.1, 0.58, 1.7)

    # Street furniture
    _repel_box(
        CURB_POS[0] - CURB_HSIZE[0],
        CURB_POS[0] + CURB_HSIZE[0],
        CURB_POS[1] - CURB_HSIZE[1],
        CURB_POS[1] + CURB_HSIZE[1],
        0.55,
        1.8,
    )
    _repel_box(
        RAIL_POS[0] - RAIL_HALF_LEN,
        RAIL_POS[0] + RAIL_HALF_LEN,
        RAIL_POS[1] - 0.12,
        RAIL_POS[1] + 0.12,
        0.55,
        1.8,
    )
    return np.column_stack([fx, fy])


def _add_vis_box(parent, name: str, pos, size, material: str, quat=None, euler=None) -> None:
  kw = {'name': name, 'type': mujoco.mjtGeom.mjGEOM_BOX, 'pos': pos, 'size': size,
        'material': material, 'group': 2, 'contype': 0, 'conaffinity': 0, 'mass': 0, 'density': 0}
  if quat is not None:
    kw['quat'] = quat
  elif euler is not None:
    kw['euler'] = euler
  parent.add_geom(**kw)


def _add_col_box(parent, name: str, pos, size, quat=None, euler=None, rgba=(0.2, 0.75, 0.35, 0.45)) -> None:
  kw = {'name': name, 'type': mujoco.mjtGeom.mjGEOM_BOX, 'pos': pos, 'size': size,
        'group': 3, 'contype': 1, 'conaffinity': 1, 'rgba': rgba,
        'friction': COL_FRICTION, 'solref': COL_SOLREF, 'solimp': COL_SOLIMP}
  if quat is not None:
    kw['quat'] = quat
  elif euler is not None:
    kw['euler'] = euler
  parent.add_geom(**kw)


def _add_rail_cylinder(parent, name: str, p1, p2, radius: float, material: str, collide: bool = True) -> None:
  parent.add_geom(
      name=f'{name}_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      fromto=[*p1, *p2],
      size=[radius, 0.0, 0.0],
      material=material,
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  if collide:
    parent.add_geom(
        name=f'{name}_col',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        fromto=[*p1, *p2],
        size=[radius, 0.0, 0.0],
        group=3,
        contype=1,
        conaffinity=1,
        rgba=[0.25, 0.55, 0.90, 0.45],
        friction=[0.65, 0.01, 0.001],
        solref=COL_SOLREF,
        solimp=COL_SOLIMP,
    )


def _add_quarter_pipe(
    spec: mujoco.MjSpec,
    mesh_dir: pathlib.Path,
    name: str,
    pos: tuple[float, float, float],
    yaw_rad: float,
    width: float,
    height: float,
    radius: float,
    deck_depth: float,
) -> None:
  """Add a curved quarter-pipe with smooth visual mesh, solid wedge colliders, coping & rear rail."""
  obj_path = mesh_dir / f'{name}.obj'
  profile = _build_quarter_pipe_mesh(obj_path, width, height, radius, n_seg=16)
  spec.add_mesh(
      name=f'{name}_mesh',
      file=f'{name}.obj',
      inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL,
  )
  body = spec.worldbody.add_body(
      name=name,
      pos=list(pos),
      quat=[math.cos(yaw_rad * 0.5), 0.0, 0.0, math.sin(yaw_rad * 0.5)],
  )
  body.add_geom(
      name=f'{name}_vis',
      type=mujoco.mjtGeom.mjGEOM_MESH,
      meshname=f'{name}_mesh',
      material='concrete_bowl',
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  # Solid convex trapezoid colliders extending down to z = -0.02 (zero hollow undersides!)
  hw = width * 0.5
  for i in range(0, len(profile) - 1, 2):
    x0, z0 = profile[i]
    x1, z1 = profile[min(i + 2, len(profile) - 1)]
    col_obj = mesh_dir / f'{name}_seg_{i}_col.obj'
    _write_trapezoid_x_col(col_obj, x0, x1, -hw, hw, -0.02, z0, z1)
    _add_convex_col_mesh(spec, body, f'{name}_seg_{i}', col_obj)

  end_x = profile[-1][0]
  _add_vis_box(body, f'{name}_deck_vis', [end_x + deck_depth * 0.5, 0.0, height * 0.5], [deck_depth * 0.5, hw, height * 0.5], 'concrete_bowl')
  _add_col_box(body, f'{name}_deck_col', [end_x + deck_depth * 0.5, 0.0, height * 0.5], [deck_depth * 0.5, hw, height * 0.5])

  for side, sy in (('l', -hw - 0.06), ('r', hw + 0.06)):
    _add_vis_box(body, f'{name}_cheek_{side}_vis', [end_x * 0.55, sy, height * 0.42], [end_x * 0.52, 0.06, height * 0.42], 'concrete_bowl')
    _add_col_box(body, f'{name}_cheek_{side}_col', [end_x * 0.55, sy, height * 0.42], [end_x * 0.52, 0.06, height * 0.42])

  _add_rail_cylinder(body, f'{name}_coping', [end_x - 0.01, -hw, height], [end_x - 0.01, hw, height], 0.032, 'steel_coping', collide=True)

  rx = end_x + deck_depth - 0.06
  for py in (-hw + 0.08, 0.0, hw - 0.08):
    _add_rail_cylinder(body, f'{name}_post_{py:.1f}', [rx, py, height], [rx, py, height + 0.85], 0.022, 'park_metal_dark', collide=False)
  _add_rail_cylinder(body, f'{name}_toprail', [rx, -hw + 0.08, height + 0.85], [rx, hw - 0.08, height + 0.85], 0.022, 'steel_coping', collide=False)
  _add_rail_cylinder(body, f'{name}_midrail', [rx, -hw + 0.08, height + 0.44], [rx, hw - 0.08, height + 0.44], 0.016, 'park_metal_dark', collide=False)


def _add_tree(parent, name: str, x: float, y: float, z0: float, scale: float = 1.0) -> None:
  trunk_h = 1.35 * scale
  parent.add_geom(
      name=f'{name}_trunk',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      fromto=[x, y, z0, x + 0.04 * scale, y - 0.02 * scale, z0 + trunk_h],
      size=[0.095 * scale, 0.0, 0.0],
      material='tree_bark',
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  clusters = [
      (0.0, 0.0, trunk_h + 0.48 * scale, 0.72 * scale, 0.68 * scale, 0.54 * scale, 'foliage_a'),
      (0.36 * scale, 0.24 * scale, trunk_h + 0.30 * scale, 0.48 * scale, 0.46 * scale, 0.40 * scale, 'foliage_b'),
      (-0.34 * scale, -0.22 * scale, trunk_h + 0.34 * scale, 0.52 * scale, 0.46 * scale, 0.42 * scale, 'foliage_c'),
      (-0.18 * scale, 0.34 * scale, trunk_h + 0.58 * scale, 0.46 * scale, 0.44 * scale, 0.38 * scale, 'foliage_b'),
      (0.22 * scale, -0.32 * scale, trunk_h + 0.52 * scale, 0.42 * scale, 0.44 * scale, 0.36 * scale, 'foliage_a'),
  ]
  for i, (ox, oy, oz, rx, ry, rz, mat) in enumerate(clusters):
    parent.add_geom(
        name=f'{name}_leaf_{i}',
        type=mujoco.mjtGeom.mjGEOM_ELLIPSOID,
        pos=[x + ox, y + oy, z0 + oz],
        size=[rx, ry, rz],
        material=mat,
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )


def _add_bench(parent, name: str, x: float, y: float, yaw_deg: float) -> None:
  b = parent.add_body(
      name=name,
      pos=[x, y, 0.0],
      quat=[math.cos(math.radians(yaw_deg) * 0.5), 0.0, 0.0, math.sin(math.radians(yaw_deg) * 0.5)],
  )
  for side, sx in (('l', -0.68), ('r', 0.68)):
    _add_vis_box(b, f'{name}_leg_{side}', [sx, 0.0, 0.21], [0.04, 0.20, 0.21], 'park_metal_dark')
  for i, sy in enumerate((-0.14, 0.0, 0.14)):
    _add_vis_box(b, f'{name}_slat_{i}', [0.0, sy, 0.435], [0.85, 0.055, 0.02], 'wood_bench')
  _add_col_box(b, f'{name}_col', [0.0, 0.0, 0.23], [0.86, 0.22, 0.23])


def _add_skateboard_prop(parent, name: str, x: float, y: float, z: float, yaw_deg: float, deck_mat: str) -> None:
  b = parent.add_body(
      name=name,
      pos=[x, y, z],
      euler=[0.28, 0.0, math.radians(yaw_deg)],
  )
  _add_vis_box(b, f'{name}_deck', [0.0, 0.0, 0.0], [0.38, 0.10, 0.008], deck_mat)
  for i, tx in enumerate((-0.24, 0.24)):
    for j, ty in enumerate((-0.075, 0.075)):
      b.add_geom(
          name=f'{name}_wheel_{i}_{j}',
          type=mujoco.mjtGeom.mjGEOM_CYLINDER,
          pos=[tx, ty, -0.04],
          size=[0.026, 0.014, 0.0],
          euler=[math.pi * 0.5, 0.0, 0.0],
          rgba=[0.93, 0.90, 0.82, 1.0],
          group=2,
          contype=0,
          conaffinity=0,
          mass=0,
          density=0,
      )


def build_skatepark(spec: mujoco.MjSpec, mesh_dir: pathlib.Path) -> SkateparkLayout:
  """Add the entire photorealistic-ish skatepark & surrounding park context to spec."""
  mesh_dir.mkdir(parents=True, exist_ok=True)
  world = spec.worldbody

  # 1. Ground planes & concrete skatepark plaza slab
  # Lower visual slab top by 3 mm so feet resting on z=0.0 physics plane never sink visually into concrete
  world.add_geom(
      name='grass_ground_vis',
      type=mujoco.mjtGeom.mjGEOM_PLANE,
      pos=[0.0, 0.0, -0.06],
      size=[60.0, 60.0, 0.1],
      material='grass',
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  world.add_geom(
      name='asphalt_border_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, -0.05],
      size=[13.0, 9.8, 0.02],
      material='asphalt',
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  _add_vis_box(world, 'plaza_slab_vis', [0.0, 0.0, -0.043], [PLAZA_HX, PLAZA_HY, 0.04], 'concrete_plaza')
  world.add_geom(
      name='plaza_floor_col',
      type=mujoco.mjtGeom.mjGEOM_PLANE,
      pos=[0.0, 0.0, 0.0],
      size=[24.0, 18.0, 0.1],
      group=3,
      contype=1,
      conaffinity=1,
      rgba=[0.20, 0.75, 0.35, 0.35],
      friction=COL_FRICTION,
      solref=COL_SOLREF,
      solimp=COL_SOLIMP,
  )

  # 2. Central Pyramid / Hip Funbox — ONE solid closed convex frustum collider (zero seams/gaps!)
  pyr_vis_obj = mesh_dir / 'pyramid_funbox.obj'
  pyr_col_obj = mesh_dir / 'pyramid_funbox_col.obj'
  _build_pyramid_meshes(pyr_vis_obj, pyr_col_obj, PYR_DX, PYR_DY, PYR_RUN, PYR_H)
  spec.add_mesh(
      name='pyramid_funbox_mesh',
      file='pyramid_funbox.obj',
      inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL,
  )
  pyr = world.add_body(name='pyramid_funbox', pos=[PYR_CX, PYR_CY, 0.0])
  pyr.add_geom(
      name='pyramid_vis',
      type=mujoco.mjtGeom.mjGEOM_MESH,
      meshname='pyramid_funbox_mesh',
      material='concrete_bowl',
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  _add_convex_col_mesh(spec, pyr, 'pyramid_funbox_solid', pyr_col_obj)

  _add_rail_cylinder(pyr, 'pyr_rail', [0.15, PYR_DY - 0.14, PYR_H + 0.18], [PYR_DX + 0.05, PYR_DY - 0.14, PYR_H + 0.18], 0.022, 'steel_coping', collide=True)
  for sx in (0.25, PYR_DX - 0.05):
    _add_rail_cylinder(pyr, f'pyr_rail_leg_{sx:.2f}', [sx, PYR_DY - 0.14, PYR_H], [sx, PYR_DY - 0.14, PYR_H + 0.18], 0.018, 'park_metal_dark', collide=True)
  _add_vis_box(pyr, 'pyr_coping_s', [0.0, -PYR_DY + 0.04, PYR_H + 0.015], [PYR_DX, 0.04, 0.02], 'curb_yellow')

  # 3. Twin Curved Quarter-Pipes
  _add_quarter_pipe(spec, mesh_dir, 'east_quarter_pipe', (EAST_QP_X0, 0.0, 0.0), 0.0, EAST_QP_Y1 - EAST_QP_Y0, EAST_QP_H, EAST_QP_R, EAST_QP_DECK)
  _add_quarter_pipe(spec, mesh_dir, 'west_quarter_pipe', (WEST_QP_X0, 0.5 * (WEST_QP_Y0 + WEST_QP_Y1), 0.0), math.pi, WEST_QP_Y1 - WEST_QP_Y0, WEST_QP_H, WEST_QP_R, WEST_QP_DECK)

  # 4. North-West Recessed Mini-Bowl with cerulean pool tiles & solid South roll-in wedge
  bowl = world.add_body(name='mini_bowl', pos=[0.0, 0.0, 0.0])
  bw_t = 0.28
  walls = [
      ('west', BOWL_X0 - bw_t * 0.5, 0.5 * (BOWL_Y0 + BOWL_Y1), bw_t * 0.5, 0.5 * (BOWL_Y1 - BOWL_Y0) + bw_t),
      ('north', 0.5 * (BOWL_X0 + BOWL_X1), BOWL_Y1 + bw_t * 0.5, 0.5 * (BOWL_X1 - BOWL_X0), bw_t * 0.5),
      ('east', BOWL_X1 + bw_t * 0.5, 0.5 * (BOWL_Y0 + BOWL_Y1), bw_t * 0.5, 0.5 * (BOWL_Y1 - BOWL_Y0) + bw_t),
      ('sw', 0.5 * (BOWL_X0 + BOWL_ROLLIN_X0), BOWL_Y0 + bw_t * 0.5, 0.5 * (BOWL_ROLLIN_X0 - BOWL_X0), bw_t * 0.5),
      ('se', 0.5 * (BOWL_ROLLIN_X1 + BOWL_X1), BOWL_Y0 + bw_t * 0.5, 0.5 * (BOWL_X1 - BOWL_ROLLIN_X1), bw_t * 0.5),
  ]
  for wname, wx, wy, hx, hy in walls:
    _add_vis_box(bowl, f'bowl_wall_{wname}_vis', [wx, wy, BOWL_H * 0.5], [hx, hy, BOWL_H * 0.5], 'concrete_bowl')
    _add_col_box(bowl, f'bowl_wall_{wname}_col', [wx, wy, BOWL_H * 0.5], [hx, hy, BOWL_H * 0.5])

  tile_h = 0.11
  tile_z = BOWL_H - tile_h - 0.015
  _add_vis_box(bowl, 'bowl_tile_w', [BOWL_X0 + 0.012, 0.5 * (BOWL_Y0 + BOWL_Y1), tile_z], [0.012, 0.5 * (BOWL_Y1 - BOWL_Y0), tile_h], 'pool_tile')
  _add_vis_box(bowl, 'bowl_tile_n', [0.5 * (BOWL_X0 + BOWL_X1), BOWL_Y1 - 0.012, tile_z], [0.5 * (BOWL_X1 - BOWL_X0), 0.012, tile_h], 'pool_tile')
  _add_vis_box(bowl, 'bowl_tile_e', [BOWL_X1 - 0.012, 0.5 * (BOWL_Y0 + BOWL_Y1), tile_z], [0.012, 0.5 * (BOWL_Y1 - BOWL_Y0), tile_h], 'pool_tile')
  _add_rail_cylinder(bowl, 'bowl_coping_w', [BOWL_X0, BOWL_Y0, BOWL_H], [BOWL_X0, BOWL_Y1, BOWL_H], 0.028, 'steel_coping', collide=False)
  _add_rail_cylinder(bowl, 'bowl_coping_n', [BOWL_X0, BOWL_Y1, BOWL_H], [BOWL_X1, BOWL_Y1, BOWL_H], 0.028, 'steel_coping', collide=False)
  _add_rail_cylinder(bowl, 'bowl_coping_e', [BOWL_X1, BOWL_Y0, BOWL_H], [BOWL_X1, BOWL_Y1, BOWL_H], 0.028, 'steel_coping', collide=False)

  for cname, cx, cy, sx, sy in (
      ('w', BOWL_X0 + 0.24, 0.5 * (BOWL_Y0 + BOWL_Y1), 0.24, 0.5 * (BOWL_Y1 - BOWL_Y0)),
      ('n', 0.5 * (BOWL_X0 + BOWL_X1), BOWL_Y1 - 0.24, 0.5 * (BOWL_X1 - BOWL_X0), 0.24),
      ('e', BOWL_X1 - 0.24, 0.5 * (BOWL_Y0 + BOWL_Y1), 0.24, 0.5 * (BOWL_Y1 - BOWL_Y0)),
  ):
    _add_vis_box(bowl, f'bowl_fillet_{cname}_vis', [cx, cy, 0.09], [sx, sy, 0.09], 'concrete_bowl')
    _add_col_box(bowl, f'bowl_fillet_{cname}_col', [cx, cy, 0.09], [sx, sy, 0.09])

  # Solid roll-in wedge (rising toward south BOWL_Y0? No, flush entry slope down into bowl!)
  ri_col = mesh_dir / 'bowl_rollin_col.obj'
  ri_verts = np.array([
      [BOWL_ROLLIN_X0, BOWL_Y0 - 0.10, -0.02],
      [BOWL_ROLLIN_X1, BOWL_Y0 - 0.10, -0.02],
      [BOWL_ROLLIN_X0, BOWL_Y0 + 1.00, -0.02],
      [BOWL_ROLLIN_X1, BOWL_Y0 + 1.00, -0.02],
      [BOWL_ROLLIN_X0, BOWL_Y0 - 0.10, 0.12],
      [BOWL_ROLLIN_X1, BOWL_Y0 - 0.10, 0.12],
  ], dtype=np.float64)
  ri_faces = np.array([
      [0, 2, 1], [1, 2, 3],
      [0, 1, 5], [0, 5, 4],
      [4, 5, 3], [4, 3, 2],
      [0, 4, 2],
      [1, 3, 5],
  ], dtype=np.int32)
  _write_convex_obj(ri_col, ri_verts, ri_faces)
  _add_convex_col_mesh(spec, bowl, 'bowl_rollin_solid', ri_col)
  ri_ang = math.atan2(0.12, 1.10)
  _add_vis_box(bowl, 'bowl_rollin_vis', [0.5 * (BOWL_ROLLIN_X0 + BOWL_ROLLIN_X1), BOWL_Y0 + 0.45, 0.058], [0.5 * (BOWL_ROLLIN_X1 - BOWL_ROLLIN_X0), 0.55, 0.06], 'concrete_bowl', euler=[-ri_ang, 0.0, 0.0])

  # 5. South-Central Manual Pad & Two-Tier Grind Ledge (solid wedge ramp)
  mpad = world.add_body(name='manual_pad', pos=[0.0, 0.0, 0.0])
  _add_vis_box(mpad, 'mpad_base_vis', [0.5 * (MPAD_X0 + MPAD_X1), 0.5 * (MPAD_Y0 + MPAD_Y1), MPAD_H * 0.5], [0.5 * (MPAD_X1 - MPAD_X0), 0.5 * (MPAD_Y1 - MPAD_Y0), MPAD_H * 0.5], 'concrete_bowl')
  _add_col_box(mpad, 'mpad_base_col', [0.5 * (MPAD_X0 + MPAD_X1), 0.5 * (MPAD_Y0 + MPAD_Y1), MPAD_H * 0.5], [0.5 * (MPAD_X1 - MPAD_X0), 0.5 * (MPAD_Y1 - MPAD_Y0), MPAD_H * 0.5])
  _add_vis_box(mpad, 'mpad_ledge_vis', [0.5 * (MPAD_X0 + MPAD_X1), 0.5 * (LEDGE_Y0 + LEDGE_Y1), LEDGE_H * 0.5], [0.5 * (MPAD_X1 - MPAD_X0), 0.5 * (LEDGE_Y1 - LEDGE_Y0), LEDGE_H * 0.5], 'concrete_plaza')
  _add_col_box(mpad, 'mpad_ledge_col', [0.5 * (MPAD_X0 + MPAD_X1), 0.5 * (LEDGE_Y0 + LEDGE_Y1), LEDGE_H * 0.5], [0.5 * (MPAD_X1 - MPAD_X0), 0.5 * (LEDGE_Y1 - LEDGE_Y0), LEDGE_H * 0.5])
  _add_rail_cylinder(mpad, 'mpad_coping', [MPAD_X0, LEDGE_Y1, LEDGE_H], [MPAD_X1, LEDGE_Y1, LEDGE_H], 0.022, 'steel_coping', collide=False)
  _add_rail_cylinder(mpad, 'mpad_front_coping', [MPAD_X0, MPAD_Y1, MPAD_H], [MPAD_X1, MPAD_Y1, MPAD_H], 0.020, 'steel_coping', collide=False)

  mr_col = mesh_dir / 'mpad_ramp_col.obj'
  _write_wedge_x_col(mr_col, MPAD_X1 + MPAD_RAMP_RUN, MPAD_X1, LEDGE_Y1, MPAD_Y1, -0.02, MPAD_H)
  _add_convex_col_mesh(spec, mpad, 'mpad_ramp_solid', mr_col)
  mr_len = math.hypot(MPAD_RAMP_RUN, MPAD_H) * 0.5
  mr_ang = math.atan2(MPAD_H, MPAD_RAMP_RUN)
  _add_vis_box(mpad, 'mpad_ramp_vis', [MPAD_X1 + MPAD_RAMP_RUN * 0.5, 0.5 * (LEDGE_Y1 + MPAD_Y1), MPAD_H * 0.5 - 0.03], [mr_len, 0.5 * (MPAD_Y1 - LEDGE_Y1), 0.035], 'concrete_bowl', euler=[0.0, mr_ang, 0.0])

  # 6. North-East 3-Step Skate Stair Set & solid roll-up bank wedge
  stairs = world.add_body(name='stair_set', pos=[0.0, 0.0, 0.0])
  sy_c = 0.5 * (STAIR_Y0 + STAIR_Y1)
  sy_h = 0.5 * (STAIR_Y1 - STAIR_Y0)
  _add_vis_box(stairs, 'stair_deck_vis', [0.5 * (STAIR_DECK_X0 + STAIR_DECK_X1), sy_c, STAIR_H * 0.5], [0.5 * (STAIR_DECK_X1 - STAIR_DECK_X0), sy_h, STAIR_H * 0.5], 'concrete_bowl')
  _add_col_box(stairs, 'stair_deck_col', [0.5 * (STAIR_DECK_X0 + STAIR_DECK_X1), sy_c, STAIR_H * 0.5], [0.5 * (STAIR_DECK_X1 - STAIR_DECK_X0), sy_h, STAIR_H * 0.5])

  sb_col = mesh_dir / 'stair_bank_col.obj'
  _write_wedge_x_col(sb_col, STAIR_X0, STAIR_DECK_X0, STAIR_Y0, STAIR_Y1, -0.02, STAIR_H)
  _add_convex_col_mesh(spec, stairs, 'stair_bank_solid', sb_col)
  bank_run = STAIR_DECK_X0 - STAIR_X0
  sb_len = math.hypot(bank_run, STAIR_H) * 0.5
  sb_ang = -math.atan2(STAIR_H, bank_run)
  _add_vis_box(stairs, 'stair_bank_vis', [0.5 * (STAIR_X0 + STAIR_DECK_X0), sy_c, STAIR_H * 0.5 - 0.04], [sb_len, sy_h, 0.04], 'concrete_bowl', euler=[0.0, sb_ang, 0.0])

  for k in range(3):
    step_h = STAIR_H * (3 - k) / 3.0
    step_x0 = STAIR_DECK_X1 + k * 0.30
    _add_vis_box(stairs, f'stair_step_{k}_vis', [step_x0 + 0.15, sy_c, step_h * 0.5], [0.15, sy_h, step_h * 0.5], 'concrete_plaza')
    _add_col_box(stairs, f'stair_step_{k}_col', [step_x0 + 0.15, sy_c, step_h * 0.5], [0.15, sy_h, step_h * 0.5])
  _add_rail_cylinder(stairs, 'stair_rail', [STAIR_DECK_X1 - 0.05, STAIR_Y0 + 0.12, STAIR_H + 0.36], [STAIR_X1 + 0.05, STAIR_Y0 + 0.12, 0.36], 0.022, 'steel_coping', collide=True)
  _add_rail_cylinder(stairs, 'stair_rail_p1', [STAIR_DECK_X1 + 0.02, STAIR_Y0 + 0.12, STAIR_H], [STAIR_DECK_X1 + 0.02, STAIR_Y0 + 0.12, STAIR_H + 0.36], 0.018, 'park_metal_dark', collide=True)
  _add_rail_cylinder(stairs, 'stair_rail_p2', [STAIR_X1 - 0.02, STAIR_Y0 + 0.12, 0.0], [STAIR_X1 - 0.02, STAIR_Y0 + 0.12, 0.36], 0.018, 'park_metal_dark', collide=True)

  # 7. South-East Mellow Pump Rollers — solid convex prism segments extending down to z = -0.02
  roll_lx = ROLL_X1 - ROLL_X0
  roll_ly = ROLL_Y1 - ROLL_Y0
  roll_cx = 0.5 * (ROLL_X0 + ROLL_X1)
  roll_cy = 0.5 * (ROLL_Y0 + ROLL_Y1)
  roll_obj = mesh_dir / 'pump_rollers.obj'
  _build_pump_rollers_mesh(roll_obj, roll_lx, roll_ly, ROLL_H)
  spec.add_mesh(
      name='pump_rollers_mesh',
      file='pump_rollers.obj',
      inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL,
  )
  rollers = world.add_body(name='pump_rollers', pos=[roll_cx, roll_cy, 0.0])
  rollers.add_geom(
      name='pump_rollers_vis',
      type=mujoco.mjtGeom.mjGEOM_MESH,
      meshname='pump_rollers_mesh',
      material='concrete_bowl',
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  n_rseg = 12
  for i in range(n_rseg):
    x0 = ROLL_X0 + roll_lx * (i / n_rseg)
    x1 = ROLL_X0 + roll_lx * ((i + 1) / n_rseg)
    z0 = _roller_height(x0, roll_cy)
    z1 = _roller_height(x1, roll_cy)
    seg_obj = mesh_dir / f'roller_seg_{i}_col.obj'
    _write_trapezoid_x_col(seg_obj, x0 - roll_cx, x1 - roll_cx, -roll_ly * 0.5, roll_ly * 0.5, -0.02, z0, z1)
    _add_convex_col_mesh(spec, rollers, f'roller_seg_{i}', seg_obj)

  # 8. Plaza Street Furniture: Yellow slappy curb + low flatbar rail
  _add_vis_box(world, 'slappy_curb_vis', [CURB_POS[0], CURB_POS[1], CURB_HSIZE[2]], CURB_HSIZE, 'curb_yellow')
  _add_col_box(world, 'slappy_curb_col', [CURB_POS[0], CURB_POS[1], CURB_HSIZE[2]], CURB_HSIZE)

  _add_rail_cylinder(world, 'flatbar_rail', [RAIL_POS[0] - RAIL_HALF_LEN, RAIL_POS[1], RAIL_H], [RAIL_POS[0] + RAIL_HALF_LEN, RAIL_POS[1], RAIL_H], 0.025, 'steel_coping', collide=True)
  for sx in (RAIL_POS[0] - RAIL_HALF_LEN + 0.16, RAIL_POS[0] + RAIL_HALF_LEN - 0.16):
    _add_rail_cylinder(world, f'flatbar_leg_{sx:.2f}', [sx, RAIL_POS[1], 0.0], [sx, RAIL_POS[1], RAIL_H], 0.020, 'park_metal_dark', collide=True)
    _add_vis_box(world, f'flatbar_foot_{sx:.2f}', [sx, RAIL_POS[1], 0.012], [0.06, 0.16, 0.012], 'park_metal_dark')

  # 9. Perimeter Graffiti Retaining Walls & Fence Railings
  wall_h = 0.92
  wall_t = 0.22
  _add_vis_box(world, 'wall_north_vis', [0.0, PLAZA_HY + wall_t * 0.5, wall_h * 0.5], [PLAZA_HX + wall_t, wall_t * 0.5, wall_h * 0.5], 'graffiti_wall')
  _add_col_box(world, 'wall_north_col', [0.0, PLAZA_HY + wall_t * 0.5, wall_h * 0.5], [PLAZA_HX + wall_t, wall_t * 0.5, wall_h * 0.5])
  _add_vis_box(world, 'wall_east_vis', [PLAZA_HX + wall_t * 0.5, 0.0, wall_h * 0.5], [wall_t * 0.5, PLAZA_HY, wall_h * 0.5], 'graffiti_wall')
  _add_col_box(world, 'wall_east_col', [PLAZA_HX + wall_t * 0.5, 0.0, wall_h * 0.5], [wall_t * 0.5, PLAZA_HY, wall_h * 0.5])
  _add_vis_box(world, 'wall_west_vis', [-PLAZA_HX - wall_t * 0.5, 0.0, wall_h * 0.5], [wall_t * 0.5, PLAZA_HY, wall_h * 0.5], 'graffiti_wall')
  _add_col_box(world, 'wall_west_col', [-PLAZA_HX - wall_t * 0.5, 0.0, wall_h * 0.5], [wall_t * 0.5, PLAZA_HY, wall_h * 0.5])
  _add_vis_box(world, 'curb_south_vis', [0.0, -PLAZA_HY - 0.14, 0.14], [PLAZA_HX + 0.22, 0.14, 0.14], 'concrete_plaza')
  _add_col_box(world, 'curb_south_col', [0.0, -PLAZA_HY - 0.14, 0.14], [PLAZA_HX + 0.22, 0.14, 0.14])

  for fx in np.linspace(-8.4, 8.4, 8):
    _add_rail_cylinder(world, f'nfence_post_{fx:.1f}', [float(fx), PLAZA_HY + 0.11, wall_h], [float(fx), PLAZA_HY + 0.11, wall_h + 0.78], 0.024, 'park_metal_dark', collide=False)
  _add_rail_cylinder(world, 'nfence_top', [-8.4, PLAZA_HY + 0.11, wall_h + 0.78], [8.4, PLAZA_HY + 0.11, wall_h + 0.78], 0.024, 'park_metal_dark', collide=False)
  _add_rail_cylinder(world, 'nfence_mid', [-8.4, PLAZA_HY + 0.11, wall_h + 0.39], [8.4, PLAZA_HY + 0.11, wall_h + 0.39], 0.016, 'park_metal_dark', collide=False)

  # 10. Corner Floodlight Poles
  for idx, (lx, ly) in enumerate(((-9.8, 6.8), (9.8, 6.8), (-9.8, -6.8), (9.8, -6.8))):
    pole_h = 5.4
    _add_rail_cylinder(world, f'light_pole_{idx}', [lx, ly, -0.04], [lx, ly, pole_h], 0.07, 'park_metal_dark', collide=False)
    head_dir = -1.0 if lx > 0 else 1.0
    _add_vis_box(world, f'light_arm_{idx}', [lx + head_dir * 0.35, ly, pole_h], [0.35, 0.06, 0.05], 'park_metal_dark')
    _add_vis_box(world, f'light_lamp_{idx}', [lx + head_dir * 0.60, ly, pole_h - 0.07], [0.22, 0.14, 0.04], 'lamp_glow')

  # 11. Concrete Planter Boxes with Sculpted Multi-Cluster Trees
  planters = [(-10.8, 5.2, 1.15), (10.8, 5.2, 1.05), (-10.8, -4.6, 0.95), (10.8, -4.8, 1.10)]
  for idx, (px, py, sc) in enumerate(planters):
    _add_vis_box(world, f'planter_{idx}', [px, py, 0.24], [0.85, 0.85, 0.28], 'planter_concrete')
    _add_tree(world, f'tree_{idx}', px, py, 0.48, scale=sc)

  # 12. Wooden Park Benches outside plaza edge
  _add_bench(world, 'bench_north', -0.4, 5.35, 0.0)
  _add_bench(world, 'bench_south_w', -5.4, -5.45, 0.0)
  _add_bench(world, 'bench_south_e', 4.6, -5.45, 0.0)

  # 13. Static Prop Details: 2 leaning skateboards & 3 traffic cones
  _add_skateboard_prop(world, 'skate_prop_a', -0.5, 5.05, 0.34, 15.0, 'skate_deck_a')
  _add_skateboard_prop(world, 'skate_prop_b', 4.7, -5.12, 0.34, -22.0, 'skate_deck_b')
  for idx, (cx, cy) in enumerate(((-8.1, -5.1), (7.8, -5.0), (5.05, 4.95))):
    world.add_geom(
        name=f'cone_{idx}',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[cx, cy, 0.16],
        size=[0.08, 0.16, 0.0],
        material='cone_orange',
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )
    _add_vis_box(world, f'cone_base_{idx}', [cx, cy, 0.015], [0.14, 0.14, 0.015], 'park_metal_dark')

  return SkateparkLayout()
