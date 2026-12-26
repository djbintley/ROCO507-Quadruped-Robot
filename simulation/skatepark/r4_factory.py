"""Shared-mesh R4 quadruped factory with exact CAD inertias and 8 PETG colorways."""

from __future__ import annotations

import math
import pathlib
import shutil
import mujoco
import numpy as np
import trimesh

SOURCE_SCENE = pathlib.Path(__file__).resolve().parent.parent / 'scene.xml'
SOURCE_ASSETS = pathlib.Path(__file__).resolve().parent.parent / 'assets'

# Exact R4 hip placements & quaternions from simulation/scene.xml
HIP_MOUNTS = (
    ('FL', 0.07230616275, 0.07230616275, [0.9238795325, 0.0, 0.0, 0.3826834324]),
    ('RL', -0.07230616275, 0.07230616275, [0.3826834324, 0.0, 0.0, 0.9238795325]),
    ('RR', -0.07230616275, -0.07230616275, [-0.3826834324, 0.0, 0.0, 0.9238795325]),
    ('FR', 0.07230616275, -0.07230616275, [0.9238795325, 0.0, 0.0, -0.3826834324]),
)

# Servo visual placement (exact from simulation/scene.xml)
YAW_SERVO_POSES = {
    'FL': ([0.0798297789, 0.0798297789, -0.01262], [0.9238795325, 0.0, 0.0, 0.3826834324]),
    'RL': ([-0.0798297789, 0.0798297789, -0.01262], [0.3826834324, 0.0, 0.0, 0.9238795325]),
    'RR': ([-0.0798297789, -0.0798297789, -0.01262], [-0.3826834324, 0.0, 0.0, 0.9238795325]),
    'FR': ([0.0798297789, -0.0798297789, -0.01262], [0.9238795325, 0.0, 0.0, -0.3826834324]),
}

# 8 curated 3D-printed PETG colorway palettes: (name, chassis_rgb, accent_rgb, light_rgb)
COLORWAYS = (
    ('gold_sage', (0.82, 0.64, 0.24), (0.34, 0.48, 0.47), (0.68, 0.74, 0.70)),
    ('coral_slate', (0.88, 0.38, 0.26), (0.25, 0.30, 0.36), (0.76, 0.78, 0.80)),
    ('teal_ice', (0.14, 0.62, 0.64), (0.22, 0.30, 0.36), (0.76, 0.86, 0.88)),
    ('cobalt_amber', (0.18, 0.39, 0.78), (0.88, 0.60, 0.16), (0.74, 0.80, 0.90)),
    ('olive_sand', (0.38, 0.48, 0.30), (0.72, 0.63, 0.48), (0.78, 0.76, 0.68)),
    ('sunset_charcoal', (0.94, 0.52, 0.16), (0.24, 0.25, 0.27), (0.86, 0.78, 0.66)),
    ('mint_graphite', (0.36, 0.76, 0.60), (0.26, 0.29, 0.31), (0.80, 0.88, 0.84)),
    ('crimson_silver', (0.78, 0.20, 0.24), (0.32, 0.34, 0.38), (0.82, 0.83, 0.85)),
)

_INERTIA_CACHE: dict[str, tuple[float, list[float], list[float], list[float]]] | None = None


def _get_inertias() -> dict[str, tuple[float, list[float], list[float], list[float]]]:
  global _INERTIA_CACHE
  if _INERTIA_CACHE is not None:
    return _INERTIA_CACHE
  m0 = mujoco.MjModel.from_xml_path(str(SOURCE_SCENE))
  cache: dict[str, tuple[float, list[float], list[float], list[float]]] = {}
  for name in ('tray', 'FL_Hip', 'FL_Upper', 'FL_Lower'):
    bid = m0.body(name).id
    cache[name] = (
        float(m0.body_mass[bid]),
        m0.body_ipos[bid].tolist(),
        m0.body_iquat[bid].tolist(),
        m0.body_inertia[bid].tolist(),
    )
  _INERTIA_CACHE = cache
  return cache


def _vertex_cluster_decimate(mesh: trimesh.Trimesh, target_faces: int) -> trimesh.Trimesh:
  """Pure-NumPy spatial vertex-clustering fallback when fast_simplification is unavailable."""
  verts = np.asarray(mesh.vertices, dtype=np.float64)
  faces = np.asarray(mesh.faces, dtype=np.int64)
  ext = verts.max(axis=0) - verts.min(axis=0)
  min_v = verts.min(axis=0)
  # Binary search cell size to land close to target_faces
  lo, hi = float(np.max(ext)) * 0.002, float(np.max(ext)) * 0.12
  best_v, best_f = verts, faces
  for _ in range(10):
    mid = 0.5 * (lo + hi)
    keys = np.floor((verts - min_v) / mid).astype(np.int64)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    new_v = np.zeros((len(counts), 3), dtype=np.float64)
    np.add.at(new_v, inv, verts)
    new_v /= counts[:, None]
    nf = inv[faces]
    valid = (nf[:, 0] != nf[:, 1]) & (nf[:, 1] != nf[:, 2]) & (nf[:, 0] != nf[:, 2])
    new_f = nf[valid]
    if len(new_f) > target_faces:
      lo = mid
    else:
      hi = mid
    best_v, best_f = new_v, new_f
  return trimesh.Trimesh(vertices=best_v, faces=best_f, process=False)


def _decimate_stl(src: pathlib.Path, dst: pathlib.Path, target_faces: int) -> None:
  mesh = trimesh.load_mesh(str(src), force='mesh')
  n_faces = len(mesh.faces)
  if n_faces <= target_faces:
    shutil.copy2(src, dst)
    return
  try:
    import fast_simplification  # type: ignore

    reduction = max(0.05, min(0.98, 1.0 - target_faces / float(n_faces)))
    verts, faces = fast_simplification.simplify(
        np.asarray(mesh.vertices, dtype=np.float32),
        np.asarray(mesh.faces, dtype=np.int32),
        reduction,
    )
    out = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
  except Exception:
    out = _vertex_cluster_decimate(mesh, target_faces)
  out.export(str(dst), file_type='stl')


def ensure_r4_meshes(mesh_dir: pathlib.Path) -> pathlib.Path:
  """Cache compact decimated visual STL meshes for fast WebGL/Filament rendering."""
  mesh_dir.mkdir(parents=True, exist_ok=True)
  targets = (
      ('Chassis', 1800),
      ('Hip', 1400),
      ('Upper', 1400),
      ('Lower', 1600),
      ('Servo', 400),
  )
  for name, target in targets:
    dst = mesh_dir / f'{name}_v2_lod.stl'
    if not dst.exists():
      _decimate_stl(SOURCE_ASSETS / f'{name}.stl', dst, target)
  return mesh_dir


def register_r4_assets(spec: mujoco.MjSpec, mesh_dir: pathlib.Path) -> None:
  """Register shared R4 visual meshes and 8 PETG PBR colorway materials once on spec."""
  ensure_r4_meshes(mesh_dir)
  shell = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
  for mesh_name, filename in (
      ('r4_chassis', 'Chassis_v2_lod.stl'),
      ('r4_hip', 'Hip_v2_lod.stl'),
      ('r4_upper', 'Upper_v2_lod.stl'),
      ('r4_lower', 'Lower_v2_lod.stl'),
      ('r4_servo', 'Servo_v2_lod.stl'),
  ):
    spec.add_mesh(
        name=mesh_name,
        file=filename,
        scale=[0.001, 0.001, 0.001],
        inertia=shell,
    )

  # Shared servo & indicator materials
  spec.add_material(
      name='r4_servo_black',
      rgba=[0.14, 0.15, 0.17, 1.0],
      metallic=0.08,
      roughness=0.48,
      specular=0.35,
  )
  led = spec.add_material(
      name='r4_led_cyan',
      rgba=[0.15, 0.78, 1.0, 1.0],
      metallic=0.0,
      roughness=0.2,
      specular=0.8,
  )
  led.emission = 0.65

  # 8 PETG colorway triplets (semi-gloss 3D-printed filament look)
  for cname, chassis_rgb, accent_rgb, light_rgb in COLORWAYS:
    spec.add_material(
        name=f'r4_{cname}_chassis',
        rgba=[*chassis_rgb, 1.0],
        metallic=0.0,
        roughness=0.36,
        specular=0.42,
    )
    spec.add_material(
        name=f'r4_{cname}_accent',
        rgba=[*accent_rgb, 1.0],
        metallic=0.0,
        roughness=0.40,
        specular=0.38,
    )
    spec.add_material(
        name=f'r4_{cname}_light',
        rgba=[*light_rgb, 1.0],
        metallic=0.0,
        roughness=0.38,
        specular=0.40,
    )


def _set_inertia(body, key: str) -> None:
  mass, ipos, iquat, inertia = _get_inertias()[key]
  body.mass = mass
  body.ipos = ipos
  body.iquat = iquat
  body.inertia = inertia
  body.explicitinertial = True


def add_r4_robot(
    spec: mujoco.MjSpec,
    idx: int,
    pos: tuple[float, float, float],
    yaw: float,
    colorway_idx: int,
) -> None:
  """Attach one articulated R4 quadruped with shared meshes & exact inertias."""
  p = f'r{idx:02d}_'
  cname = COLORWAYS[colorway_idx % len(COLORWAYS)][0]
  mat_chassis = f'r4_{cname}_chassis'
  mat_accent = f'r4_{cname}_accent'
  mat_light = f'r4_{cname}_light'

  tray = spec.worldbody.add_body(
      name=f'{p}tray',
      pos=list(pos),
      quat=[math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)],
  )
  tray.add_freejoint(name=f'{p}free')
  _set_inertia(tray, 'tray')

  # Chassis visual + front direction LED indicator
  tray.add_geom(
      name=f'{p}tray_vis',
      type=mujoco.mjtGeom.mjGEOM_MESH,
      meshname='r4_chassis',
      quat=[0.9238795325, 0.0, 0.0, 0.3826834324],
      material=mat_chassis,
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  tray.add_geom(
      name=f'{p}front_led',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.098, 0.0, 0.015],
      size=[0.004, 0.024, 0.0025],
      material='r4_led_cyan',
      group=2,
      contype=0,
      conaffinity=0,
      mass=0,
      density=0,
  )
  # Tray collision box (group 3, semi-transparent orange)
  tray.add_geom(
      name=f'{p}tray_col',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, -0.004],
      size=[0.098, 0.098, 0.015],
      group=3,
      contype=1,
      conaffinity=1,
      mass=0,
      rgba=[1.0, 0.45, 0.15, 0.45],
      friction=[0.65, 0.01, 0.001],
      solref=[0.010, 1.0],
      solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
  )

  # 4 articulated legs
  for leg, hx, hy, hq in HIP_MOUNTS:
    s_pos, s_quat = YAW_SERVO_POSES[leg]
    tray.add_geom(
        name=f'{p}{leg}_yaw_servo_vis',
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname='r4_servo',
        pos=s_pos,
        quat=s_quat,
        material='r4_servo_black',
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )

    hb = tray.add_body(name=f'{p}{leg}_Hip', pos=[hx, hy, 0.0], quat=hq)
    _set_inertia(hb, 'FL_Hip')
    hb.add_joint(
        name=f'{p}{leg}_Hip',
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0.0, 0.0, 1.0],
        range=[-1.3962634, 1.3962634],
        armature=0.0005,
        damping=0.04,
        frictionloss=0.008,
    )
    hb.add_geom(
        name=f'{p}{leg}_hip_vis',
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname='r4_hip',
        material=mat_accent,
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )
    hb.add_geom(
        name=f'{p}{leg}_pitch_servo_vis',
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname='r4_servo',
        pos=[0.065, -0.01262, -0.03136],
        quat=[-0.5, 0.5, 0.5, 0.5],
        material='r4_servo_black',
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )

    ub = hb.add_body(name=f'{p}{leg}_Upper', pos=[0.065, 0.0, -0.042])
    _set_inertia(ub, 'FL_Upper')
    ub.add_joint(
        name=f'{p}{leg}_Upper',
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0.0, 1.0, 0.0],
        range=[-1.5707963, 1.5707963],
        armature=0.0005,
        damping=0.04,
        frictionloss=0.008,
    )
    ub.add_geom(
        name=f'{p}{leg}_upper_vis',
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname='r4_upper',
        material=mat_light,
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )
    ub.add_geom(
        name=f'{p}{leg}_knee_servo_vis',
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname='r4_servo',
        pos=[0.0, -0.01262, -0.14064],
        quat=[0.5, -0.5, 0.5, 0.5],
        material='r4_servo_black',
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )
    ub.add_geom(
        name=f'{p}{leg}_upper_col',
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.0, 0.0, -0.036, 0.0, 0.0, -0.113],
        size=[0.013, 0.0, 0.0],
        group=3,
        contype=1,
        conaffinity=1,
        mass=0,
        rgba=[1.0, 0.45, 0.15, 0.45],
        friction=[0.65, 0.01, 0.001],
        solref=[0.010, 1.0],
        solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
    )

    lb = ub.add_body(name=f'{p}{leg}_Lower', pos=[0.0, 0.0, -0.13])
    _set_inertia(lb, 'FL_Lower')
    lb.add_joint(
        name=f'{p}{leg}_Lower',
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0.0, 1.0, 0.0],
        range=[-1.5707963, 1.5707963],
        armature=0.0005,
        damping=0.04,
        frictionloss=0.008,
    )
    lb.add_geom(
        name=f'{p}{leg}_lower_vis',
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname='r4_lower',
        material=mat_accent,
        group=2,
        contype=0,
        conaffinity=0,
        mass=0,
        density=0,
    )
    lb.add_geom(
        name=f'{p}{leg}_shin_col',
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.0, 0.0, -0.030, 0.0, 0.0, -0.112],
        size=[0.011, 0.0, 0.0],
        group=3,
        contype=1,
        conaffinity=1,
        mass=0,
        rgba=[1.0, 0.45, 0.15, 0.45],
        friction=[0.70, 0.01, 0.001],
        solref=[0.010, 1.0],
        solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
    )
    lb.add_geom(
        name=f'{p}{leg}_foot_col',
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        pos=[0.0, 0.0, -0.13],
        size=[0.0190, 0.0, 0.0],
        group=3,
        contype=1,
        conaffinity=1,
        mass=0,
        rgba=[1.0, 0.65, 0.15, 0.55],
        condim=3,
        friction=[0.88, 0.008, 0.001],
        solref=[0.010, 1.0],
        solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
    )

    # Exclude internal self-collisions while keeping robot-to-robot contact enabled
    spec.add_exclude(bodyname1=f'{p}tray', bodyname2=f'{p}{leg}_Upper')
    spec.add_exclude(bodyname1=f'{p}tray', bodyname2=f'{p}{leg}_Lower')

    for jn in (f'{p}{leg}_Hip', f'{p}{leg}_Upper', f'{p}{leg}_Lower'):
      act = spec.add_actuator(
          name=f'{jn}_pos',
          target=jn,
          trntype=mujoco.mjtTrn.mjTRN_JOINT,
      )
      act.set_to_position(kp=24.0, kv=0.22)
      act.forcelimited = True
      act.forcerange = [-1.15, 1.15]
