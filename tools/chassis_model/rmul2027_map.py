"""Import the RMUL 2027 STEP-R1 arena into a MuJoCo scene.

The map transfer package is an incremental Gazebo/ROS package, but it contains
the official STEP triangulation in sim coordinates (``step_geometry.json.gz``)
plus the official top texture. MuJoCo cannot use collinear/coplanar DAE meshes
as collision geoms directly, so this module:

  * writes per-colour visual OBJ meshes from the triangulation;
  * uses the official floor texture on a visual-only plane;
  * emits conservative collision boxes for the physical arena features.

Coordinates match the package convention: x=east, y=north, z=up, floor z=0,
with the inner field [0,12] x [0,8] m. ``offset_x/offset_y`` translate map
coordinates so a chosen spawn point sits at world (0,0).
"""
from __future__ import annotations

import gzip
import json
import os
import re
from pathlib import Path
from typing import Iterable

import numpy as np

DEFAULT_MAP_ROOT = Path('/home/yeht/RMUL2027_map_transfer_20261016_STEP_R1')
ENV_MAP_ROOT = 'RMUL2027_MAP'


def find_map_root(value=None) -> Path | None:
    """Resolve the map transfer package root, or return None if unavailable."""
    candidates = []
    if value not in (None, False, '', True):
        candidates.append(Path(value).expanduser())
    env = os.environ.get(ENV_MAP_ROOT)
    if env:
        candidates.append(Path(env).expanduser())
    candidates.append(DEFAULT_MAP_ROOT)
    candidates.append(Path(__file__).resolve().parent / 'assets' / 'rmul2027')
    for candidate in candidates:
        try:
            root = candidate.resolve()
        except OSError:
            continue
        if (root / 'src/guodong_sentry_sim/maps/rmul_2027/step_geometry.json.gz').is_file():
            return root
    return None


def geometry_path(root: Path) -> Path:
    return root / 'src/guodong_sentry_sim/maps/rmul_2027/step_geometry.json.gz'


def texture_path(root: Path) -> Path:
    return (root / 'src/guodong_sentry_sim/models/rmul_2027/materials/textures'
            / 'official_top.png')


def load_faces(root: Path):
    with gzip.open(geometry_path(root), 'rt', encoding='utf-8') as stream:
        data = json.load(stream)
    return data['faces']


def _is_planar(vertices: np.ndarray) -> bool:
    if len(vertices) < 4:
        return True
    center = vertices.mean(axis=0)
    _, singular, _ = np.linalg.svd(vertices - center, full_matrices=False)
    return singular.shape[0] < 3 or float(singular[2]) < 1e-7 * max(1., float(singular[0]))


def _write_obj(path: Path, triangles: np.ndarray, planar: bool):
    """Write triangles as OBJ; give planar decal groups a tiny thickness."""
    tris = np.asarray(triangles, dtype=float).reshape(-1, 3, 3)
    if planar and len(tris):
        # MuJoCo requires a non-coplanar mesh for convex-hull construction,
        # even for visual-only geoms. Extrude the thin decals by 0.2 mm.
        normal = np.cross(tris[0, 1] - tris[0, 0], tris[0, 2] - tris[0, 0])
        norm = float(np.linalg.norm(normal))
        if norm > 1e-12:
            normal = normal / norm * 0.0002
        else:
            normal = np.array([0., 0., 0.0002])
        top = tris + normal
        bottom = tris - normal
        pieces = [top, bottom]
        for i in range(len(tris)):
            a, b, c = tris[i]
            n = normal / max(float(np.linalg.norm(normal)), 1e-12) * 0.0002
            at, bt, ct = a + n, b + n, c + n
            ab, bb, cb = a - n, b - n, c - n
            pieces.extend([
                np.array([[at, bt, bb], [at, bb, ab]]),
                np.array([[bt, ct, cb], [bt, cb, bb]]),
                np.array([[ct, at, ab], [ct, ab, cb]]),
            ])
        tris = np.concatenate(pieces, axis=0)
    with path.open('w', encoding='utf-8') as f:
        for tri in tris:
            for vertex in tri:
                f.write(f'v {vertex[0]:.9g} {vertex[1]:.9g} {vertex[2]:.9g}\n')
        for i in range(0, len(tris) * 3, 3):
            f.write(f'f {i + 1} {i + 2} {i + 3}\n')


def _box(name: str, x0: float, y0: float, z0: float,
         x1: float, y1: float, z1: float,
         offx: float, offy: float, friction: float,
         rgba: str = '0.55 0.58 0.62 0.35') -> str:
    cx = 0.5 * (x0 + x1) + offx
    cy = 0.5 * (y0 + y1) + offy
    cz = 0.5 * (z0 + z1)
    sx = 0.5 * (x1 - x0)
    sy = 0.5 * (y1 - y0)
    sz = 0.5 * (z1 - z0)
    return (
        f'<geom name="{name}" type="box" size="{sx:.6f} {sy:.6f} {sz:.6f}" '
        f'pos="{cx:.6f} {cy:.6f} {cz:.6f}" rgba="{rgba}" '
        f'friction="{friction:.3f} 0.01 0.001" contype="5" conaffinity="5" '
        f'solref="0.003 1" solimp="0.95 0.99 0.001" />'
    )


def collision_geoms(root: Path, offx: float, offy: float,
                    friction: float = 0.8) -> list[str]:
    """Build static collision boxes for the official STEP R1 arena.

    The official top texture supplies the visual markings; these boxes follow
    the measured bounds in maps/rmul_2027/step_measurements.json.
    """
    geoms = [
        # Perimeter walls: outer [-0.3,12.3] x [-0.3,8.3], height 0.42 m.
        _box('rmul_wall_west', -0.3, -0.3, 0.0, 0.0, 8.3, 0.42, offx, offy, friction),
        _box('rmul_wall_east', 12.0, -0.3, 0.0, 12.3, 8.3, 0.42, offx, offy, friction),
        _box('rmul_wall_south', 0.0, -0.3, 0.0, 12.0, 0.0, 0.42, offx, offy, friction),
        _box('rmul_wall_north', 0.0, 8.0, 0.0, 12.0, 8.3, 0.42, offx, offy, friction),
        # Red / blue highland decks (2.0 x 4.06 m, 0.2 m high).
        _box('rmul_red_highland', 2.5, 3.0, 0.0, 4.5, 7.06, 0.2, offx, offy, friction,
             '0.88 0.95 1.0 1'),
        _box('rmul_blue_highland', 7.5, 0.94, 0.0, 9.5, 5.0, 0.2, offx, offy, friction,
             '0.88 0.95 1.0 1'),
        # Highland parapets: 0.15 x 1.8 m, top z=0.4.
        _box('rmul_red_parapet', 4.35, 3.9, 0.2, 4.5, 5.7, 0.4, offx, offy, friction,
             '0.2 0.2 0.2 1'),
        _box('rmul_blue_parapet', 7.5, 2.3, 0.2, 7.65, 4.1, 0.4, offx, offy, friction,
             '0.2 0.2 0.2 1'),
        # Workbenches (0.75 x 0.45 m, top z=0.403 m).
        _box('rmul_red_workbench', 0.0, 7.55, 0.0, 0.75, 8.0, 0.403, offx, offy, friction,
             '0.88 0.95 1.0 1'),
        _box('rmul_blue_workbench', 11.25, 0.0, 0.0, 12.0, 0.45, 0.403, offx, offy, friction,
             '0.88 0.95 1.0 1'),
        # Central control zone plate: 3 x 3 m, top z=0.01 m.
        _box('rmul_center_control', 4.5, 2.5, 0.0, 7.5, 5.5, 0.01, offx, offy, friction,
             '0.64 0.80 0.90 0.8'),
        # Tunnel roof slabs: underside z=0.25 m, top z=0.27 m.
        _box('rmul_red_tunnel_roof', 3.325, 6.98, 0.25, 3.675, 7.94, 0.27, offx, offy, friction,
             '0.88 0.95 1.0 1'),
        _box('rmul_blue_tunnel_roof', 8.325, 0.06, 0.25, 8.675, 1.02, 0.27, offx, offy, friction,
             '0.88 0.95 1.0 1'),
    ]
    return geoms


def inject_into_xml(text: str, temp_dir: Path, root: Path,
                    spawn=(1.25, 6.75), floor_friction: float = 0.8,
                    visual: bool = True) -> str:
    """Return XML with RMUL visual assets and static collision boxes inserted."""
    offx = -float(spawn[0])
    offy = -float(spawn[1])
    asset_lines = []
    mesh_geoms = []

    if visual:
        faces = load_faces(root)
        groups: dict[tuple, list] = {}
        for face in faces:
            tris = np.asarray(face['triangles_m'], dtype=float).reshape(-1, 3, 3)
            if len(tris) == 0:
                continue
            # Skip the flat floor/2-3 mm mat layers: the textured plane below
            # displays the official floor atlas without z-fighting.
            if float(tris[:, :, 2].max()) <= 0.0045:
                continue
            # Pad to 1/1000 colour key.
            color = tuple(int(round(float(c) * 1000.0)) for c in face['srgb'])
            groups.setdefault(color, []).append(tris)
        asset_dir = temp_dir / 'rmul2027_visual'
        asset_dir.mkdir(parents=True, exist_ok=True)
        for idx, (color, chunks) in enumerate(sorted(groups.items())):
            tris = np.concatenate(chunks, axis=0)
            vertices = tris.reshape(-1, 3)
            planar = _is_planar(vertices)
            obj_name = f'rmul_visual_{idx}.obj'
            _write_obj(asset_dir / obj_name, tris, planar)
            asset_lines.append(
                f'<mesh name="rmul_visual_{idx}" file="{asset_dir / obj_name}" />'
            )
            r, g, b = (c / 1000.0 for c in color)
            mesh_geoms.append(
                f'<geom name="rmul_visual_{idx}" type="mesh" mesh="rmul_visual_{idx}" '
                f'pos="{offx:.6f} {offy:.6f} 0" rgba="{r:.4f} {g:.4f} {b:.4f} 1" '
                f'contype="0" conaffinity="0" />'
            )
        tex = texture_path(root)
        if tex.is_file():
            asset_lines.append(f'<texture name="rmul_floor_tex" type="2d" file="{tex}" />')
            asset_lines.append(
                '<material name="rmul_floor_mat" texture="rmul_floor_tex" '
                'texrepeat="1 1" texuniform="false" specular="0.05" shininess="0.1" />'
            )
            mesh_geoms.append(
                f'<geom name="rmul_floor_visual" type="plane" size="6 4 0.01" '
                f'pos="{offx + 6.0:.6f} {offy + 4.0:.6f} 0.0003" '
                f'material="rmul_floor_mat" contype="0" conaffinity="0" />'
            )

    collision = collision_geoms(root, offx, offy, floor_friction)
    if asset_lines:
        if '</asset>' not in text:
            raise RuntimeError('MuJoCo XML lacks asset block for RMUL map')
        text = text.replace('</asset>', '\n    ' + '\n    '.join(asset_lines) + '\n  </asset>', 1)
    world_extra = '\n    ' + '\n    '.join(mesh_geoms + collision)
    text = text.replace('<worldbody>', '<worldbody>' + world_extra, 1)
    # Floor collision plane friction follows the map setting.
    def replace_floor(match):
        line = match.group(0)
        return re.sub(r'friction="[^"]+"', f'friction="{floor_friction:.3f} 0.01 0.001"', line)
    text = re.sub(r'<geom name="floor"[^>]*/>', replace_floor, text, count=1)
    return text
