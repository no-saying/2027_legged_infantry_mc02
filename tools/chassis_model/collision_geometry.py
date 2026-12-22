"""Refine wheel/base contacts without changing the existing floor envelope.

The full base STL hull bridges the space between CAD components beside the
wheels. Its false contacts prevented short-leg recovery. Convex parts retain
physical wheel/base collisions; the original hull still handles the floor.
The decomposition is approximate (see the asset's warning and parameters).
"""
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import re


@lru_cache(maxsize=1)
def _parts():
    assets = Path(__file__).resolve().parent/'assets'
    asset = json.loads((assets/'collision/base_link_convex.json').read_text())
    if hashlib.sha256((assets/asset['source']).read_bytes()).hexdigest() != asset['source_sha256']:
        raise RuntimeError('base collision decomposition does not match the CAD mesh')
    meshes, geoms = [], []
    # These CoACD parts over-approximate the concave chassis recesses beside
    # the wheels and bulge into the wheel envelope. Part 18 bridged a left-side
    # recess (contacted from l≈120 mm at swing -0.2); parts 28/32/44/47 are the
    # outboard side plates that blocked wheel retraction at l≈135-155 mm during
    # step-up (wheel centre stopped ~3 cm below the 0.2 m step top, so the
    # driven wheel wedged into the step corner and MuJoCo ejected the chassis).
    # The source CAD excludes base_link<->wheel contacts; removing these false
    # hull contacts lets the wheel retract to ~90 mm and roll smoothly onto the
    # step instead of being forced through the corner.
    skip_parts = {18, 28, 32, 44, 47}
    for i, part in enumerate(asset['parts']):
        if i in skip_parts:
            continue
        name = f'base_wheel_collision_{i}'
        vertices = ' '.join(format(x, '.9g') for row in part['vertices'] for x in row)
        faces = ' '.join(str(x) for row in part['faces'] for x in row)
        meshes.append(f'<mesh name="{name}" vertex="{vertices}" face="{faces}" />')
        geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" '
                     'contype="2" conaffinity="2" group="3" rgba="0.4 0.8 0.5 0.15" />')
    return '\n'.join(meshes), '\n'.join(geoms)


def refine_base_wheel_collision(xml):
    meshes, geoms = _parts()
    xml = xml.replace('</asset>', meshes+'\n</asset>', 1)
    xml, count = re.subn(r'(<geom type="mesh" mesh="mesh_0"[^>]*?)(\s*/>)',
        lambda m: m[1]+' contype="4" conaffinity="4"'+m[2]+'\n'+geoms, xml, count=1)
    if count != 1:
        raise RuntimeError('missing base CAD collision mesh')
    # Bit 1: ordinary links/floor/wheels; bit 2: wheels/base parts;
    # bit 4: floor/original base hull. Both sides must retain the intended pair.
    xml, count = re.subn(r'(<geom name="floor"[^>]*?)contype="1" conaffinity="1"',
                         r'\1contype="5" conaffinity="5"', xml, count=1)
    if count != 1:
        raise RuntimeError('missing floor collision geometry')
    old = 'type="cylinder" size="0.0735 0.01425" contype="1" conaffinity="1"'
    if xml.count(old) != 2:
        raise RuntimeError('missing wheel collision cylinders')
    return xml.replace(old, old.replace('contype="1" conaffinity="1"',
                                       'contype="3" conaffinity="3"'))
