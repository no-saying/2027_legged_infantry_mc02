#!/usr/bin/env python3
"""Regenerate the approximate CAD convex parts used for wheel/base contact."""
import hashlib
import json
from pathlib import Path

import coacd
import numpy as np
import trimesh


def main():
    assets = Path(__file__).resolve().parent/'assets'
    path = assets/'collision/base_link_convex.json'
    asset = json.loads(path.read_text())
    source = assets/asset['source']
    mesh = trimesh.load(source, force='mesh')
    options = dict(asset['parameters'])
    mesh.merge_vertices(digits_vertex=options.pop('merge_vertex_digits'))
    hulls = coacd.run_coacd(coacd.Mesh(np.asarray(mesh.vertices, dtype=np.float64),
                                     np.asarray(mesh.faces, dtype=np.int32)), **options)
    asset['source_sha256'] = hashlib.sha256(source.read_bytes()).hexdigest()
    asset['parts'] = [dict(vertices=v.tolist(), faces=f.tolist()) for v,f in hulls]
    asset['warning'] = ('Approximate convex parts; inspect generator concavity warnings and '
                        'validate wheel clearance. Floor contact retains the original hull.')
    path.write_text(json.dumps(asset, separators=(',', ':'))+'\n')
    print(f'Wrote {len(hulls)} convex parts to {path}')


if __name__ == '__main__':
    main()
