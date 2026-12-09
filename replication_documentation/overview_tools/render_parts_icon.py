"""Gamepad assembly for the 'Part Meshes' input tile: assembled pose,
part colours as in render_traj_blender.py (get_part_shapes)."""
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(
    os.path.abspath(__file__)), '..', '..'))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'rendering'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render_motion_tile  # noqa: E402,F401  (patches bbox, Blender 4.2)
import bbox  # noqa: E402
from planning.robot.geometry import load_part_meshes  # noqa: E402
from rendering.render_traj_blender import get_part_shapes  # noqa: E402

# usage: render_parts_icon.py <assembly> <out.png> <explode> <w> <h> <spp>
#        [camera distance factor, default 1] [camera yaw deg, default 0]
assembly, out = sys.argv[1], sys.argv[2]
explode, w, h, spp = (float(sys.argv[3]), int(sys.argv[4]),
                      int(sys.argv[5]), int(sys.argv[6]))
dist = float(sys.argv[7]) if len(sys.argv) > 7 else 1.0  # camera
yaw = np.radians(float(sys.argv[8])) if len(sys.argv) > 8 else 0.0  # camera, about z
meshes = load_part_meshes(os.path.join(REPO, 'assets/fabrica', assembly),
                          transform='none', combined=False)
center = np.mean([m.bounds.mean(0) for m in meshes.values()], axis=0)
blender = bbox.Blender(width=w, height=h, samples=spp, use_gpu=False,
                       use_denoise=True, transparent=True)
blender.set_ambient_light(bbox.utils.Color.from_rgb(0.45, 0.45, 0.45, 1.0))
bbox.light.SunLight(strength=2.0, angle=0.3, origin=(0.3, -0.6, 1.0),
                    target=(0, 0, 0))
shapes = get_part_shapes(meshes)
for name, lst in shapes.items():
    m = meshes[name]
    # explode upwards (z) by the height of the part's centre over the base
    lift = max(m.bounds.mean(0)[2] - center[2], 0.0) * explode
    for s in lst:
        s.set_location(((-center[0]) * 0.1, (-center[1]) * 0.1,
                        (-center[2] + lift) * 0.1))
        s.set_scale(0.1)
rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0],
               [0, 0, 1]])
cam = bbox.cam.PerspectiveCam(origin=tuple(rz @ (dist * np.array((1.7, -3.0, 2.6)))),
                              target=(0, 0, 0.1),
                              up=(0, 0, 1), fov=30)
blender.render(out, cam)
