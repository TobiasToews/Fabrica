"""Render tile 5 of the overview figure: strict motion planning.

Two images from one verified flat plan (traj.npy of run_motion_plan.py):
  A  still image: move arm, carried part, 1 cm clearance hull, walls
  B  overlay (onion skin): several poses of the same insertion stacked,
     early poses faint, the last one opaque, no path trace

The hold arm is hidden (in the lab a human holds the first part).
The hull is an illustration (convex hull of hand, fingers and carried
part grown by 1 cm), not the exact geometry the checks use.
The virtual side walls are placed at +-65 cm along the robot's y axis
(franka-interface branch fabrica-ics); the floor wall lies below the
table and is left out.

Units: traj.npy and the meshes are in cm; the Blender scene in dm
(scale 0.1), as in rendering/render_traj_blender.py.
"""
import argparse
import os
import pickle
import sys

import numpy as np

REPO = os.environ.get('FABRICA_REPO', os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'rendering'))

import imageio.v2 as imageio  # noqa: E402
import trimesh  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

import bbox  # noqa: E402
from planning.robot.geometry import (  # noqa: E402
    load_arm_meshes, load_gripper_meshes, load_part_meshes)
from rendering.render_traj_blender import (  # noqa: E402
    get_arm_shapes, get_gripper_shapes, get_mat_map, get_part_shapes)

def _set_normal_mode(self, mode='vertex', **kwargs):
    """bbox targets Blender 4.0; 4.1+ dropped use_auto_smooth."""
    mesh = self.bpy_data
    if mode.casefold() == 'vertex':
        angle = np.radians(kwargs.pop('auto_smooth_angle', 30.0))
        if hasattr(mesh, 'use_auto_smooth'):
            mesh.use_auto_smooth = kwargs.pop('use_auto_smooth', False)
            mesh.auto_smooth_angle = angle
            mesh.shade_smooth()
        else:
            mesh.shade_smooth()
            if hasattr(mesh, 'set_sharpness_by_angle'):
                mesh.set_sharpness_by_angle(angle=angle)
    else:
        mesh.shade_flat()


bbox.shape.base.BaseShape.set_normal_mode = _set_normal_mode

SCALE = 0.1  # cm -> dm
WALL_Y_CM = 65.0  # franka-interface side walls, robot frame
HULL_BODIES = ['panda_hand', 'panda_leftfinger', 'panda_rightfinger']


def grown_hull(mesh, d):
    """Convex hull of a mesh grown by d (Minkowski sum with a sphere)."""
    if isinstance(mesh, trimesh.Scene):
        mesh = mesh.to_geometry()
    hull = mesh.convex_hull
    dirs = trimesh.creation.icosphere(subdivisions=2).vertices
    pts = (hull.vertices[:, None, :] + d * dirs[None]).reshape(-1, 3)
    return trimesh.convex.convex_hull(pts)


def wall_box(link0, y_robot, x_range, z_range):
    """Thin box at robot-frame y = y_robot, in world cm."""
    R, t = link0[:3, :3], link0[:3, 3]
    corners = []
    for x in x_range:
        for z in z_range:
            for dy in (-0.15, 0.15):
                p_robot = np.array([x, y_robot + dy, z - t[2]])
                corners.append(R @ p_robot + t)
    return trimesh.convex.convex_hull(np.array(corners))


def pose(shape, matrix):
    shape.set_rotation(Rotation.from_matrix(matrix[:3, :3]).as_euler('xyz'))
    shape.set_location(matrix[:3, 3] * SCALE)
    shape.set_scale(SCALE)


def set_visible(shape, visible):
    shape.bpy_obj.hide_render = not visible
    shape.bpy_obj.hide_viewport = not visible


def main(args):
    log_dir = os.path.join(REPO, args.log_dir)
    assembly_dir = os.path.join(REPO, args.assembly_dir)
    asset_dir = os.path.join(REPO, 'assets')
    os.makedirs(args.out, exist_ok=True)

    with open(os.path.join(log_dir, 'grasps.pkl'), 'rb') as fp:
        grasps = pickle.load(fp)
    arm_type, gripper_type = grasps['arm'], grasps['gripper']
    has_ft = grasps['ft_sensor']
    traj = np.load(os.path.join(log_dir, 'traj.npy'), allow_pickle=True)

    arm_meshes = load_arm_meshes(arm_type, asset_dir, visual=True,
                                 convex=False, combined=False)
    gripper_meshes = load_gripper_meshes(gripper_type, asset_dir,
                                         has_ft_sensor=True, visual=True,
                                         combined=False)
    part_meshes = load_part_meshes(assembly_dir, transform='none',
                                   combined=False)
    board = trimesh.load_mesh(os.path.join(asset_dir, 'optical_board.obj'))

    blender = bbox.Blender(width=args.width, height=args.height,
                           resolution_percentage=100, samples=args.spp,
                           use_gpu=args.gpu, use_denoise=True,
                           max_bounces=4, transparent=True)
    blender.set_ambient_light(bbox.utils.Color.from_rgb(0.45, 0.45, 0.45, 1.0))
    bbox.light.SunLight(strength=args.sun, angle=0.3,
                        origin=(0.4, -0.6, 1.0), target=(0, 0, 0))

    mat_map = get_mat_map()
    shapes = {}
    shapes.update(get_arm_shapes(arm_type, arm_meshes, mat_map))
    shapes.update(get_gripper_shapes(gripper_type, gripper_meshes, has_ft,
                                     mat_map))
    shapes.update(get_part_shapes(part_meshes))
    board_shape = bbox.shape.MeshShape.from_trimesh(board)
    board_shape.set_mat(bbox.mat.PlasticMat(
        bbox.utils.Color.from_rgb(0.80, 0.80, 0.80, 1.0, value=1.5)))
    shapes['optical_board'] = [board_shape]

    # hold arm: hidden (a human holds the first part)
    for name, lst in shapes.items():
        if name.endswith('_hold'):
            for s in lst:
                set_visible(s, False)

    hull_mat = bbox.mat.TransparentMat(
        bbox.utils.Color.from_rgb(0.35, 0.65, 1.0, 1.0),
        alpha=args.hull_alpha, transmission=0.0, roughness=0.4)
    all_meshes = {**arm_meshes, **gripper_meshes, **part_meshes}
    hulls = {}  # (body, pad in cm) -> shape, made on first use

    def get_hull(name, pad):
        if (name, pad) not in hulls:
            h = bbox.shape.MeshShape.from_trimesh(
                grown_hull(all_meshes[name], pad))
            h.set_mat(hull_mat)
            h.set_normal_mode('vertex', use_auto_smooth=True)
            hulls[(name, pad)] = h
        return hulls[(name, pad)]

    wall_mat = bbox.mat.TransparentMat(
        bbox.utils.Color.from_rgb(0.85, 0.25, 0.2, 1.0),
        alpha=args.wall_alpha, transmission=0.0, roughness=0.6)
    link0 = traj[0]['panda_link0_move']
    edge_mat = bbox.mat.PlasticMat(
        bbox.utils.Color.from_rgb(0.85, 0.2, 0.15, 1.0, value=2.0))
    x0, x1, z0, z1 = -35.0, 75.0, 0.0, args.wall_height
    e = 0.8  # cm, half width of the frame bars
    walls = [y for y, use in ((-WALL_Y_CM, args.wall_left),
                              (WALL_Y_CM, args.wall_right)) if use]
    for y in walls:
        pieces = [(wall_box(link0, y, (x0, x1), (z0, z1)), wall_mat)]
        for xr, zr in (((x0, x1), (z1 - e, z1 + e)),
                       ((x0 - e, x0 + e), (z0, z1)),
                       ((x1 - e, x1 + e), (z0, z1))):
            pieces.append((wall_box(link0, y, xr, zr), edge_mat))
        for mesh, mat in pieces:
            w = bbox.shape.MeshShape.from_trimesh(mesh)
            w.set_mat(mat)
            pose(w, np.eye(4))

    cam = bbox.cam.PerspectiveCam(
        origin=np.array(args.cam_origin) * SCALE,
        target=np.array(args.cam_target) * SCALE, up=(0, 0, 1),
        fov=args.fov)

    part_key = f'part{args.part}'
    rest = traj[0][part_key][:3, 3]
    carry_from = next(k for k in range(len(traj))
                      if np.linalg.norm(traj[k][part_key][:3, 3] - rest)
                      > 1e-3)

    def apply_frame(k, robot=True, grip_pad=0.0, part_pad=0.0):
        """Pose every body as in frame k; show hulls of the given pads."""
        frame = traj[k]
        for name, lst in shapes.items():
            if name.endswith('_hold'):
                continue
            for s in lst:
                if name not in frame:
                    set_visible(s, False)
                    continue
                pose(s, frame[name])
                vis = robot or not name.endswith('_move')
                if name == part_key and not robot:
                    vis = False
                set_visible(s, vis)
        for h in hulls.values():
            set_visible(h, False)
        if not robot:
            return
        wanted = [(b, grip_pad) for b in HULL_BODIES] + [(part_key, part_pad)]
        for body, pad in wanted:
            if pad <= 0:
                continue
            h = get_hull(body, pad)
            key = body if body.startswith('part') else body + '_move'
            pose(h, frame[key])
            set_visible(h, True)

    def render(k, path, robot=True, grip_pad=0.0, part_pad=0.0):
        apply_frame(k, robot, grip_pad, part_pad)
        blender.render(path, cam)
        return imageio.imread(path).astype(np.float32) / 255.0

    def overlay(specs, name):
        """specs: list of (frame, gripper pad, part pad, alpha)."""
        bg = render(specs[-1][0], os.path.join(args.out, f'{name}_bg.png'),
                    robot=False)
        out = bg.copy()
        # faintest first, so a more opaque pose stays on top where they overlap
        for k, gp, pp, alpha in sorted(specs, key=lambda sp: sp[3]):
            img = render(k, os.path.join(args.out, f'{name}_pose_{k}.png'),
                         grip_pad=gp, part_pad=pp)
            diff = np.abs(img - bg).max(axis=2, keepdims=True)
            # alpha > 1: gain on the soft mask, so that faint pixels of
            # the pose (light arm on a light background, shadows) are
            # taken over fully as well
            mask = np.clip(np.clip((diff - 0.02) * 12.0, 0.0, 1.0) * alpha,
                           0.0, 1.0)
            out = out * (1 - mask) + img * mask
        imageio.imwrite(os.path.join(args.out, f'{name}_overlay.png'),
                        (np.clip(out, 0, 1) * 255).astype(np.uint8))

    if args.still is not None and args.still >= 0:
        gp, pp = (float(v) for v in args.still_pad.split(':'))
        render(args.still, os.path.join(args.out, f'A_still_{args.still}.png'),
               grip_pad=gp, part_pad=pp)

    if args.poses:
        specs = []
        for item in args.poses.split(','):
            k, gp, pp, a = item.split(':')
            specs.append((int(k), float(gp), float(pp), float(a)))
        overlay(specs, 'C')


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--log-dir',
                   default='logs/v0.3_exp_gamepad_flat_z33_run1/gamepad')
    p.add_argument('--assembly-dir', default='assets/fabrica/gamepad')
    p.add_argument('--part', type=int, default=4)
    p.add_argument('--still', type=int, default=1620)
    p.add_argument('--still-pad', default='1.0:1.0',
                   help='gripper pad : part pad (cm) of the still image')
    p.add_argument('--poses', default='1265:1.0:0:0.4,1450:1.0:1.0:0.4,'
                   '1700:0.2:0:1.0',
                   help='frame:gripper pad:part pad:opacity, comma separated;'
                   ' pads in cm, 0 = no hull')
    p.add_argument('--out', required=True)
    p.add_argument('--width', type=int, default=800)
    p.add_argument('--height', type=int, default=600)
    p.add_argument('--spp', type=int, default=16)
    p.add_argument('--gpu', action='store_true')
    p.add_argument('--sun', type=float, default=2.0)
    p.add_argument('--hull-alpha', type=float, default=0.25)
    p.add_argument('--wall-alpha', type=float, default=0.05)
    p.add_argument('--wall-height', type=float, default=70.0)
    p.add_argument('--wall-left', type=int, default=0)
    p.add_argument('--wall-right', type=int, default=0)
    p.add_argument('--cam-origin', type=float, nargs=3,
                   default=[-40.0, -110.0, 80.0])
    p.add_argument('--cam-target', type=float, nargs=3,
                   default=[25.0, 0.0, 10.0])
    p.add_argument('--fov', type=float, default=50.0)
    main(p.parse_args())
