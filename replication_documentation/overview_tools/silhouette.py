"""Flat 2D outlines of assembly parts, for Fabrica-style schematics.

The part meshes (assets/fabrica/<assembly>/<id>.obj, cm, assembled frame)
are rotated into a view and projected orthographically; the projected
triangles of one part are merged into one polygon (its silhouette).
"""
import os

import numpy as np
import trimesh
from shapely.geometry import Polygon
from shapely.ops import unary_union

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

# Fabrica Fig. 2 colours (most frequent pixel colours of its tiles,
# paper.pdf at 600 dpi)
BLUE_FILL = '#BCD9E7'   # moving part
BLUE_EDGE = '#4878BC'   # its outline; also the held part in tile 3
PLATE = '#88A4CE'       # held base plate, tile 2
GHOST = '#A6A6A6'       # faded goal assembly
GRAPH_GRAY = '#8E8E8E'  # level boxes of the graphs
GREEN = '#C6DEB7'       # optimal path, tile 3
CYAN = '#5BC0DE'        # move grasp, tile 3 inset
BG_GRAY = '#ECECEC'     # panel


def load_parts(assembly='gamepad'):
    """Part meshes by id (int), cm, assembled frame."""
    part_dir = os.path.join(REPO, 'assets', 'fabrica', assembly)
    ids = sorted(int(f[:-4]) for f in os.listdir(part_dir)
                 if f.endswith('.obj') and f[:-4].isdigit())
    return {i: trimesh.load(os.path.join(part_dir, f'{i}.obj'))
            for i in ids}


def view_matrix(yaw_deg, tilt_deg):
    """Rotation into a view: z about yaw, then tilt about the new x.

    After the rotation, x is right on the page, z is up and y points
    away from the viewer (depth).
    """
    a, b = np.radians(yaw_deg), np.radians(tilt_deg)
    rz = np.array([[np.cos(a), -np.sin(a), 0],
                   [np.sin(a), np.cos(a), 0],
                   [0, 0, 1]])
    rx = np.array([[1, 0, 0],
                   [0, np.cos(b), -np.sin(b)],
                   [0, np.sin(b), np.cos(b)]])
    return rx @ rz


def silhouette(mesh, R, offset=(0.0, 0.0, 0.0)):
    """Outline of a mesh in the view R, as a shapely polygon (page cm).

    offset: translation (cm, assembled frame) applied before the view,
    e.g. to show a part lifted out of the assembly.
    """
    v = (mesh.vertices + np.asarray(offset)) @ R.T
    pts = v[:, [0, 2]]
    tris = [Polygon(pts[f]) for f in mesh.faces]
    tris = [t for t in tris if t.area > 1e-9]
    return unary_union(tris).buffer(0)


def depth(mesh, R, offset=(0.0, 0.0, 0.0)):
    """Mean depth of a mesh in the view R (larger = farther)."""
    return float(((mesh.vertices.mean(0) + np.asarray(offset)) @ R.T)[1])


def project(point, R):
    """Page coordinates (cm) of a 3D point (cm, assembled frame)."""
    p = np.asarray(point) @ R.T
    return np.array([p[0], p[2]])


def draw_poly(ax, poly, face, edge, lw=1.2, alpha=1.0, zorder=1,
              ls='-'):
    """Fill and outline a shapely (multi)polygon on a matplotlib axis."""
    geoms = getattr(poly, 'geoms', [poly])
    for g in geoms:
        x, y = g.exterior.xy
        ax.fill(x, y, facecolor=face, edgecolor=edge, linewidth=lw,
                alpha=alpha, zorder=zorder, linestyle=ls,
                joinstyle='round')


def gripper(ax, c, u, w=0.9, L=0.9, color='black', lw=1.3, zorder=8):
    """Gripper icon in Fabrica's style (an open bracket).

    c: point between the finger tips; u: direction from the gripper
    towards the part (the approach); w: half opening; L: finger length.
    """
    u = np.asarray(u, float) / np.linalg.norm(u)
    v = np.array([-u[1], u[0]])
    c = np.asarray(c, float)
    tips = [c + w * v, c - w * v]
    bases = [t - L * u for t in tips]
    palm_c = c - L * u
    stem = palm_c - 0.6 * L * u
    kw = dict(color=color, lw=lw, zorder=zorder, solid_capstyle='round')
    for t, b in zip(tips, bases):
        ax.plot([t[0], b[0]], [t[1], b[1]], **kw)
    ax.plot([bases[0][0], bases[1][0]], [bases[0][1], bases[1][1]], **kw)
    ax.plot([palm_c[0], stem[0]], [palm_c[1], stem[1]], **kw)
    return stem


def arm(ax, base_box, joints, link_w=7.0, zorder=3):
    """Robot arm in Fabrica's style: base box, white links, joints.

    base_box: (x, y, width, height); joints: list of points from the
    shoulder to the wrist (page units).
    """
    from matplotlib.patches import Circle, Rectangle
    x, y, bw, bh = base_box
    ax.add_patch(Rectangle((x, y), bw, bh, fc='white', ec='black',
                           lw=1.8, zorder=zorder))
    j = np.asarray(joints, float)
    ax.plot(j[:, 0], j[:, 1], color='black', lw=link_w + 3.0,
            solid_capstyle='round', solid_joinstyle='round',
            zorder=zorder + 1)
    ax.plot(j[:, 0], j[:, 1], color='white', lw=link_w,
            solid_capstyle='round', solid_joinstyle='round',
            zorder=zorder + 2)
    for k, p in enumerate(j[:-1]):
        r = 0.95 if k < 2 else 0.7
        ax.add_patch(Circle(p, r, fc='white', ec='black', lw=1.8,
                            zorder=zorder + 3))
