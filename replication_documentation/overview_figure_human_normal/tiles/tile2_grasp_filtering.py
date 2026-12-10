"""Tile 2 (Grasp Filtering) of the overview figure, for human_normal.

Same layout as Fabrica's Fig. 2, tile 2 (and as the gamepad version).
The state shown: leg 1 is already in the base (part 0), leg 2 is the
next part. Top: the precedence nodes over the faded assembly, leg 2
with candidate grasps. Bottom: the move arm inserts leg 2 while the
hold arm holds the base.

View from behind, so leg 2 is on the left (next to the move arm).
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'overview_tools'))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch  # noqa: E402
from shapely.affinity import scale, translate  # noqa: E402

from silhouette import (BG_GRAY, BLUE_FILL, GHOST, PLATE, arm,  # noqa: E402
                        draw_poly, gripper, load_parts, project,
                        silhouette, view_matrix)

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = HERE
BASE, DONE, NEXT = 0, 1, 2
LIFT = 3.0  # cm, leg 2 drawn this far above its goal (bottom scene)


def bounds(poly):
    return poly.bounds  # minx, miny, maxx, maxy


def node(ax, p, label, fill='white', r=1.05):
    ax.add_patch(Circle(p, r, fc=fill, ec='black', lw=1.6, zorder=9))
    ax.text(*p, label, ha='center', va='center', fontsize=11, zorder=10)


def edge(ax, p0, p1, r=1.05):
    p0, p1 = np.asarray(p0), np.asarray(p1)
    d = (p1 - p0) / np.linalg.norm(p1 - p0)
    ax.add_patch(FancyArrowPatch(
        p0 + r * d, p1 - r * d, arrowstyle='-|>', mutation_scale=14,
        lw=1.8, color='black', zorder=8, shrinkA=0, shrinkB=0))


def main():
    parts = load_parts('human_normal')
    R = view_matrix(180, 12)
    S_TOP, S_BOT = 1.05, 1.05  # drawing scale of the figure, top/bottom
    sil = {i: silhouette(parts[i], R) for i in (BASE, DONE, NEXT)}
    centre = {i: project(parts[i].vertices.mean(0), R)
              for i in (BASE, DONE, NEXT)}

    def place(poly, k, off):
        return translate(scale(poly, k, k, origin=(0, 0)), *off)

    fig, ax = plt.subplots(figsize=(4.4, 4.5))
    fig.patch.set_facecolor(BG_GRAY)
    ax.set_facecolor(BG_GRAY)

    # ---- top: nodes over the faded assembly --------------------------
    T = np.array([-8.0, 22.0])
    for i in (BASE, DONE, NEXT):
        draw_poly(ax, place(sil[i], S_TOP, T), 'white', GHOST, lw=1.6,
                  alpha=0.55, zorder=2)
    p3 = S_TOP * centre[BASE] + T + [0, -0.6]
    p4 = S_TOP * centre[DONE] + T + [0, 2.0]
    p2 = S_TOP * centre[NEXT] + T + [0, 2.0]
    edge(ax, p3, p4)
    edge(ax, p3, p2)
    node(ax, p3, str(BASE))
    node(ax, p4, str(DONE))
    node(ax, p2, str(NEXT), fill=BLUE_FILL)

    # part 2 with candidate grasps, linked to its node
    big = scale(sil[NEXT], 1.0, 1.0, origin='centroid')
    q = np.array([14.5, 27.5])
    big = translate(big, *(q - np.array(big.centroid.coords[0])))
    draw_poly(ax, big, BLUE_FILL, 'black', lw=1.8, zorder=4)
    # node 1 sits right of node 2: lead the line up and over it
    up = max(p2[1], p4[1]) + 2.6
    ax.plot([p2[0], p2[0], bounds(big)[0] - 3.2],
            [p2[1] + 1.05, up, q[1]], color='black', lw=1.0, zorder=3)
    hw = (bounds(big)[2] - bounds(big)[0]) / 2
    hh = (bounds(big)[3] - bounds(big)[1]) / 2
    for ang in (35, 145, 215, 325):
        a = np.radians(ang)
        out = np.array([np.cos(a) * (hw + 1.9), np.sin(a) * (hh + 1.6)])
        gripper(ax, q + out, -out, w=0.8, L=0.85, lw=1.4)

    # ---- bottom: two arms, part 2 being inserted ---------------------
    B = np.array([0.0, 3.0])
    base_b = place(sil[BASE], S_BOT, B)
    ghost_goal = place(sil[NEXT], S_BOT, B)
    held = place(silhouette(parts[NEXT], R, (0, 0, LIFT)), S_BOT, B)
    draw_poly(ax, base_b, PLATE, 'black', lw=1.8, zorder=4)
    draw_poly(ax, place(sil[DONE], S_BOT, B), 'white', 'black', lw=1.5,
              zorder=5)
    draw_poly(ax, ghost_goal, 'white', GHOST, lw=1.4, alpha=0.6,
              zorder=5, ls='--')
    draw_poly(ax, held, BLUE_FILL, 'black', lw=1.8, zorder=6)

    hx0, hy0, hx1, hy1 = bounds(held)
    hcx = (hx0 + hx1) / 2
    # move arm (left): top grasp of part 2
    stem = gripper(ax, (hcx, hy1 - 0.7), (0, -1), w=(hx1 - hx0) / 2 + 0.25,
                   L=1.0, lw=1.8)
    arm(ax, (-21.5, -1.0, 8.0, 2.6),
        [(-17.5, 1.6), (-17.5, 12.0), (-10.5, stem[1] + 2.4),
         (stem[0], stem[1] + 1.4), stem], link_w=9.0)
    # dashed arrow: insertion
    ax.add_patch(FancyArrowPatch(
        (hx0 - 1.2, hy1 + 0.5), (hx0 - 1.2, hy0 - 0.2),
        arrowstyle='-|>', mutation_scale=13, lw=1.8, color='black',
        linestyle=(0, (2.5, 2)), zorder=7))

    # hold arm (right): grasps the base at its right end, from the side
    bx0, by0, bx1, by1 = bounds(base_b)
    # the base's lower slab (the part below its central stub)
    slab_top = by0 + 2.6 * S_BOT
    gc = (bx1 - 0.8, (by0 + slab_top) / 2)
    stem_h = gripper(ax, gc, (-1, 0), w=(slab_top - by0) / 2 + 0.25,
                     L=1.0, lw=1.8)
    arm(ax, (13.5, -1.0, 8.0, 2.6),
        [(17.5, 1.6), (17.5, 11.5), (14.0, 12.5),
         (stem_h[0] + 1.6, stem_h[1] + 0.2), stem_h], link_w=9.0)

    ax.set_aspect('equal')
    ax.set_xlim(-22.5, 22.5)
    ax.set_ylim(-1.8, 34.5)
    ax.axis('off')
    plt.subplots_adjust(0, 0, 1, 1)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(OUT, f'tile2_grasp_filtering.{ext}'),
                    dpi=400, facecolor=BG_GRAY)


if __name__ == '__main__':
    main()
