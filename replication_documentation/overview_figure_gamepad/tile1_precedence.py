"""Tile 1 (Precedence Planning) of the overview figure, for the gamepad.

Same layout as Fabrica's Fig. 2, tile 1: on the left the disassembly
by levels (the parts of a level move out along their disassembly
direction, light blue; what stays is white), on the right the
precedence graph by the same levels.

Data: logs/v0.3_exp_gamepad_flat_z33_run1/gamepad/precedence.pkl
  edges 3 -> 0, 1, 2, 4, 5 (the base before every other part);
  directions (node attribute 'action'): 0, 1, 2, 5 up (+z),
  4 along +y (pushed out sideways).
"""
import os
import sys
import pickle

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'overview_tools'))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch  # noqa: E402,E501

from silhouette import (BG_GRAY, BLUE_EDGE, BLUE_FILL, REPO, depth,  # noqa: E402,E501
                        draw_poly, load_parts, project, silhouette,
                        view_matrix)

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(REPO, 'logs', 'v0.3_exp_gamepad_flat_z33_run1',
                   'gamepad')
BASE = 3


def arrow(ax, p0, p1, lw=2.2, color='black'):
    ax.add_patch(FancyArrowPatch(
        p0, p1, arrowstyle='-|>', mutation_scale=16, lw=lw,
        color=color, zorder=6, shrinkA=0, shrinkB=0))


def main():
    G = pickle.load(open(os.path.join(LOG, 'precedence.pkl'), 'rb'))
    movers = sorted(int(n) for n in G.nodes if int(n) != BASE)
    action = {int(n): np.asarray(a['action'])
              for n, a in G.nodes(data=True) if a['action'] is not None}

    parts = load_parts()
    R = view_matrix(180, 25)
    lift = 1.6  # cm, parts of the level drawn this far out of place
    off = {i: (action[i] * lift if i in action else np.zeros(3))
           for i in parts}
    sil = {i: silhouette(parts[i], R, off[i]) for i in parts}
    sil_base_alone = silhouette(parts[BASE], R)

    fig, ax = plt.subplots(figsize=(6.2, 5.4))
    fig.patch.set_facecolor(BG_GRAY)
    ax.set_facecolor(BG_GRAY)

    from shapely.affinity import translate

    # level 1 (top): every part except the base moves out; placed
    # above level 2 with room for the arrow of the base
    lo1 = min(min(np.array(p.exterior.coords)[:, 1])
              for i in parts for p in getattr(sil[i], 'geoms', [sil[i]]))
    hi2 = max(y for _, y in sil_base_alone.exterior.coords)
    y1 = hi2 + 3.0 - lo1
    marks = []  # page points that must stay inside the image
    draw_poly(ax, translate(sil[BASE], 0, y1), 'white', 'black', lw=1.6,
              zorder=1)
    for i in sorted(movers, key=lambda i: -depth(parts[i], R, off[i])):
        draw_poly(ax, translate(sil[i], 0, y1), BLUE_FILL, BLUE_EDGE,
                  lw=1.6, zorder=2)
    o = project(np.zeros(3), R)
    for i in movers:
        d = project(action[i], R) - o
        d = d / np.linalg.norm(d)
        g = sil[i]
        pts = np.vstack([np.array(p.exterior.coords)
                         for p in getattr(g, 'geoms', [g])])
        far = pts[np.argmax(pts @ d)]
        if d[1] > 0.9:  # straight up: start above the centre
            far = np.array([g.centroid.x, far[1]])
        tip = far + np.array([0, y1])
        a0 = tip + 0.3 * d
        a1 = tip + 1.7 * d
        arrow(ax, a0, a1)
        marks += [a1 + 0.6 * d]
        if d[1] > 0.9:
            lab, ha = a1 + np.array([0.25, -0.35]), 'left'
        else:
            lab, ha = a1 + np.array([0.3, 0.0]), 'left'
        ax.text(*lab, f'$o_{i}$', fontsize=13, ha=ha, va='center',
                zorder=7)

    # level 2 (bottom): the base
    draw_poly(ax, sil_base_alone, BLUE_FILL, BLUE_EDGE, lw=1.6, zorder=2)
    top = max(y for _, y in sil_base_alone.exterior.coords)
    cx = sil_base_alone.centroid.x - 3.6  # beside the arrow of part 4
    arrow(ax, (cx, top + 0.35), (cx, top + 1.9))
    ax.text(cx + 0.45, top + 1.2, f'$o_{BASE}$', fontsize=13,
            ha='left', va='center')

    # precedence graph, same levels
    gx0 = max(x for x, _ in sil_base_alone.exterior.coords) + 1.6
    gw = 7.6
    lvl_y = {1: translate(sil[BASE], 0, y1).centroid.y + 1.0,
             2: sil_base_alone.centroid.y}
    box_h = 2.2
    for y in lvl_y.values():
        ax.add_patch(FancyBboxPatch(
            (gx0, y - box_h / 2), gw, box_h,
            boxstyle='round,pad=0,rounding_size=0.55', fc='none',
            ec='#9A9A9A', lw=1.3, zorder=1))
    r = 0.55
    xs = np.linspace(gx0 + 0.95, gx0 + gw - 0.95, len(movers))
    pos = {i: (x, lvl_y[1]) for i, x in zip(movers, xs)}
    pos[BASE] = (gx0 + gw / 2, lvl_y[2])
    for u, v in G.edges:
        p0, p1 = np.array(pos[int(u)]), np.array(pos[int(v)])
        d = (p1 - p0) / np.linalg.norm(p1 - p0)
        ax.add_patch(FancyArrowPatch(
            p0 + r * d, p1 - r * d, arrowstyle='-|>', mutation_scale=10,
            lw=1.0, color='black', zorder=3, shrinkA=0, shrinkB=0))
    for i, (x, y) in pos.items():
        ax.add_patch(Circle((x, y), r, fc='white', ec='black', lw=1.3,
                            zorder=4))
        ax.text(x, y, str(i), ha='center', va='center', fontsize=12,
                zorder=5)

    ax.set_aspect('equal')
    pts = [np.array(sil_base_alone.exterior.coords)]
    for i in parts:
        for p in getattr(sil[i], 'geoms', [sil[i]]):
            pts.append(np.array(p.exterior.coords) + [0, y1])
    pts = np.vstack(pts + [np.array(marks)])
    ax.set_xlim(pts[:, 0].min() - 0.6, gx0 + gw + 0.4)
    ax.set_ylim(pts[:, 1].min() - 0.6, pts[:, 1].max() + 0.4)
    w = gx0 + gw + 0.4 - pts[:, 0].min() + 0.6
    h = pts[:, 1].max() - pts[:, 1].min() + 1.0
    fig.set_size_inches(6.2, 6.2 * h / w)
    ax.axis('off')
    plt.subplots_adjust(0, 0, 1, 1)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(HERE, f'tile1_precedence.{ext}'),
                    dpi=400, facecolor=BG_GRAY)


if __name__ == '__main__':
    main()
