"""Tile 1 (Precedence Planning) for any assembly, Fabrica style.

Disassembly by levels from precedence.pkl: level 1 holds the parts that
no other part depends on, they move out first; then the next level of
the remaining parts, down to the base. Each level is drawn as the
remaining assembly: its own parts light blue with an arrow along their
disassembly direction (node attribute 'action'), the rest white. The
levels are laid out in a grid (cols per row), level numbers in grey;
the precedence graph on the right has one box per level.

usage: tile1_levels.py <assembly> <log dir> <out stem>
           [--yaw 0] [--tilt 10] [--cols 2] [--lift 1.6]
"""
import argparse
import os
import pickle
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch  # noqa: E402,E501
from shapely.affinity import translate  # noqa: E402

from silhouette import (BG_GRAY, BLUE_EDGE, BLUE_FILL, GRAPH_GRAY,  # noqa: E402,E501
                        REPO, depth, draw_poly, load_parts, project,
                        silhouette, view_matrix)


def levels_of(G):
    """Disassembly levels: lists of part ids, first removed first."""
    H = G.copy()
    out = []
    while H.number_of_nodes():
        top = sorted(int(n) for n in H.nodes if H.out_degree(n) == 0)
        out.append(top)
        H.remove_nodes_from([str(n) for n in top])
    return out


def arrow(ax, p0, p1, lw=2.2):
    ax.add_patch(FancyArrowPatch(
        p0, p1, arrowstyle='-|>', mutation_scale=12, lw=lw,
        color='black', zorder=6, shrinkA=0, shrinkB=0))


def coords(poly):
    return np.vstack([np.array(p.exterior.coords)
                      for p in getattr(poly, 'geoms', [poly])])


def main(a):
    log = a.log if os.path.isabs(a.log) else os.path.join(REPO, a.log)
    G = pickle.load(open(os.path.join(log, 'precedence.pkl'), 'rb'))
    levels = levels_of(G)
    action = {int(n): np.asarray(d['action'])
              for n, d in G.nodes(data=True) if d['action'] is not None}
    parts = load_parts(a.assembly)
    R = view_matrix(a.yaw, a.tilt)
    o = project(np.zeros(3), R)

    fig, ax = plt.subplots()
    fig.patch.set_facecolor(BG_GRAY)
    ax.set_facecolor(BG_GRAY)

    # draw each level at the origin first to know its size
    drawings = []
    for li, lev in enumerate(levels):
        remaining = [p for L in levels[li:] for p in L]
        items = []  # (poly, face, edge, z)
        arrows = []
        for p in sorted(remaining, key=lambda i: -depth(parts[i], R)):
            moving = p in lev
            off = action[p] * a.lift if (moving and p in action) else 0
            poly = silhouette(parts[p], R, np.zeros(3) + off)
            if moving:
                items.append((poly, BLUE_FILL, BLUE_EDGE, 3))
                d = (project(action[p], R) - o) if p in action else \
                    np.array([0.0, 1.0])
                d = d / np.linalg.norm(d)
                pts = coords(poly)
                far = pts[np.argmax(pts @ d)]
                if abs(d[1]) > 0.9:
                    far = np.array([poly.centroid.x, far[1]])
                arrows.append((p, far + 0.3 * d, far + 2.6 * d, d))
            else:
                items.append((poly, 'white', 'black', 2))
        pts = np.vstack([coords(it[0]) for it in items] +
                        [np.array([e for _, _, e, _ in arrows])
                         if arrows else np.zeros((0, 2))])
        drawings.append((items, arrows, pts.min(0), pts.max(0)))

    # grid layout: column width from the widest level, row height
    # from the tallest level of that row
    cols = a.cols
    rows = int(np.ceil(len(levels) / cols))
    cw = max(mx[0] - mn[0] for _, _, mn, mx in drawings) + 2.5
    row_h = [max(mx[1] - mn[1] for _, _, mn, mx in
                 drawings[r * cols:(r + 1) * cols]) + 2.2
             for r in range(rows)]
    row_y0 = [sum(row_h[r + 1:]) for r in range(rows)]  # bottom of row
    total_h = sum(row_h)
    marks = []
    for li, (items, arrows, mn, mx) in enumerate(drawings):
        r, c = divmod(li, cols)
        dx = c * cw + (cw - (mx[0] - mn[0])) / 2 - mn[0]
        dy = row_y0[r] + 0.4 - mn[1]
        for poly, face, edge, z in items:
            draw_poly(ax, translate(poly, dx, dy), face, edge, lw=1.6,
                      zorder=z)
        for p, a0, a1, d in arrows:
            a0, a1 = a0 + [dx, dy], a1 + [dx, dy]
            arrow(ax, a0, a1)
            if d[1] > 0.9:
                lab, ha = a1 + [0.25, -0.35], 'left'
            elif d[0] < 0:
                lab, ha = a1 + [-0.2, 0.0], 'right'
            else:
                lab, ha = a1 + [0.2, 0.0], 'left'
            ax.text(*lab, f'$o_{{{p}}}$', fontsize=12, ha=ha,
                    va='center', zorder=7)
            marks.append(a1 + 0.8 * d + (2.0 * d if abs(d[0]) > 0.9
                                          else 0))
        ax.text(c * cw + 0.1, row_y0[r] + row_h[r] - 0.3, str(li + 1),
                fontsize=11, color=GRAPH_GRAY, fontweight='bold',
                ha='left', va='top')
        marks += [np.array([c * cw, row_y0[r]]),
                  np.array([(c + 1) * cw, row_y0[r] + row_h[r]])]

    # graph: one box per level, top = level 1; sized with the drawing
    gs = max(1.0, total_h / (3.2 * len(levels)))
    r = 0.55 * gs
    step = 1.6 * gs
    gx0 = cols * cw + 0.8 + 0.6 * gs
    gw = max(len(L) for L in levels) * step + 1.0 * gs
    bh = min(2.2 * gs, total_h / len(levels) - 0.6)
    ys = np.linspace(total_h - bh / 2 - 0.3, bh / 2 + 0.3, len(levels))
    pos = {}
    for li, (L, y) in enumerate(zip(levels, ys)):
        ax.add_patch(FancyBboxPatch(
            (gx0, y - bh / 2), gw, bh,
            boxstyle=f'round,pad=0,rounding_size={0.5 * gs}', fc='none',
            ec=GRAPH_GRAY, lw=1.3, zorder=1))
        ax.text(gx0 - 0.25, y, str(li + 1), fontsize=11,
                color=GRAPH_GRAY, fontweight='bold', ha='right',
                va='center')
        xs = gx0 + gw / 2 + (np.arange(len(L)) - (len(L) - 1) / 2) * step
        for p, x in zip(L, xs):
            pos[p] = np.array([x, y])
    for u, v in G.edges:
        p0, p1 = pos[int(u)], pos[int(v)]
        d = (p1 - p0) / np.linalg.norm(p1 - p0)
        ax.add_patch(FancyArrowPatch(
            p0 + r * d, p1 - r * d, arrowstyle='-|>', mutation_scale=10,
            lw=1.0, color='black', zorder=3, shrinkA=0, shrinkB=0))
    for p, (x, y) in pos.items():
        ax.add_patch(Circle((x, y), r, fc='white', ec='black', lw=1.3,
                            zorder=4))
        ax.text(x, y, str(p), ha='center', va='center',
                fontsize=12 * min(gs, 1.4), zorder=5)

    marks = np.array(marks)
    x0, x1 = min(marks[:, 0].min(), 0) - 0.4, gx0 + gw + 0.4
    y0, y1 = min(marks[:, 1].min(), 0) - 0.4, max(marks[:, 1].max(),
                                                   total_h) + 0.4
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal')
    ax.axis('off')
    fig.set_size_inches(6.2, 6.2 * (y1 - y0) / (x1 - x0))
    plt.subplots_adjust(0, 0, 1, 1)
    for ext in ('pdf', 'png'):
        fig.savefig(f'{a.out}.{ext}', dpi=400, facecolor=BG_GRAY)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('assembly')
    p.add_argument('log')
    p.add_argument('out')
    p.add_argument('--yaw', type=float, default=0.0)
    p.add_argument('--tilt', type=float, default=10.0)
    p.add_argument('--cols', type=int, default=2)
    p.add_argument('--lift', type=float, default=1.6)
    main(p.parse_args())
