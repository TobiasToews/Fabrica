"""Tile 3 (Sequence-Grasp Optimization) of the overview figure,
human_normal.

The graph is Fabrica's (paper.pdf, Fig. 2, tile 3, cut at 600 dpi); only
the inset is redrawn: the step of the second-to-last insertion of the
optimized sequence (move arm: 1, 2, 3, 4, 5, 6 -> arm 5, inserted
sideways). Legs 1, 2, torso 3 and arm 4 are in (white), arm 5 comes in
(light blue, move grasp cyan), the base 0 is held (dark blue, hold
grasp dark blue).
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'overview_tools'))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402
from PIL import Image  # noqa: E402
from shapely.affinity import scale, translate  # noqa: E402

from silhouette import (BG_GRAY, BLUE_EDGE, BLUE_FILL, CYAN, draw_poly,  # noqa: E402
                        gripper, load_parts, silhouette, view_matrix)

HERE = os.path.dirname(os.path.abspath(__file__))
CROP = os.path.join(HERE, '..', '..', 'overview_figure', 'fabrica_crops',
                    'seq_grasp_opt.png')
BASE, DONE, NEXT = 0, (1, 2, 3, 4), 5
LIFT = 2.5  # cm, arm 5 drawn this far out along its direction
ACTION = (1.0, 0.0, 0.0)  # disassembly direction of arm 5 (precedence.pkl)
INSET = (316, 204, 538, 365)  # frame of the inset in the crop, pixels
LINE = 2.0  # frame line width, pixels
CUT_X = 542  # keep columns left of this (crop pixels)


def main():
    img = np.array(Image.open(CROP).convert('RGB'))
    img = img[:, :CUT_X]  # right of the inset: Fabrica's big arrow
    H, W = img.shape[:2]
    fig = plt.figure(figsize=(W / 100, H / 100))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, extent=(0, W, H, 0), interpolation='lanczos')
    x0, y0, x1, y1 = INSET
    # rest of Fabrica's big arrow, right of the inset frame
    for ya, yb in ((0, y0 - 1), (y1 + 1, H)):
        ax.add_patch(Rectangle((x1 - 3, ya), W - x1 + 4, yb - ya,
                               fc=BG_GRAY, ec='none', zorder=2))
    ax.add_patch(Rectangle((x0 + LINE, y0 + LINE), x1 - x0 - 2 * LINE,
                           y1 - y0 - 2 * LINE, fc='white', ec='none',
                           zorder=2))

    parts = load_parts('human_normal')
    R = view_matrix(180, 12)
    sil = {i: silhouette(parts[i], R) for i in parts}
    held = silhouette(parts[NEXT], R, LIFT * np.asarray(ACTION))

    # page cm -> inset pixels (y down); fit the whole scene
    from shapely.ops import unary_union
    scene = unary_union([sil[BASE], held] + [sil[i] for i in DONE])
    bx0, by0, bx1, by1 = scene.bounds
    k = min((x1 - x0 - 70) / (bx1 - bx0), (y1 - y0 - 24) / (by1 - by0))
    ox = (x0 + x1) / 2 - k * (bx0 + bx1) / 2
    oy = y1 - 12 + k * by0

    def px(poly):
        p = scale(poly, k, -k, origin=(0, 0))
        return translate(p, ox, oy)

    def pt(p):
        return np.array([ox + k * p[0], oy - k * p[1]])

    lw = 1.6
    draw_poly(ax, px(sil[BASE]), BLUE_EDGE, 'black', lw=lw, zorder=3)
    for i in DONE:
        draw_poly(ax, px(sil[i]), 'white', 'black', lw=lw, zorder=4)
    draw_poly(ax, px(held), BLUE_FILL, 'black', lw=lw, zorder=5)

    hx0, hy0, hx1, hy1 = px(held).bounds  # pixels, y down
    # insertion direction on the page (opposite to the disassembly)
    o = pt(np.zeros(2))
    d3 = -np.asarray(ACTION)
    dpg = pt((R @ d3)[[0, 2]]) - o
    dpg = dpg / np.linalg.norm(dpg)
    cy = (hy0 + hy1) / 2
    start = np.array([hx0 if dpg[0] > 0 else hx1, cy]) - dpg * 28
    ax.add_patch(FancyArrowPatch(
        start - [0, 14], start - [0, 14] + dpg * 22, arrowstyle='-|>',
        mutation_scale=9, lw=1.4, color='black',
        linestyle=(0, (2, 1.6)), zorder=6))
    # move grasp (cyan), from above arm 5
    gripper(ax, ((hx0 + hx1) / 2, hy0 + 3), (0, 1), w=(hx1 - hx0) / 4,
            L=10, color=CYAN, lw=2.0, zorder=7)
    # hold grasp (dark blue), at the right end of the base
    pbx0, pby0, pbx1, pby1 = px(sil[BASE]).bounds
    gripper(ax, (pbx1 + 1, pby1 - 8), (-1, -0.5), w=9,
            L=11, color=BLUE_EDGE, lw=2.0, zorder=7)

    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis('off')
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(HERE, f'tile3_seq_grasp_opt.{ext}'),
                    dpi=500)


if __name__ == '__main__':
    main()
