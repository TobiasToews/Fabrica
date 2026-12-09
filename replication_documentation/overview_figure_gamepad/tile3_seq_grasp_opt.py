"""Tile 3 (Sequence-Grasp Optimization) of the overview figure, gamepad.

The graph is Fabrica's (paper.pdf, Fig. 2, tile 3, cut at 600 dpi); only
the inset is redrawn: the step of the second-to-last insertion of the
optimized sequence (move arm: 4, 2, 5, 0, 1 -> part 0, the left
joystick). Parts 4, 2, 5 are in (white), part 0 comes down (light blue,
move grasp cyan), the base is held (dark blue, hold grasp dark blue).
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'overview_tools'))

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
CROP = os.path.join(HERE, '..', 'overview_figure', 'fabrica_crops',
                    'seq_grasp_opt.png')
BASE, DONE, NEXT = 3, (4, 2, 5), 0
LIFT = 2.2  # cm, part 0 drawn this far above its goal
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

    parts = load_parts()
    R = view_matrix(180, 12)
    sil = {i: silhouette(parts[i], R) for i in parts}
    held = silhouette(parts[NEXT], R, (0, 0, LIFT))

    # page cm -> inset pixels (y down); fit the base with a margin
    bx0, by0, bx1, by1 = sil[BASE].bounds
    k = (x1 - x0 - 44) / (bx1 - bx0)  # pixels per cm
    ox = x0 + 12 - k * bx0
    oy = y1 - 18 + k * by0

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
    # dashed insertion arrow above part 0
    cx = (hx0 + hx1) / 2
    ax.add_patch(FancyArrowPatch(
        (cx, hy0 - 26), (cx, hy0 - 5), arrowstyle='-|>',
        mutation_scale=9, lw=1.4, color='black',
        linestyle=(0, (2, 1.6)), zorder=6))
    # move grasp (cyan), from the right side of part 0
    s = 1.0 / k  # helper: pixel lengths given in cm for gripper()
    gripper(ax, (hx1 + 2, (hy0 + hy1) / 2), (-1, 0.35), w=10, L=11,
            color=CYAN, lw=2.0, zorder=7)
    # hold grasp (dark blue), at the right end of the base
    pbx0, pby0, pbx1, pby1 = px(sil[BASE]).bounds
    gripper(ax, (pbx1 + 1, (pby0 + pby1) / 2 + 2), (-1, -0.5), w=11,
            L=12, color=BLUE_EDGE, lw=2.0, zorder=7)
    del s

    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis('off')
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(HERE, f'tile3_seq_grasp_opt.{ext}'),
                    dpi=500)


if __name__ == '__main__':
    main()
