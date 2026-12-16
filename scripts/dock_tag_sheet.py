"""The charging dock's tags, printable 1:1: one A4 page with the piece to cut out and stick on the deck.

    uv run --with opencv-contrib-python-headless --with matplotlib scripts/dock_tag_sheet.py [--out FILE]

PRINT AT 100 % (actual size): the 100 mm bar checks it, and the big tag's black square must measure
BIG[1]. Matt paper: a shiny one is unreadable under a lamp. Where it goes is docs/robot/dock.md's.

The numbers are `[dock]`'s defaults (`robotd-params/src/lib.rs`, `DockParams`): the robot works out
where it stands from them, so they must agree.
"""

import argparse

import cv2
from matplotlib import patches
from matplotlib import pyplot as plt

# number, side of the black square, its middle ahead of a docked robot's trunk: mm
BIG = (42, 56.0, 122.0)
SMALL = (43, 20.0, 68.0)
# The piece: from the foot of the pedestal to just short of the ramps, mm ahead of the docked trunk.
PIECE = (44.0, 157.0)
WIDTH = 110.0
A4 = (210.0, 297.0)
# On the page: the middle line, and where the docked trunk would be.
X0, Y0 = A4[0] / 2, 80.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="dock_tags.pdf")
    out = ap.parse_args().out

    fig = plt.figure(figsize=(A4[0] / 25.4, A4[1] / 25.4))
    ax = fig.add_axes((0, 0, 1, 1))
    ax.set_xlim(0, A4[0])
    ax.set_ylim(0, A4[1])
    ax.axis("off")

    back, front = Y0 + PIECE[0], Y0 + PIECE[1]
    ax.add_patch(patches.Rectangle((X0 - WIDTH / 2, back), WIDTH, front - back, fill=False, lw=0.6,
                                   ls=(0, (5, 3)), edgecolor="0.4"))

    # Each tag's printed top is up the page, towards the ramps.
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for number, side, ahead in (BIG, SMALL):
        bitmap = cv2.aruco.generateImageMarker(d, number, 8 * 50)
        ax.imshow(bitmap, cmap="gray", vmin=0, vmax=255, interpolation="nearest",
                  extent=(X0 - side / 2, X0 + side / 2, Y0 + ahead - side / 2, Y0 + ahead + side / 2))
    ax.set_xlim(0, A4[0])
    ax.set_ylim(0, A4[1])

    # Arrows on the piece itself, so that it still says which way round once cut out. Clear of the
    # white a tag needs round it.
    for x in (X0 - 46, X0 + 46):
        ax.annotate("", (x, front - 6), (x, front - 40), arrowprops={"arrowstyle": "-|>", "lw": 2, "color": "0.35"})
        ax.text(x, front - 46, "RAMPS", ha="center", va="top", rotation=90, fontsize=9, color="0.35")
    ax.text(X0 + 30, back + 5, "this edge against the pedestal", ha="center", fontsize=5.5, color="0.35")
    ax.plot([X0, X0], [back, back + 4], color="0.4", lw=0.6)
    ax.plot([X0, X0], [front - 3, front], color="0.4", lw=0.6)

    ax.text(20, A4[1] - 20, "microduck charging dock — tags for the deck", fontsize=13, weight="bold")
    for i, line in enumerate((
        "Print at 100 % (actual size) on matt paper, and measure the bar at the bottom.",
        "Cut along the dashed line. Lay it flat on the deck between the ramps and the pedestal,",
        "arrows towards the ramps, the bottom edge against the pedestal, the ticks on the middle line.",
    )):
        ax.text(20, A4[1] - 29 - 5 * i, line, fontsize=9)
    ax.text(20, 40, f"AprilTag 36h11: #{BIG[0]}, black square {BIG[1]:.0f} mm, middle {BIG[2]:.0f} mm ahead of the "
            f"docked trunk; #{SMALL[0]}, {SMALL[1]:.0f} mm, {SMALL[2]:.0f} mm ahead.", fontsize=7)
    ax.plot([20, 120], [25, 25], color="black", lw=1.5)
    for u in (20, 120):
        ax.plot([u, u], [22, 28], color="black", lw=1.0)
    ax.text(124, 23.5, "100 mm", fontsize=8)
    fig.savefig(out)
    print(f"→ {out} (print at 100 %)")


if __name__ == "__main__":
    main()
