"""Draw a compact camera/IMU panel for the experimental figure."""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle


OUTPUT = Path(__file__).resolve().parent
plt.rcParams.update({"font.family": "Arial", "svg.fonttype": "none"})
WHITE, BLUE, GREEN = "#f4f7ff", "#80caff", "#00f58a"
fig, ax = plt.subplots(figsize=(12, 5.9))
fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
ax.set(xlim=(0, 1), ylim=(0, 1))
ax.axis("off")


def label(x, y, text, size=20, color=WHITE, weight="normal", ha="center"):
    ax.text(x, y, text, ha=ha, va="center", fontsize=size, color=color,
            fontweight=weight)


def box(x, y, width, height, color=BLUE):
    ax.add_patch(FancyBboxPatch(
        (x, y), width, height, boxstyle="round,pad=0.008,rounding_size=0.018",
        linewidth=1.8, edgecolor=color, facecolor="none"))


def arrow(start, end, color=BLUE):
    ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>",
                                mutation_scale=19, linewidth=2, color=color))


def camera(cx, cy, side=False):
    ax.add_patch(FancyBboxPatch(
        (cx - 0.046, cy - 0.031), 0.069, 0.062,
        boxstyle="round,pad=0.004,rounding_size=0.008",
        facecolor="none", edgecolor=BLUE, linewidth=2))
    ax.add_patch(Polygon([(cx + 0.027, cy + 0.018),
                          (cx + 0.052, cy + 0.034),
                          (cx + 0.052, cy - 0.034),
                          (cx + 0.027, cy - 0.018)],
                         closed=True, facecolor="none", edgecolor=BLUE, linewidth=2))
    # A short view-direction indicator distinguishes the two camera views.
    if side:
        ax.plot([cx - 0.026, cx + 0.003], [cy - 0.012, cy + 0.012], color=BLUE, lw=1.7)
    else:
        ax.add_patch(Circle((cx - 0.012, cy), 0.011, fill=False, edgecolor=BLUE, lw=1.7))


centres = [0.18, 0.50, 0.82]
for cx in centres:
    box(cx - 0.139, 0.505, 0.278, 0.365)

camera(centres[0], 0.78)
camera(centres[1], 0.78, side=True)

# IMU chip, with small pins on all four sides.
cx, cy = centres[2], 0.78
ax.add_patch(Rectangle((cx - 0.027, cy - 0.036), 0.054, 0.072,
                       fill=False, edgecolor=BLUE, linewidth=2))
for offset in [-0.017, 0, 0.017]:
    ax.plot([cx + offset, cx + offset], [cy + 0.036, cy + 0.05], color=BLUE, lw=1.7)
    ax.plot([cx + offset, cx + offset], [cy - 0.036, cy - 0.05], color=BLUE, lw=1.7)
    ax.plot([cx - 0.027, cx - 0.038], [cy + offset, cy + offset], color=BLUE, lw=1.7)
    ax.plot([cx + 0.027, cx + 0.038], [cy + offset, cy + offset], color=BLUE, lw=1.7)

for x, title, subtitle in zip(
        centres,
        ["Camera 1", "Camera 2", "IMU sensor"],
        ["Front view", "Side view", "Orientation"]):
    label(x, 0.672, title, size=22, weight="bold")
    label(x, 0.599, subtitle, size=16)

label(centres[0], 0.544, "Lateral x  +  height z", size=16, color=BLUE)
label(centres[1], 0.544, "Depth y", size=16, color=BLUE)
label(centres[2], 0.544, "Roll  +  pitch", size=16, color=BLUE)

# Three sensor streams converge above the PC controller.
for x in centres:
    ax.plot([x, x], [0.497, 0.416], color=BLUE, linewidth=2)
ax.plot([centres[0], centres[2]], [0.416, 0.416], color=BLUE, linewidth=2)
arrow((0.5, 0.416), (0.5, 0.345))

box(0.282, 0.125, 0.436, 0.205)
# Laptop icon.
ax.add_patch(Rectangle((0.31, 0.213), 0.072, 0.075,
                       fill=False, edgecolor=WHITE, linewidth=1.7))
ax.add_patch(Polygon([(0.31, 0.213), (0.30, 0.195), (0.392, 0.195), (0.382, 0.213)],
                     fill=False, edgecolor=WHITE, linewidth=1.7))
label(0.548, 0.27, "PC controller", size=22, weight="bold")
label(0.548, 0.207, "Tracking + stabilization", size=15)
label(0.5, 0.15, "Four amplitude commands", size=15, color=GREEN)

arrow((0.728, 0.228), (0.795, 0.228), GREEN)
label(0.873, 0.265, "4-channel", size=17, color=GREEN)
label(0.873, 0.205, "HIFU drive", size=17, color=GREEN)

# Transparent assets are intended for the figure's black background.
fig.savefig(OUTPUT / "camera_imu_setup.svg", transparent=True)
fig.savefig(OUTPUT / "camera_imu_setup.png", dpi=300, transparent=True)
fig.savefig(OUTPUT / "camera_imu_setup_preview.png", dpi=160, facecolor="black")
plt.close(fig)
print(f"Saved setup panel to {OUTPUT}")
