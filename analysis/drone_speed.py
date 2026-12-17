"""Measure the in-plane speed of the underwater drone from the front camera.

The drone body is segmented by colour under blue light. Frame times come from
the save time of each image, because the camera rate was uneven (about 8 per
second). Motion towards or away from the camera is not measured.

Usage:  python analysis/drone_speed.py
Output: data/drone_speed/track.csv, summary.csv, speed_vs_time.png
"""
import csv
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "data" / "drone_runs" / "20260430_193651"
OUT = ROOT / "data" / "drone_speed"

PX_PER_MM = 4.38        # from the 10 mm scale bar drawn on a frame of this run
STEP_S = 0.1            # uniform time grid
SMOOTH_STEPS = 5        # 0.5 s moving average
# Seconds from the first image; boundaries chosen from the trajectory
PHASES = {"whole flight": (14, 195), "lift-off": (14, 19),
          "hover": (40, 80), "lateral motion": (98, 155)}


def drone_centroid(frame):
    if frame[200:680, 250:1250, 2].mean() >= 10:    # white light, before the run
        return np.nan, np.nan
    mask = (frame[200:640, 230:1270, 1] > 25).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    _, _, stats, centres = cv2.connectedComponentsWithStats(mask)
    keep = [i for i in range(1, len(stats)) if stats[i, 4] > 300]
    if not keep:
        return np.nan, np.nan
    area = stats[keep, 4:5].astype(float)
    x, y = (centres[keep] * area).sum(0) / area.sum()
    return x + 230, y + 200


def main():
    cap = cv2.VideoCapture(str(RUN / "camera1_front.mp4"))
    points = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        points.append(drone_centroid(frame))
    with open(RUN / "camera1_front_frames.csv", newline="") as fh:
        times = np.array([float(r["t_s"]) for r in csv.DictReader(fh)])
    points = np.array(points)
    assert len(points) == len(times)

    valid = ~np.isnan(points[:, 0])
    t = np.arange(PHASES["whole flight"][0], times[-1], STEP_S)
    kernel = np.ones(SMOOTH_STEPS) / SMOOTH_STEPS
    xy = np.column_stack([
        np.convolve(np.pad(np.interp(t, times[valid], points[valid, c]) / PX_PER_MM,
                           SMOOTH_STEPS // 2, mode="edge"), kernel, "valid") for c in range(2)])
    xy[:, 1] = xy[0, 1] - xy[:, 1]      # height above the start
    velocity = np.gradient(xy, STEP_S, axis=0)
    speed = np.hypot(*velocity.T)

    OUT.mkdir(parents=True, exist_ok=True)
    np.savetxt(OUT / "track.csv", np.column_stack([t, xy, velocity, speed]), delimiter=",",
               fmt="%.3f", header="t_s,x_mm,height_mm,vx_mm_s,vz_mm_s,speed_mm_s", comments="")
    with open(OUT / "summary.csv", "w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["phase", "start_s", "end_s", "mean_mm_s", "median_mm_s", "p98_mm_s",
                         "max_mm_s", "max_up_mm_s", "x_range_mm", "height_range_mm"])
        for name, (start, end) in PHASES.items():
            m = (t >= start) & (t < end)
            s = speed[m]
            row = [name, start, end] + [round(float(v), 1) for v in (
                s.mean(), np.median(s), np.percentile(s, 98), s.max(), velocity[m, 1].max(),
                np.ptp(xy[m, 0]), np.ptp(xy[m, 1]))]
            writer.writerow(row)
            print(row)

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for ax, y, label in zip(axes, (xy[:, 0], xy[:, 1], speed),
                            ("x (mm)", "height (mm)", "speed (mm/s)")):
        ax.plot(t, y, lw=1)
        ax.set_ylabel(label)
    axes[-1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(OUT / "speed_vs_time.png", dpi=120)


if __name__ == "__main__":
    main()
