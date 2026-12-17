"""Measure the speed of the wheeled vehicle from the top-view videos.

The green gears are segmented by colour in every frame and their centroid is
the vehicle position. The scale comes from the 300 mm ruler in view; videos
without a ruler are scaled from the apparent size of the gears.

Usage:  python analysis/car_speed.py
Output: data/car_speed/summary.csv, video_XX_track.csv, speed_vs_time.png
"""
import csv
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
VIDEOS = ROOT / "data" / "car_videos"
OUT = ROOT / "data" / "car_speed"

FPS = 30.0
SMOOTH_FRAMES = 15                  # 0.5 s moving average
MOVING_RANGE = (2.0, 40.0)          # mm/s; above this the vehicle fell or tumbled
RULER_VIDEOS = {2, 4, 5, 6, 8, 9, 10}
# Sped-up copies of other videos: {copy: (original, playback factor)}
SPED_UP = {1: (11, 2), 2: (8, 4), 3: (11, 4)}
GLARE_VIDEO, GLARE_END_S = 7, 7.0   # glare hides the gears at the start


def ruler_scale(frame):
    """Pixels per mm, from the 10 mm periodicity of the ruler markings."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(float)
    best_score, best_scale = 0, None
    for x0 in range(380, 470, 2):
        for y0 in range(100, 600, 50):
            p = gray[y0:y0 + 250, x0:x0 + 8].mean(1)
            p = (p - np.convolve(p, np.ones(25) / 25, "same"))[15:-15]
            if p.std() < 1:
                continue
            ac = np.correlate(p, p, "full")[len(p) - 1:]
            ac /= ac[0]
            lag1 = 14 + int(np.argmax(ac[14:24]))
            lag2 = 30 + int(np.argmax(ac[30:44]))
            score = ac[lag1] + ac[lag2]
            if score > best_score and abs(lag2 / 2 - lag1) < 1.5:
                a, b, c = ac[lag2 - 1:lag2 + 2]
                best_score = score
                best_scale = (lag2 + 0.5 * (a - c) / (a - 2 * b + c)) / 20.0
    return best_scale


def track(path, min_saturation):
    """Return per-frame gear centroid (px), gear area (px^2) and first frame."""
    cap = cv2.VideoCapture(str(path))
    points, areas, first = [], [], None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if first is None:
            first = frame
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (30, min_saturation, 60), (85, 255, 255))
        if min_saturation < 80:
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        _, _, stats, centres = cv2.connectedComponentsWithStats(mask)
        keep = [i for i in range(1, len(stats)) if stats[i, 4] > 40]
        if keep:
            weight = stats[keep, 4].astype(float)
            points.append((centres[keep] * weight[:, None]).sum(0) / weight.sum())
            areas.append(weight.sum())
        else:
            points.append((np.nan, np.nan))
            areas.append(np.nan)
    cap.release()
    return np.array(points), np.array(areas), first


def smooth(xy):
    pad = SMOOTH_FRAMES // 2
    padded = np.pad(xy, ((pad, pad), (0, 0)), mode="edge")
    kernel = np.ones(SMOOTH_FRAMES) / SMOOTH_FRAMES
    return np.column_stack([np.convolve(padded[:, c], kernel, "valid") for c in range(2)])


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    data = {}
    for n in range(1, 13):
        path = next(VIDEOS.glob(f"video_{n:02d}.*"))
        points, areas, first = track(path, 40 if n == GLARE_VIDEO else 80)
        scale = ruler_scale(first) if n in RULER_VIDEOS else None
        data[n] = (path.name, points, np.nanmedian(areas), scale)

    ruler = [(np.sqrt(area) / scale, scale) for _, _, area, scale in data.values() if scale]
    gear_mm, median_scale = np.median(ruler, axis=0)
    print(f"gear size {gear_mm:.1f} mm, median ruler scale {median_scale:.3f} px/mm")

    rows = []
    fig, axes = plt.subplots(4, 3, figsize=(14, 12))
    for ax, (n, (name, points, area, scale)) in zip(axes.flat, data.items()):
        source = "ruler"
        if n == GLARE_VIDEO:
            scale, source = median_scale, "assumed (median of ruler videos)"
        elif scale is None:
            scale, source = np.sqrt(area) / gear_mm, "gear size"

        t = np.arange(len(points)) / FPS
        valid = ~np.isnan(points[:, 0])
        filled = np.column_stack([np.interp(t, t[valid], points[valid, c]) for c in range(2)])
        xy = smooth(filled / scale)
        speed = np.hypot(*np.gradient(xy, 1 / FPS, axis=0).T)

        used = speed[t > GLARE_END_S] if n == GLARE_VIDEO else speed
        moving = used[(used > MOVING_RANGE[0]) & (used < MOVING_RANGE[1])]
        original, factor = SPED_UP.get(n, (None, 1))
        rows.append({
            "video": name,
            "note": f"{factor}x sped-up copy of video {original:02d}; do not use" if original else "",
            "frames": len(points),
            "tracked_pct": round(100 * valid.mean()),
            "px_per_mm": round(scale, 3),
            "scale_source": source,
            "median_moving_mm_s": round(np.median(moving), 1),
            "p90_moving_mm_s": round(np.percentile(moving, 90), 1),
        })
        np.savetxt(OUT / f"video_{n:02d}_track.csv",
                   np.column_stack([t, xy, speed, valid]), delimiter=",", fmt="%.4f",
                   header="t_s,x_mm,y_mm,speed_mm_s,detected", comments="")
        ax.plot(t, speed, lw=1)
        ax.set(title=f"video {n:02d}" + (f" ({factor}x copy)" if original else ""),
               xlabel="t (s)", ylabel="speed (mm/s)")

    fig.tight_layout()
    fig.savefig(OUT / "speed_vs_time.png", dpi=110)
    with open(OUT / "summary.csv", "w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for row in rows:
        print(row["video"], row["median_moving_mm_s"], row["p90_moving_mm_s"], row["note"])


if __name__ == "__main__":
    main()
