"""Pack saved drone camera images into one video per camera, with frame times.

The controller saves one PNG per frame at an uneven rate (about 8 per second).
Each PNG becomes one video frame, and its save time goes into a CSV. The video
frame rate is the mean of the run, so use the CSV, not the frame rate, for timing.

Usage:  python tools/export_drone_runs.py "D:/Experiments HIFU" 20260430_193651 ...
"""
import csv
import shutil
import sys
from pathlib import Path

import cv2

OUT = Path(__file__).resolve().parents[1] / "data" / "drone_runs"


def export_camera(images, target):
    files = sorted(images.glob("frame_*.png"), key=lambda p: int(p.stem.split("_")[-1]))
    times = [p.stat().st_mtime for p in files]
    fps = (len(files) - 1) / (times[-1] - times[0])
    size = cv2.imread(str(files[0])).shape[1::-1]
    video = cv2.VideoWriter(str(target.with_suffix(".mp4")), cv2.CAP_FFMPEG,
                            cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
    if not video.isOpened():
        raise RuntimeError("video encoder not available")
    rows = []
    for path, t in zip(files, times):
        frame = cv2.imread(str(path))
        if frame is None or frame.shape[1::-1] != size:
            print(f"skipped {path.name}")
            continue
        video.write(frame)
        rows.append((len(rows), f"{t:.3f}", f"{t - times[0]:.3f}", path.name))
    video.release()
    with open(f"{target}_frames.csv", "w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["frame", "unix_time_s", "t_s", "source_image"])
        writer.writerows(rows)
    print(f"{target.parent.name}/{target.name}: {len(rows)} frames, {fps:.2f} fps, "
          f"{target.with_suffix('.mp4').stat().st_size / 1e6:.1f} MB", flush=True)


def main():
    source, runs = Path(sys.argv[1]), sys.argv[2:]
    for run in runs:
        src, dst = source / f"experiment_{run}", OUT / run
        dst.mkdir(parents=True, exist_ok=True)
        shutil.copy2(next((src / "logs").glob("run_log_*.csv")), dst / "run_log.csv")
        for name in ("position_graphs.png", "pid_voltage_graphs.png"):
            if (src / name).exists():
                shutil.copy2(src / name, dst / name)
        export_camera(src / "images" / "camera_0", dst / "camera1_front")
        export_camera(src / "images" / "camera_1", dst / "camera2_side")


if __name__ == "__main__":
    main()
