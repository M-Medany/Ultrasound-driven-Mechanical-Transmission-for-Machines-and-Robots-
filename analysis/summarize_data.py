"""Build index tables for the raw data in data/.

Writes data/run_logs/INDEX.csv (one row per run log) and
data/resonance/SUMMARY.csv (one row per sweep range and file).

Usage:  python analysis/summarize_data.py
"""
import csv
import re
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "data"


def write(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"{path.relative_to(DATA.parent)}: {len(rows)} rows")


def index_run_logs():
    out = []
    for path in sorted((DATA / "run_logs").glob("run_log_*.csv")):
        with open(path, newline="", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        amps = [float(r[f"amp_{c}"]) for r in rows for c in ("front", "back", "right", "left")]
        times = [float(r["timestamp"]) for r in rows]
        out.append({
            "file": path.name,
            "rows": len(rows),
            "duration_s": round(times[-1] - times[0], 1) if times else 0,
            "rows_output_on": sum(r["out_front"] == "ON" for r in rows),
            "rows_imu_ok": sum(r["imu_status"] == "OK" for r in rows),
            "rows_camera_target_set": sum(r["target_selected"] == "1" for r in rows),
            "amp_min_vpp": min(amps, default=""),
            "amp_max_vpp": max(amps, default=""),
        })
    write(DATA / "run_logs" / "INDEX.csv", out)


def summarize_resonance():
    out = []
    root = DATA / "resonance"
    for path in sorted(root.rglob("*.txt")):
        text = path.read_text(encoding="utf-8", errors="replace")
        base = {"file": path.relative_to(root).as_posix(),
                "drive_v": re.match(r"(\d+)V", path.name).group(1)}
        up = r"Increasing\): (\d+) Hz, Position: (\d+)"
        down = r"Decreasing\): (\d+) Hz, Position: (\d+)"
        blocks = re.findall(r"Range (\d+)-(\d+) Hz:(.*?)(?=Range|Overall|$)", text, re.S)
        for low, high, body in blocks:
            u, d = re.search(up, body), re.search(down, body)
            out.append({**base, "range_hz": f"{low}-{high}",
                        "peak_up_hz": u and u[1], "height_up_px": u and u[2],
                        "peak_down_hz": d and d[1], "height_down_px": d and d[2]})
        if not blocks:
            f = re.search(r"Maximum Height: (\d+) Hz", text)
            h = re.search(r"Maximum Height: (\d+)\s*$", text, re.M)
            out.append({**base, "range_hz": "overall only", "peak_up_hz": "", "height_up_px": "",
                        "peak_down_hz": f and f[1], "height_down_px": h and h[1]})
    write(root / "SUMMARY.csv", out)


if __name__ == "__main__":
    if (DATA / "run_logs").exists():
        index_run_logs()
    summarize_resonance()
