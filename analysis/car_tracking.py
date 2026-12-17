import argparse
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

import cv2
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap, Normalize

try:
    from tkinter import Tk
    from tkinter.filedialog import askopenfilename
except Exception:  # On headless machines Tk can be missing.
    Tk = None
    askopenfilename = None


TRACKER_PREFERENCE_ORDER = ("CSRT", "KCF", "MOSSE", "MIL")

# --- Visual design tokens (dark dashboard, validated data-viz palette) ---------
SURFACE = "#1a1a19"     # chart surface
INK = "#ffffff"         # primary ink
SUB = "#c3c2b7"         # secondary ink
MUTED = "#898781"       # axis / tick labels
GRID = "#2c2c2a"        # hairline gridline
BASE = "#383835"        # baseline / axis
SPEED_LINE = "#3987e5"  # blue series (dark-mode step)
ACCENT = "#eb6834"      # current / peak marker (orange)
START_C = "#1baf7a"     # start marker (aqua)
END_C = "#e34948"       # end marker (red)
# Sequential blue ramp, dark -> bright, so faster = brighter on the dark surface.
SPEED_RAMP = ["#104281", "#184f95", "#256abf", "#3987e5", "#5598e7", "#86b6ef", "#cde2fb"]


def speed_colormap() -> LinearSegmentedColormap:
    return LinearSegmentedColormap.from_list("speed_blue", SPEED_RAMP)


def create_tracker(tracker_name: str) -> "cv2.Tracker":
    """Instantiate the requested tracker if it exists in the current OpenCV build."""
    name = tracker_name.upper()

    if name == "CSRT":
        if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerCSRT_create"):
            return cv2.legacy.TrackerCSRT_create()
        if hasattr(cv2, "TrackerCSRT_create"):
            return cv2.TrackerCSRT_create()
        raise RuntimeError("CSRT requires opencv-contrib-python.")

    if name == "KCF":
        if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerKCF_create"):
            return cv2.legacy.TrackerKCF_create()
        if hasattr(cv2, "TrackerKCF_create"):
            return cv2.TrackerKCF_create()
        raise RuntimeError("KCF tracker is unavailable in this build.")

    if name == "MOSSE":
        if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerMOSSE_create"):
            return cv2.legacy.TrackerMOSSE_create()
        if hasattr(cv2, "TrackerMOSSE_create"):
            return cv2.TrackerMOSSE_create()
        raise RuntimeError("MOSSE tracker is unavailable in this build.")

    if name == "MIL":
        if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerMIL_create"):
            return cv2.legacy.TrackerMIL_create()
        if hasattr(cv2, "TrackerMIL_create"):
            return cv2.TrackerMIL_create()
        raise RuntimeError("MIL tracker is unavailable in this build.")

    raise ValueError(f"Unsupported tracker: {tracker_name}")


def select_tracker(primary: str, fallbacks: Iterable[str]) -> Tuple[str, "cv2.Tracker"]:
    attempted: List[str] = []
    messages: List[str] = []

    for candidate in [primary, *fallbacks]:
        candidate_upper = candidate.upper()
        if candidate_upper in attempted:
            continue
        attempted.append(candidate_upper)
        try:
            tracker = create_tracker(candidate_upper)
            return candidate_upper, tracker
        except (RuntimeError, ValueError) as exc:
            messages.append(f"{candidate_upper}: {exc}")

    raise RuntimeError(
        "Unable to create any tracker. Enable opencv-contrib-python or choose a different tracker.\n"
        + "\n".join(messages)
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Track an object in a video and plot its trajectory and speed."
    )
    parser.add_argument(
        "video",
        type=Path,
        nargs="?",
        help="Path to the input video file (e.g. MP4). If omitted a file dialog opens.",
    )
    parser.add_argument(
        "--video-dir",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "data" / "car_videos",
        help="Directory to search when opening the file dialog (defaults to data/car_videos).",
    )
    parser.add_argument(
        "--tracker",
        type=str,
        default="CSRT",
        help="Preferred tracker (default: CSRT). Other options include KCF, MOSSE, MIL.",
    )
    parser.add_argument(
        "--fallback-trackers",
        type=str,
        nargs="*",
        default=[name for name in TRACKER_PREFERENCE_ORDER if name != "CSRT"],
        metavar="NAME",
        help="Tracker names to try if the preferred tracker is unavailable.",
    )
    parser.add_argument(
        "--no-display",
        action="store_true",
        help="Skip the real-time video preview window (useful for headless runs).",
    )
    parser.add_argument(
        "--no-live-plot",
        action="store_true",
        help="Skip the live speed/trajectory dashboard; only show the final figure.",
    )
    parser.add_argument(
        "--display-skip",
        type=int,
        default=1,
        metavar="N",
        help="Render only every Nth frame in the preview window to speed up playback (default: 1).",
    )
    parser.add_argument(
        "--plot-every",
        type=int,
        default=3,
        metavar="N",
        help="Refresh the live dashboard every Nth tracked frame (default: 3).",
    )
    parser.add_argument(
        "--scale",
        type=float,
        default=1.0,
        help="Real-world units per pixel (e.g. metres/px). Default 1.0 keeps speed in px.",
    )
    parser.add_argument(
        "--units",
        type=str,
        default="px",
        help="Distance unit label for speed when --scale is set (default: px). E.g. 'm', 'cm'.",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=None,
        help="Override the video frame rate used to convert distance into speed.",
    )
    parser.add_argument(
        "--smooth",
        type=int,
        default=5,
        metavar="N",
        help="Moving-average window (frames) applied to speed to reduce jitter (default: 5).",
    )
    parser.add_argument(
        "--output-figure",
        type=Path,
        default=None,
        help="Optional path to save the final summary figure instead of (or in addition to) showing it.",
    )
    return parser.parse_args()


def resolve_video_path(video_arg: Optional[Path], initial_dir: Path) -> Path:
    if video_arg is not None:
        return video_arg

    if askopenfilename is None:
        raise RuntimeError(
            "No video path provided and Tkinter is unavailable to open a file dialog."
        )

    root = Tk()
    root.withdraw()

    initial_directory = initial_dir if initial_dir.exists() else Path.cwd()
    file_path = askopenfilename(
        title="Select video for tracking",
        initialdir=str(initial_directory),
        filetypes=[
            ("Video files", "*.mp4 *.avi *.mov *.mkv"),
            ("All files", "*.*"),
        ],
    )
    root.destroy()

    if not file_path:
        raise RuntimeError("No video selected.")
    return Path(file_path)


def bbox_center(bbox: Tuple[float, float, float, float]) -> Tuple[float, float]:
    x, y, w, h = bbox
    return x + w / 2.0, y + h / 2.0


def moving_average(values: np.ndarray, window: int) -> np.ndarray:
    """Centred moving average that keeps the input length (window<=1 is a no-op)."""
    if window <= 1 or values.size == 0:
        return values
    window = min(window, values.size)
    kernel = np.ones(window) / window
    # 'same' keeps length; edges use a shrinking effective window via renormalisation.
    smoothed = np.convolve(values, kernel, mode="same")
    norm = np.convolve(np.ones_like(values), kernel, mode="same")
    return smoothed / norm


def compute_speed(times: np.ndarray, xs: np.ndarray, ys: np.ndarray, scale: float) -> np.ndarray:
    """Per-point speed in units/second. speed[0] = 0; speed[i] uses points i-1 -> i."""
    speed = np.zeros(times.size)
    if times.size < 2:
        return speed
    dt = np.diff(times)
    dt[dt <= 0] = np.nan  # guard against duplicate timestamps
    dist = np.hypot(np.diff(xs), np.diff(ys)) * scale
    speed[1:] = dist / dt
    return np.nan_to_num(speed, nan=0.0)


def style_axis(ax) -> None:
    ax.set_facecolor(SURFACE)
    ax.tick_params(colors=MUTED, labelsize=8)
    for spine in ax.spines.values():
        spine.set_color(BASE)
    ax.xaxis.label.set_color(SUB)
    ax.yaxis.label.set_color(SUB)
    ax.title.set_color(INK)


class LiveDashboard:
    """A two-panel live view: trajectory coloured by speed + speed vs time."""

    def __init__(self, tracker_name: str, frame_shape: Tuple[int, int], units: str) -> None:
        self.units = units
        plt.ion()
        self.fig = plt.figure(figsize=(11, 5), facecolor=SURFACE, layout="constrained")
        self.fig.canvas.manager.set_window_title(f"{tracker_name} — live speed dashboard")
        gs = self.fig.add_gridspec(1, 2, width_ratios=[1.15, 1.0])

        h, w = frame_shape
        # --- Trajectory panel ---
        self.ax_traj = self.fig.add_subplot(gs[0, 0])
        style_axis(self.ax_traj)
        self.ax_traj.set_title("Trajectory (colour = speed)", fontsize=11, pad=8)
        self.ax_traj.set_xlabel("X (pixels)")
        self.ax_traj.set_ylabel("Y (pixels)")
        self.ax_traj.set_xlim(0, w)
        self.ax_traj.set_ylim(h, 0)  # image coords: y grows downward
        self.ax_traj.set_aspect("equal", adjustable="box")

        self.cmap = speed_colormap()
        self.norm = Normalize(vmin=0.0, vmax=1.0)
        self.lc = LineCollection([], cmap=self.cmap, norm=self.norm, linewidths=2.5)
        self.ax_traj.add_collection(self.lc)
        self.start_dot = self.ax_traj.scatter([], [], s=55, c=START_C, zorder=5,
                                              edgecolors=SURFACE, linewidths=1.5, label="Start")
        self.head_dot = self.ax_traj.scatter([], [], s=70, c=ACCENT, zorder=6,
                                             edgecolors=SURFACE, linewidths=1.5, label="Current")
        self.cbar = self.fig.colorbar(self.lc, ax=self.ax_traj, fraction=0.046, pad=0.02)
        self.cbar.set_label(f"Speed ({units}/s)", color=SUB, fontsize=8)
        self.cbar.ax.yaxis.set_tick_params(color=MUTED, labelsize=7)
        plt.setp(plt.getp(self.cbar.ax.axes, "yticklabels"), color=MUTED)
        self.cbar.outline.set_edgecolor(BASE)

        # --- Speed vs time panel ---
        self.ax_spd = self.fig.add_subplot(gs[0, 1])
        style_axis(self.ax_spd)
        self.ax_spd.set_title("Speed over time", fontsize=11, pad=8)
        self.ax_spd.set_xlabel("Time (s)")
        self.ax_spd.set_ylabel(f"Speed ({units}/s)")
        self.ax_spd.grid(True, color=GRID, linewidth=0.8)
        (self.spd_line,) = self.ax_spd.plot([], [], color=SPEED_LINE, linewidth=2.0)
        self.spd_head = self.ax_spd.scatter([], [], s=45, c=ACCENT, zorder=5)
        self.readout = self.ax_spd.text(
            0.97, 0.95, "", transform=self.ax_spd.transAxes, ha="right", va="top",
            color=INK, fontsize=15, fontweight="bold",
        )

    def update(self, times: np.ndarray, xs: np.ndarray, ys: np.ndarray, speed: np.ndarray) -> bool:
        if xs.size < 2:
            return True
        pts = np.column_stack([xs, ys])
        segments = np.stack([pts[:-1], pts[1:]], axis=1)
        seg_speed = speed[1:]
        vmax = float(np.nanmax(speed)) or 1.0

        self.lc.set_segments(segments)
        self.lc.set_array(seg_speed)
        self.norm.vmin, self.norm.vmax = 0.0, vmax
        self.cbar.update_normal(self.lc)

        self.start_dot.set_offsets([[xs[0], ys[0]]])
        self.head_dot.set_offsets([[xs[-1], ys[-1]]])

        self.spd_line.set_data(times, speed)
        self.spd_head.set_offsets([[times[-1], speed[-1]]])
        self.ax_spd.set_xlim(0, max(times[-1], 1e-3))
        self.ax_spd.set_ylim(0, vmax * 1.15 + 1e-6)
        self.readout.set_text(f"{speed[-1]:.1f} {self.units}/s")

        try:
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
        except Exception:
            return False  # window was closed
        return plt.fignum_exists(self.fig.number)

    def close(self) -> None:
        plt.close(self.fig)


def final_summary_figure(tracker_name: str, times: np.ndarray, xs: np.ndarray,
                         ys: np.ndarray, speed: np.ndarray, units: str,
                         frame_shape: Tuple[int, int]):
    """A polished, static two-panel summary for saving / final display."""
    fig = plt.figure(figsize=(12, 5.2), facecolor=SURFACE, layout="constrained")
    gs = fig.add_gridspec(1, 2, width_ratios=[1.15, 1.0])
    h, w = frame_shape

    ax_traj = fig.add_subplot(gs[0, 0])
    style_axis(ax_traj)
    ax_traj.set_title(f"Tracked trajectory ({tracker_name})", fontsize=12, pad=8)
    ax_traj.set_xlabel("X (pixels)")
    ax_traj.set_ylabel("Y (pixels)")
    ax_traj.set_xlim(0, w)
    ax_traj.set_ylim(h, 0)
    ax_traj.set_aspect("equal", adjustable="box")

    pts = np.column_stack([xs, ys])
    segments = np.stack([pts[:-1], pts[1:]], axis=1)
    vmax = float(np.nanmax(speed)) or 1.0
    lc = LineCollection(segments, cmap=speed_colormap(), norm=Normalize(0, vmax), linewidths=3.0)
    lc.set_array(speed[1:])
    ax_traj.add_collection(lc)
    ax_traj.scatter(xs[0], ys[0], s=70, c=START_C, edgecolors=SURFACE, linewidths=1.5,
                    zorder=5, label="Start")
    ax_traj.scatter(xs[-1], ys[-1], s=90, c=END_C, edgecolors=SURFACE, linewidths=1.5,
                    zorder=6, label="End")
    leg = ax_traj.legend(loc="upper right", framealpha=0.0, labelcolor=SUB, fontsize=8)
    cbar = fig.colorbar(lc, ax=ax_traj, fraction=0.046, pad=0.02)
    cbar.set_label(f"Speed ({units}/s)", color=SUB, fontsize=9)
    cbar.ax.yaxis.set_tick_params(color=MUTED, labelsize=8)
    plt.setp(plt.getp(cbar.ax.axes, "yticklabels"), color=MUTED)
    cbar.outline.set_edgecolor(BASE)

    ax_spd = fig.add_subplot(gs[0, 1])
    style_axis(ax_spd)
    ax_spd.set_title("Speed over time", fontsize=12, pad=8)
    ax_spd.set_xlabel("Time (s)")
    ax_spd.set_ylabel(f"Speed ({units}/s)")
    ax_spd.grid(True, color=GRID, linewidth=0.8)
    ax_spd.plot(times, speed, color=SPEED_LINE, linewidth=2.2)
    ax_spd.fill_between(times, speed, color=SPEED_LINE, alpha=0.12)

    mean_v = float(np.mean(speed[1:])) if speed.size > 1 else 0.0
    peak_v = vmax
    peak_i = int(np.argmax(speed))
    ax_spd.axhline(mean_v, color=MUTED, linewidth=1.0, linestyle="--")
    ax_spd.annotate(f"mean {mean_v:.1f}", (times[-1], mean_v), color=MUTED, fontsize=8,
                    ha="right", va="bottom")
    ax_spd.scatter(times[peak_i], peak_v, s=55, c=ACCENT, zorder=5)
    ax_spd.annotate(f"peak {peak_v:.1f} {units}/s", (times[peak_i], peak_v), color=INK,
                    fontsize=9, ha="center", va="bottom", xytext=(0, 6),
                    textcoords="offset points")
    ax_spd.set_xlim(0, max(times[-1], 1e-3))
    ax_spd.set_ylim(0, vmax * 1.18 + 1e-6)

    return fig


def main() -> None:
    args = parse_args()
    if args.display_skip < 1:
        raise ValueError("--display-skip must be >= 1")
    if args.plot_every < 1:
        raise ValueError("--plot-every must be >= 1")
    video_path = resolve_video_path(args.video, args.video_dir)

    if not video_path.exists():
        raise FileNotFoundError(f"Video not found: {video_path}")

    tracker_name, tracker = select_tracker(args.tracker, args.fallback_trackers)

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"Unable to open video: {video_path}")

    fps = args.fps or cap.get(cv2.CAP_PROP_FPS)
    if not fps or fps <= 0 or np.isnan(fps):
        fps = 30.0
        print("Could not read FPS from the video; assuming 30 fps. Override with --fps.")
    print(f"Using {fps:.2f} fps. Speed reported in {args.units}/s (scale={args.scale} {args.units}/px).")

    ok, frame = cap.read()
    if not ok:
        cap.release()
        raise RuntimeError("Could not read the first frame from the video.")
    frame_h, frame_w = frame.shape[:2]

    print("Drag to select the object, press ENTER/SPACE to confirm, or press C to cancel.")
    selection_window = "Select ROI"
    cv2.namedWindow(selection_window, cv2.WINDOW_NORMAL)
    bbox = cv2.selectROI(selection_window, frame, fromCenter=False, showCrosshair=True)
    cv2.destroyWindow(selection_window)

    if bbox == (0, 0, 0, 0):
        cap.release()
        print("ROI selection cancelled. Exiting without tracking.")
        return

    tracker.init(frame, bbox)

    cx0, cy0 = bbox_center(bbox)
    times: List[float] = [0.0]
    xs: List[float] = [cx0]
    ys: List[float] = [cy0]

    display_window = f"{tracker_name} Tracking"
    show_preview = not args.no_display
    if show_preview:
        cv2.namedWindow(display_window, cv2.WINDOW_AUTOSIZE)

    show_live = not args.no_live_plot
    dashboard: Optional[LiveDashboard] = None
    if show_live:
        try:
            dashboard = LiveDashboard(tracker_name, (frame_h, frame_w), args.units)
        except Exception as exc:  # headless / no GUI backend
            print(f"Live dashboard unavailable ({exc}); continuing without it.")
            show_live = False

    frame_idx = 0
    max_trail_segments = 200

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame_idx += 1

        tracked, tracked_bbox = tracker.update(frame)
        if tracked:
            cx, cy = bbox_center(tracked_bbox)
            times.append(frame_idx / fps)
            xs.append(cx)
            ys.append(cy)

        if show_live and dashboard is not None and tracked and frame_idx % args.plot_every == 0:
            t_arr = np.asarray(times)
            x_arr = np.asarray(xs)
            y_arr = np.asarray(ys)
            speed = compute_speed(t_arr, x_arr, y_arr, args.scale)
            speed = moving_average(speed, args.smooth)
            alive = dashboard.update(t_arr, x_arr, y_arr, speed)
            if not alive:
                show_live = False

        if not show_preview:
            continue

        if args.display_skip > 1 and frame_idx % args.display_skip != 0:
            continue

        display_frame = frame
        if tracked:
            x, y, w, h = [int(v) for v in tracked_bbox]
            cv2.rectangle(display_frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(display_frame, (int(cx), int(cy)), 4, (0, 0, 255), -1)

            for i in range(1, min(len(xs), max_trail_segments)):
                pt1 = (int(xs[-i]), int(ys[-i]))
                pt2 = (int(xs[-i - 1]), int(ys[-i - 1]))
                cv2.line(display_frame, pt1, pt2, (255, 0, 0), 1)
        else:
            cv2.putText(
                display_frame,
                "Tracking failure detected",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
            )

        cv2.imshow(display_window, display_frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break

    cap.release()
    if show_preview:
        cv2.destroyWindow(display_window)
    cv2.destroyAllWindows()
    if dashboard is not None:
        dashboard.close()

    if len(xs) < 2:
        print("Not enough points tracked to plot a trajectory.")
        return

    t_arr = np.asarray(times)
    x_arr = np.asarray(xs)
    y_arr = np.asarray(ys)
    speed = compute_speed(t_arr, x_arr, y_arr, args.scale)
    speed = moving_average(speed, args.smooth)

    peak = float(np.nanmax(speed))
    mean = float(np.mean(speed[1:])) if speed.size > 1 else 0.0
    distance = float(np.sum(np.hypot(np.diff(x_arr), np.diff(y_arr))) * args.scale)
    print(
        f"Tracked {len(xs)} points over {t_arr[-1]:.2f} s | "
        f"path length {distance:.1f} {args.units} | "
        f"mean speed {mean:.2f} {args.units}/s | peak {peak:.2f} {args.units}/s"
    )

    plt.ioff()
    fig = final_summary_figure(tracker_name, t_arr, x_arr, y_arr, speed, args.units,
                               (frame_h, frame_w))

    if args.output_figure is not None:
        fig.savefig(args.output_figure, dpi=300, facecolor=SURFACE)
        print(f"Saved summary figure to {args.output_figure}")

    plt.show()


if __name__ == "__main__":
    main()
