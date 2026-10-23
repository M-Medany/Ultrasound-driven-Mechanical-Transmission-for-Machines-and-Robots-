import cv2 as cv
import os
import threading
import time
import win32api
import win32gui
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from mpu_imu import shared_data_imu, data_lock_imu

shared_data = {
    "diff_x": 0,
    "diff_y": 0,
    "desired_x": 0,
    "desired_y": 0,
    "tracking_active": False,
    "target_selected": False,
}
data_lock = threading.Lock()
stop_event = threading.Event()

# Updated by main.py each control tick (actual Vpp values, ×15 applied when displayed)
shared_voltage = {"front": 0.0, "back": 0.0, "right": 0.0, "left": 0.0}
voltage_lock = threading.Lock()

_ARIAL_PATH = r"C:\Windows\Fonts\arial.ttf"
_font_cache = {}


def _get_arial(size):
    if size not in _font_cache:
        try:
            _font_cache[size] = ImageFont.truetype(_ARIAL_PATH, size)
        except OSError:
            _font_cache[size] = ImageFont.load_default()
    return _font_cache[size]


def _draw_voltage_bar(draw, lx, ly, bar_w, bar_h, fill_ratio, label, font):
    """Draw a horizontal voltage bar with | stripes (PIL version for saved images)."""
    EMPTY   = (50,  50,  50)
    FILLED  = (0,  200,  80)
    STRIPE  = (0,  130,  50)
    OUTLINE = (160, 160, 160)
    WHITE   = (255, 255, 255)

    # Label left of bar
    draw.text((lx, ly), label, font=font, fill=WHITE)
    bx = lx + 52

    # Empty background
    draw.rectangle([bx, ly, bx + bar_w, ly + bar_h], fill=EMPTY, outline=OUTLINE, width=1)

    # Filled portion (grows left to right)
    filled_w = int(bar_w * fill_ratio)
    if filled_w > 0:
        draw.rectangle([bx + 1, ly + 1, bx + filled_w, ly + bar_h - 1], fill=FILLED)
        # | stripes inside filled area
        x = bx + 4
        while x < bx + filled_w - 1:
            draw.line([(x, ly + 2), (x, ly + bar_h - 2)], fill=STRIPE, width=1)
            x += 5


def _draw_save_frame(frame, fps, roll, pitch):
    """Render Arial text + horizontal voltage bars onto frame for saving."""
    MIN_V = 1.0
    MAX_V = 1.5
    BAR_W, BAR_H = 140, 15
    ROW_H = 28
    FONT_SIZE = 24

    with voltage_lock:
        volts = {k: v for k, v in shared_voltage.items()}

    def fill(name):
        v = volts.get(name, 0.0)
        if v <= 0:
            return 0.0
        return max(0.0, min(1.0, (v - MIN_V) / (MAX_V - MIN_V)))

    pil_img = Image.fromarray(cv.cvtColor(frame, cv.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(pil_img)
    tf = _get_arial(FONT_SIZE)
    lf = _get_arial(20)

    draw.text((10,  5), f"Roll:  {round(roll)} deg",  font=tf, fill=(255, 200,   0))
    draw.text((10, 36), f"Pitch: {round(pitch)} deg", font=tf, fill=(255, 200,   0))

    y0 = 74
    for i, name in enumerate(("front", "back", "right", "left")):
        _draw_voltage_bar(draw, 10, y0 + i * ROW_H, BAR_W, BAR_H,
                          fill(name), name.capitalize(), lf)

    frame[:] = cv.cvtColor(np.array(pil_img), cv.COLOR_RGB2BGR)


def _draw_cv_bars(frame, volts):
    """Draw 4 horizontal green voltage bars below Roll/Pitch (OpenCV, live display)."""
    MIN_V, MAX_V = 1.0, 1.5
    BAR_W, BAR_H = 120, 13
    ROW_H  = 22
    LBL_X  = 10
    BAR_X  = 62
    Y0     = 90
    EMPTY  = (50,  50,  50)
    FILLED = (0,  180,  60)
    STRIPE = (0,  110,  40)
    OUTLN  = (160, 160, 160)
    WHITE  = (255, 255, 255)

    def fill(name):
        v = volts.get(name, 0.0)
        if v <= 0:
            return 0.0
        return max(0.0, min(1.0, (v - MIN_V) / (MAX_V - MIN_V)))

    for i, name in enumerate(("front", "back", "right", "left")):
        by = Y0 + i * ROW_H
        cv.putText(frame, name.capitalize(), (LBL_X, by + BAR_H),
                   cv.FONT_HERSHEY_SIMPLEX, 0.42, WHITE, 1)
        bx = BAR_X
        cv.rectangle(frame, (bx, by), (bx + BAR_W, by + BAR_H), EMPTY, -1)
        cv.rectangle(frame, (bx, by), (bx + BAR_W, by + BAR_H), OUTLN, 1)
        fw = int(BAR_W * fill(name))
        if fw > 0:
            cv.rectangle(frame, (bx + 1, by + 1), (bx + fw, by + BAR_H - 1), FILLED, -1)
            x = bx + 4
            while x < bx + fw - 1:
                cv.line(frame, (x, by + 2), (x, by + BAR_H - 2), STRIPE, 1)
                x += 5


def _backend_options(preferred_backend):
    backend_map = {
        "dshow": ("CAP_DSHOW", cv.CAP_DSHOW),
        "msmf": ("CAP_MSMF", cv.CAP_MSMF),
        "default": ("default", None),
    }
    if preferred_backend in backend_map:
        return [backend_map[preferred_backend]]
    return [
        ("CAP_DSHOW", cv.CAP_DSHOW),
        ("default", None),
        ("CAP_MSMF", cv.CAP_MSMF),
    ]


def _open_camera(camera_index=-1, preferred_backend="auto", strict_index=False):
    candidate_indices = []
    if camera_index is not None and camera_index >= 0:
        candidate_indices.append(camera_index)
    if not strict_index:
        candidate_indices.extend(i for i in range(6) if i not in candidate_indices)

    backends = _backend_options(preferred_backend)

    for backend_name, backend in backends:
        for idx in candidate_indices:
            cap = cv.VideoCapture(idx) if backend is None else cv.VideoCapture(idx, backend)
            if not cap.isOpened():
                cap.release()
                continue

            success, frame = cap.read()
            if success and frame is not None:
                print(f"Opened camera index {idx} using {backend_name}")
                return cap, idx

            cap.release()

    return None, None


def _configure_focus(cap):
    autofocus_env = os.getenv("CAMERA_AUTOFOCUS")
    if autofocus_env is not None:
        autofocus_on = autofocus_env.strip().lower() in {"1", "true", "yes", "on"}
        cap.set(cv.CAP_PROP_AUTOFOCUS, 1 if autofocus_on else 0)

    focus_env = os.getenv("CAMERA_FOCUS")
    if focus_env is not None:
        try:
            cap.set(cv.CAP_PROP_FOCUS, float(focus_env))
        except ValueError:
            print(f"Ignoring invalid CAMERA_FOCUS value: {focus_env}")


def selectROI(frame, window_name="Frame"):
    bbox = cv.selectROI(window_name, frame, fromCenter=False, showCrosshair=True)
    print(f"Selected ROI: {bbox}")
    return bbox


def create_tracker():
    if hasattr(cv, "TrackerCSRT_create"):
        return cv.TrackerCSRT_create(), "CSRT"
    if hasattr(cv, "legacy") and hasattr(cv.legacy, "TrackerCSRT_create"):
        return cv.legacy.TrackerCSRT_create(), "legacy CSRT"
    if hasattr(cv, "TrackerKCF_create"):
        return cv.TrackerKCF_create(), "KCF"
    if hasattr(cv, "legacy") and hasattr(cv.legacy, "TrackerKCF_create"):
        return cv.legacy.TrackerKCF_create(), "legacy KCF"
    raise AttributeError("No supported OpenCV tracker is available in this environment.")


def selectPoint(selected_point, window_name="Frame"):
    def mouse_callback(event, x, y, flags, param):
        if event == cv.EVENT_LBUTTONDOWN:
            selected_point[0] = (x, y)
            print(f"Selected point: {selected_point[0]}")
    cv.setMouseCallback(window_name, mouse_callback)


def drawBox(frame, bbox):
    x, y, w, h = [int(v) for v in bbox]
    cv.rectangle(frame, (x, y), (x+w, y+h), (255, 0, 255), 2, 1)
    return x, y, w, h


def get_direction():
    direction = []
    if win32api.GetKeyState(ord('W')) < 0:
        direction.append("Forward")
    if win32api.GetKeyState(ord('S')) < 0:
        direction.append("Backward")
    if win32api.GetKeyState(ord('A')) < 0:
        direction.append("Left")
    if win32api.GetKeyState(ord('D')) < 0:
        direction.append("Right")
    return " + ".join(direction) if direction else "Stationary"


def _timestamp_label():
    return time.strftime("%Y%m%d_%H%M%S")



def object_tracking(camera_index=-1, shared_data_dict=None, window_name="Frame", experiment_dir=None):
    if shared_data_dict is None:
        shared_data_dict = shared_data
    global data_lock, stop_event
    if camera_index == 1:
        requested_width = int(os.getenv("CAMERA_WIDTH_2", "640"))
        requested_height = int(os.getenv("CAMERA_HEIGHT_2", "480"))
    else:
        requested_width = int(os.getenv("CAMERA_WIDTH", "1280"))
        requested_height = int(os.getenv("CAMERA_HEIGHT", "720"))
    preferred_backend = os.getenv("CAMERA_BACKEND", "dshow").strip().lower()
    strict_index = os.getenv("CAMERA_STRICT_INDEX", "1").strip().lower() in {"1", "true", "yes", "on"}
    enable_recording = os.getenv("ENABLE_RECORDING", "0").strip().lower() in {"1", "true", "yes"}
    if experiment_dir is None:
        experiment_dir = os.getenv("EXPERIMENT_DIR")
    if experiment_dir:
        default_video_dir = os.path.join(experiment_dir, "videos")
        default_image_dir = os.path.join(experiment_dir, "images", f"camera_{camera_index}")
    else:
        default_video_dir = "recordings"
        default_image_dir = f"captures/camera_{camera_index}"
    video_output_dir = os.getenv("VIDEO_OUTPUT_DIR", default_video_dir)
    video_output_path = os.getenv(
        f"VIDEO_OUTPUT_PATH_{camera_index}",
        os.path.join(video_output_dir, f"tracking_camera_{camera_index}_{_timestamp_label()}.avi"),
    )
    image_output_dir = os.getenv(f"IMAGE_OUTPUT_DIR_{camera_index}", os.getenv("IMAGE_OUTPUT_DIR", default_image_dir))
    cap, active_camera_index = _open_camera(camera_index, preferred_backend=preferred_backend, strict_index=strict_index)
    if cap is None:
        print(
            f"Failed to open camera index {camera_index} using backend '{preferred_backend}'. "
            "Check the selected camera index, Elgato connection, and camera privacy settings."
        )
        return

    def _read_initial_frame(capture):
        try:
            success, initial_frame = capture.read()
        except cv.error:
            return False, None
        if success and initial_frame is not None:
            return success, initial_frame
        return False, None

    success, frame = _read_initial_frame(cap)

    if success:
        _configure_focus(cap)
        cap.set(cv.CAP_PROP_FRAME_WIDTH, requested_width)
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, requested_height)
        resized_success, resized_frame = _read_initial_frame(cap)
        if resized_success:
            success, frame = resized_success, resized_frame
        else:
            print(
                f"Requested {requested_width}x{requested_height}, but camera index "
                f"{active_camera_index} could not apply it. Falling back to native resolution."
            )
            cap.release()
            cap, active_camera_index = _open_camera(
                active_camera_index,
                preferred_backend=preferred_backend,
                strict_index=True,
            )
            if cap is None:
                print("Failed to reopen the camera after resolution fallback.")
                return
            success, frame = _read_initial_frame(cap)

    if not success:
        print(f"Failed to read from camera index {active_camera_index}.")
        cap.release()
        return

    frame_height, frame_width = frame.shape[:2]
    print(
        f"Tracking started on camera index {active_camera_index} "
        f"at {frame_width}x{frame_height}."
    )

    tracker = None
    bbox = None
    selecting_box = False

    out = None
    if enable_recording:
        os.makedirs(os.path.dirname(video_output_path) or ".", exist_ok=True)
        fourcc = cv.VideoWriter_fourcc(*'XVID')
        out = cv.VideoWriter(video_output_path, fourcc, 20.0, (frame_width, frame_height))
        if out.isOpened():
            print(f"Recording video to {video_output_path}")
        else:
            print(f"Failed to open video writer for {video_output_path}")
            out.release()
            out = None
    os.makedirs(image_output_dir, exist_ok=True)

    selected_point = [None]
    prev_time = time.time()
    saved_image_count = 0
    last_save_time = 0.0

    cv.namedWindow(window_name)
    if "Camera 1" in window_name:
        win32gui.MoveWindow(win32gui.FindWindow(None, window_name), 0, 0, 640, 480, True)
    elif "Camera 2" in window_name:
        win32gui.MoveWindow(win32gui.FindWindow(None, window_name), 640, 0, 640, 480, True)

    while not stop_event.is_set():
        success, frame = cap.read()
        if not success:
            print("Failed to read from camera.")
            break

        # Pristine copy — no tracking overlays, used for saved images
        clean_frame = frame.copy()

        curr_time = time.time()
        fps = 1 / (curr_time - prev_time)
        prev_time = curr_time

        if out is not None:
            out.write(frame)

        # IMU data
        with data_lock_imu:
            roll = shared_data_imu.get("roll", 0.0)
            pitch = shared_data_imu.get("pitch", 0.0)

        # Live display overlays (cv.putText — fast, Hershey font)
        cv.putText(frame, f"FPS: {fps:.1f}",          (10, 25),  cv.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0),    2)
        cv.putText(frame, f"Roll:  {round(roll)} deg", (10, 55),  cv.FONT_HERSHEY_SIMPLEX, 0.70, (0, 200, 255), 2)
        cv.putText(frame, f"Pitch: {round(pitch)} deg",(10, 85),  cv.FONT_HERSHEY_SIMPLEX, 0.70, (0, 200, 255), 2)
        with voltage_lock:
            volts_snapshot = {k: v for k, v in shared_voltage.items()}
        _draw_cv_bars(frame, volts_snapshot)

        key = cv.waitKey(2) & 0xFF

        # Press 'b' to select ROI for tracking
        if key == ord("b") or key == ord("B"):
            print("Select ROI for tracking.")
            candidate_bbox = selectROI(frame.copy(), window_name)
            x, y, w, h = [int(v) for v in candidate_bbox]
            if w <= 1 or h <= 1:
                print("Invalid ROI selected. Please drag a larger box around the object.")
                tracker = None
                bbox = None
                selecting_box = False
                with data_lock:
                    shared_data_dict["tracking_active"] = False
            else:
                try:
                    tracker, tracker_name = create_tracker()
                    tracker.init(frame, tuple(candidate_bbox))
                    bbox = tuple(candidate_bbox)
                    selecting_box = True
                    with data_lock:
                        shared_data_dict["tracking_active"] = True
                    print(f"Tracker initialized with {tracker_name}.")
                except Exception as exc:
                    print(f"Tracker initialization failed: {exc}")
                    tracker = None
                    bbox = None
                    selecting_box = False
                    with data_lock:
                        shared_data_dict["tracking_active"] = False

        # Tracking overlays drawn on display frame only (NOT on clean_frame)
        if tracker is not None and selecting_box:
            success, bbox = tracker.update(frame)
            if success:
                x, y, w, h = drawBox(frame, bbox)
                center_y = int(y + h // 2)
                center_x = int(x + w // 2)

                if selected_point[0] is not None:
                    desired_x = selected_point[0][0]
                    desired_y = selected_point[0][1]
                    diff_x = center_x - desired_x
                    diff_y = center_y - desired_y

                    with data_lock:
                        shared_data_dict["diff_x"] = diff_x
                        shared_data_dict["diff_y"] = diff_y
                        shared_data_dict["desired_x"] = desired_x
                        shared_data_dict["desired_y"] = desired_y
                        shared_data_dict["tracking_active"] = True
                        shared_data_dict["target_selected"] = True

                    cv.line(frame, (desired_x, center_y), (center_x, center_y), (255, 255, 0), 2)
                    cv.line(frame, (center_x, desired_y), (center_x, center_y), (255, 200, 0), 2)
                    cv.line(frame, (desired_x, 0), (desired_x, frame.shape[0]), (0, 255, 0), 2)
                    cv.line(frame, (0, desired_y), (frame.shape[1], desired_y), (0, 255, 0), 2)
                else:
                    with data_lock:
                        shared_data_dict["target_selected"] = False
            else:
                with data_lock:
                    shared_data_dict["diff_x"] = 0
                    shared_data_dict["diff_y"] = 0
                    shared_data_dict["tracking_active"] = False
                tracker = None
                bbox = None
                selecting_box = False

        # Saved image: clean frame + Arial overlays, no tracking
        if curr_time - last_save_time >= 0.1:
            save_frame = clean_frame.copy()
            _draw_save_frame(save_frame, fps, roll, pitch)
            image_path = os.path.join(image_output_dir, f"frame_{_timestamp_label()}_{saved_image_count:06d}.png")
            if cv.imwrite(image_path, save_frame, [cv.IMWRITE_PNG_COMPRESSION, 0]):
                saved_image_count += 1
                last_save_time = curr_time

        # 'P' key: manual save
        if key == ord("p") or key == ord("P"):
            save_frame = clean_frame.copy()
            _draw_save_frame(save_frame, fps, roll, pitch)
            image_path = os.path.join(image_output_dir, f"frame_{_timestamp_label()}_{saved_image_count:03d}.png")
            if cv.imwrite(image_path, save_frame, [cv.IMWRITE_PNG_COMPRESSION, 0]):
                saved_image_count += 1
                print(f"Saved image to {image_path}")
            else:
                print(f"Failed to save image to {image_path}")

        cv.imshow(window_name, frame)
        selectPoint(selected_point, window_name)

        if key == 27:
            stop_event.set()
            break

        time.sleep(0.002)

    if out is not None:
        out.release()
        print(f"Video saved to {video_output_path}")
    cap.release()
    cv.destroyAllWindows()


if __name__ == "__main__":
    object_tracking()
