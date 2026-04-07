import cv2 as cv
import os
import threading
import time  # Add import for time module
import win32api  # Add import for win32api
from mpu_imu import shared_data_imu, data_lock_imu  # Add this import

shared_data = {
    "diff_x": 0,
    "diff_y": 0,
    "desired_x": 0,
    "desired_y": 0,
    "tracking_active": False,
    "target_selected": False,
}
data_lock = threading.Lock()
stop_event = threading.Event()  # Event to signal termination


def _open_camera(camera_index=-1):
    """
    Try a preferred camera index first, then scan a small range of indices.
    Returns an opened VideoCapture and the selected index.
    """
    candidate_indices = []
    if camera_index is not None and camera_index >= 0:
        candidate_indices.append(camera_index)
    candidate_indices.extend(i for i in range(6) if i not in candidate_indices)

    backends = [
        ("CAP_DSHOW", cv.CAP_DSHOW),
        ("default", None),
        ("CAP_MSMF", cv.CAP_MSMF),
    ]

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

def selectROI(frame):
    bbox = cv.selectROI("Frame", frame, fromCenter=False, showCrosshair=True)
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

def selectPoint(selected_point):
    def mouse_callback(event, x, y, flags, param):
        if event == cv.EVENT_LBUTTONDOWN:  # Left mouse button click
            selected_point[0] = (x, y)
            print(f"Selected point: {selected_point[0]}")
    cv.setMouseCallback("Frame", mouse_callback)

def drawBox(frame, bbox):
    x, y, w, h = [int(v) for v in bbox]
    cv.rectangle(frame, (x, y), (x+w, y+h), (255, 0, 255), 2, 1)
    return x, y, w, h

def get_direction():
    """
    Determine the direction of movement based on key presses.
    """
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

def object_tracking(camera_index=-1):
    global shared_data, data_lock, stop_event
    requested_width = int(os.getenv("CAMERA_WIDTH", "1280"))
    requested_height = int(os.getenv("CAMERA_HEIGHT", "720"))
    enable_recording = os.getenv("ENABLE_RECORDING", "0").strip().lower() in {"1", "true", "yes"}
    video_output_path = os.getenv("VIDEO_OUTPUT_PATH", f"recordings/tracking_{_timestamp_label()}.avi")
    image_output_dir = os.getenv("IMAGE_OUTPUT_DIR", "captures")
    cap, active_camera_index = _open_camera(camera_index)
    if cap is None:
        print("Failed to open any camera. Check the Elgato connection and camera privacy settings.")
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
            cap, active_camera_index = _open_camera(active_camera_index)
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

    selected_point = [None]  # Use a mutable container to allow updates
    prev_time = time.time()  # Initialize previous time for FPS calculation
    saved_image_count = 0

    # Register mouse callback once after window is created
    cv.namedWindow("Frame")
    # selectPoint(selected_point)  # Remove this line

    while not stop_event.is_set():
        success, frame = cap.read()
        if not success:
            print("Failed to read from camera.")
            break

        if out is not None:
            out.write(frame)

        # Calculate FPS
        curr_time = time.time()
        fps = 1 / (curr_time - prev_time)
        prev_time = curr_time

        # Display FPS on the frame
        cv.putText(frame, f"FPS: {fps:.2f}", (10, 30), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)
        cv.putText(frame, f"Resolution: {frame.shape[1]}x{frame.shape[0]}", (10, 180), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 200, 255), 2)

        # Determine the current direction
        direction = get_direction()
        cv.putText(frame, f"Movement: {direction}", (10, 60), cv.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
        cv.putText(frame, "B: ROI  Click: target  P: save image  ESC: quit", (10, 270), cv.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)

        # Get roll and pitch from IMU and display on frame
        with data_lock_imu:
            roll = shared_data_imu.get("roll", 0.0)
            pitch = shared_data_imu.get("pitch", 0.0)
            imu_last_update = shared_data_imu.get("last_update", 0.0)
            imu_status = shared_data_imu.get("status", "Unknown")
        imu_age = time.time() - imu_last_update if imu_last_update else float("inf")
        cv.putText(frame, f"Roll: {round(roll)} deg", (10, 120), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 200, 255), 2)
        cv.putText(frame, f"Pitch: {round(pitch)} deg", (10, 150), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 200, 255), 2)
        cv.putText(frame, f"IMU age: {imu_age:.1f}s", (10, 210), cv.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
        cv.putText(frame, f"IMU status: {imu_status[:60]}", (10, 240), cv.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)

        key = cv.waitKey(2) & 0xFF

        # Press 'b' to select ROI (box) for tracking
        if key == ord("b") or key == ord("B"):
            print("Select ROI for tracking.")
            candidate_bbox = selectROI(frame.copy())
            x, y, w, h = [int(v) for v in candidate_bbox]
            if w <= 1 or h <= 1:
                print("Invalid ROI selected. Please drag a larger box around the object.")
                tracker = None
                bbox = None
                selecting_box = False
                with data_lock:
                    shared_data["tracking_active"] = False
            else:
                try:
                    tracker, tracker_name = create_tracker()
                    tracker.init(frame, tuple(candidate_bbox))
                    bbox = tuple(candidate_bbox)
                    selecting_box = True
                    with data_lock:
                        shared_data["tracking_active"] = True
                    print(f"Tracker initialized with {tracker_name}.")
                except Exception as exc:
                    print(f"Tracker initialization failed: {exc}")
                    tracker = None
                    bbox = None
                    selecting_box = False
                    with data_lock:
                        shared_data["tracking_active"] = False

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
                        shared_data["diff_x"] = diff_x
                        shared_data["diff_y"] = diff_y
                        shared_data["desired_x"] = desired_x
                        shared_data["desired_y"] = desired_y
                        shared_data["tracking_active"] = True
                        shared_data["target_selected"] = True

                    cv.line(frame, (desired_x, center_y), (center_x, center_y), (255, 255, 0), 2)
                    cv.line(frame, (center_x, desired_y), (center_x, center_y), (255, 200, 0), 2)
                    cv.line(frame, (desired_x, 0), (desired_x, frame.shape[0]), (0, 255, 0), 2)
                    cv.line(frame, (0, desired_y), (frame.shape[1], desired_y), (0, 255, 0), 2)
                    cv.putText(frame, f"X error: {diff_x}", (10, 90), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 255), 2)
                    cv.putText(frame, f"Y error: {diff_y}", (10, 115), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 220, 255), 2)
                else:
                    with data_lock:
                        shared_data["target_selected"] = False
                    cv.putText(frame, "No point selected", (10, 90), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 255), 2)
            else:
                cv.putText(frame, "Tracking Failed", (10, 90), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 255), 2)
                with data_lock:
                    shared_data["diff_x"] = 0
                    shared_data["diff_y"] = 0
                    shared_data["tracking_active"] = False
                tracker = None
                bbox = None
                selecting_box = False
        elif key == ord("p") or key == ord("P"):
            image_path = os.path.join(image_output_dir, f"frame_{_timestamp_label()}_{saved_image_count:03d}.png")
            if cv.imwrite(image_path, frame):
                saved_image_count += 1
                print(f"Saved image to {image_path}")
            else:
                print(f"Failed to save image to {image_path}")
        else:
            cv.putText(frame, "Press 'b' to select a bounding box", (10, 90), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 255), 2)

        # Display the frame
        cv.imshow("Frame", frame)

        # Ensure mouse callback is always set after imshow
        selectPoint(selected_point)

        # Exit on ESC key
        if key == 27:  # ESC key
            stop_event.set()
            break

        # Yield a little time back to the IMU thread on busy systems.
        time.sleep(0.002)

    if out is not None:
        out.release()
        print(f"Video saved to {video_output_path}")
    cap.release()
    cv.destroyAllWindows()

if __name__ == "__main__":
    object_tracking()

