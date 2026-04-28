import os
import time
from pathlib import Path

import cv2 as cv

from utils.func_gen import setFreqVoltPID
from utils.object_tracking import create_tracker, drawBox
from utils.tektronix_func_gen import FuncGen


ADDRESS_1 = "USB0::0x0699::0x0353::2147075::INSTR"
ADDRESS_2 = "USB0::0x0699::0x0353::2439003::INSTR"

CAMERA_INDEX = int(os.getenv("CAMERA_INDEX", "1"))
FREQUENCY = [1750000, 1750000, 1750000, 1750000]
OUTPUT_STATES = ["ON", "ON", "ON", "ON"]
# Physical order: [front, back, right, left]
BASELINE_VOLTAGE = [0.95, 0.95, 0.95, 0.95]
HIGH_VOLTAGE = 1.2
LOW_VOLTAGE = 0.95
LOG_PATH = Path("camera_motion_probe_log.csv")


def open_camera(camera_index):
    cap = cv.VideoCapture(camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera index {camera_index}.")
    return cap


def select_roi(frame):
    bbox = cv.selectROI("Probe", frame, fromCenter=False, showCrosshair=True)
    x, y, w, h = [int(v) for v in bbox]
    if w <= 1 or h <= 1:
        return None
    return tuple(bbox)


def profile_voltage(profile_name):
    if profile_name == "neutral":
        return BASELINE_VOLTAGE.copy()
    if profile_name == "forward":
        return [LOW_VOLTAGE, HIGH_VOLTAGE, HIGH_VOLTAGE, LOW_VOLTAGE]
    if profile_name == "backward":
        return [HIGH_VOLTAGE, LOW_VOLTAGE, LOW_VOLTAGE, HIGH_VOLTAGE]
    if profile_name == "left":
        return [HIGH_VOLTAGE, HIGH_VOLTAGE, LOW_VOLTAGE, LOW_VOLTAGE]
    if profile_name == "right":
        return [LOW_VOLTAGE, LOW_VOLTAGE, HIGH_VOLTAGE, HIGH_VOLTAGE]
    if profile_name == "up":
        return [HIGH_VOLTAGE, HIGH_VOLTAGE, HIGH_VOLTAGE, HIGH_VOLTAGE]
    if profile_name == "down":
        return [LOW_VOLTAGE, LOW_VOLTAGE, LOW_VOLTAGE, LOW_VOLTAGE]
    raise ValueError(f"Unknown profile: {profile_name}")


def apply_profile(fgen_1, fgen_2, profile_name):
    voltage = profile_voltage(profile_name)
    setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, voltage, OUTPUT_STATES)
    print(f"Applied profile '{profile_name}': {voltage}")
    return voltage


def append_log(profile_name, reference_center, current_center):
    dx = current_center[0] - reference_center[0]
    dy = current_center[1] - reference_center[1]
    header = "timestamp,profile,ref_x,ref_y,current_x,current_y,dx,dy\n"
    if not LOG_PATH.exists():
        LOG_PATH.write_text(header, encoding="ascii")
    with LOG_PATH.open("a", encoding="ascii") as fh:
        fh.write(
            f"{time.time():.3f},{profile_name},{reference_center[0]},{reference_center[1]},"
            f"{current_center[0]},{current_center[1]},{dx},{dy}\n"
        )
    print(f"Logged profile '{profile_name}': dx={dx}, dy={dy}")


def main():
    fgen_1 = FuncGen(ADDRESS_1)
    fgen_2 = FuncGen(ADDRESS_2)
    cap = open_camera(CAMERA_INDEX)

    tracker = None
    bbox = None
    tracker_name = None
    reference_center = None
    current_profile = "neutral"
    current_voltage = apply_profile(fgen_1, fgen_2, current_profile)

    try:
        cv.namedWindow("Probe")

        while True:
            ok, frame = cap.read()
            if not ok:
                print("Failed to read camera frame.")
                break

            if tracker is not None:
                ok, bbox = tracker.update(frame)
                if ok:
                    x, y, w, h = drawBox(frame, bbox)
                    center = (int(x + w // 2), int(y + h // 2))
                    cv.circle(frame, center, 5, (0, 255, 255), -1)
                    if reference_center is not None:
                        cv.circle(frame, reference_center, 5, (0, 255, 0), -1)
                        cv.line(frame, reference_center, center, (255, 255, 0), 2)
                        dx = center[0] - reference_center[0]
                        dy = center[1] - reference_center[1]
                        cv.putText(frame, f"dx={dx} dy={dy}", (10, 90), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 255), 2)
                else:
                    cv.putText(frame, "Tracking failed - press B to reselect", (10, 90), cv.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 255), 2)
                    tracker = None
                    bbox = None

            cv.putText(frame, f"profile: {current_profile}", (10, 30), cv.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
            cv.putText(frame, "B box  SPACE set ref  ENTER log  1 neutral  W/A/S/D/Q/E profiles  ESC quit", (10, 60), cv.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            cv.imshow("Probe", frame)

            key = cv.waitKey(1) & 0xFF
            if key == 27:
                break
            if key in (ord("b"), ord("B")):
                candidate = select_roi(frame.copy())
                if candidate is not None:
                    tracker, tracker_name = create_tracker()
                    tracker.init(frame, candidate)
                    bbox = candidate
                    print(f"Tracker initialized with {tracker_name}.")
            elif key == ord("1"):
                current_profile = "neutral"
                current_voltage = apply_profile(fgen_1, fgen_2, current_profile)
            elif key in (ord("w"), ord("W")):
                current_profile = "forward"
                current_voltage = apply_profile(fgen_1, fgen_2, current_profile)
            elif key in (ord("s"), ord("S")):
                current_profile = "backward"
                current_voltage = apply_profile(fgen_1, fgen_2, current_profile)
            elif key in (ord("a"), ord("A")):
                current_profile = "left"
                current_voltage = apply_profile(fgen_1, fgen_2, current_profile)
            elif key in (ord("d"), ord("D")):
                current_profile = "right"
                current_voltage = apply_profile(fgen_1, fgen_2, current_profile)
            elif key in (ord("q"), ord("Q")):
                current_profile = "up"
                current_voltage = apply_profile(fgen_1, fgen_2, current_profile)
            elif key in (ord("e"), ord("E")):
                current_profile = "down"
                current_voltage = apply_profile(fgen_1, fgen_2, current_profile)
            elif key == 32 and tracker is not None and bbox is not None:
                x, y, w, h = [int(v) for v in bbox]
                reference_center = (int(x + w // 2), int(y + h // 2))
                print(f"Reference center set to {reference_center}")
            elif key in (13, 10) and tracker is not None and bbox is not None and reference_center is not None:
                x, y, w, h = [int(v) for v in bbox]
                current_center = (int(x + w // 2), int(y + h // 2))
                append_log(current_profile, reference_center, current_center)

    finally:
        try:
            setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, BASELINE_VOLTAGE, ["OFF", "OFF", "OFF", "OFF"])
        except Exception:
            pass
        cap.release()
        cv.destroyAllWindows()
        fgen_1.close()
        fgen_2.close()


if __name__ == "__main__":
    main()
