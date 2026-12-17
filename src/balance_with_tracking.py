"""
Balance + tracking script.

Turns on all 4 actuators at a base voltage, reads IMU roll/pitch, applies
PID corrections to level the drone, and optionally adjusts voltages based on
camera tracking error to follow a target.

Controls:
    Space       - toggle outputs ON / OFF
    C           - calibrate: sample current IMU angles as the balance setpoint
    B (camera)  - draw bounding box around target to track
    Click       - set desired position in camera window
    ESC         - stop and save results
"""

import csv
import os
import threading
import time

import win32api
import matplotlib.pyplot as plt

from mpu_imu import imu_thread, shared_data_imu, data_lock_imu, stop_event_imu
from utils.tektronix_func_gen import FuncGen
from utils.func_gen import setFreqVoltPID
from utils.pid_control import PIDController
from utils.roll_pitch_control import pitch_roll_stability
from utils.object_tracking import object_tracking, data_lock, stop_event

# ---------------------------------------------------------------------------
# Hardware addresses
# ---------------------------------------------------------------------------
ADDRESS_1 = "USB0::0x0699::0x0353::2439003::INSTR"   # FG1 – back / front
ADDRESS_2 = "USB0::0x0699::0x0353::2147075::INSTR"   # FG2 – left / right

# ---------------------------------------------------------------------------
# Signal parameters
# ---------------------------------------------------------------------------
FREQUENCY    = [1750000, 1750000, 1750000, 1750000]  # [front, back, right, left]
# Midpoint of the safe band gives equal up/down correction authority
BASE_VOLTAGE = 1.075
MAX_VOLTAGE  = 1.2
MIN_VOLTAGE  = 0.95

# ---------------------------------------------------------------------------
# Calibration
# ---------------------------------------------------------------------------
CALIB_DURATION = 3.0   # seconds to sample IMU when C is pressed

# ---------------------------------------------------------------------------
# PID gains
# ---------------------------------------------------------------------------
KP, KI, KD = 0.001, 0.001, 0.002

# ---------------------------------------------------------------------------
# Camera follow gains
# ---------------------------------------------------------------------------
ENABLE_CAMERA             = os.getenv("ENABLE_CAMERA", "1").strip().lower() not in {"0", "false", "no"}
CAMERA_INDEX_1            = int(os.getenv("CAMERA_INDEX_1", "0"))
CAMERA_INDEX_2            = int(os.getenv("CAMERA_INDEX_2", "1"))
CAMERA_FOLLOW_X_DEADBAND  = 8
CAMERA_FOLLOW_Y_DEADBAND  = 8
CAMERA_FOLLOW_X_GAIN      = 0.01
CAMERA_FOLLOW_Y_GAIN      = 0.01
CAMERA_FOLLOW_MAX_DELTA   = 0.2
SMOOTHING_ALPHA           = 0.35

# ---------------------------------------------------------------------------
# Recording
# ---------------------------------------------------------------------------
OUTPUT_DIR    = "balance_results"
LOG_INTERVAL  = 0.05      # seconds between CSV rows
SETTLE_WINDOW = 5.0       # seconds of data used to compute final average

# ---------------------------------------------------------------------------
# Key codes
# ---------------------------------------------------------------------------
KEY_SPACE = 0x20
KEY_ESC   = 0x1B
KEY_CALIB = ord('C')


shared_data_camera1 = {
    "diff_x": 0, "diff_y": 0,
    "desired_x": 0, "desired_y": 0,
    "tracking_active": False, "target_selected": False,
}
shared_data_camera2 = {
    "diff_x": 0, "diff_y": 0,
    "desired_x": 0, "desired_y": 0,
    "tracking_active": False, "target_selected": False,
}


def _timestamp():
    return time.strftime("%Y%m%d_%H%M%S")


def _sample_imu(duration):
    """Sample IMU for `duration` seconds and return (mean_roll, mean_pitch)."""
    samples_roll  = []
    samples_pitch = []
    t_end = time.time() + duration
    while time.time() < t_end:
        with data_lock_imu:
            samples_roll.append(shared_data_imu["roll"])
            samples_pitch.append(shared_data_imu["pitch"])
        time.sleep(0.05)
    if not samples_roll:
        return 0.0, 0.0
    return sum(samples_roll) / len(samples_roll), sum(samples_pitch) / len(samples_pitch)


def balance_loop(fgen_1, fgen_2, rows):
    """
    Runs in a daemon thread so the main thread stays free to pump the
    Windows/OpenCV message queue for the camera windows.
    """
    pid_controllers = [PIDController(KP, KI, KD) for _ in range(4)]
    voltage         = [BASE_VOLTAGE] * 4
    output_states   = ["OFF", "OFF", "OFF", "OFF"]
    outputs_on      = False

    # Setpoint: the roll/pitch the PID tries to maintain.
    # Press C to set these to the current IMU readings.
    roll_setpoint  = 0.0
    pitch_setpoint = 0.0

    space_was_down   = False
    calib_was_down   = False
    prev_time        = time.time()
    smoothed_diff_x  = 0.0
    smoothed_diff_y  = 0.0

    # Rate-limit fgen writes to avoid flooding the instrument
    fgen_update_interval = 0.05
    last_fgen_update     = 0.0
    pending_fgen_update  = False

    print("\nSpace = toggle ON/OFF    C = calibrate setpoint    ESC = stop & save")
    print(f"Base voltage: {BASE_VOLTAGE:.3f} V  (range {MIN_VOLTAGE:.2f}–{MAX_VOLTAGE:.2f} V)")
    print("Tip: place the drone in its natural resting position and press C before pressing Space.\n")
    if ENABLE_CAMERA:
        print("Camera: press B in camera window to pick target, then click desired point\n")

    try:
        while not stop_event_imu.is_set() and not stop_event.is_set():
            now = time.time()
            dt  = max(now - prev_time, 1e-3)
            prev_time = now

            # --- toggle outputs with Space (edge detect) ---
            space_down = win32api.GetKeyState(KEY_SPACE) < 0
            if space_down and not space_was_down:
                outputs_on    = not outputs_on
                output_states = ["ON"] * 4 if outputs_on else ["OFF"] * 4
                print(f"\nOutputs {'ON' if outputs_on else 'OFF'}")
            space_was_down = space_down

            # --- C key: calibrate setpoint ---
            calib_down = win32api.GetKeyState(KEY_CALIB) < 0
            if calib_down and not calib_was_down:
                print(f"\nCalibrating setpoint – sampling IMU for {CALIB_DURATION:.0f} s, hold drone steady...")
                roll_setpoint, pitch_setpoint = _sample_imu(CALIB_DURATION)
                # Reset voltages and PID integrators so we start fresh from the new setpoint
                voltage = [BASE_VOLTAGE] * 4
                for pid in pid_controllers:
                    pid.reset()
                print(f"Setpoint set → roll={roll_setpoint:+.2f}°  pitch={pitch_setpoint:+.2f}°")
                pending_fgen_update = True
            calib_was_down = calib_down

            # --- read IMU ---
            with data_lock_imu:
                roll       = shared_data_imu["roll"]
                pitch      = shared_data_imu["pitch"]
                imu_status = shared_data_imu.get("status", "?")

            # --- read camera tracking error ---
            tracking_active = False
            target_selected = False
            raw_diff_x = 0.0
            raw_diff_y = 0.0

            if ENABLE_CAMERA:
                with data_lock:
                    cam1_active = shared_data_camera1["target_selected"]
                    cam2_active = shared_data_camera2["target_selected"]
                    if cam1_active:
                        raw_diff_x      = shared_data_camera1["diff_x"]
                        raw_diff_y      = shared_data_camera1["diff_y"]
                        tracking_active = shared_data_camera1["tracking_active"]
                        target_selected = True
                    elif cam2_active:
                        raw_diff_x      = shared_data_camera2["diff_x"]
                        raw_diff_y      = shared_data_camera2["diff_y"]
                        tracking_active = shared_data_camera2["tracking_active"]
                        target_selected = True

            smoothed_diff_x = SMOOTHING_ALPHA * raw_diff_x + (1 - SMOOTHING_ALPHA) * smoothed_diff_x
            smoothed_diff_y = SMOOTHING_ALPHA * raw_diff_y + (1 - SMOOTHING_ALPHA) * smoothed_diff_y

            if outputs_on:
                prev_voltage = voltage.copy()

                # ---- Step 1: balance (IMU PID) ----
                # Subtract setpoint so PID targets the calibrated level, not 0°/0°
                pitch_roll_stability(
                    voltage,
                    roll  - roll_setpoint,
                    pitch - pitch_setpoint,
                    pid_controllers, dt, 2.0,
                )

                # ---- Step 2: camera follow correction on top of balance ----
                auto_follow_applied = False
                if tracking_active and target_selected:
                    x_error = 0.0
                    y_error = 0.0
                    if smoothed_diff_x > CAMERA_FOLLOW_X_DEADBAND:
                        x_error = smoothed_diff_x - CAMERA_FOLLOW_X_DEADBAND
                    elif smoothed_diff_x < -CAMERA_FOLLOW_X_DEADBAND:
                        x_error = smoothed_diff_x + CAMERA_FOLLOW_X_DEADBAND
                    if smoothed_diff_y > CAMERA_FOLLOW_Y_DEADBAND:
                        y_error = smoothed_diff_y - CAMERA_FOLLOW_Y_DEADBAND
                    elif smoothed_diff_y < -CAMERA_FOLLOW_Y_DEADBAND:
                        y_error = smoothed_diff_y + CAMERA_FOLLOW_Y_DEADBAND

                    if x_error or y_error:
                        x_delta = max(min(x_error * CAMERA_FOLLOW_X_GAIN, CAMERA_FOLLOW_MAX_DELTA), -CAMERA_FOLLOW_MAX_DELTA)
                        y_delta = max(min(y_error * CAMERA_FOLLOW_Y_GAIN, CAMERA_FOLLOW_MAX_DELTA), -CAMERA_FOLLOW_MAX_DELTA)

                        left_right = [ x_delta,  x_delta, -x_delta, -x_delta]
                        front_back = [-y_delta,  y_delta,  y_delta, -y_delta]
                        for i in range(4):
                            voltage[i] = max(min(voltage[i] + left_right[i] + front_back[i], MAX_VOLTAGE), MIN_VOLTAGE)
                        auto_follow_applied = True

                if voltage != prev_voltage:
                    pending_fgen_update = True

                rows.append({
                    "timestamp":       f"{now:.3f}",
                    "roll":            f"{roll:.3f}",
                    "pitch":           f"{pitch:.3f}",
                    "imu_status":      imu_status,
                    "tracking_active": int(tracking_active),
                    "target_selected": int(target_selected),
                    "diff_x":          f"{raw_diff_x:.1f}",
                    "diff_y":          f"{raw_diff_y:.1f}",
                    "camera_follow":   int(auto_follow_applied),
                    "v_front":         f"{voltage[0]:.4f}",
                    "v_back":          f"{voltage[1]:.4f}",
                    "v_right":         f"{voltage[2]:.4f}",
                    "v_left":          f"{voltage[3]:.4f}",
                })

                print(
                    f"roll={roll:+6.2f}° (err={roll-roll_setpoint:+5.2f}°)  "
                    f"pitch={pitch:+6.2f}° (err={pitch-pitch_setpoint:+5.2f}°)  "
                    f"V=[{voltage[0]:.3f},{voltage[1]:.3f},{voltage[2]:.3f},{voltage[3]:.3f}]  "
                    f"cam={'follow' if auto_follow_applied else 'balance':7s}",
                    end="\r",
                )

            # --- rate-limited fgen update ---
            if pending_fgen_update and (now - last_fgen_update) >= fgen_update_interval:
                setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, voltage, output_states)
                last_fgen_update    = now
                pending_fgen_update = False

            if win32api.GetKeyState(KEY_ESC) < 0:
                print("\nESC pressed – stopping.")
                stop_event.set()
                stop_event_imu.set()
                break

            time.sleep(LOG_INTERVAL)

    finally:
        setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, voltage, ["OFF"] * 4)


def save_results(rows):
    if not rows:
        print("No data recorded.")
        return

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    ts = _timestamp()

    # --- CSV ---
    csv_path = os.path.join(OUTPUT_DIR, f"balance_track_{ts}.csv")
    fieldnames = [
        "timestamp", "roll", "pitch", "imu_status",
        "tracking_active", "target_selected", "diff_x", "diff_y", "camera_follow",
        "v_front", "v_back", "v_right", "v_left",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nCSV saved  → {csv_path}")

    # --- settled averages ---
    t_end   = float(rows[-1]["timestamp"])
    settled = [r for r in rows if float(r["timestamp"]) >= t_end - SETTLE_WINDOW]
    if settled:
        avg = {k: sum(float(r[k]) for r in settled) / len(settled)
               for k in ("v_front", "v_back", "v_right", "v_left")}
        print("\n--- Settled balance voltages (last 5 s average) ---")
        for k, v in avg.items():
            print(f"  {k}: {v:.4f} V")
        avg_path = os.path.join(OUTPUT_DIR, f"balance_track_avg_{ts}.txt")
        with open(avg_path, "w") as f:
            f.write("# Settled balance voltages (last 5 s average)\n")
            for k, v in avg.items():
                f.write(f"{k} = {v:.4f}\n")
        print(f"Averages saved → {avg_path}")

    # --- plot ---
    times   = [float(r["timestamp"]) - float(rows[0]["timestamp"]) for r in rows]
    v_front = [float(r["v_front"]) for r in rows]
    v_back  = [float(r["v_back"])  for r in rows]
    v_right = [float(r["v_right"]) for r in rows]
    v_left  = [float(r["v_left"])  for r in rows]
    rolls   = [float(r["roll"])    for r in rows]
    pitches = [float(r["pitch"])   for r in rows]
    diff_x  = [float(r["diff_x"])  for r in rows]
    diff_y  = [float(r["diff_y"])  for r in rows]

    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)

    axes[0].plot(times, v_front, label="front")
    axes[0].plot(times, v_back,  label="back")
    axes[0].plot(times, v_right, label="right")
    axes[0].plot(times, v_left,  label="left")
    axes[0].axhline(BASE_VOLTAGE, color="gray", linestyle="--", linewidth=0.8, label="base")
    axes[0].set_ylabel("Amplitude (Vpp)")
    axes[0].set_title("Balance + tracking voltages over time")
    axes[0].legend(loc="upper right")
    axes[0].grid(True)

    axes[1].plot(times, rolls,   label="roll",  color="tab:blue")
    axes[1].plot(times, pitches, label="pitch", color="tab:red")
    axes[1].axhline(0, color="gray", linestyle="--", linewidth=0.8)
    axes[1].set_ylabel("Angle (deg)")
    axes[1].set_title("IMU roll & pitch")
    axes[1].legend(loc="upper right")
    axes[1].grid(True)

    axes[2].plot(times, diff_x, label="diff_x", color="tab:green")
    axes[2].plot(times, diff_y, label="diff_y", color="tab:orange")
    axes[2].axhline(0, color="gray", linestyle="--", linewidth=0.8)
    axes[2].set_ylabel("Tracking error (px)")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_title("Camera tracking error")
    axes[2].legend(loc="upper right")
    axes[2].grid(True)

    fig.tight_layout()
    plot_path = os.path.join(OUTPUT_DIR, f"balance_track_plot_{ts}.png")
    fig.savefig(plot_path, dpi=150)
    print(f"Plot saved  → {plot_path}")
    plt.show()


if __name__ == "__main__":
    # --- IMU thread ---
    imu_t = threading.Thread(target=imu_thread, daemon=True)
    imu_t.start()
    print("IMU thread started. Waiting 2 s for first readings...")
    time.sleep(2)

    # --- function generators ---
    fgen_1 = FuncGen(ADDRESS_1)
    fgen_2 = FuncGen(ADDRESS_2)

    rows = []

    try:
        fgen_1.ch1.set_function("SQU")
        fgen_1.ch2.set_function("SQU")
        fgen_2.ch1.set_function("SQU")
        fgen_2.ch2.set_function("SQU")
        setFreqVoltPID(fgen_1, fgen_2, FREQUENCY,
                       [BASE_VOLTAGE] * 4, ["OFF"] * 4)

        # Run balance loop in a daemon thread so the main thread stays free
        # to pump the Windows/OpenCV message queue for the camera windows.
        balance_t = threading.Thread(
            target=balance_loop, args=(fgen_1, fgen_2, rows), daemon=True
        )
        balance_t.start()

        if ENABLE_CAMERA:
            cam1_t = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_1, shared_data_camera1, "Camera 1", OUTPUT_DIR),
                daemon=True,
            )
            cam2_t = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_2, shared_data_camera2, "Camera 2", OUTPUT_DIR),
                daemon=True,
            )
            cam1_t.start()
            cam2_t.start()
            print(f"Camera threads started (indices {CAMERA_INDEX_1} and {CAMERA_INDEX_2}).")
            # Main thread pumps the message queue while waiting
            while not stop_event.is_set() and not stop_event_imu.is_set():
                time.sleep(0.05)
        else:
            print("Camera disabled – running IMU-only balance mode.")
            while not stop_event_imu.is_set() and not stop_event.is_set():
                time.sleep(0.05)

    finally:
        stop_event.set()
        stop_event_imu.set()
        balance_t.join(timeout=3)
        imu_t.join(timeout=2)
        fgen_1.close()
        fgen_2.close()

    save_results(rows)
