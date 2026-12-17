"""
Linear amplitude balance + tracking.

Amplitude is computed fresh every frame as a direct linear function of
current IMU roll/pitch error and camera tracking error — no PID, no
integrator, no derivative.  The idea mirrors HIFU beam steering: each
actuator's amplitude is set proportionally to how much "lift" it needs
to provide at this instant.

Voltage model (per actuator i):
    V[i] = BASE
          + ROLL_GAIN  * roll_err  * ROLL_WEIGHT[i]
          + PITCH_GAIN * pitch_err * PITCH_WEIGHT[i]
          + X_GAIN     * x_err     * X_WEIGHT[i]
          + Y_GAIN     * y_err     * Y_WEIGHT[i]
    V[i] = clamp(V[i], MIN_VOLTAGE, MAX_VOLTAGE)

Actuator order throughout: [front, back, right, left]
Weight sign conventions (same as pitch_roll_stability / main.py):
    ROLL_WEIGHT  [-1, -1, +1, +1]  roll>0 → right low → raise right, lower left
    PITCH_WEIGHT [-1, +1, +1, -1]  pitch>0 → back low → raise back, lower front
    X_WEIGHT     [+1, +1, -1, -1]  camera x>0 → target right → shift right
    Y_WEIGHT     [-1, +1, +1, -1]  camera y>0 → target below → shift forward

Controls:
    Space  - toggle outputs ON / OFF
    C      - calibrate: sample current IMU angles as the balance setpoint
    ESC    - stop and save results
    (in camera window) B = draw bounding box, click = set desired point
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
BASE_VOLTAGE = 1.075   # midpoint of safe band → equal up/down correction authority
MAX_VOLTAGE  = 1.2
MIN_VOLTAGE  = 0.95

# ---------------------------------------------------------------------------
# Linear gain parameters  (V per degree, V per pixel)
# Tune these to adjust how aggressively each error source drives the actuators.
# At 10° roll error with ROLL_GAIN=0.005 → ±0.05 V correction (40% of range).
# ---------------------------------------------------------------------------
ROLL_GAIN  = float(os.getenv("ROLL_GAIN",  "0.005"))
PITCH_GAIN = float(os.getenv("PITCH_GAIN", "0.005"))
X_GAIN     = float(os.getenv("X_GAIN",     "0.002"))
Y_GAIN     = float(os.getenv("Y_GAIN",     "0.002"))

# Dead-bands: errors smaller than these are ignored
IMU_DEADBAND      = 2.0   # degrees
CAMERA_X_DEADBAND = 8.0   # pixels
CAMERA_Y_DEADBAND = 8.0   # pixels

# Smoothing for camera error (exponential moving average)
SMOOTHING_ALPHA = 0.35

# ---------------------------------------------------------------------------
# Per-actuator weight vectors  [front, back, right, left]
# ---------------------------------------------------------------------------
ROLL_WEIGHT  = [-1, -1, +1, +1]
PITCH_WEIGHT = [-1, +1, +1, -1]
X_WEIGHT     = [+1, +1, -1, -1]
Y_WEIGHT     = [-1, +1, +1, -1]

# ---------------------------------------------------------------------------
# Camera
# ---------------------------------------------------------------------------
ENABLE_CAMERA  = os.getenv("ENABLE_CAMERA", "1").strip().lower() not in {"0", "false", "no"}
CAMERA_INDEX_1 = int(os.getenv("CAMERA_INDEX_1", "0"))
CAMERA_INDEX_2 = int(os.getenv("CAMERA_INDEX_2", "1"))

# ---------------------------------------------------------------------------
# Recording
# ---------------------------------------------------------------------------
OUTPUT_DIR    = "balance_results"
LOG_INTERVAL  = 0.05     # seconds between loop iterations
SETTLE_WINDOW = 5.0      # seconds of data for final average

# ---------------------------------------------------------------------------
# Key codes
# ---------------------------------------------------------------------------
KEY_SPACE = 0x20
KEY_ESC   = 0x1B
KEY_CALIB = ord('C')

# ---------------------------------------------------------------------------
# Calibration
# ---------------------------------------------------------------------------
CALIB_DURATION = 3.0    # seconds to sample IMU when C is pressed

# ---------------------------------------------------------------------------
# Shared camera data
# ---------------------------------------------------------------------------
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


def compute_voltages(roll_err, pitch_err, x_err, y_err):
    """
    Pure linear mapping from current errors to actuator voltages.
    Returns a list of 4 floats clamped to [MIN_VOLTAGE, MAX_VOLTAGE].
    """
    voltages = []
    for i in range(4):
        v = (BASE_VOLTAGE
             + ROLL_GAIN  * roll_err  * ROLL_WEIGHT[i]
             + PITCH_GAIN * pitch_err * PITCH_WEIGHT[i]
             + X_GAIN     * x_err     * X_WEIGHT[i]
             + Y_GAIN     * y_err     * Y_WEIGHT[i])
        voltages.append(max(min(v, MAX_VOLTAGE), MIN_VOLTAGE))
    return voltages


def _sample_imu(duration):
    """Sample IMU for `duration` seconds and return (mean_roll, mean_pitch)."""
    samples_roll, samples_pitch = [], []
    t_end = time.time() + duration
    while time.time() < t_end:
        with data_lock_imu:
            samples_roll.append(shared_data_imu["roll"])
            samples_pitch.append(shared_data_imu["pitch"])
        time.sleep(0.05)
    if not samples_roll:
        return 0.0, 0.0
    return sum(samples_roll) / len(samples_roll), sum(samples_pitch) / len(samples_pitch)


def _apply_deadband(value, band):
    """Return the error outside the dead-band, zero inside."""
    if value > band:
        return value - band
    if value < -band:
        return value + band
    return 0.0


def balance_loop(fgen_1, fgen_2, rows):
    """
    Runs in a daemon thread so the main thread stays free to pump the
    Windows/OpenCV message queue for the camera windows.
    """
    voltage       = [BASE_VOLTAGE] * 4
    output_states = ["OFF", "OFF", "OFF", "OFF"]
    outputs_on    = False

    roll_setpoint  = 0.0
    pitch_setpoint = 0.0

    space_was_down = False
    calib_was_down = False
    smoothed_x     = 0.0
    smoothed_y     = 0.0

    fgen_update_interval = 0.05
    last_fgen_update     = 0.0
    pending_fgen_update  = False

    print("\nSpace = toggle ON/OFF    C = calibrate setpoint    ESC = stop & save")
    print(f"Gains  roll={ROLL_GAIN} V/°  pitch={PITCH_GAIN} V/°  "
          f"cam_x={X_GAIN} V/px  cam_y={Y_GAIN} V/px")
    print(f"Base voltage: {BASE_VOLTAGE:.3f} V  (range {MIN_VOLTAGE:.2f}–{MAX_VOLTAGE:.2f} V)")
    print("Tip: put the drone in its natural resting position and press C first.\n")
    if ENABLE_CAMERA:
        print("Camera: press B in camera window to pick target, then click desired point\n")

    try:
        while not stop_event_imu.is_set() and not stop_event.is_set():
            now = time.time()

            # --- toggle outputs ---
            space_down = win32api.GetKeyState(KEY_SPACE) < 0
            if space_down and not space_was_down:
                outputs_on    = not outputs_on
                output_states = ["ON"] * 4 if outputs_on else ["OFF"] * 4
                if not outputs_on:
                    voltage = [BASE_VOLTAGE] * 4
                pending_fgen_update = True
                print(f"\nOutputs {'ON' if outputs_on else 'OFF'}")
            space_was_down = space_down

            # --- C key: calibrate setpoint ---
            calib_down = win32api.GetKeyState(KEY_CALIB) < 0
            if calib_down and not calib_was_down:
                print(f"\nCalibrating – sampling IMU for {CALIB_DURATION:.0f} s, hold drone steady...")
                roll_setpoint, pitch_setpoint = _sample_imu(CALIB_DURATION)
                print(f"Setpoint → roll={roll_setpoint:+.2f}°  pitch={pitch_setpoint:+.2f}°")
            calib_was_down = calib_down

            # --- read IMU ---
            with data_lock_imu:
                roll       = shared_data_imu["roll"]
                pitch      = shared_data_imu["pitch"]
                imu_status = shared_data_imu.get("status", "?")

            # --- read camera ---
            tracking_active = False
            target_selected = False
            raw_x = 0.0
            raw_y = 0.0

            if ENABLE_CAMERA:
                with data_lock:
                    c1 = shared_data_camera1["target_selected"]
                    c2 = shared_data_camera2["target_selected"]
                    if c1:
                        raw_x           = shared_data_camera1["diff_x"]
                        raw_y           = shared_data_camera1["diff_y"]
                        tracking_active = shared_data_camera1["tracking_active"]
                        target_selected = True
                    elif c2:
                        raw_x           = shared_data_camera2["diff_x"]
                        raw_y           = shared_data_camera2["diff_y"]
                        tracking_active = shared_data_camera2["tracking_active"]
                        target_selected = True

            smoothed_x = SMOOTHING_ALPHA * raw_x + (1 - SMOOTHING_ALPHA) * smoothed_x
            smoothed_y = SMOOTHING_ALPHA * raw_y + (1 - SMOOTHING_ALPHA) * smoothed_y

            if outputs_on:
                # Errors from setpoint (dead-banded)
                roll_err  = _apply_deadband(roll  - roll_setpoint,  IMU_DEADBAND)
                pitch_err = _apply_deadband(pitch - pitch_setpoint, IMU_DEADBAND)

                # Camera error only when actively tracking
                x_err = 0.0
                y_err = 0.0
                if tracking_active and target_selected:
                    x_err = _apply_deadband(smoothed_x, CAMERA_X_DEADBAND)
                    y_err = _apply_deadband(smoothed_y, CAMERA_Y_DEADBAND)

                voltage = compute_voltages(roll_err, pitch_err, x_err, y_err)
                pending_fgen_update = True

                rows.append({
                    "timestamp":       f"{now:.3f}",
                    "roll":            f"{roll:.3f}",
                    "pitch":           f"{pitch:.3f}",
                    "roll_err":        f"{roll_err:.3f}",
                    "pitch_err":       f"{pitch_err:.3f}",
                    "imu_status":      imu_status,
                    "tracking_active": int(tracking_active),
                    "target_selected": int(target_selected),
                    "diff_x":          f"{raw_x:.1f}",
                    "diff_y":          f"{raw_y:.1f}",
                    "x_err":           f"{x_err:.1f}",
                    "y_err":           f"{y_err:.1f}",
                    "v_front":         f"{voltage[0]:.4f}",
                    "v_back":          f"{voltage[1]:.4f}",
                    "v_right":         f"{voltage[2]:.4f}",
                    "v_left":          f"{voltage[3]:.4f}",
                })

                print(
                    f"roll_err={roll_err:+5.1f}°  pitch_err={pitch_err:+5.1f}°  "
                    f"x_err={x_err:+5.0f}px  y_err={y_err:+5.0f}px  "
                    f"V=[{voltage[0]:.3f},{voltage[1]:.3f},{voltage[2]:.3f},{voltage[3]:.3f}]",
                    end="\r",
                )

            # --- rate-limited fgen write ---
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
        setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, [BASE_VOLTAGE] * 4, ["OFF"] * 4)


def save_results(rows):
    if not rows:
        print("No data recorded.")
        return

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    ts = _timestamp()

    # --- CSV ---
    csv_path = os.path.join(OUTPUT_DIR, f"linear_{ts}.csv")
    fieldnames = [
        "timestamp", "roll", "pitch", "roll_err", "pitch_err", "imu_status",
        "tracking_active", "target_selected", "diff_x", "diff_y", "x_err", "y_err",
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
               for k in ("v_front", "v_back", "v_right", "v_left", "roll_err", "pitch_err")}
        print("\n--- Last 5 s averages ---")
        for k, v in avg.items():
            unit = "°" if "err" in k else "V"
            print(f"  {k}: {v:.4f}{unit}")

    # --- plot ---
    times     = [float(r["timestamp"]) - float(rows[0]["timestamp"]) for r in rows]
    v_front   = [float(r["v_front"])   for r in rows]
    v_back    = [float(r["v_back"])    for r in rows]
    v_right   = [float(r["v_right"])   for r in rows]
    v_left    = [float(r["v_left"])    for r in rows]
    roll_err  = [float(r["roll_err"])  for r in rows]
    pitch_err = [float(r["pitch_err"]) for r in rows]
    x_err     = [float(r["x_err"])     for r in rows]
    y_err     = [float(r["y_err"])     for r in rows]

    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)

    axes[0].plot(times, v_front, label="front")
    axes[0].plot(times, v_back,  label="back")
    axes[0].plot(times, v_right, label="right")
    axes[0].plot(times, v_left,  label="left")
    axes[0].axhline(BASE_VOLTAGE, color="gray", linestyle="--", linewidth=0.8, label="base")
    axes[0].axhline(MIN_VOLTAGE,  color="red",  linestyle=":",  linewidth=0.8, label="min")
    axes[0].axhline(MAX_VOLTAGE,  color="red",  linestyle=":",  linewidth=0.8, label="max")
    axes[0].set_ylabel("Amplitude (Vpp)")
    axes[0].set_title("Linear balance – actuator amplitudes")
    axes[0].legend(loc="upper right")
    axes[0].grid(True)

    axes[1].plot(times, roll_err,  label="roll error",  color="tab:blue")
    axes[1].plot(times, pitch_err, label="pitch error", color="tab:red")
    axes[1].axhline(0, color="gray", linestyle="--", linewidth=0.8)
    axes[1].set_ylabel("Angle error (°)")
    axes[1].set_title("IMU error from setpoint")
    axes[1].legend(loc="upper right")
    axes[1].grid(True)

    axes[2].plot(times, x_err, label="x error", color="tab:green")
    axes[2].plot(times, y_err, label="y error", color="tab:orange")
    axes[2].axhline(0, color="gray", linestyle="--", linewidth=0.8)
    axes[2].set_ylabel("Camera error (px)")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_title("Camera tracking error")
    axes[2].legend(loc="upper right")
    axes[2].grid(True)

    fig.tight_layout()
    plot_path = os.path.join(OUTPUT_DIR, f"linear_plot_{ts}.png")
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

        # Balance runs in a daemon thread; main thread stays free for OpenCV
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
            while not stop_event.is_set() and not stop_event_imu.is_set():
                time.sleep(0.05)
        else:
            print("Camera disabled – IMU-only linear balance mode.")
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
