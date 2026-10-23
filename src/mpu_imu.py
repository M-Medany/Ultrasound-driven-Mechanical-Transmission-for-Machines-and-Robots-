import serial
import time
import math
import threading
import os
import matplotlib.pyplot as plt
from collections import deque

SERIAL_PORT = 'COM4'
BAUD_RATE = 115200
SERIAL_TIMEOUT = 0.5
RECONNECT_DELAY  = 0.5   # seconds to wait before retrying connection
NO_DATA_TIMEOUT  = 3.0   # seconds of silence → close and reopen port to reset Arduino
RAW_DEBUG = os.getenv("IMU_RAW_DEBUG", "0").strip().lower() in {"1", "true", "yes"}
ROLL_OFFSET = 1.38
PITCH_OFFSET = -3.78

# For filtering
ROLL_HISTORY = deque(maxlen=10)
PITCH_HISTORY = deque(maxlen=10)

shared_data_imu = {
    "roll": 0.0,
    "pitch": 0.0,
    "last_update": 0.0,
    "status": "No IMU data yet",
}
data_lock_imu = threading.Lock()
stop_event_imu = threading.Event()


def safe_print(message):
    try:
        print(message)
    except OSError:
        pass


def set_imu_status(status):
    with data_lock_imu:
        shared_data_imu["status"] = status

def calculate_acc_roll_pitch(ax, ay, az):
    """
    Calculate roll and pitch using accelerometer data.
    """
    acc_roll = math.atan2(ay, az) * 180 / math.pi
    acc_pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2)) * 180 / math.pi
    return acc_roll, acc_pitch

def parse_arduino_line(line):
    """
    Parse a line from the Arduino serial output and extract values.
    Returns a tuple (ax, ay, az) or None if not a recognized IMU line.
    """
    if line.startswith("Acceleration X:"):
        try:
            # Example: Acceleration X: -0.01, Y: 0.02, Z: 9.81 m/s^2
            parts = line.replace("Acceleration X:", "").replace("m/s^2", "").strip().split(",")
            ax = float(parts[0])
            ay = float(parts[1].replace("Y:", ""))
            az = float(parts[2].replace("Z:", ""))
            return ax, ay, az
        except Exception:
            return None

    try:
        parts = [float(value.strip()) for value in line.split(",")]
        if len(parts) >= 3:
            return parts[0], parts[1], parts[2]
    except Exception:
        return None

    return None

def imu_thread():
    """
    Thread function to continuously read IMU data and update shared_data.
    """
    while not stop_event_imu.is_set():
        ser = None
        try:
            set_imu_status(f"Connecting to IMU on {SERIAL_PORT}")
            ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=SERIAL_TIMEOUT)
            time.sleep(1.0)   # Arduino needs ~1s to finish booting after DTR reset
            ser.reset_input_buffer()
            set_imu_status("Waiting for IMU samples")
            safe_print(f"IMU connected on {SERIAL_PORT}. Reading data...")

            last_print_time = 0.0
            last_valid_sample_time = time.time()
            last_invalid_line_time = 0.0
            last_waiting_print_time = 0.0
            startup_debug_lines = 0
            valid_samples = 0
            invalid_lines = 0

            while not stop_event_imu.is_set():
                raw_line = ser.readline()
                now = time.time()

                if not raw_line:
                    silent_for = now - last_valid_sample_time
                    if silent_for > 1.0:
                        set_imu_status(f"Waiting for IMU samples for {silent_for:.1f}s")
                        if (now - last_waiting_print_time) >= 2.0:
                            safe_print(
                                f"IMU waiting on {SERIAL_PORT}: no serial line for {silent_for:.1f}s"
                            )
                            last_waiting_print_time = now
                    if silent_for > NO_DATA_TIMEOUT:
                        safe_print(
                            f"IMU: {silent_for:.1f}s of silence — closing port to reset Arduino"
                        )
                        break   # exits inner loop → finally closes ser → outer loop reconnects
                    continue

                line = raw_line.decode('utf-8', errors='ignore').strip()
                if RAW_DEBUG and line and startup_debug_lines < 20:
                    safe_print(f"IMU raw line: {line}")
                    startup_debug_lines += 1

                acc = parse_arduino_line(line)
                if acc:
                    valid_samples += 1
                    ax, ay, az = acc
                    roll, pitch = calculate_acc_roll_pitch(ax, ay, az)
                    roll += ROLL_OFFSET
                    pitch += PITCH_OFFSET
                    ROLL_HISTORY.append(roll)
                    PITCH_HISTORY.append(pitch)
                    filtered_roll = sum(ROLL_HISTORY) / len(ROLL_HISTORY)
                    filtered_pitch = sum(PITCH_HISTORY) / len(PITCH_HISTORY)
                    with data_lock_imu:
                        shared_data_imu["roll"] = filtered_roll
                        shared_data_imu["pitch"] = filtered_pitch
                        shared_data_imu["last_update"] = time.time()
                        shared_data_imu["status"] = "OK"
                    last_valid_sample_time = time.time()

                    if time.time() - last_print_time >= 0.5:
                        safe_print(f"Roll: {filtered_roll:.2f}, Pitch: {filtered_pitch:.2f}")
                        last_print_time = time.time()
                else:
                    invalid_lines += 1
                    if line and (now - last_invalid_line_time) >= 2.0:
                        safe_print(f"Skipping unrecognized IMU line: {line}")
                        last_invalid_line_time = now
                    if (now - last_valid_sample_time) >= 2.0:
                        set_imu_status(
                            f"No valid IMU samples for {now - last_valid_sample_time:.1f}s "
                            f"(valid={valid_samples}, invalid={invalid_lines})"
                        )
        except serial.SerialException as e:
            set_imu_status(f"Serial error: {e}")
            safe_print(f"IMU serial error: {e}")
        except OSError as e:
            set_imu_status(f"IMU OS error: {e}")
            safe_print(f"IMU OS error: {e}")
        except Exception as e:
            set_imu_status(f"IMU thread exception: {type(e).__name__}: {e}")
            safe_print(f"IMU thread exception: {type(e).__name__}: {e}")
        finally:
            if ser is not None and ser.is_open:
                ser.close()

        if not stop_event_imu.is_set():
            safe_print(f"Retrying IMU connection in {RECONNECT_DELAY:.1f}s...")
            time.sleep(RECONNECT_DELAY)

    set_imu_status("IMU stopped")
    safe_print("IMU thread stopped.")


def collect_imu_data(duration_seconds=15):
    """
    Collect roll and pitch samples for a fixed duration and return them.
    """
    timestamps = []
    roll_samples = []
    pitch_samples = []

    ser = None
    start_time = None
    last_print_time = 0.0

    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        time.sleep(2)
        start_time = time.time()
        safe_print(f"Collecting IMU data for {duration_seconds} seconds...")

        while time.time() - start_time < duration_seconds:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            acc = parse_arduino_line(line)
            if not acc:
                continue

            ax, ay, az = acc
            roll, pitch = calculate_acc_roll_pitch(ax, ay, az)
            roll += ROLL_OFFSET
            pitch += PITCH_OFFSET

            elapsed = time.time() - start_time
            timestamps.append(elapsed)
            roll_samples.append(roll)
            pitch_samples.append(pitch)

            if time.time() - last_print_time >= 0.5:
                safe_print(f"Roll: {roll:.2f}, Pitch: {pitch:.2f}")
                last_print_time = time.time()

    except serial.SerialException as e:
        safe_print(f"Serial error: {e}")
    finally:
        if ser is not None and ser.is_open:
            ser.close()

    return timestamps, roll_samples, pitch_samples


def save_imu_plot(timestamps, roll_samples, pitch_samples, save_path="imu_plot.png"):
    """
    Save a roll/pitch plot to disk.
    """
    if not timestamps:
        safe_print("No IMU samples were collected, so no plot was created.")
        return False

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.plot(timestamps, roll_samples, label="Roll (deg)", color="tab:blue")
    ax.plot(timestamps, pitch_samples, label="Pitch (deg)", color="tab:red")
    ax.set_title("IMU Roll and Pitch Over Time")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle (deg)")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(save_path)
    plt.close(fig)
    safe_print(f"IMU plot saved to {save_path}")
    return True


def live_plot_imu(window_seconds=20, save_path="imu_live_plot.png"):
    """
    Plot roll and pitch in real time until the plot window is closed or Ctrl+C is pressed.
    """
    timestamps = []
    roll_samples = []
    pitch_samples = []

    time_window = deque()
    roll_window = deque()
    pitch_window = deque()

    ser = None
    start_time = None
    last_print_time = 0.0

    plt.ion()
    fig, ax = plt.subplots(figsize=(10, 5))
    roll_line, = ax.plot([], [], label="Roll (deg)", color="tab:blue")
    pitch_line, = ax.plot([], [], label="Pitch (deg)", color="tab:red")
    ax.set_title("Live IMU Roll and Pitch")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle (deg)")
    ax.grid(True)
    ax.legend()

    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        time.sleep(2)
        start_time = time.time()
        safe_print("Starting live IMU plot. Close the plot window or press Ctrl+C to stop.")

        while plt.fignum_exists(fig.number):
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            acc = parse_arduino_line(line)
            if not acc:
                plt.pause(0.01)
                continue

            ax_val, ay_val, az_val = acc
            roll, pitch = calculate_acc_roll_pitch(ax_val, ay_val, az_val)
            roll += 1.38
            pitch -= 3.78

            if roll <= 0:
                roll = -180 - roll
            else:
                roll = 180 - roll

            elapsed = time.time() - start_time
            timestamps.append(elapsed)
            roll_samples.append(roll)
            pitch_samples.append(pitch)

            time_window.append(elapsed)
            roll_window.append(roll)
            pitch_window.append(pitch)

            while time_window and elapsed - time_window[0] > window_seconds:
                time_window.popleft()
                roll_window.popleft()
                pitch_window.popleft()

            roll_line.set_data(list(time_window), list(roll_window))
            pitch_line.set_data(list(time_window), list(pitch_window))

            if time_window:
                ax.set_xlim(time_window[0], max(time_window[-1], time_window[0] + 1))
                combined = list(roll_window) + list(pitch_window)
                y_min = min(combined) - 5
                y_max = max(combined) + 5
                if y_min == y_max:
                    y_max = y_min + 1
                ax.set_ylim(y_min, y_max)

            if time.time() - last_print_time >= 0.5:
                safe_print(f"Roll: {roll:.2f}, Pitch: {pitch:.2f}")
                last_print_time = time.time()

            fig.canvas.draw_idle()
            plt.pause(0.01)

    except KeyboardInterrupt:
        safe_print("Live IMU plot interrupted by user.")
    except serial.SerialException as e:
        safe_print(f"Serial error: {e}")
    finally:
        if ser is not None and ser.is_open:
            ser.close()
        if timestamps:
            save_imu_plot(timestamps, roll_samples, pitch_samples, save_path=save_path)
        plt.close(fig)

if __name__ == "__main__":
    live_plot_imu()
