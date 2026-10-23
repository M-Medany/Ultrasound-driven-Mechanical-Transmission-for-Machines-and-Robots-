import serial
import time
import math
import threading

SERIAL_PORT = 'COM4'
BAUD_RATE = 115200
RECONNECT_DELAY  = 3.0   # seconds to wait before reconnection attempt
NO_DATA_TIMEOUT  = 5.0   # seconds of silence before closing and reopening the port

# last_update and status are now populated so the main loop staleness check works.
shared_data_imu = {
    "roll": 0.0,
    "pitch": 0.0,
    "last_update": 0.0,   # epoch time of last successful parse
    "status": "Starting",
}
data_lock_imu = threading.Lock()
stop_event_imu = threading.Event()


def safe_print(message):
    try:
        print(message)
    except OSError:
        pass


def calculate_acc_roll_pitch(ax, ay, az):
    acc_roll  = math.atan2(ay, ax) * 180 / math.pi
    acc_pitch = math.atan2(-az, math.sqrt(ay**2 + ax**2)) * 180 / math.pi
    return acc_roll, acc_pitch


def parse_arduino_line(line):
    """Return (ax, ay, az) from an 'Acceleration X: ...' line, or None."""
    if not line.startswith("Acceleration X:"):
        return None
    try:
        # Example: Acceleration X: -0.01, Y: 0.02, Z: 9.81 m/s^2
        parts = line.replace("Acceleration X:", "").replace("m/s^2", "").strip().split(",")
        ax = float(parts[0])
        ay = float(parts[1].replace("Y:", ""))
        az = float(parts[2].replace("Z:", ""))
        return ax, ay, az
    except Exception:
        return None


def imu_thread():
    """
    Continuously read IMU data.  Auto-reconnects if the serial port drops so
    a USB glitch or Arduino reset does not permanently kill the thread.
    """
    while not stop_event_imu.is_set():
        ser = None
        try:
            with data_lock_imu:
                shared_data_imu["status"] = f"Connecting to {SERIAL_PORT}..."
            safe_print(f"IMU: connecting to {SERIAL_PORT}...")

            ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
            time.sleep(2)   # let Arduino finish its reset
            safe_print("IMU: connected, reading data.")

            with data_lock_imu:
                shared_data_imu["status"] = "OK"

            last_print_time  = 0.0
            last_data_time   = time.time()   # track when we last got a valid line

            while not stop_event_imu.is_set():
                try:
                    line = ser.readline().decode('utf-8', errors='ignore').strip()
                except serial.SerialException:
                    raise   # bubble up to the reconnect handler

                acc = parse_arduino_line(line)
                if acc:
                    ax, ay, az = acc
                    roll, pitch = calculate_acc_roll_pitch(ax, ay, az)
                    roll -= 0.7
                    if roll <= 0:
                        roll = -180 - roll
                    elif roll > 0:
                        roll = 180 - roll

                    now = time.time()
                    last_data_time = now
                    with data_lock_imu:
                        shared_data_imu["roll"]        = roll
                        shared_data_imu["pitch"]       = pitch
                        shared_data_imu["last_update"] = now
                        shared_data_imu["status"]      = "OK"

                    if now - last_print_time >= 0.5:
                        safe_print(f"IMU  roll={roll:.2f}  pitch={pitch:.2f}")
                        last_print_time = now
                else:
                    # readline() returned empty or unrecognised line.
                    # If this keeps happening the Arduino has likely frozen
                    # (common when HIFUs cause EMI). Force a reconnect.
                    silent_for = time.time() - last_data_time
                    if silent_for > NO_DATA_TIMEOUT:
                        msg = f"No IMU data for {silent_for:.1f}s — reconnecting"
                        safe_print(f"IMU: {msg}")
                        with data_lock_imu:
                            shared_data_imu["status"] = msg
                        break   # exit inner loop → triggers close/reopen

        except serial.SerialException as e:
            msg = f"Serial error: {e}"
            safe_print(f"IMU {msg} — reconnecting in {RECONNECT_DELAY:.0f}s...")
            with data_lock_imu:
                shared_data_imu["status"] = msg

        except Exception as e:
            msg = f"Unexpected error: {e}"
            safe_print(f"IMU {msg} — reconnecting in {RECONNECT_DELAY:.0f}s...")
            with data_lock_imu:
                shared_data_imu["status"] = msg

        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass

        # Wait before retrying, but wake immediately if stop is requested.
        stop_event_imu.wait(RECONNECT_DELAY)

    safe_print("IMU thread stopped.")


if __name__ == "__main__":
    imu_thread()
