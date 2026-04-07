import serial
import time
import math
import threading

SERIAL_PORT = 'COM4'
BAUD_RATE = 115200

shared_data_imu = {"roll": 0.0, "pitch": 0.0}
data_lock_imu = threading.Lock()
stop_event_imu = threading.Event()


def safe_print(message):
    try:
        print(message)
    except OSError:
        pass

def calculate_acc_roll_pitch(ax, ay, az):
    """
    Calculate roll and pitch using accelerometer data.
    """
    acc_roll = math.atan2(ay, ax) * 180 / math.pi
    acc_pitch = math.atan2(-az, math.sqrt(ay**2 + ax**2)) * 180 / math.pi
    return acc_roll, acc_pitch

def parse_arduino_line(line):
    """
    Parse a line from the Arduino serial output and extract values.
    Returns a tuple (ax, ay, az) or None if not an acceleration line.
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
    return None

def imu_thread():
    """
    Thread function to continuously read IMU data and update shared_data.
    """
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        time.sleep(2)
        safe_print("IMU thread started. Reading data...")

        ax = ay = az = 0.0
        last_print_time = 0.0

        while not stop_event_imu.is_set():
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            acc = parse_arduino_line(line)
            if acc:
                ax, ay, az = acc
                roll, pitch = calculate_acc_roll_pitch(ax, ay, az)
                roll -= 0.7
                if roll <= 0:
                    roll = -180 - roll
                elif roll > 0:
                    roll = 180 - roll
                with data_lock_imu:
                    shared_data_imu["roll"] = roll
                    shared_data_imu["pitch"] = pitch
            
            if time.time() - last_print_time >= 0.5:
                safe_print(f"Roll: {shared_data_imu['roll']:.2f}, Pitch: {shared_data_imu['pitch']:.2f}")
                last_print_time = time.time()
                
                
            

    except serial.SerialException as e:
        safe_print(f"Serial error: {e}")
    finally:
        if 'ser' in locals():
            ser.close()
        safe_print("IMU thread stopped.")

if __name__ == "__main__":
    
    imu_thread()
