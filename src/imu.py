import serial
import time
import math
import threading  # Add threading for multithreading support
import matplotlib.pyplot as plt

SERIAL_PORT = 'COM3'  # Adjust for your system
BAUD_RATE = 115200
ALPHA = 0.98  # Complementary filter coefficient

# Shared data and lock for multithreading
shared_data_imu = {"roll": 0.0, "pitch": 0.0}
data_lock_imu = threading.Lock()
stop_event_imu = threading.Event()

timer = time.time()

def calculate_acc_roll_pitch(ax, ay, az, gx=None, gy=None, dt=None, prev_roll=0.0, prev_pitch=0.0):
    """
    Calculate roll and pitch using accelerometer data, and optionally integrate gyroscopic data
    with a complementary filter.
    """
    # Calculate accelerometer-based roll and pitch
    acc_roll = math.atan2(ay, az) * 180 / math.pi
    acc_pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2)) * 180 / math.pi

    # # If gyroscopic data and dt are provided, apply complementary filter
    # if gx is not None and gy is not None and dt is not None:
    #     # Integrate gyroscopic data
    #     gyro_roll = prev_roll + gx * dt
    #     gyro_pitch = prev_pitch + gy * dt

    #     # Apply complementary filter
    #     roll = ALPHA * gyro_roll + (1 - ALPHA) * acc_roll
    #     pitch = ALPHA * gyro_pitch + (1 - ALPHA) * acc_pitch

    #     return roll, pitch

    # If no gyroscopic data, return accelerometer-based roll and pitch
    return acc_roll, acc_pitch

def imu_thread():
    """
    Thread function to continuously read IMU data and update shared_data.
    """
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        time.sleep(2)
        print("IMU thread started. Reading data...")

        roll = 0.0
        pitch = 0.0
        prev_time = time.time()

        while not stop_event_imu.is_set():
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                try:
                    data = list(map(float, line.split(',')))
                    if len(data) < 6:
                        print(f"Skipping malformed line: {line}")
                        continue

                    ax, ay, az = data[0:3]
                    gx, gy, gz = data[3:6]

                    current_time = time.time()
                    dt = current_time - prev_time
                    prev_time = current_time

                    # Calculate roll and pitch using complementary filter
                    roll, pitch = calculate_acc_roll_pitch(ax, ay, az, gx, gy, dt, roll, pitch)

                    # Update shared data
                    with data_lock_imu:
                        shared_data_imu["roll"] = roll
                        shared_data_imu["pitch"] = pitch

                except ValueError:
                    print(f"Skipping invalid line: {line}")
    except serial.SerialException as e:
        print(f"Serial error: {e}")
    finally:
        if 'ser' in locals():
            ser.close()
        print("IMU thread stopped.")

def read_imu_data_and_plot():
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        time.sleep(2)
        print("Reading IMU data... Press Ctrl+C to stop.")

        roll = 0.0
        pitch = 0.0

        roll_data = []
        pitch_data = []
        timestamps = []

        prev_time = time.time()

        while True:
            line = ser.readline().decode('utf-8').strip()
            if line:
                try:
                    data = list(map(float, line.split(',')))
                    if len(data) < 6:
                        print(f"Skipping malformed line: {line}")
                        continue

                    ax, ay, az = data[0:3]
                    gx, gy, gz = data[3:6]

                    # Print gyroscopic data
                    print(f"Gyroscope Data - gx: {gx:.2f}, gy: {gy:.2f}, gz: {gz:.2f}")
                    print(f"Accelerometer Data - ax: {ax:.2f}, ay: {ay:.2f}, az: {az:.2f}")

                    current_time = time.time()
                    dt = current_time - prev_time
                    prev_time = current_time

                    # Accelerometer angles
                    acc_roll, acc_pitch = calculate_acc_roll_pitch(ax, ay, az, gx, gy)

                    # # Integrate gyroscope angles
                    # roll += gx * 0.5 * dt
                    # pitch += gy * 0.5 * dt

                    # # Apply complementary filter
                    # roll = ALPHA * roll + (1 - ALPHA) * acc_roll
                    # pitch = ALPHA * pitch + (1 - ALPHA) * acc_pitch

                    if timer % 10 == 0:
                        # Print the roll and pitch
                        print(f"Roll: {acc_roll:.2f}°, Pitch: {acc_pitch:.2f}°")

                    # Store data
                    timestamps.append(current_time)
                    roll_data.append(acc_roll)
                    pitch_data.append(acc_pitch)

                except ValueError:
                    print(f"Skipping invalid line: {line}")
    except KeyboardInterrupt:
        print("\nData collection stopped. Plotting...")
    except serial.SerialException as e:
        print(f"Serial error: {e}")
        return
    finally:
        if 'ser' in locals():
            ser.close()

    # Convert timestamps to relative time
    t0 = timestamps[0]
    timestamps = [t - t0 for t in timestamps]

    # Plot the data
    plt.figure()
    plt.plot(timestamps, roll_data, label='Roll (°)')
    plt.plot(timestamps, pitch_data, label='Pitch (°)')
    plt.xlabel('Time (s)')
    plt.ylabel('Angle (°)')
    plt.title('IMU Roll and Pitch (Complementary Filter)')
    plt.legend()
    plt.grid(True)
    plt.show()

if __name__ == "__main__":
    read_imu_data_and_plot()
