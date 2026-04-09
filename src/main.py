import os
import threading
import time
import win32api

from utils.tektronix_func_gen import FuncGen
from utils.plots import plot_position_graphs, plot_pid_and_voltage_graphs
from utils.keyboard import CheckKeyPresses, key_terminate, toggle_roll_pitch_pid
from utils.func_gen import ControlSignal, setFreqVoltPID
from utils.drone_map import SIGNAL_LABELS
from utils.pid_control import PIDController
from utils.object_tracking import object_tracking, data_lock, shared_data, stop_event
from utils.roll_pitch_control import pitch_roll_stability, pitch_roll_movement
from utils.movement import tilt_drone
from mpu_imu import imu_thread, shared_data_imu, data_lock_imu, stop_event_imu


SERIAL_PORT = "COM4"
BAUD_RATE = 115200
ENABLE_CAMERA = os.getenv("ENABLE_CAMERA", "2").strip().lower() not in {"0", "false", "no"}
CAMERA_INDEX = int(os.getenv("CAMERA_INDEX", "2"))

MAX_VOLTAGE = 1.2
MIN_VOLTAGE = 0.5
CAMERA_FOLLOW_X_DEADBAND = 8
CAMERA_FOLLOW_Y_DEADBAND = 8
CAMERA_FOLLOW_X_GAIN = 0.01
CAMERA_FOLLOW_Y_GAIN = 0.01
CAMERA_FOLLOW_MAX_DELTA = 1.25
FOLLOW_LOG_INTERVAL = 0.25

pid_controllers = [
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
]
height_pid = PIDController(Kp=0.001, Ki=0.0005, Kd=0.001)

# Function Generator 1 -> Tektronix AFG1062, serial 2439003
Address_1 = "USB0::0x0699::0x0353::2439003::INSTR"
# Function Generator 2 -> Tektronix AFG1062, serial 2147075
Address_2 = "USB0::0x0699::0x0353::2147075::INSTR"
Frequency = [1750000, 1750000, 1750000, 1750000]
Voltage = [0.5, 0.5, 0.5, 0.5]
output_states = ["ON", "ON", "ON", "ON"]

frequency_history = [[] for _ in range(4)]
position_history = []
voltage_history = [[] for _ in range(4)]
desired_position_history = []
pid_history = {"P": [], "I": [], "D": []}
roll_history = []
pitch_history = []


def control_loop(fgen_1, fgen_2):
    global Frequency, Voltage, output_states

    prev_time = time.time()
    fgen_update_interval = 0.05
    last_fgen_update = 0.0
    pending_fgen_update = False

    alpha = 0.35
    smoothed_diff_x = 0.0
    smoothed_diff_y = 0.0
    initial_voltage = Voltage.copy()

    last_imu_warning_time = 0.0
    last_follow_log_time = 0.0
    roll_pitch_pid_active = False

    while not stop_event.is_set() and not stop_event_imu.is_set():
        outputs_dirty = False

        previous_output_states = output_states.copy()
        previous_frequency = Frequency.copy()
        previous_voltage = Voltage.copy()

        Frequency_bool, Voltage_bool, selected_signal, output_states, _, pid_mode = CheckKeyPresses()
        Frequency, Voltage, initial_voltage = ControlSignal(
            Frequency,
            Voltage,
            Frequency_bool,
            Voltage_bool,
            selected_signal,
            initial_voltage,
        )
        Voltage = [max(min(v, MAX_VOLTAGE), MIN_VOLTAGE) for v in Voltage]
        initial_voltage = [max(min(v, MAX_VOLTAGE), MIN_VOLTAGE) for v in initial_voltage]
        if Frequency != previous_frequency or Voltage != previous_voltage:
            outputs_dirty = True

        if toggle_roll_pitch_pid():
            roll_pitch_pid_active = not roll_pitch_pid_active
            print(f"Roll and Pitch PID Control {'Activated' if roll_pitch_pid_active else 'Deactivated'}")
            time.sleep(0.3)

        if ENABLE_CAMERA:
            with data_lock:
                raw_diff_x = shared_data["diff_x"]
                raw_diff_y = shared_data["diff_y"]
                desired_x = shared_data["desired_x"]
                tracking_active = shared_data["tracking_active"]
                target_selected = shared_data["target_selected"]
        else:
            raw_diff_x = 0.0
            raw_diff_y = 0.0
            desired_x = 0.0
            tracking_active = False
            target_selected = False

        with data_lock_imu:
            roll = shared_data_imu["roll"]
            pitch = shared_data_imu["pitch"]
            imu_last_update = shared_data_imu.get("last_update", 0.0)
            imu_status = shared_data_imu.get("status", "Unknown")

        now = time.time()
        if now - imu_last_update > 2.0 and now - last_imu_warning_time >= 2.0:
            print(f"IMU not updating in main loop. Status: {imu_status}")
            last_imu_warning_time = now

        smoothed_diff_x = alpha * raw_diff_x + (1 - alpha) * smoothed_diff_x
        smoothed_diff_y = alpha * raw_diff_y + (1 - alpha) * smoothed_diff_y

        auto_follow_active = ENABLE_CAMERA and tracking_active and target_selected
        auto_follow_applied = False

        if auto_follow_active and not roll_pitch_pid_active:
            current_time = time.time()
            prev_time = current_time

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

            x_delta = max(min(x_error * CAMERA_FOLLOW_X_GAIN, CAMERA_FOLLOW_MAX_DELTA), -CAMERA_FOLLOW_MAX_DELTA)
            y_delta = max(min(y_error * CAMERA_FOLLOW_Y_GAIN, CAMERA_FOLLOW_MAX_DELTA), -CAMERA_FOLLOW_MAX_DELTA)

            desired_position_history.append(desired_x)
            position_history.append(desired_x - smoothed_diff_x)

            if x_error or y_error:
                left_right = [x_delta, x_delta, -x_delta, -x_delta]
                front_back = [-y_delta, y_delta, y_delta, -y_delta]
                target_voltage = []
                for i in range(4):
                    command = initial_voltage[i] + left_right[i] + front_back[i]
                    target_voltage.append(max(min(command, MAX_VOLTAGE), MIN_VOLTAGE))
                Voltage = target_voltage
                for i in range(4):
                    voltage_history[i].append(Voltage[i])
                outputs_dirty = True
                auto_follow_applied = True
                if current_time - last_follow_log_time >= FOLLOW_LOG_INTERVAL:
                    print(f"Target follow error: x={smoothed_diff_x:.2f} px, y={smoothed_diff_y:.2f} px")
                    last_follow_log_time = current_time

        if not roll_pitch_pid_active and not auto_follow_applied:
            new_voltage = tilt_drone(Voltage.copy(), initial_voltage)
            if new_voltage != Voltage:
                Voltage = new_voltage
                outputs_dirty = True

        if roll_pitch_pid_active:
            imu_current_time = time.time()
            imu_dt = max(imu_current_time - prev_time, 1e-3)
            prev_time = imu_current_time

            if ENABLE_CAMERA and abs(smoothed_diff_x) > 5:
                lateral_error = smoothed_diff_x - 5 if smoothed_diff_x > 5 else smoothed_diff_x + 5
                lateral_correction = height_pid.compute(lateral_error, imu_dt)
                Voltage[0] = max(min(Voltage[0] + lateral_correction, MAX_VOLTAGE), MIN_VOLTAGE)
                Voltage[1] = max(min(Voltage[1] + lateral_correction, MAX_VOLTAGE), MIN_VOLTAGE)
                Voltage[2] = max(min(Voltage[2] - lateral_correction, MAX_VOLTAGE), MIN_VOLTAGE)
                Voltage[3] = max(min(Voltage[3] - lateral_correction, MAX_VOLTAGE), MIN_VOLTAGE)

            roll_history.append(roll)
            pitch_history.append(pitch)
            pid_components = pid_controllers[2].get_pid_components()
            pid_history["P"].append(pid_components["P"])
            pid_history["I"].append(pid_components["I"])
            pid_history["D"].append(pid_components["D"])

            tolerance = 2
            if win32api.GetKeyState(ord("W")) < 0:
                pitch_roll_movement(Voltage, roll, pitch, pid_controllers, imu_dt, tolerance, direction="forward")
            elif win32api.GetKeyState(ord("S")) < 0:
                pitch_roll_movement(Voltage, roll, pitch, pid_controllers, imu_dt, tolerance, direction="backward")
            elif win32api.GetKeyState(ord("A")) < 0:
                pitch_roll_movement(Voltage, roll, pitch, pid_controllers, imu_dt, tolerance, direction="left")
            elif win32api.GetKeyState(ord("D")) < 0:
                pitch_roll_movement(Voltage, roll, pitch, pid_controllers, imu_dt, tolerance, direction="right")
            else:
                pitch_roll_stability(Voltage, roll, pitch, pid_controllers, imu_dt, tolerance)
            outputs_dirty = True

        if output_states != previous_output_states:
            outputs_dirty = True

        if outputs_dirty:
            pending_fgen_update = True

        now = time.time()
        if pending_fgen_update and (now - last_fgen_update) >= fgen_update_interval:
            setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)
            last_fgen_update = now
            pending_fgen_update = False

        if win32api.GetKeyState(key_terminate) < 0:
            print("Terminating the loop")
            stop_event.set()
            stop_event_imu.set()
            break

        time.sleep(0.01)


if __name__ == "__main__":
    imu_thread_instance = threading.Thread(target=imu_thread, daemon=True)
    imu_thread_instance.start()
    print("IMU thread started.")
    print("Physical control order:")
    for signal_number, label in SIGNAL_LABELS.items():
        print(f"  {signal_number}: {label}")
    print("Hardware wiring:")
    print("  FG1 CH1 -> back-left")
    print("  FG1 CH2 -> front-right")
    print("  FG2 CH1 -> front-left")
    print("  FG2 CH2 -> back-right")

    fgen_1 = FuncGen(Address_1)
    fgen_2 = FuncGen(Address_2)
    control_thread = None

    try:
        setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)
        control_thread = threading.Thread(target=control_loop, args=(fgen_1, fgen_2), daemon=True)
        control_thread.start()

        if ENABLE_CAMERA:
            object_tracking(camera_index=CAMERA_INDEX)
        else:
            print("Camera disabled. Running IMU-only mode.")
            while not stop_event_imu.is_set():
                time.sleep(0.05)

    finally:
        stop_event.set()
        stop_event_imu.set()
        output_states = ["OFF", "OFF", "OFF", "OFF"]
        setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)
        if control_thread is not None:
            control_thread.join(timeout=2)
        imu_thread_instance.join(timeout=2)
        fgen_1.close()
        fgen_2.close()

    plot_position_graphs(position_history, desired_position_history, roll_history, pitch_history, save_path="position_graphs.png")
    plot_pid_and_voltage_graphs(frequency_history, voltage_history, pid_history, save_path="pid_voltage_graphs.png")
