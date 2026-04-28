import os
import threading
import time
import win32api

from utils.tektronix_func_gen import FuncGen
from utils.plots import plot_position_graphs, plot_pid_and_voltage_graphs
from utils.keyboard import CheckKeyPresses, key_terminate, toggle_roll_pitch_pid
from utils.func_gen import ControlSignal, setFreqVoltPID
import threading
from utils.drone_map import SIGNAL_LABELS
from utils.pid_control import PIDController
from utils.object_tracking import object_tracking, data_lock, stop_event
from utils.roll_pitch_control import pitch_roll_stability, pitch_roll_movement
from utils.movement import tilt_drone
from utils.run_logger import RunLogger
from mpu_imu import imu_thread, shared_data_imu, data_lock_imu, stop_event_imu


shared_data_camera1 = {
    "diff_x": 0,
    "diff_y": 0,
    "desired_x": 0,
    "desired_y": 0,
    "tracking_active": False,
    "target_selected": False,
}
shared_data_camera2 = {
    "diff_x": 0,
    "diff_y": 0,
    "desired_x": 0,
    "desired_y": 0,
    "tracking_active": False,
    "target_selected": False,
}


def timestamp_label():
    return time.strftime("%Y%m%d_%H%M%S")


SERIAL_PORT = "COM4"
BAUD_RATE = 115200
ENABLE_CAMERA = os.getenv("ENABLE_CAMERA", "2").strip().lower() not in {"0", "false", "no"}
CAMERA_INDEX_1 = int(os.getenv("CAMERA_INDEX_1", "0"))
CAMERA_INDEX_2 = int(os.getenv("CAMERA_INDEX_2", "1"))
EXPERIMENT_ROOT = os.getenv("EXPERIMENT_ROOT", "experiments")
EXPERIMENT_DIR = os.getenv(
    "EXPERIMENT_DIR",
    os.path.join(EXPERIMENT_ROOT, f"experiment_{timestamp_label()}"),
)
os.makedirs(EXPERIMENT_DIR, exist_ok=True)

MAX_VOLTAGE = 1.2
MIN_VOLTAGE = 0.4
CAMERA_FOLLOW_X_DEADBAND = 8
CAMERA_FOLLOW_Y_DEADBAND = 8
CAMERA_FOLLOW_X_GAIN = 0.01
CAMERA_FOLLOW_Y_GAIN = 0.01
CAMERA_FOLLOW_MAX_DELTA = 0.2
FOLLOW_LOG_INTERVAL = 0.25
AMPLITUDE_RAMP_STEP = 0.03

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
# Physical order: [front, back, right, left]
Voltage = [0.95, 0.95, 0.95, 0.95]
output_states = ["OFF", "OFF", "OFF", "OFF"]

frequency_history = [[] for _ in range(4)]
position_history = []
voltage_history = [[] for _ in range(4)]
desired_position_history = []
pid_history = {"P": [], "I": [], "D": []}
roll_history = []
pitch_history = []


def current_action(roll_pitch_pid_active, tracking_active, target_selected):
    if win32api.GetKeyState(ord("W")) < 0:
        return "forward"
    if win32api.GetKeyState(ord("S")) < 0:
        return "backward"
    if win32api.GetKeyState(ord("A")) < 0:
        return "left"
    if win32api.GetKeyState(ord("D")) < 0:
        return "right"
    if win32api.GetKeyState(ord("Q")) < 0:
        return "up"
    if win32api.GetKeyState(ord("E")) < 0:
        return "down"
    if roll_pitch_pid_active:
        return "roll_pitch_pid_hold"
    if tracking_active and target_selected:
        return "camera_follow"
    return "idle"


def slew_limit_voltage(previous_voltage, target_voltage, max_step):
    ramped = []
    for previous, target in zip(previous_voltage, target_voltage):
        delta = target - previous
        if delta > max_step:
            ramped.append(previous + max_step)
        elif delta < -max_step:
            ramped.append(previous - max_step)
        else:
            ramped.append(target)
    return ramped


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
    roll_pitch_pid_active = True
    logger = RunLogger(output_dir=os.path.join(EXPERIMENT_DIR, "logs"))
    last_log_time = 0.0

    try:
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
            any_output_on = any(state == "ON" for state in output_states)

            if toggle_roll_pitch_pid():
                roll_pitch_pid_active = not roll_pitch_pid_active
                print(f"Roll and Pitch PID Control {'Activated' if roll_pitch_pid_active else 'Deactivated'}")
                time.sleep(0.3)

            if ENABLE_CAMERA:
                with data_lock:
                    # Use one camera at a time for control. Averaging two
                    # different views can cancel or invert the target error.
                    cam1_active = shared_data_camera1["target_selected"]
                    cam2_active = shared_data_camera2["target_selected"]
                    if cam1_active:
                        raw_diff_x = shared_data_camera1["diff_x"]
                        raw_diff_y = shared_data_camera1["diff_y"]
                        desired_x = shared_data_camera1["desired_x"]
                        desired_y = shared_data_camera1["desired_y"]
                        tracking_active = shared_data_camera1["tracking_active"]
                        target_selected = True
                    elif cam2_active:
                        raw_diff_x = shared_data_camera2["diff_x"]
                        raw_diff_y = shared_data_camera2["diff_y"]
                        desired_x = shared_data_camera2["desired_x"]
                        desired_y = shared_data_camera2["desired_y"]
                        tracking_active = shared_data_camera2["tracking_active"]
                        target_selected = True
                    else:
                        raw_diff_x = 0.0
                        raw_diff_y = 0.0
                        desired_x = 0.0
                        desired_y = 0.0
                        tracking_active = False
                        target_selected = False
            else:
                raw_diff_x = 0.0
                raw_diff_y = 0.0
                desired_x = 0.0
                desired_y = 0.0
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

            auto_follow_active = any_output_on and ENABLE_CAMERA and tracking_active and target_selected
            auto_follow_applied = False

            if auto_follow_active:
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

                print(f"Tracking corrections: x_delta={x_delta:.3f}, y_delta={y_delta:.3f}")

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
                    print(f"Target voltages: {Voltage}")
                    outputs_dirty = True
                    auto_follow_applied = True
                    if current_time - last_follow_log_time >= FOLLOW_LOG_INTERVAL:
                        print(f"Target follow error: x={smoothed_diff_x:.2f} px, y={smoothed_diff_y:.2f} px")
                        last_follow_log_time = current_time

            if any_output_on and not auto_follow_applied:
                new_voltage = tilt_drone(Voltage.copy(), initial_voltage)
                if new_voltage != Voltage:
                    Voltage = new_voltage
                    outputs_dirty = True

            if any_output_on and roll_pitch_pid_active and not auto_follow_active:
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

            if Voltage != previous_voltage:
                Voltage = slew_limit_voltage(previous_voltage, Voltage, AMPLITUDE_RAMP_STEP)
                Voltage = [max(min(v, MAX_VOLTAGE), MIN_VOLTAGE) for v in Voltage]
                outputs_dirty = True

            if outputs_dirty:
                pending_fgen_update = True

            now = time.time()
            if pending_fgen_update and (now - last_fgen_update) >= fgen_update_interval:
                setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)
                last_fgen_update = now
                pending_fgen_update = False

            if (now - last_log_time) >= 0.1:
                logger.log(
                    {
                        "timestamp": f"{now:.3f}",
                        "action": current_action(roll_pitch_pid_active, tracking_active, target_selected),
                        "roll_pitch_pid_active": int(roll_pitch_pid_active),
                        "tracking_active": int(tracking_active),
                        "target_selected": int(target_selected),
                        "desired_x": desired_x,
                        "desired_y": desired_y,
                        "diff_x": raw_diff_x,
                        "diff_y": raw_diff_y,
                        "roll": f"{roll:.3f}",
                        "pitch": f"{pitch:.3f}",
                        "imu_status": imu_status,
                        "freq_front": Frequency[0],
                        "freq_back": Frequency[1],
                        "freq_right": Frequency[2],
                        "freq_left": Frequency[3],
                        "amp_front": f"{Voltage[0]:.3f}",
                        "amp_back": f"{Voltage[1]:.3f}",
                        "amp_right": f"{Voltage[2]:.3f}",
                        "amp_left": f"{Voltage[3]:.3f}",
                        "out_front": "OFF" if Voltage[0] <= 0 else output_states[0],
                        "out_back": "OFF" if Voltage[1] <= 0 else output_states[1],
                        "out_right": "OFF" if Voltage[2] <= 0 else output_states[2],
                        "out_left": "OFF" if Voltage[3] <= 0 else output_states[3],
                    }
                )
                last_log_time = now

            if win32api.GetKeyState(key_terminate) < 0:
                print("Terminating the loop")
                stop_event.set()
                stop_event_imu.set()
                break

            time.sleep(0.01)
    finally:
        logger.close()


if __name__ == "__main__":
    os.environ["EXPERIMENT_DIR"] = EXPERIMENT_DIR
    print(f"Experiment folder: {EXPERIMENT_DIR}")
    imu_thread_instance = threading.Thread(target=imu_thread, daemon=True)
    imu_thread_instance.start()
    print("IMU thread started.")
    print("Physical control order:")
    for signal_number, label in SIGNAL_LABELS.items():
        print(f"  {signal_number}: {label}")
    print("Hardware wiring:")
    print("  FG1 CH1 -> left")
    print("  FG1 CH2 -> right")
    print("  FG2 CH1 -> front")
    print("  FG2 CH2 -> back")

    fgen_1 = FuncGen(Address_1)
    fgen_2 = FuncGen(Address_2)
    control_thread = None

    try:
        fgen_1.ch1.set_function("SQU")
        fgen_1.ch2.set_function("SQU")
        fgen_2.ch1.set_function("SQU")
        fgen_2.ch2.set_function("SQU")
        setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)
        control_thread = threading.Thread(target=control_loop, args=(fgen_1, fgen_2), daemon=True)
        control_thread.start()

        if ENABLE_CAMERA:
            camera1_thread = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_1, shared_data_camera1, "Camera 1", EXPERIMENT_DIR),
                daemon=True,
            )
            camera2_thread = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_2, shared_data_camera2, "Camera 2", EXPERIMENT_DIR),
                daemon=True,
            )
            camera1_thread.start()
            camera2_thread.start()
            print("Camera threads started for indices", CAMERA_INDEX_1, "and", CAMERA_INDEX_2)
            while not stop_event.is_set():
                time.sleep(0.05)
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

    plot_position_graphs(
        position_history,
        desired_position_history,
        roll_history,
        pitch_history,
        save_path=os.path.join(EXPERIMENT_DIR, "position_graphs.png"),
    )
    plot_pid_and_voltage_graphs(
        frequency_history,
        voltage_history,
        pid_history,
        save_path=os.path.join(EXPERIMENT_DIR, "pid_voltage_graphs.png"),
    )
