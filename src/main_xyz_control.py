import os
import threading
import time
import win32api

from mpu_imu import data_lock_imu, imu_thread, shared_data_imu, stop_event_imu
from utils.drone_map import SIGNAL_LABELS
from utils.func_gen import setFreqVoltPID
from utils.keyboard import CheckKeyPresses, key_terminate
from utils.object_tracking import data_lock, object_tracking, stop_event
from utils.pid_control import PIDController
from utils.run_logger import RunLogger
from utils.tektronix_func_gen import FuncGen


def timestamp_label():
    return time.strftime("%Y%m%d_%H%M%S")


def env_float(name, default):
    return float(os.getenv(name, str(default)))


def env_sign(name, default):
    value = env_float(name, default)
    return 1.0 if value >= 0 else -1.0


ENABLE_CAMERA = os.getenv("ENABLE_CAMERA", "2").strip().lower() not in {"0", "false", "no"}
CAMERA_INDEX_FRONT = int(os.getenv("CAMERA_INDEX_1", "0"))
CAMERA_INDEX_SIDE = int(os.getenv("CAMERA_INDEX_2", "1"))
EXPERIMENT_ROOT = os.getenv("EXPERIMENT_ROOT", "experiments")
EXPERIMENT_DIR = os.getenv(
    "EXPERIMENT_DIR",
    os.path.join(EXPERIMENT_ROOT, f"experiment_xyz_{timestamp_label()}"),
)
os.makedirs(EXPERIMENT_DIR, exist_ok=True)

# Function Generator 1 -> Tektronix AFG1062, serial 2439003
ADDRESS_1 = "USB0::0x0699::0x0353::2439003::INSTR"
# Function Generator 2 -> Tektronix AFG1062, serial 2147075
ADDRESS_2 = "USB0::0x0699::0x0353::2147075::INSTR"

MIN_AMPLITUDE = env_float("XYZ_MIN_AMPLITUDE", 1.2)
MAX_AMPLITUDE = env_float("XYZ_MAX_AMPLITUDE", 1.6)
BASE_AMPLITUDE = env_float("XYZ_BASE_AMPLITUDE", (MIN_AMPLITUDE + MAX_AMPLITUDE) / 2)
AMPLITUDE_RAMP_STEP = env_float("XYZ_RAMP_STEP", 0.03)
FGEN_UPDATE_INTERVAL = env_float("XYZ_FGEN_UPDATE_INTERVAL", 0.05)
LOG_INTERVAL = env_float("XYZ_LOG_INTERVAL", 0.1)

ROLL_BASELINE_DEG = env_float("ROLL_BASELINE_DEG", 149.0)
PITCH_BASELINE_DEG = env_float("PITCH_BASELINE_DEG", 81.0)
ROLL_TOLERANCE_DEG = env_float("XYZ_ROLL_TOLERANCE_DEG", 2.0)
PITCH_TOLERANCE_DEG = env_float("XYZ_PITCH_TOLERANCE_DEG", 2.0)

CAMERA_DEADBAND_PX = env_float("XYZ_CAMERA_DEADBAND_PX", 8.0)
CAMERA_ALPHA = env_float("XYZ_CAMERA_ALPHA", 0.35)

# Camera geometry convention:
#   front camera: diff_x -> x/right-left, diff_y -> z/up-down
#   side camera:  diff_x -> y/in-out,     diff_y -> z/up-down
# If a test moves the wrong way, flip only the matching sign env var to -1.
FRONT_X_SIGN = env_sign("XYZ_FRONT_X_SIGN", -1.0)
FRONT_Z_SIGN = env_sign("XYZ_FRONT_Z_SIGN", -1.0)
SIDE_Y_SIGN = env_sign("XYZ_SIDE_Y_SIGN", -1.0)
SIDE_Z_SIGN = env_sign("XYZ_SIDE_Z_SIGN", -1.0)

X_GAIN = env_float("XYZ_X_GAIN", 0.002)
Y_GAIN = env_float("XYZ_Y_GAIN", 0.002)
Z_GAIN = env_float("XYZ_Z_GAIN", 0.0015)
ROLL_GAIN = env_float("XYZ_ROLL_GAIN", 0.003)
PITCH_GAIN = env_float("XYZ_PITCH_GAIN", 0.003)

MAX_X_CMD = env_float("XYZ_MAX_X_CMD", 0.16)
MAX_Y_CMD = env_float("XYZ_MAX_Y_CMD", 0.16)
MAX_Z_CMD = env_float("XYZ_MAX_Z_CMD", 0.12)
MAX_ROLL_CMD = env_float("XYZ_MAX_ROLL_CMD", 0.12)
MAX_PITCH_CMD = env_float("XYZ_MAX_PITCH_CMD", 0.12)
MANUAL_CMD = env_float("XYZ_MANUAL_CMD", 0.12)
MANUAL_Z_CMD = env_float("XYZ_MANUAL_Z_CMD", 0.10)

FREQUENCY = [1750000, 1750000, 1750000, 1750000]
VOLTAGE = [BASE_AMPLITUDE, BASE_AMPLITUDE, BASE_AMPLITUDE, BASE_AMPLITUDE]
OUTPUT_STATES = ["OFF", "OFF", "OFF", "OFF"]

shared_data_front = {
    "diff_x": 0,
    "diff_y": 0,
    "desired_x": 0,
    "desired_y": 0,
    "tracking_active": False,
    "target_selected": False,
}
shared_data_side = {
    "diff_x": 0,
    "diff_y": 0,
    "desired_x": 0,
    "desired_y": 0,
    "tracking_active": False,
    "target_selected": False,
}

pid_x = PIDController(Kp=X_GAIN, Ki=0.0, Kd=0.0)
pid_y = PIDController(Kp=Y_GAIN, Ki=0.0, Kd=0.0)
pid_z = PIDController(Kp=Z_GAIN, Ki=0.0, Kd=0.0)
pid_roll = PIDController(Kp=ROLL_GAIN, Ki=0.0, Kd=0.0)
pid_pitch = PIDController(Kp=PITCH_GAIN, Ki=0.0, Kd=0.0)


def clamp(value, low, high):
    return max(min(value, high), low)


def deadband(value, band):
    if value > band:
        return value - band
    if value < -band:
        return value + band
    return 0.0


def limited_pid(pid, error, dt, limit):
    return clamp(pid.compute(error, dt), -limit, limit)


def slew_limit(previous, target, max_step):
    ramped = []
    for old, new in zip(previous, target):
        delta = new - old
        if delta > max_step:
            ramped.append(old + max_step)
        elif delta < -max_step:
            ramped.append(old - max_step)
        else:
            ramped.append(new)
    return ramped


def read_camera_errors(smoothed):
    with data_lock:
        front = shared_data_front.copy()
        side = shared_data_side.copy()

    front_active = front["tracking_active"] and front["target_selected"]
    side_active = side["tracking_active"] and side["target_selected"]

    raw_front_x = float(front["diff_x"]) if front_active else 0.0
    raw_front_z = float(front["diff_y"]) if front_active else 0.0
    raw_side_y = float(side["diff_x"]) if side_active else 0.0
    raw_side_z = float(side["diff_y"]) if side_active else 0.0

    smoothed["front_x"] = CAMERA_ALPHA * raw_front_x + (1 - CAMERA_ALPHA) * smoothed["front_x"]
    smoothed["front_z"] = CAMERA_ALPHA * raw_front_z + (1 - CAMERA_ALPHA) * smoothed["front_z"]
    smoothed["side_y"] = CAMERA_ALPHA * raw_side_y + (1 - CAMERA_ALPHA) * smoothed["side_y"]
    smoothed["side_z"] = CAMERA_ALPHA * raw_side_z + (1 - CAMERA_ALPHA) * smoothed["side_z"]

    z_samples = []
    if front_active:
        z_samples.append(FRONT_Z_SIGN * deadband(smoothed["front_z"], CAMERA_DEADBAND_PX))
    if side_active:
        z_samples.append(SIDE_Z_SIGN * deadband(smoothed["side_z"], CAMERA_DEADBAND_PX))

    return {
        "x": FRONT_X_SIGN * deadband(smoothed["front_x"], CAMERA_DEADBAND_PX) if front_active else 0.0,
        "y": SIDE_Y_SIGN * deadband(smoothed["side_y"], CAMERA_DEADBAND_PX) if side_active else 0.0,
        "z": sum(z_samples) / len(z_samples) if z_samples else 0.0,
        "front_active": front_active,
        "side_active": side_active,
        "front_raw_x": raw_front_x,
        "front_raw_z": raw_front_z,
        "side_raw_y": raw_side_y,
        "side_raw_z": raw_side_z,
    }


def manual_commands():
    x_cmd = 0.0
    y_cmd = 0.0
    z_cmd = 0.0
    if win32api.GetKeyState(ord("A")) < 0:
        x_cmd -= MANUAL_CMD
    if win32api.GetKeyState(ord("D")) < 0:
        x_cmd += MANUAL_CMD
    if win32api.GetKeyState(ord("W")) < 0:
        y_cmd += MANUAL_CMD
    if win32api.GetKeyState(ord("S")) < 0:
        y_cmd -= MANUAL_CMD
    if win32api.GetKeyState(ord("Q")) < 0:
        z_cmd += MANUAL_Z_CMD
    if win32api.GetKeyState(ord("E")) < 0:
        z_cmd -= MANUAL_Z_CMD
    return x_cmd, y_cmd, z_cmd


def mix_hifu_amplitudes(base, x_cmd, y_cmd, z_cmd, roll_cmd, pitch_cmd):
    """
    Mix body commands into physical actuator order [front, back, right, left].

    z_cmd raises/lowers all HIFUs together.
    x_cmd moves right/left using right-left difference.
    y_cmd moves in/out using back-front difference.
    roll_cmd and pitch_cmd are attitude corrections from the IMU.
    """
    right_left = x_cmd + roll_cmd
    back_front = y_cmd + pitch_cmd
    mixed = [
        base + z_cmd - back_front,   # front
        base + z_cmd + back_front,   # back
        base + z_cmd + right_left,   # right
        base + z_cmd - right_left,   # left
    ]
    return [clamp(v, MIN_AMPLITUDE, MAX_AMPLITUDE) for v in mixed]


def control_loop(fgen_1, fgen_2):
    global VOLTAGE, OUTPUT_STATES
    logger = RunLogger(output_dir=os.path.join(EXPERIMENT_DIR, "logs_xyz"))
    previous_voltage = VOLTAGE.copy()
    previous_time = time.time()
    last_update = 0.0
    last_log = 0.0
    smoothed = {"front_x": 0.0, "front_z": 0.0, "side_y": 0.0, "side_z": 0.0}
    print(
        "XYZ control: front camera controls x/z, side camera controls y/z. "
        f"range={MIN_AMPLITUDE:.2f}..{MAX_AMPLITUDE:.2f}, base={BASE_AMPLITUDE:.2f}"
    )
    print(
        "Camera signs: "
        f"front_x={FRONT_X_SIGN:+.0f}, front_z={FRONT_Z_SIGN:+.0f}, "
        f"side_y={SIDE_Y_SIGN:+.0f}, side_z={SIDE_Z_SIGN:+.0f}"
    )

    try:
        while not stop_event.is_set() and not stop_event_imu.is_set():
            _, _, _, OUTPUT_STATES, _, _ = CheckKeyPresses()
            any_output_on = any(state == "ON" for state in OUTPUT_STATES)
            now = time.time()
            dt = max(now - previous_time, 1e-3)
            previous_time = now

            with data_lock_imu:
                roll = shared_data_imu["roll"]
                pitch = shared_data_imu["pitch"]
                imu_last_update = shared_data_imu.get("last_update", 0.0)
                imu_status = shared_data_imu.get("status", "Unknown")

            roll_error = roll - ROLL_BASELINE_DEG
            pitch_error = pitch - PITCH_BASELINE_DEG
            camera_error = read_camera_errors(smoothed) if ENABLE_CAMERA else {
                "x": 0.0,
                "y": 0.0,
                "z": 0.0,
                "front_active": False,
                "side_active": False,
                "front_raw_x": 0.0,
                "front_raw_z": 0.0,
                "side_raw_y": 0.0,
                "side_raw_z": 0.0,
            }

            x_cmd = limited_pid(pid_x, camera_error["x"], dt, MAX_X_CMD)
            y_cmd = limited_pid(pid_y, camera_error["y"], dt, MAX_Y_CMD)
            z_cmd = limited_pid(pid_z, camera_error["z"], dt, MAX_Z_CMD)

            manual_x, manual_y, manual_z = manual_commands()
            x_cmd = clamp(x_cmd + manual_x, -MAX_X_CMD, MAX_X_CMD)
            y_cmd = clamp(y_cmd + manual_y, -MAX_Y_CMD, MAX_Y_CMD)
            z_cmd = clamp(z_cmd + manual_z, -MAX_Z_CMD, MAX_Z_CMD)

            if abs(roll_error) > ROLL_TOLERANCE_DEG:
                roll_cmd = limited_pid(pid_roll, roll_error, dt, MAX_ROLL_CMD)
            else:
                pid_roll.reset()
                roll_cmd = 0.0

            if abs(pitch_error) > PITCH_TOLERANCE_DEG:
                pitch_cmd = limited_pid(pid_pitch, pitch_error, dt, MAX_PITCH_CMD)
            else:
                pid_pitch.reset()
                pitch_cmd = 0.0

            target_voltage = mix_hifu_amplitudes(
                BASE_AMPLITUDE,
                x_cmd,
                y_cmd,
                z_cmd,
                roll_cmd,
                pitch_cmd,
            )
            if not any_output_on:
                target_voltage = [BASE_AMPLITUDE, BASE_AMPLITUDE, BASE_AMPLITUDE, BASE_AMPLITUDE]

            VOLTAGE = slew_limit(previous_voltage, target_voltage, AMPLITUDE_RAMP_STEP)
            previous_voltage = VOLTAGE.copy()

            if now - last_update >= FGEN_UPDATE_INTERVAL:
                setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, VOLTAGE, OUTPUT_STATES)
                last_update = now

            if now - last_log >= LOG_INTERVAL:
                logger.log(
                    {
                        "timestamp": f"{now:.3f}",
                        "action": "xyz_mixer",
                        "roll_pitch_pid_active": 1,
                        "tracking_active": int(camera_error["front_active"] or camera_error["side_active"]),
                        "target_selected": int(camera_error["front_active"] or camera_error["side_active"]),
                        "desired_x": 0,
                        "desired_y": 0,
                        "diff_x": f"{camera_error['front_raw_x']:.3f}",
                        "diff_y": f"{camera_error['front_raw_z']:.3f}",
                        "roll": f"{roll:.3f}",
                        "pitch": f"{pitch:.3f}",
                        "roll_rel": f"{roll_error:.3f}",
                        "pitch_rel": f"{pitch_error:.3f}",
                        "imu_status": imu_status,
                        "freq_front": FREQUENCY[0],
                        "freq_back": FREQUENCY[1],
                        "freq_right": FREQUENCY[2],
                        "freq_left": FREQUENCY[3],
                        "amp_front": f"{VOLTAGE[0]:.3f}",
                        "amp_back": f"{VOLTAGE[1]:.3f}",
                        "amp_right": f"{VOLTAGE[2]:.3f}",
                        "amp_left": f"{VOLTAGE[3]:.3f}",
                        "out_front": OUTPUT_STATES[0],
                        "out_back": OUTPUT_STATES[1],
                        "out_right": OUTPUT_STATES[2],
                        "out_left": OUTPUT_STATES[3],
                    }
                )
                print(
                    f"cmd x={x_cmd:+.3f} y={y_cmd:+.3f} z={z_cmd:+.3f} "
                    f"roll={roll_cmd:+.3f} pitch={pitch_cmd:+.3f} "
                    f"V=[{VOLTAGE[0]:.3f}, {VOLTAGE[1]:.3f}, {VOLTAGE[2]:.3f}, {VOLTAGE[3]:.3f}]"
                )
                last_log = now

            if win32api.GetKeyState(key_terminate) < 0:
                stop_event.set()
                stop_event_imu.set()
                break

            time.sleep(0.01)
    finally:
        logger.close()


if __name__ == "__main__":
    os.environ["EXPERIMENT_DIR"] = EXPERIMENT_DIR
    print(f"Experiment folder: {EXPERIMENT_DIR}")
    print("Physical control order:")
    for signal_number, label in SIGNAL_LABELS.items():
        print(f"  {signal_number}: {label}")
    print("Hardware wiring:")
    print("  FG1 CH1 -> left")
    print("  FG1 CH2 -> right")
    print("  FG2 CH1 -> front")
    print("  FG2 CH2 -> back")

    imu_thread_instance = threading.Thread(target=imu_thread, daemon=True)
    imu_thread_instance.start()

    fgen_1 = FuncGen(ADDRESS_1)
    fgen_2 = FuncGen(ADDRESS_2)
    control_thread = None

    try:
        for channel in [fgen_1.ch1, fgen_1.ch2, fgen_2.ch1, fgen_2.ch2]:
            channel.set_function("SQU")
        setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, VOLTAGE, OUTPUT_STATES)

        control_thread = threading.Thread(target=control_loop, args=(fgen_1, fgen_2), daemon=True)
        control_thread.start()

        if ENABLE_CAMERA:
            camera_front_thread = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_FRONT, shared_data_front, "Camera 1 Front", EXPERIMENT_DIR),
                daemon=True,
            )
            camera_side_thread = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_SIDE, shared_data_side, "Camera 2 Side", EXPERIMENT_DIR),
                daemon=True,
            )
            camera_front_thread.start()
            camera_side_thread.start()
            print("Camera threads started: camera 1 front, camera 2 side")

        while not stop_event.is_set() and not stop_event_imu.is_set():
            time.sleep(0.05)
    finally:
        stop_event.set()
        stop_event_imu.set()
        OUTPUT_STATES = ["OFF", "OFF", "OFF", "OFF"]
        setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, VOLTAGE, OUTPUT_STATES)
        if control_thread is not None:
            control_thread.join(timeout=2)
        imu_thread_instance.join(timeout=2)
        fgen_1.close()
        fgen_2.close()
