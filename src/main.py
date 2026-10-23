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
from utils.object_tracking import object_tracking, data_lock, stop_event, shared_voltage, voltage_lock
from utils.roll_pitch_control import pitch_roll_stability
from utils.movement import tilt_drone
from utils.run_logger_3d import RunLogger3D as RunLogger
from mpu_imu import imu_thread, shared_data_imu, data_lock_imu, stop_event_imu


# Camera 1 = FRONT camera:  diff_x → lateral (left/right),  diff_y → height (up/down)
# Camera 2 = SIDE  camera:  diff_x → depth  (forward/back), diff_y → height (cross-check only)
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


def timestamp_label():
    return time.strftime("%Y%m%d_%H%M%S")


# ── Hardware ──────────────────────────────────────────────────────────────────
SERIAL_PORT = "COM4"
BAUD_RATE = 115200

# Function Generator 1 -> Tektronix AFG1062, serial 2439003
Address_1 = "USB0::0x0699::0x0353::2439003::INSTR"
# Function Generator 2 -> Tektronix AFG1062, serial 2147075
Address_2 = "USB0::0x0699::0x0353::2147075::INSTR"

# ── Environment / paths ───────────────────────────────────────────────────────
ENABLE_CAMERA = os.getenv("ENABLE_CAMERA", "1").strip().lower() not in {"0", "false", "no"}
CAMERA_INDEX_1 = int(os.getenv("CAMERA_INDEX_1", "0"))   # front camera
CAMERA_INDEX_2 = int(os.getenv("CAMERA_INDEX_2", "1"))   # side camera
EXPERIMENT_ROOT = os.getenv("EXPERIMENT_ROOT", "experiments")
EXPERIMENT_DIR = os.getenv(
    "EXPERIMENT_DIR",
    os.path.join(EXPERIMENT_ROOT, f"experiment_{timestamp_label()}"),
)
os.makedirs(EXPERIMENT_DIR, exist_ok=True)

# ── Voltage limits ────────────────────────────────────────────────────────────
MAX_VOLTAGE = 1.5
MIN_VOLTAGE = 0.6
AMPLITUDE_RAMP_STEP = 0.5    # max Vpp change per control loop tick (slew rate)

# ── IMU baselines ─────────────────────────────────────────────────────────────
# Absolute IMU angles when the platform is physically level.
ROLL_BASELINE_DEG  = float(os.getenv("ROLL_BASELINE_DEG",  "149.0"))
PITCH_BASELINE_DEG = float(os.getenv("PITCH_BASELINE_DEG", "81.0"))

# ── Camera axis sign conventions ──────────────────────────────────────────────
# Verify each sign experimentally:
#   1. Turn on HIFUs, select camera target.
#   2. Manually push drone RIGHT. If it doesn't return (or moves more right), flip CAMERA1_LATERAL_SIGN.
#   Repeat for DEPTH (push forward, camera 2) and HEIGHT (push up/down, camera 1).
CAMERA1_LATERAL_SIGN = 1   # camera1 diff_x > 0  →  drone is to the RIGHT of desired
CAMERA2_DEPTH_SIGN   = 1   # camera2 diff_x > 0  →  drone is FORWARD of desired
CAMERA1_HEIGHT_SIGN  = 1   # camera1 diff_y > 0  →  drone is BELOW desired (image Y-axis is down)

# ── Camera control parameters ─────────────────────────────────────────────────
CAMERA_LATERAL_DEADBAND = 8    # pixels — suppress jitter below this
CAMERA_DEPTH_DEADBAND   = 8
CAMERA_HEIGHT_DEADBAND  = 8
MAX_CAMERA_CORRECTION   = 0.2  # Vpp hard cap per axis
CAMERA_SMOOTH_ALPHA     = 0.35 # EWMA weight for new sample (higher = more responsive, more noise)
FOLLOW_LOG_INTERVAL     = 0.25 # seconds between camera-correction console prints

# ── PID controllers ───────────────────────────────────────────────────────────
# IMU roll/pitch stabilisation
pid_controllers = [
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
    PIDController(Kp=0.001, Ki=0.001, Kd=0.002),
]

# Camera closed-loop position controllers (one per spatial axis).
# Start with these gains and increase Kp if response is sluggish.
pid_lateral = PIDController(Kp=0.002, Ki=0.0005, Kd=0.001)  # camera1 diff_x → left/right
pid_depth   = PIDController(Kp=0.002, Ki=0.0005, Kd=0.001)  # camera2 diff_x → forward/back
pid_height  = PIDController(Kp=0.002, Ki=0.0005, Kd=0.001)  # camera1 diff_y → up/down

# ── Initial signal state ──────────────────────────────────────────────────────
# Physical order throughout all control code: [front, back, right, left]
Frequency     = [1750000, 1750000, 1750000, 1750000]
Voltage       = [1.25,    1.25,    1.25,    1.25]
output_states = ["OFF",   "OFF",   "OFF",   "OFF"]

# ── History buffers for end-of-run plots ──────────────────────────────────────
frequency_history        = [[] for _ in range(4)]
voltage_history          = [[] for _ in range(4)]
position_history         = []   # camera1 lateral (sm_lateral) for plotting
desired_position_history = []   # always 0 — desired error is zero
pid_history              = {"P": [], "I": [], "D": []}
roll_history             = []
pitch_history            = []


# ── Helper functions ──────────────────────────────────────────────────────────

def _clamp_voltage(v):
    return max(min(v, MAX_VOLTAGE), MIN_VOLTAGE)


def _apply_deadband(error, deadband):
    """Symmetric deadband: returns 0 inside ±deadband, reduced magnitude outside."""
    if error > deadband:
        return error - deadband
    if error < -deadband:
        return error + deadband
    return 0.0


def _camera_correction(pid, smoothed_raw, deadband, sign, dt):
    """
    Convert a smoothed pixel error into a voltage correction (Vpp).

    sign  : flip the error direction to match physical wiring (+1 or -1).
    Returns 0.0 and resets the PID integrator when inside the deadband
    so no windup accumulates from steady small errors.
    """
    error = _apply_deadband(smoothed_raw * sign, deadband)
    if error == 0.0:
        pid.reset()
        return 0.0
    raw = pid.compute(error, dt)
    return max(min(raw, MAX_CAMERA_CORRECTION), -MAX_CAMERA_CORRECTION)


def slew_limit_voltage(previous, target, max_step):
    """Rate-limit each channel independently so the HIFUs ramp smoothly."""
    result = []
    for prev, tgt in zip(previous, target):
        delta = tgt - prev
        if delta > max_step:
            result.append(prev + max_step)
        elif delta < -max_step:
            result.append(prev - max_step)
        else:
            result.append(tgt)
    return result


def current_action(roll_pitch_pid_active, cam1_active, cam2_active):
    if win32api.GetKeyState(ord("W")) < 0: return "forward"
    if win32api.GetKeyState(ord("S")) < 0: return "backward"
    if win32api.GetKeyState(ord("A")) < 0: return "left"
    if win32api.GetKeyState(ord("D")) < 0: return "right"
    if win32api.GetKeyState(ord("Q")) < 0: return "up"
    if win32api.GetKeyState(ord("E")) < 0: return "down"
    if cam1_active or cam2_active:         return "camera_follow"
    if roll_pitch_pid_active:              return "imu_hold"
    return "idle"


# ── Main control loop ─────────────────────────────────────────────────────────

def control_loop(fgen_1, fgen_2):
    global Frequency, Voltage, output_states

    fgen_update_interval = 0.05   # seconds between hardware writes
    last_fgen_update     = 0.0
    pending_fgen_update  = False

    # Independent EWMA state for each camera axis.
    sm_lateral = 0.0   # camera1 diff_x  (left/right)
    sm_height  = 0.0   # camera1 diff_y  (up/down)
    sm_depth   = 0.0   # camera2 diff_x  (forward/back)

    initial_voltage       = Voltage.copy()
    last_imu_warning_time = 0.0
    last_follow_log_time  = 0.0
    roll_pitch_pid_active = True
    logger                = RunLogger(output_dir=os.path.join(EXPERIMENT_DIR, "logs"))
    last_log_time         = 0.0
    printed_baseline      = False

    # Single dt source — computed once per loop tick so every PID in the same
    # iteration uses the same dt.  Previously dt was computed inside sub-blocks
    # which caused near-zero dt when both camera and IMU blocks ran together.
    prev_loop_time = time.time()

    try:
        while not stop_event.is_set() and not stop_event_imu.is_set():

            # ── Timing ───────────────────────────────────────────────────────
            now = time.time()
            dt  = max(now - prev_loop_time, 1e-3)
            prev_loop_time = now

            # ── Snapshot for dirty-flag comparison ────────────────────────
            previous_output_states = output_states.copy()
            previous_frequency     = Frequency.copy()
            previous_voltage       = Voltage.copy()
            outputs_dirty          = False

            # ── Key presses ───────────────────────────────────────────────
            Frequency_bool, Voltage_bool, selected_signal, output_states, _, pid_mode = (
                CheckKeyPresses()
            )
            Frequency, Voltage, initial_voltage = ControlSignal(
                Frequency, Voltage, Frequency_bool, Voltage_bool,
                selected_signal, initial_voltage,
            )
            Voltage         = [_clamp_voltage(v) for v in Voltage]
            initial_voltage = [_clamp_voltage(v) for v in initial_voltage]

            if Frequency != previous_frequency or Voltage != previous_voltage:
                outputs_dirty = True

            any_output_on = any(s == "ON" for s in output_states)

            # ── Roll/pitch PID toggle (R key) ─────────────────────────────
            if toggle_roll_pitch_pid():
                roll_pitch_pid_active = not roll_pitch_pid_active
                print(f"Roll/Pitch PID {'ON' if roll_pitch_pid_active else 'OFF'}")
                time.sleep(0.3)

            # ── IMU ───────────────────────────────────────────────────────
            with data_lock_imu:
                roll            = shared_data_imu["roll"]
                pitch           = shared_data_imu["pitch"]
                imu_last_update = shared_data_imu.get("last_update", 0.0)
                imu_status      = shared_data_imu.get("status", "Unknown")

            roll_rel  = roll  - ROLL_BASELINE_DEG
            pitch_rel = pitch - PITCH_BASELINE_DEG

            if not printed_baseline:
                print(
                    f"IMU baselines: roll={ROLL_BASELINE_DEG:.2f} deg, "
                    f"pitch={PITCH_BASELINE_DEG:.2f} deg"
                )
                printed_baseline = True

            if now - imu_last_update > 2.0 and now - last_imu_warning_time >= 2.0:
                print(f"IMU not updating. Status: {imu_status}")
                last_imu_warning_time = now

            # ── Camera data ───────────────────────────────────────────────
            # Both cameras are read every tick and each serves a different axis.
            # Never pick one OR the other.
            cam1_lateral_raw = 0.0
            cam1_height_raw  = 0.0
            cam2_depth_raw   = 0.0
            cam1_active      = False
            cam2_active      = False

            if ENABLE_CAMERA:
                with data_lock:
                    if shared_data_camera1["target_selected"]:
                        cam1_lateral_raw = float(shared_data_camera1["diff_x"])
                        cam1_height_raw  = float(shared_data_camera1["diff_y"])
                        cam1_active      = True
                    if shared_data_camera2["target_selected"]:
                        cam2_depth_raw = float(shared_data_camera2["diff_x"])
                        cam2_active    = True

            # Smooth each axis independently with EWMA.
            # When a camera loses its target raw→0 and the smoothed value
            # decays naturally — no hard reset causes a sudden jump.
            sm_lateral = CAMERA_SMOOTH_ALPHA * cam1_lateral_raw + (1 - CAMERA_SMOOTH_ALPHA) * sm_lateral
            sm_height  = CAMERA_SMOOTH_ALPHA * cam1_height_raw  + (1 - CAMERA_SMOOTH_ALPHA) * sm_height
            sm_depth   = CAMERA_SMOOTH_ALPHA * cam2_depth_raw   + (1 - CAMERA_SMOOTH_ALPHA) * sm_depth

            # ── Voltage computation ───────────────────────────────────────
            manual_wasd = any(
                win32api.GetKeyState(k) < 0
                for k in (ord("W"), ord("S"), ord("A"), ord("D"), ord("Q"), ord("E"))
            )

            if manual_wasd:
                # Manual mode: fixed high/low pattern from tilt_drone.
                # Reset camera PIDs so the integrators are clean on auto-resume.
                Voltage = tilt_drone(Voltage.copy(), initial_voltage)
                pid_lateral.reset()
                pid_depth.reset()
                pid_height.reset()
                outputs_dirty = True

            else:
                # Auto mode: camera position + IMU stabilisation.
                # Recompute from initial_voltage every tick — prevents last
                # iteration's correction from compounding into the next.
                target = initial_voltage.copy()

                if any_output_on:

                    # ── Camera position corrections ───────────────────────
                    # Corrections are applied only when the respective camera
                    # has an active target. Otherwise the PID is reset to
                    # prevent integral windup.

                    if cam1_active:
                        lat_corr = _camera_correction(
                            pid_lateral, sm_lateral,
                            CAMERA_LATERAL_DEADBAND, CAMERA1_LATERAL_SIGN, dt,
                        )
                        hgt_corr = _camera_correction(
                            pid_height, sm_height,
                            CAMERA_HEIGHT_DEADBAND, CAMERA1_HEIGHT_SIGN, dt,
                        )
                    else:
                        lat_corr = 0.0
                        hgt_corr = 0.0
                        pid_lateral.reset()
                        pid_height.reset()

                    if cam2_active:
                        dep_corr = _camera_correction(
                            pid_depth, sm_depth,
                            CAMERA_DEPTH_DEADBAND, CAMERA2_DEPTH_SIGN, dt,
                        )
                    else:
                        dep_corr = 0.0
                        pid_depth.reset()

                    # Voltage mixing — physical order [front, back, right, left]
                    #
                    #   Lateral (left/right):
                    #     positive → drone should move RIGHT
                    #     → raise right [2], lower left [3]
                    #
                    #   Depth (forward/back):
                    #     positive → drone should move FORWARD
                    #     → lower front [0] (tilt nose down), raise back [1]
                    #
                    #   Height (up/down):
                    #     positive → drone should move UP
                    #     → raise all four equally
                    #
                    lateral_mix = [ 0.0,  0.0, +1.0, -1.0]
                    depth_mix   = [-1.0, +1.0,  0.0,  0.0]
                    height_mix  = [+1.0, +1.0, +1.0, +1.0]

                    for i in range(4):
                        target[i] += (
                              lateral_mix[i] * lat_corr
                            + depth_mix[i]   * dep_corr
                            + height_mix[i]  * hgt_corr
                        )
                        target[i] = _clamp_voltage(target[i])

                    if (cam1_active or cam2_active) and now - last_follow_log_time >= FOLLOW_LOG_INTERVAL:
                        print(
                            f"Camera corr — lateral:{lat_corr:+.3f}V  "
                            f"depth:{dep_corr:+.3f}V  height:{hgt_corr:+.3f}V  "
                            f"| px  lateral:{cam1_lateral_raw:.0f}  "
                            f"depth:{cam2_depth_raw:.0f}  height:{cam1_height_raw:.0f}"
                        )
                        last_follow_log_time = now

                    # ── IMU roll/pitch stabilisation ──────────────────────
                    # Runs on top of the camera-corrected target so both
                    # layers compose cleanly without fighting each other.
                    if roll_pitch_pid_active:
                        roll_history.append(roll_rel)
                        pitch_history.append(pitch_rel)
                        pid_components = pid_controllers[0].get_pid_components()
                        pid_history["P"].append(pid_components["P"])
                        pid_history["I"].append(pid_components["I"])
                        pid_history["D"].append(pid_components["D"])

                        pitch_roll_stability(
                            target, roll_rel, pitch_rel,
                            pid_controllers, dt, 2,
                            base_voltage=target.copy(),
                        )

                    # Record history for end-of-run plots
                    position_history.append(sm_lateral)
                    desired_position_history.append(0.0)
                    for i in range(4):
                        voltage_history[i].append(target[i])

                else:
                    # HIFUs are off — reset all PIDs so no windup spike on turn-on.
                    pid_lateral.reset()
                    pid_depth.reset()
                    pid_height.reset()
                    for pid in pid_controllers:
                        pid.reset()

                Voltage = target
                outputs_dirty = True

            # ── Output-state change → dirty ───────────────────────────────
            if output_states != previous_output_states:
                outputs_dirty = True

            # ── Slew limiting ─────────────────────────────────────────────
            Voltage = slew_limit_voltage(previous_voltage, Voltage, AMPLITUDE_RAMP_STEP)
            Voltage = [_clamp_voltage(v) for v in Voltage]
            if Voltage != previous_voltage:
                outputs_dirty = True

            # ── Share voltages with camera overlay ────────────────────────
            with voltage_lock:
                shared_voltage["front"] = Voltage[0] if output_states[0] == "ON" else 0.0
                shared_voltage["back"]  = Voltage[1] if output_states[1] == "ON" else 0.0
                shared_voltage["right"] = Voltage[2] if output_states[2] == "ON" else 0.0
                shared_voltage["left"]  = Voltage[3] if output_states[3] == "ON" else 0.0

            # ── Push to function generators (rate-limited) ────────────────
            if outputs_dirty:
                pending_fgen_update = True
            if pending_fgen_update and (now - last_fgen_update) >= fgen_update_interval:
                setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)
                last_fgen_update    = now
                pending_fgen_update = False

            # ── Logging ───────────────────────────────────────────────────
            if (now - last_log_time) >= 0.1:
                logger.log({
                    "timestamp":             f"{now:.3f}",
                    "action":                current_action(roll_pitch_pid_active, cam1_active, cam2_active),
                    "roll_pitch_pid_active": int(roll_pitch_pid_active),
                    "cam1_active":           int(cam1_active),
                    "cam2_active":           int(cam2_active),
                    "cam1_diff_x":           f"{cam1_lateral_raw:.1f}",
                    "cam1_diff_y":           f"{cam1_height_raw:.1f}",
                    "cam2_diff_x":           f"{cam2_depth_raw:.1f}",
                    "roll":                  f"{roll:.3f}",
                    "pitch":                 f"{pitch:.3f}",
                    "roll_rel":              f"{roll_rel:.3f}",
                    "pitch_rel":             f"{pitch_rel:.3f}",
                    "imu_status":            imu_status,
                    "freq_front":            Frequency[0],
                    "freq_back":             Frequency[1],
                    "freq_right":            Frequency[2],
                    "freq_left":             Frequency[3],
                    "amp_front":             f"{Voltage[0]:.3f}",
                    "amp_back":              f"{Voltage[1]:.3f}",
                    "amp_right":             f"{Voltage[2]:.3f}",
                    "amp_left":              f"{Voltage[3]:.3f}",
                    "out_front":             output_states[0],
                    "out_back":              output_states[1],
                    "out_right":             output_states[2],
                    "out_left":              output_states[3],
                })
                last_log_time = now

            # ── Terminate ─────────────────────────────────────────────────
            if win32api.GetKeyState(key_terminate) < 0:
                print("Terminating.")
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

    print("Physical channel order: [front, back, right, left]")
    for signal_number, label in SIGNAL_LABELS.items():
        print(f"  {signal_number}: {label}")
    print("Hardware wiring:")
    print("  FG1 CH1 → back")
    print("  FG1 CH2 → front")
    print("  FG2 CH1 → left")
    print("  FG2 CH2 → right")
    print(f"Camera 1 (index {CAMERA_INDEX_1}): FRONT  →  lateral + height")
    print(f"Camera 2 (index {CAMERA_INDEX_2}): SIDE   →  depth (forward/back)")

    fgen_1 = FuncGen(Address_1)
    fgen_2 = FuncGen(Address_2)
    control_thread = None

    try:
        fgen_1.ch1.set_function("SQU")
        fgen_1.ch2.set_function("SQU")
        fgen_2.ch1.set_function("SQU")
        fgen_2.ch2.set_function("SQU")
        setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)
        control_thread = threading.Thread(
            target=control_loop, args=(fgen_1, fgen_2), daemon=True
        )
        control_thread.start()

        if ENABLE_CAMERA:
            camera1_thread = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_1, shared_data_camera1, "Camera 1 (Front)", EXPERIMENT_DIR),
                daemon=True,
            )
            camera2_thread = threading.Thread(
                target=object_tracking,
                args=(CAMERA_INDEX_2, shared_data_camera2, "Camera 2 (Side)", EXPERIMENT_DIR),
                daemon=True,
            )
            camera1_thread.start()
            camera2_thread.start()
            print(f"Camera threads started (front={CAMERA_INDEX_1}, side={CAMERA_INDEX_2}).")
            while not stop_event.is_set():
                time.sleep(0.05)
        else:
            print("Camera disabled. IMU-only mode.")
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
