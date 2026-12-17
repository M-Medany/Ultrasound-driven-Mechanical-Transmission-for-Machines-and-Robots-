"""
Standalone balance script.

Turns on all 4 actuators at a base voltage, reads IMU roll/pitch, applies
PID corrections to level the drone, and records everything to CSV + a plot.

Controls:
    Space   - toggle outputs ON / OFF
    ESC     - stop and save results
"""

import csv
import os
import time
import threading

import win32api
import matplotlib.pyplot as plt

from mpu_imu import imu_thread, shared_data_imu, data_lock_imu, stop_event_imu
from utils.tektronix_func_gen import FuncGen
from utils.func_gen import setFreqVoltPID
from utils.pid_control import PIDController

# ---------------------------------------------------------------------------
# Hardware addresses  (same as main.py)
# ---------------------------------------------------------------------------
ADDRESS_1 = "USB0::0x0699::0x0353::2439003::INSTR"   # FG1 – back / front
ADDRESS_2 = "USB0::0x0699::0x0353::2147075::INSTR"   # FG2 – left / right

# ---------------------------------------------------------------------------
# Signal parameters
# ---------------------------------------------------------------------------
FREQUENCY   = [1750000, 1750000, 1750000, 1750000]   # [front, back, right, left]
BASE_VOLTAGE = 0.95
MAX_VOLTAGE  = 1.2
MIN_VOLTAGE  = 0.95    # keep balance voltages in the safe operating band

# ---------------------------------------------------------------------------
# PID gains  (same as main.py)
# ---------------------------------------------------------------------------
KP, KI, KD = 0.001, 0.001, 0.002

# ---------------------------------------------------------------------------
# Recording
# ---------------------------------------------------------------------------
OUTPUT_DIR = "balance_results"
LOG_INTERVAL = 0.05      # seconds between CSV rows
SETTLE_WINDOW = 5.0      # seconds of data used to compute final average

# ---------------------------------------------------------------------------
# Key codes
# ---------------------------------------------------------------------------
KEY_SPACE = 0x20
KEY_ESC   = 0x1B


def _timestamp():
    return time.strftime("%Y%m%d_%H%M%S")


def balance_loop(fgen_1, fgen_2):
    pid = [PIDController(KP, KI, KD) for _ in range(4)]
    voltage = [BASE_VOLTAGE] * 4
    output_states = ["OFF", "OFF", "OFF", "OFF"]
    outputs_on = False

    space_was_down = False
    prev_time = time.time()

    rows = []
    print("\nSpace = toggle ON/OFF    ESC = stop & save\n")

    try:
        while not stop_event_imu.is_set():
            now = time.time()
            dt  = max(now - prev_time, 1e-3)
            prev_time = now

            # --- toggle outputs with Space (edge detect) ---
            space_down = win32api.GetKeyState(KEY_SPACE) < 0
            if space_down and not space_was_down:
                outputs_on = not outputs_on
                output_states = ["ON"] * 4 if outputs_on else ["OFF"] * 4
                print(f"Outputs {'ON' if outputs_on else 'OFF'}")
            space_was_down = space_down

            # --- read IMU ---
            with data_lock_imu:
                roll  = shared_data_imu["roll"]
                pitch = shared_data_imu["pitch"]
                imu_status = shared_data_imu.get("status", "?")

            # --- PID correction (only when outputs on) ---
            if outputs_on:
                tolerance = 2.0   # degrees dead-band

                # Roll > 0 : right side low → raise right [2,3], lower left [0,1]
                # Roll < 0 : left  side low → raise left  [0,1], lower right [2,3]
                if abs(roll) > tolerance:
                    sign = 1 if roll > 0 else -1
                    err  = abs(roll)
                    corr = pid[0].compute(err, dt)
                    # left  (0,1): subtract when roll>0, add when roll<0
                    voltage[0] = max(min(voltage[0] - sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)
                    voltage[1] = max(min(voltage[1] - sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)
                    # right (2,3): add when roll>0, subtract when roll<0
                    voltage[2] = max(min(voltage[2] + sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)
                    voltage[3] = max(min(voltage[3] + sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)

                # Pitch > 0 : back  side low → raise back [1,2], lower front [0,3]
                # Pitch < 0 : front side low → raise front[0,3], lower back  [1,2]
                if abs(pitch) > tolerance:
                    sign = 1 if pitch > 0 else -1
                    err  = abs(pitch)
                    corr = pid[1].compute(err, dt)
                    # front (0,3): subtract when pitch>0, add when pitch<0
                    voltage[0] = max(min(voltage[0] - sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)
                    voltage[3] = max(min(voltage[3] - sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)
                    # back  (1,2): add when pitch>0, subtract when pitch<0
                    voltage[1] = max(min(voltage[1] + sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)
                    voltage[2] = max(min(voltage[2] + sign * corr, MAX_VOLTAGE), MIN_VOLTAGE)

                setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, voltage, output_states)

                rows.append({
                    "timestamp": f"{now:.3f}",
                    "roll":      f"{roll:.3f}",
                    "pitch":     f"{pitch:.3f}",
                    "imu_status": imu_status,
                    "v_front":   f"{voltage[0]:.4f}",
                    "v_back":    f"{voltage[1]:.4f}",
                    "v_right":   f"{voltage[2]:.4f}",
                    "v_left":    f"{voltage[3]:.4f}",
                })

                print(
                    f"roll={roll:+6.2f}°  pitch={pitch:+6.2f}°  "
                    f"V=[{voltage[0]:.3f}, {voltage[1]:.3f}, "
                    f"{voltage[2]:.3f}, {voltage[3]:.3f}]",
                    end="\r",
                )

            if win32api.GetKeyState(KEY_ESC) < 0:
                print("\nESC pressed – stopping.")
                break

            time.sleep(LOG_INTERVAL)

    finally:
        # safe shutdown
        setFreqVoltPID(fgen_1, fgen_2, FREQUENCY, voltage, ["OFF"] * 4)

    return rows


def save_results(rows):
    if not rows:
        print("No data recorded.")
        return

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    ts = _timestamp()

    # --- CSV ---
    csv_path = os.path.join(OUTPUT_DIR, f"balance_{ts}.csv")
    fieldnames = ["timestamp", "roll", "pitch", "imu_status",
                  "v_front", "v_back", "v_right", "v_left"]
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"CSV saved → {csv_path}")

    # --- compute settled averages (last SETTLE_WINDOW seconds) ---
    t_end   = float(rows[-1]["timestamp"])
    settled = [r for r in rows if float(r["timestamp"]) >= t_end - SETTLE_WINDOW]
    if settled:
        avg = {
            "v_front": sum(float(r["v_front"]) for r in settled) / len(settled),
            "v_back":  sum(float(r["v_back"])  for r in settled) / len(settled),
            "v_right": sum(float(r["v_right"]) for r in settled) / len(settled),
            "v_left":  sum(float(r["v_left"])  for r in settled) / len(settled),
        }
        print("\n--- Settled balance voltages (last 5 s average) ---")
        for k, v in avg.items():
            print(f"  {k}: {v:.4f} V")

        avg_path = os.path.join(OUTPUT_DIR, f"balance_avg_{ts}.txt")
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

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 7), sharex=True)

    ax1.plot(times, v_front, label="front")
    ax1.plot(times, v_back,  label="back")
    ax1.plot(times, v_right, label="right")
    ax1.plot(times, v_left,  label="left")
    ax1.axhline(BASE_VOLTAGE, color="gray", linestyle="--", linewidth=0.8, label="base")
    ax1.set_ylabel("Amplitude (Vpp)")
    ax1.set_title("Balance voltages over time")
    ax1.legend(loc="upper right")
    ax1.grid(True)

    ax2.plot(times, rolls,   label="roll",  color="tab:blue")
    ax2.plot(times, pitches, label="pitch", color="tab:red")
    ax2.axhline(0, color="gray", linestyle="--", linewidth=0.8)
    ax2.set_ylabel("Angle (deg)")
    ax2.set_xlabel("Time (s)")
    ax2.set_title("IMU roll & pitch")
    ax2.legend(loc="upper right")
    ax2.grid(True)

    fig.tight_layout()
    plot_path = os.path.join(OUTPUT_DIR, f"balance_plot_{ts}.png")
    fig.savefig(plot_path, dpi=150)
    print(f"Plot saved  → {plot_path}")
    plt.show()


if __name__ == "__main__":
    imu_t = threading.Thread(target=imu_thread, daemon=True)
    imu_t.start()
    print("IMU thread started. Waiting 2 s for first readings...")
    time.sleep(2)

    fgen_1 = FuncGen(ADDRESS_1)
    fgen_2 = FuncGen(ADDRESS_2)

    try:
        fgen_1.ch1.set_function("SQU")
        fgen_1.ch2.set_function("SQU")
        fgen_2.ch1.set_function("SQU")
        fgen_2.ch2.set_function("SQU")
        setFreqVoltPID(fgen_1, fgen_2, FREQUENCY,
                       [BASE_VOLTAGE] * 4, ["OFF"] * 4)

        rows = balance_loop(fgen_1, fgen_2)
        save_results(rows)

    finally:
        stop_event_imu.set()
        imu_t.join(timeout=2)
        fgen_1.close()
        fgen_2.close()
