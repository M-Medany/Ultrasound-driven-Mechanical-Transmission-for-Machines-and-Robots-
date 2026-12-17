# Ultrasound Activated Multifunctional Amphibious Robotic Vehicles

Code and data for macroscale robots driven by high-intensity focused ultrasound (HIFU) streaming jets: a wheeled amphibious vehicle and a four-transducer underwater drone.

Ultrasound actuation has revolutionized microscale robotics, yet macroscale ultrasound actuation remains underdeveloped because of fundamental scaling limitations. Here, HIFU-generated streaming jets turn gears, converting linear acoustic momentum into rotational torque. This decouples actuation efficiency from object size and enables millimeter- to centimeter-scale robotic systems, including a wireless centrifugal pump, a soft gripper and an amphibious vehicle.

## Contents

| Path | What it is |
|---|---|
| `src/main.py` | **Drone controller**: two cameras, IMU and four HIFU channels |
| `src/utils/` | Function-generator driver, tracking, PID, mixing, logging |
| `firmware/basic_readings/` | Arduino sketch that streams MPU-6050 acceleration |
| `analysis/car_speed.py` | Vehicle speed from the top-view videos |
| `analysis/drone_speed.py` | Drone speed from the front camera |
| `analysis/car_tracking.py` | Interactive tracking of one video |
| `analysis/summarize_data.py` | Builds the index tables in `data/` |
| `tools/export_drone_runs.py` | Packs saved drone images into videos with frame times |
| `tools/test_imu_serial.py` | Prints raw IMU serial lines |
| `data/` | Raw and processed data, described in [data/README.md](data/README.md) |
| `docs/control_system.md` | Control parameters, equations and known issues |

Earlier and alternative scripts in `src/`, not used by `main.py`: `main_xyz_control.py`, `balance.py`, `balance_with_tracking.py`, `linear_balance.py`, `calibration.py`, `camera_motion_probe.py`, `imu.py`, `utils/mpu_imu.py`, `utils/arduino.py`, `utils/read_bluetooth.py`, `utils/video_capture.py`.

## Setup

Control requires Windows (keyboard input uses `pywin32`) and a VISA driver for the function generators. The analysis scripts need only OpenCV, NumPy and Matplotlib.

```powershell
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Running the drone

Set the serial port in `src/mpu_imu.py` and the function-generator addresses in `src/main.py`, then:

```powershell
python -u src/main.py       # cameras and IMU
.\run_no_camera.ps1         # IMU only
```

| Key | Action |
|---|---|
| Space | All transducers on/off (they start off) |
| B, then click | Draw a box around the drone, then set its target (in each camera window) |
| R | Roll/pitch stabilization on/off |
| W A S D Q E | Manual override |
| V or F, 1-4, arrows | Adjust amplitude or frequency of one channel |
| Esc | Stop and switch outputs off |

Each run writes logs, images and plots to `experiments/experiment_<timestamp>/`.

## Reproducing the analysis

```powershell
python analysis/car_speed.py
python analysis/drone_speed.py
python analysis/summarize_data.py
```

## Third-party code

- `src/utils/tektronix_func_gen.py` is based on [tektronix-func-gen](https://github.com/asvela/tektronix-func-gen) (MIT).
- `src/utils/dnn_model/` holds YOLOv4 configuration files. The weights are not included and `main.py` does not use them.
