# Ultrasound-Activated Multifunctional Amphibious Robotic Vehicles

Code and data for macroscale robots driven by streaming jets from high-intensity focused ultrasound (HIFU): a wheeled amphibious vehicle and a four-transducer underwater drone.

Ultrasound actuation has revolutionized microscale robotics, yet macroscale ultrasound actuation remains underdeveloped because of fundamental scaling limitations. Here, HIFU-generated streaming jets turn gears, converting linear acoustic momentum into rotational torque. This decouples actuation efficiency from object size and enables millimeter- to centimeter-scale robotic systems, including a wireless centrifugal pump, a soft gripper and an amphibious vehicle.

![Two cameras and an IMU feed a PC controller, which sets the drive amplitude of four HIFU transducers](figures/camera_imu_setup_preview.png)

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
| `characterization/` | Transducer impedance and rotor speed: data, scripts and figures ([details](characterization/README.md)) |
| `tools/export_drone_runs.py` | Packs saved drone images into videos with frame times |
| `tools/test_imu_serial.py` | Prints raw IMU serial lines |
| `data/` | Raw and processed data, described in [data/README.md](data/README.md) |
| `docs/control_system.md` | Control parameters, equations and [known issues](docs/control_system.md#known-issues) |
| `figures/` | Source and output of the setup schematic above |

`src/` also holds earlier and alternative scripts that `main.py` does not use: `main_xyz_control.py`, `balance.py`, `balance_with_tracking.py`, `linear_balance.py`, `calibration.py`, `camera_motion_probe.py`, `utils/read_bluetooth.py` and `utils/video_capture.py`.

## Setup

Requires Python 3.10 or later.

```powershell
git clone https://github.com/M-Medany/Ultrasound-Activated-Multifunctional-Amphibious-Robotic-Vehicles.git
cd Ultrasound-Activated-Multifunctional-Amphibious-Robotic-Vehicles
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt -r characterization/requirements.txt
```

## Reproducing the analysis

No hardware is needed. Each script overwrites its output in the repository.

```powershell
python analysis/car_speed.py
python analysis/drone_speed.py
python analysis/summarize_data.py
python characterization/plot_hifu_impedance.py
python characterization/plot_rotor_speed.py
```

To track a video by hand, run `python analysis/car_tracking.py data/car_videos/video_04.mp4`, draw a box around the vehicle and press Enter.

## Running the drone

The controller runs on Windows, because it reads the keyboard through `pywin32`. It needs:

- two Tektronix AFG1062 function generators on USB and a VISA driver, such as NI-VISA;
- four HIFU transducers with drive amplifiers, connected as listed in [docs/control_system.md](docs/control_system.md#hardware-interface);
- an MPU-6050 on an Arduino running `firmware/basic_readings/`;
- two USB cameras, facing the front and the side of the tank.

Set the serial port in `src/mpu_imu.py` and the function-generator addresses in `src/main.py` (`python src/utils/address.py` lists them), then:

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

**Roll and pitch are sensor angles, not the tilt of the drone.** They are not zero when the drone is level, because of the way the IMU is mounted. The controller subtracts a level reference of 149° roll and 81° pitch; set `ROLL_BASELINE_DEG` and `PITCH_BASELINE_DEG` to the readings of your own drone when level.

## Citation

The reference to the accompanying paper will be added here once it is published.

## License

Copyright (C) 2026 Mahmoud Medany and contributors.

The code is released under the [GNU General Public License v3.0](LICENSE). `src/utils/tektronix_func_gen.py` is a modified copy of [tektronix-func-gen](https://github.com/asvela/tektronix-func-gen) by Andreas Svela, used under the MIT License included in that file.

The data and figures in `data/`, `figures/`, `characterization/data/` and `characterization/figures/` are released under the [Creative Commons Attribution 4.0 International License (CC BY 4.0)](https://creativecommons.org/licenses/by/4.0/).
