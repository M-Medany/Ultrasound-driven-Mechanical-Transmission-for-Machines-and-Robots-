# Ultrasound-Activated Multifunctional Amphibious Robotic Vehicles

Code and data for the manuscript *Ultrasound-driven Mechanical Transmission for Machines and Robots*: machines and robots powered by high-intensity focused ultrasound (HIFU), including wheeled vehicles and a four-thruster submersible.

## About the paper

Conventional machines carry power from a motor to where it is needed through gears, belts and shafts. The paper shows that focused ultrasound can supply that power without contact, for places where cables, pneumatic lines or drive shafts are impractical, such as sealed fluid-handling devices, untethered robots and implants.

A focused ultrasound beam in water gives two mechanical outputs:

- **Thrust.** The beam drives a jet of liquid, and the reaction force pushes the transducer the other way. A transducer therefore works as a thruster with no moving parts.
- **Rotation.** A beam aimed to one side of the axis of a submerged gear loads the gear unevenly and turns it. The side of the offset sets the direction of rotation and its size sets the speed; a beam aimed at the axis gives no rotation. The gear is a passive 3D-printed part with no wires, magnets or drive shaft.

Compound gears then carry the rotation to other parts of the machine, where the gear ratio sets speed and torque. The work is done away from the ultrasound beam, and can be done outside the water. One actuation method can therefore serve several functions, each set by the mechanical design.

The paper demonstrates this with:

- a single gear that mixes liquid, a two-finger gripper and a pump whose rotor is driven through its housing;
- an underwater wheeled vehicle with two gear trains, steered by driving the left and right sides unequally;
- a submersible with four ultrasound thrusters, which ascends, moves sideways and hovers under feedback from two cameras and an inertial measurement unit;
- a remotely operated vehicle that combines the four thrusters, the gear-driven wheels and a plug-in pump module;
- a wheeled vehicle that drives on dry land, in which a gear in a small water-filled chamber turns wheels outside the water.

This repository holds the control software of the submersible, which the code calls the drone, the speed analysis of the wheeled vehicle and the submersible, and the electrical and rotational characterization of the transducers and gears. The acoustic simulations in the paper are not part of it.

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

The reference to the accompanying paper, *Ultrasound-driven Mechanical Transmission for Machines and Robots*, will be added here once it is published.

## License

Copyright (C) 2026 Mahmoud Medany and contributors.

The code is released under the [GNU General Public License v3.0](LICENSE). `src/utils/tektronix_func_gen.py` is a modified copy of [tektronix-func-gen](https://github.com/asvela/tektronix-func-gen) by Andreas Svela, used under the MIT License included in that file.

The data and figures in `data/`, `characterization/data/` and `characterization/figures/` are released under the [Creative Commons Attribution 4.0 International License (CC BY 4.0)](https://creativecommons.org/licenses/by/4.0/).
