# Ultrasound Activated Multifunctional Amphibious Robotic Vehicles

Ultrasound actuation has revolutionized microscale robotic actuation, engineering, and applications, yet macroscale robotic actuation remains underdeveloped due to fundamental scaling limitations. Here, these limits are bypassed by using HIFU-generated streaming jets to actuate gears, converting linear acoustic momentum into rotational torque. This approach decouples actuation efficiency from object size, enabling millimeter- to centimeter-scale robotic systems.

By systematically optimizing transducer positioning and gear geometry, the platform demonstrates rapid rotation of millimeter- to centimeter-scale gears, rotational control with millimeter-scale spatial resolution, and programmable directionality. By integrating this rotation mechanism with gear transmission, the system supports a compact wireless centrifugal pump, a soft gripper, and an ultrasound-driven amphibious vehicle capable of terrestrial and aquatic locomotion.

This repository collects the code, control logic, calibration scripts, and experiment structure for that platform in a single maintained workspace.

## Project Layout

- `src/main.py`: main runtime for function generators, IMU, and camera tracking
- `src/calibration.py`: resonance and calibration utilities
- `src/camera_motion_probe.py`: directional camera-motion probing tool
- `src/utils/`: hardware, tracking, plotting, and control helpers
- `basic_readings/`: Arduino baseline sketches and sensor-side experiments
- `config/`: project configuration files
- `docs/`: notes and supporting documentation
- `test/`: archived experiment outputs and test artifacts

## Setup

1. Create and activate a Python virtual environment.
2. Install dependencies:

```powershell
pip install -r requirements.txt
```

## Running

Main control loop:

```powershell
python -u src/main.py
```

Calibration:

```powershell
python -u src/calibration.py
```

IMU test:

```powershell
python -u test_imu.py
```

## Repository Notes

- Generated captures, recordings, plots, Python caches, and local virtual environments are ignored by git.
- Large model weights such as `src/utils/dnn_model/yolov4.weights` are kept local and are not committed to GitHub by default.
