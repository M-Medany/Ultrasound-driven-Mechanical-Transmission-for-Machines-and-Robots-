# Ultrasound Activated Multifunctional Amphibious Robotic Vehicles

Cleaned project workspace for the ultrasound-actuated robotic vehicle platform.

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

## Notes

- This repository is intended to replace older scattered working copies with one maintainable project.
- Generated captures, recordings, plots, Python caches, and local virtual environments are ignored by git.
- Large model weights such as `src/utils/dnn_model/yolov4.weights` are kept local and are not committed to GitHub by default.
