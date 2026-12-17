# Drone control system

Parameters as implemented in `src/main.py` and the modules it imports.

## Hardware interface

| Item | Value |
|---|---|
| Function generators | 2 x Tektronix AFG1062, two channels each |
| Waveform | Square, 1.75 MHz |
| Amplitude | 1.25 Vpp nominal, limited to 0.6-1.5 Vpp |
| Channels | FG1: CH1 back, CH2 front. FG2: CH1 left, CH2 right |
| Camera 1 (front) | 1280 x 720 px; lateral and height |
| Camera 2 (side) | 640 x 480 px requested; depth |
| IMU | MPU-6050, +/-8 g, 21 Hz bandwidth, 50 ms loop delay, 115200 baud |

## Sensing

- **Position:** CSRT tracker; error = box centre minus clicked target, in pixels.
- **Camera filter:** exponential smoothing, weight 0.35 for the new sample, then an 8 px subtractive deadband.
- **Attitude:** roll = atan2(ay, az) + 1.38 deg; pitch = atan2(-ax, sqrt(ay^2 + az^2)) - 3.78 deg; mean of the last 10 samples. The gyroscope is not used.
- **Level reference:** roll 149 deg, pitch 81 deg.

## Control

| Controller | Kp | Ki | Kd | Output limit | Deadband |
|---|---|---|---|---|---|
| Lateral, depth, height (per px) | 0.002 | 0.0005 | 0.001 | +/-0.2 Vpp | 8 px |
| Roll, pitch (per deg) | 0.001 | 0.001 | 0.002 | +/-0.25 Vpp | 2 deg |

Error integrals are limited to +/-5. With base amplitude V0:

```
front = V0 + height - depth   - pitch
back  = V0 + height + depth   + pitch
right = V0 + height + lateral + roll
left  = V0 + height - lateral - roll
```

Amplitudes are sent at most every 50 ms and logged at most every 100 ms. Manual keys bypass the controllers and set the selected transducers to 1.5 or 0.6 Vpp.

## Behaviour in the recorded runs

In the four runs in `data/drone_runs/`, the selected targets were usually far from the drone. The lateral error was at least 108 px, enough to hold the correction at its 0.2 Vpp limit, in 78-99% of the samples with camera 1 active. The drone was therefore mostly steered by the choice of target, and these runs do not show it settling at a target position. Manual override keys were not used. In run `20260430_193651`, IMU stabilization was on throughout, camera 1 control started about 36 s into the log and camera 2 control at about 110 s.

## Known issues

The control code is kept as it was used, so these are documented rather than changed.

1. **Left/right axis is inconsistent.** Camera control uses the right/left pair for lateral motion, but manual A/D uses front/back and W/S uses right/left.
2. **Depth sign is unverified.** With `CAMERA2_DEPTH_SIGN = 1` the correction may push the drone away from its target.
3. **Roll is not the drone's tilt angle.** A small tilt is magnified by 1/cos(pitch) in the roll value, with the pitch taken before the -3.78 deg offset: about 4 times at a reading of 71 deg and 11 times at 81 deg.
4. **The integral terms are very small:** at most 0.005 Vpp (attitude) and 0.0025 Vpp (position).
5. **Saved frames are not 30 fps.** Images are saved at 10 per second or fewer. Use the timestamps in the file names for timing, not the frame rate of a video made from them.
6. **`calibration.py` cannot drive the transducers as written:** its output states stay OFF throughout the sweep.
7. **Older scripts use outdated channel layouts.** `balance.py`, `linear_balance.py` and `camera_motion_probe.py` mix the channels as corners rather than sides, and `camera_motion_probe.py` lists the two function generators in the opposite order to `main.py`.
8. **The roll error does not wrap at +/-180 deg.** When the roll passes 180 deg and reads, for example, -166 deg, the error becomes -315 deg instead of +45 deg, and the roll correction saturates in the wrong direction. This affects 18 samples of run `20260430_190911` and 15 of run `20260430_193651`, about 1% of the samples with the outputs on.
9. **The level reference differs from the resting attitude.** Before lift-off, with the drone resting on the tank floor, the median readings in the four runs were 112-125 deg roll and 71-83 deg pitch, not 149 and 81 deg.
