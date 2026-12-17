# Data

| Folder | Contents |
|---|---|
| `car_videos/` | 12 top-view videos of the wheeled vehicle |
| `car_speed/` | Output of `analysis/car_speed.py`: summary, per-frame tracks and plot |
| `drone_runs/` | The last four drone runs (30 April 2026): both cameras, control log and plots |
| `drone_speed/` | Output of `analysis/drone_speed.py` for run `20260430_193651` |
| `resonance/` | Frequency sweeps of individual transducers; `SUMMARY.csv` lists every peak |
| `run_logs/` | 58 drone controller logs, 14-15 April 2026; `INDEX.csv` describes each |
| `balance/` | Three balance runs, 20 April 2026 |
| `pid_tuning/` | Plots and notes from early PID tests |

Not in the repository because of size: 53 earlier drone runs and the original PNG images (kept in `D:/Experiments HIFU`), raw test frames (about 12 GB), balance-run images (690 MB) and PID test videos (74 MB).

## Car videos

- Videos 04-12 are used for the speed results. Time is taken as 30 frames per second.
- **Videos 01-03 are sped-up copies; do not measure speed from them.** Video 01 is video 11 at 2x, 03 is video 11 at 4x, and 02 is video 08 at 4x.
- Scale: the 300 mm ruler in videos 02, 04, 05, 06, 08, 09 and 10. Videos 01, 03, 11 and 12 use the apparent gear size, which varies by about 5% between ruler videos.
- Video 07 has no ruler and strong glare. Its scale is assumed and the first 7 s are excluded.

In `car_speed/summary.csv`, `median_moving` and `p90_moving` use speeds of 2-40 mm/s. Faster motion is excluded: in videos 04 and 10 it is the vehicle falling or tumbling. In the track files, `detected` is 0 where the position was interpolated.

## Drone runs

Each run folder holds `camera1_front.mp4`, `camera2_side.mp4`, `run_log.csv` and the end-of-run plots. `tools/export_drone_runs.py` made the videos from the original images, one video frame per image.

- **Take times from `*_frames.csv`, not from the video frame rate.** Images were saved unevenly at about 8 per second; the CSV holds the save time of each one. `unix_time_s` uses the same clock as `timestamp` in the run log.
- A 30 fps version of run `20260430_193651` was made earlier. It plays about 3.7 times faster than real time.
- Scale of the front camera: 4.38 px/mm, from the 10 mm scale bar drawn on a frame of run `20260430_193651`. The side camera has no scale.
- Speeds cover the front camera's image plane only and are averaged over 0.5 s.

## Run logs

Amplitudes are function-generator settings in Vpp, roll and pitch are in degrees and `diff_x`/`diff_y` are pixel offsets from the target. `rows_imu_ok` in the index is the number of rows with a working IMU; in many logs it is low or zero. These logs were recorded with an earlier controller version, with lower amplitude limits than the current `main.py`.

## Resonance sweeps

Each sweep recorded the vertical displacement of the actuator in pixels while the frequency was swept up and down through 1.4-1.8 MHz and 2.3-2.6 MHz. `drive_v` is taken from the file name. Comments about unreliable runs are kept in the original text files.
