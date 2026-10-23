import csv
import os
import time


def _timestamp_label():
    return time.strftime("%Y%m%d_%H%M%S")


class RunLogger3D:
    """
    CSV logger for the 3-axis (lateral / depth / height) camera control loop.

    Camera 1 = front  →  cam1_diff_x (lateral), cam1_diff_y (height)
    Camera 2 = side   →  cam2_diff_x (depth / forward-back)
    """

    def __init__(self, output_dir="logs"):
        os.makedirs(output_dir, exist_ok=True)
        self.path = os.path.join(output_dir, f"run_log_{_timestamp_label()}.csv")
        self._fh = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(
            self._fh,
            fieldnames=[
                "timestamp",
                "action",
                "roll_pitch_pid_active",
                # Camera 1 = front (lateral + height), Camera 2 = side (depth)
                "cam1_active",
                "cam2_active",
                "cam1_diff_x",   # lateral pixel error  (left/right)
                "cam1_diff_y",   # height pixel error   (up/down)
                "cam2_diff_x",   # depth pixel error    (forward/back)
                "roll",
                "pitch",
                "roll_rel",
                "pitch_rel",
                "imu_status",
                "freq_front",
                "freq_back",
                "freq_right",
                "freq_left",
                "amp_front",
                "amp_back",
                "amp_right",
                "amp_left",
                "out_front",
                "out_back",
                "out_right",
                "out_left",
            ],
        )
        self._writer.writeheader()
        self._fh.flush()

    def log(self, row):
        self._writer.writerow(row)
        self._fh.flush()

    def close(self):
        if not self._fh.closed:
            self._fh.close()
