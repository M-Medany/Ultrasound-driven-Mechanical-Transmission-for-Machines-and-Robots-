"""Print the raw serial output of the IMU for ten seconds."""

import time

import serial

from mpu_imu import BAUD_RATE, SERIAL_PORT

DURATION_S = 10


def main():
    with serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=3) as port:
        time.sleep(2.5)  # opening the port resets the Arduino
        print(f"{SERIAL_PORT} opened, reading for {DURATION_S} seconds...")
        start = time.time()
        while time.time() - start < DURATION_S:
            line = port.readline().decode("utf-8", errors="ignore").strip()
            if line:
                print(repr(line))
    print("Done")


if __name__ == "__main__":
    main()
