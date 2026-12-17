import serial
import time

try:
    s = serial.Serial('COM4', 115200, timeout=3)
    time.sleep(2.5)
    print("COM4 opened, reading for 10 seconds...")
    start = time.time()
    while time.time() - start < 10:
        line = s.readline().decode('utf-8', errors='ignore').strip()
        if line:
            print(repr(line))
    s.close()
    print("Done")
except Exception as e:
    print(f"Error: {e}")
