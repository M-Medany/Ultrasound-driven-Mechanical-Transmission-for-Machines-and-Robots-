import serial
import time

SERIAL_PORT = 'COM7'   # Replace with your HC-05 COM port
BAUD_RATE = 115200  # Common baud rate for HC-05

def read_bluetooth():
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        time.sleep(2)  # Wait for connection to stabilize
        print(f"Connected to {SERIAL_PORT} at {BAUD_RATE} baud.\n")

        while True:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                print("Received:", line)

    except serial.SerialException as e:
        print("Serial error:", e)
    except KeyboardInterrupt:
        print("Stopped by user.")
    finally:
        if 'ser' in locals() and ser.is_open:
            ser.close()

if __name__ == "__main__":
    read_bluetooth()
