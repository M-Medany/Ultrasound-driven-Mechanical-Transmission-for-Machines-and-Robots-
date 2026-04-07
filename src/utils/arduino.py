from pyfirmata import Arduino
from utils.keyboard import key_6, key_7, key_8, key_9, win32api

# Setting up the connection to the arduino
board = Arduino("COM3")

# Initialising the pins
pin_6 = board.get_pin('d:6:o')
pin_7 = board.get_pin('d:7:o')
pin_8 = board.get_pin('d:8:o')
pin_9 = board.get_pin('d:9:o')

HIGH = True
LOW = False

def ArduinoPins():
    
    # Check for key presses to turn off relays
    if win32api.GetKeyState(key_6) < 0:
        print("Turning off relay on pin 6")
        pin_6.write(HIGH)
    else:
        pin_6.write(LOW)

    if win32api.GetKeyState(key_7) < 0:
        print("Turning off relay on pin 7")
        pin_7.write(HIGH)
    else:
        pin_7.write(LOW)

    if win32api.GetKeyState(key_8) < 0:
        print("Turning off relay on pin 8")
        pin_8.write(HIGH)
    else:
        pin_8.write(LOW)

    if win32api.GetKeyState(key_9) < 0:
        print("Turning off relay on pin 9")
        pin_9.write(HIGH)
    else:
        pin_9.write(LOW)