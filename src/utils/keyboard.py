import win32api  # For detecting key presses
from utils.drone_map import signal_label

Frequency_bool = False
Voltage_bool = False
pid_change = False  # Flag to indicate if PID constants need to be changed
# Helps to avoid multiple toggles with a single key press
frequency_toggle_pressed = False
voltage_toggle_pressed = False
power_toggle_pressed = False
signal_toggle_pressed = [False, False, False, False]  # Toggle states for the 4 supported signal selection keys
pid_toggle_pressed = False
pid_mode_toggle_pressed = False  # Helps to avoid multiple toggles with a single key press
selected_signal = 1  # Default signal
output_states = ["OFF", "OFF", "OFF", "OFF"]  # Start safe; press Space to enable all HIFUs.
pid_mode = "voltage"  # Default PID control mode

# Define keys for increasing frequency and voltage
key_up = 0x26  # Up arrow key
key_down = 0x28  # Down arrow key
key_toggle_frequency = 0x46  # Key 'F'
key_toggle_voltage = 0x56  # Key 'V'

# Define keys for selecting signal
key_1 = 0x31  # Key '1'
key_2 = 0x32  # Key '2'
key_3 = 0x33  # Key '3'
key_4 = 0x34  # Key '4'
# Define key to toggle power
key_toggle_power = 0x20  # Space key

# Define key to change PID constants "u"
key_change_pid = 0x55  # Key 'U'
# Define key to toggle PID control mode
key_toggle_pid_mode = 0x4D  # Key 'M'
# Define key to terminate the while loop
key_terminate = 0x1B  # ESC key


def CheckKeyPresses():
    global Frequency_bool, Voltage_bool, frequency_toggle_pressed, voltage_toggle_pressed, power_toggle_pressed
    global signal_toggle_pressed, selected_signal, output_states, pid_change, pid_toggle_pressed, pid_mode, pid_mode_toggle_pressed
    # Check for key presses to toggle frequency and voltage
    if win32api.GetKeyState(key_toggle_frequency) < 0:
        if not frequency_toggle_pressed:
            Frequency_bool = not Frequency_bool
            frequency_toggle_pressed = True
            print(f"Frequency toggled {'on' if Frequency_bool else 'off'}")
    else:
        frequency_toggle_pressed = False

    if win32api.GetKeyState(key_toggle_voltage) < 0:
        if not voltage_toggle_pressed:
            Voltage_bool = not Voltage_bool
            voltage_toggle_pressed = True
            print(f"Voltage toggled {'on' if Voltage_bool else 'off'}")
    else:
        voltage_toggle_pressed = False
    
    # Check for key presses to toggle power
    if win32api.GetKeyState(key_toggle_power) < 0:
        if not power_toggle_pressed:
            # Toggle all HIFUs together. Individual number keys still choose
            # which physical direction is selected for voltage/frequency edits.
            next_state = "ON" if any(state == "OFF" for state in output_states) else "OFF"
            output_states = [next_state, next_state, next_state, next_state]
            power_toggle_pressed = True
            print(f"Power for all HIFUs toggled to {next_state}")
    else:
        power_toggle_pressed = False

    # Check for key presses to select signal
    if win32api.GetKeyState(key_1) < 0:
        if not signal_toggle_pressed[0]:
            selected_signal = 1
            signal_toggle_pressed = [True, False, False, False]
            print(f"{signal_label(selected_signal)} selected")
    else:
        signal_toggle_pressed[0] = False

    if win32api.GetKeyState(key_2) < 0:
        if not signal_toggle_pressed[1]:
            selected_signal = 2
            signal_toggle_pressed = [False, True, False, False]
            print(f"{signal_label(selected_signal)} selected")
    else:
        signal_toggle_pressed[1] = False

    if win32api.GetKeyState(key_3) < 0:
        if not signal_toggle_pressed[2]:
            selected_signal = 3
            signal_toggle_pressed = [False, False, True, False]
            print(f"{signal_label(selected_signal)} selected")
    else:
        signal_toggle_pressed[2] = False

    if win32api.GetKeyState(key_4) < 0:
        if not signal_toggle_pressed[3]:
            selected_signal = 4
            signal_toggle_pressed = [False, False, False, True]
            print(f"{signal_label(selected_signal)} selected")
    else:
        signal_toggle_pressed[3] = False

    # Does user want to change PID constants?
    if win32api.GetKeyState(key_change_pid) < 0:
        if not pid_toggle_pressed:
            pid_change = not pid_change  # Toggle PID control on/off
            pid_toggle_pressed = True
            print(f"PID control {'enabled' if pid_change else 'disabled'}")
    else:
        pid_toggle_pressed = False

    # Check for key press to toggle PID control mode
    if win32api.GetKeyState(key_toggle_pid_mode) < 0:
        if not pid_mode_toggle_pressed:
            pid_mode = "frequency" if pid_mode == "voltage" else "voltage"
            pid_mode_toggle_pressed = True
            print(f"PID control mode toggled to {pid_mode}")
    else:
        pid_mode_toggle_pressed = False

    return Frequency_bool, Voltage_bool, selected_signal, output_states, pid_change, pid_mode

def toggle_roll_pitch_pid():
    """
    Check if the 'R' key is pressed to toggle the roll and pitch PID control loop.
    """
    return win32api.GetKeyState(ord('R')) < 0
