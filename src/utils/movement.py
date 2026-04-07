import win32api
"""Manual movement profiles in physical corner order:
    [front-left, back-left, back-right, front-right]
"""

# def tilt_drone(voltage, initial_voltage):
#     """
#     Adjust the voltage values for actuators based on WASD key presses.
#     Gradually return voltages to initial values when no key is pressed.
#     """
#     # Start with the current voltage as the base
#     updated_voltage = voltage.copy()
# 
#     # Define the increment step for voltage adjustment
#     step = 0.25
# 
#     # Adjust voltages based on key presses
#     if win32api.GetKeyState(ord('W')) < 0:  # Forward: Reduce 1 & 2, Increase 3 & 4
#         updated_voltage[0] = max(voltage[0] - step, 0.5)
#         updated_voltage[1] = max(voltage[1] - step, 0.5)
#         updated_voltage[2] = min(voltage[2] + step, 3)
#         updated_voltage[3] = min(voltage[3] + step, 3)
#     if win32api.GetKeyState(ord('S')) < 0:  # Backward: Increase 1 & 2, Reduce 3 & 4
#         updated_voltage[0] = min(voltage[0] + step, 3)
#         updated_voltage[1] = min(voltage[1] + step, 3)
#         updated_voltage[2] = max(voltage[2] - step, 0.5)
#         updated_voltage[3] = max(voltage[3] - step, 0.5)
#     if win32api.GetKeyState(ord('A')) < 0:  # Left: Increase 1 & 4, Reduce 2 & 3
#         updated_voltage[0] = min(voltage[0] + step, 3)
#         updated_voltage[1] = max(voltage[1] - step, 0.5)
#         updated_voltage[2] = max(voltage[2] - step, 0.5)
#         updated_voltage[3] = min(voltage[3] + step, 3)
#     if win32api.GetKeyState(ord('D')) < 0:  # Right: Reduce 1 & 4, Increase 2 & 3
#         updated_voltage[0] = max(voltage[0] - step, 0.5)
#         updated_voltage[1] = min(voltage[1] + step, 3)
#         updated_voltage[2] = min(voltage[2] + step, 3)
#         updated_voltage[3] = max(voltage[3] - step, 0.5)
# 
#     # Adjust voltages for moving up and down
#     if win32api.GetKeyState(ord('Q')) < 0:  # Up: Increase all actuators
#         for i in range(4):
#             updated_voltage[i] = min(updated_voltage[i] + step, 3)  # Use updated_voltage for adjustments
#     if win32api.GetKeyState(ord('E')) < 0:  # Down: Decrease all actuators
#         for i in range(4):
#             updated_voltage[i] = max(updated_voltage[i] - step, 0.5)  # Use updated_voltage for adjustments
# 
#     # Gradually return voltages to initial values only for tilting movements
#     if not (win32api.GetKeyState(ord('W')) < 0 or win32api.GetKeyState(ord('S')) < 0 or
#             win32api.GetKeyState(ord('A')) < 0 or win32api.GetKeyState(ord('D')) < 0):
#         for i in range(4):
#             if updated_voltage[i] < initial_voltage[i]:
#                 updated_voltage[i] = min(updated_voltage[i] + step, initial_voltage[i])
#             elif updated_voltage[i] > initial_voltage[i]:
#                 updated_voltage[i] = max(updated_voltage[i] - step, initial_voltage[i])
# 
#     return updated_voltage

def tilt_drone(voltage, initial_voltage):
    """
    Adjust the voltage values for actuators based on WASD key presses.
    Implement forward, backward, left, right, upward, and downward movements.
    Return to the original stable position when no keys are pressed.
    """
    updated_voltage = initial_voltage.copy()
    max_v = 2.8
    low_v = 0.5
    high_v = min(max(initial_voltage) + 0.5, max_v)

    if win32api.GetKeyState(ord('W')) < 0:  # Forward: lower front [0,3], raise back [1,2]
        updated_voltage[0] = low_v
        updated_voltage[1] = high_v
        updated_voltage[2] = high_v
        updated_voltage[3] = low_v

    elif win32api.GetKeyState(ord('S')) < 0:  # Backward: raise front [0,3], lower back [1,2]
        updated_voltage[0] = high_v
        updated_voltage[1] = low_v
        updated_voltage[2] = low_v
        updated_voltage[3] = high_v

    elif win32api.GetKeyState(ord('A')) < 0:  # Left: raise left [0,1], lower right [2,3]
        updated_voltage[0] = high_v
        updated_voltage[1] = high_v
        updated_voltage[2] = low_v
        updated_voltage[3] = low_v

    elif win32api.GetKeyState(ord('D')) < 0:  # Right: lower left [0,1], raise right [2,3]
        updated_voltage[0] = low_v
        updated_voltage[1] = low_v
        updated_voltage[2] = high_v
        updated_voltage[3] = high_v

    elif win32api.GetKeyState(ord('Q')) < 0:  # Up: increase all actuators together
        for i in range(4):
            updated_voltage[i] = high_v

    elif win32api.GetKeyState(ord('E')) < 0:  # Down: decrease all actuators together
        for i in range(4):
            updated_voltage[i] = low_v

    return updated_voltage
