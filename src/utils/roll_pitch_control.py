MAX_V = 2.8
MIN_V = 1.001


def pitch_roll_stability(Voltage, roll, pitch, pid_controllers, imu_dt, TOLERANCE):
    """
    Keep the drone level using IMU roll/pitch feedback.
    Increasing amplitude on one wing lifts it; decreasing lowers it.

    Actuator layout:
        0 (front-left)   3 (front-right)
        1 (back-left)    2 (back-right)

    Roll > 0: right side low  → raise right [2,3], lower left [0,1]
    Roll < 0: left side low   → raise left  [0,1], lower right [2,3]
    Pitch > 0: back side low  → raise back  [1,2], lower front [0,3]
    Pitch < 0: front side low → raise front [0,3], lower back  [1,2]
    """
    for i, pid in enumerate(pid_controllers):
        if abs(roll) > TOLERANCE:
            if roll > 0:  # right side low: raise right, lower left
                if i in [0, 1]:
                    pid_output = pid.compute(roll, imu_dt)
                    Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)
                elif i in [2, 3]:
                    pid_output = pid.compute(roll, imu_dt)
                    Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
            elif roll < 0:  # left side low: raise left, lower right
                if i in [0, 1]:
                    pid_output = pid.compute(-roll, imu_dt)
                    Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
                elif i in [2, 3]:
                    pid_output = pid.compute(-roll, imu_dt)
                    Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)

        if abs(pitch) > TOLERANCE:
            if pitch > 0:  # back side low: raise back, lower front
                if i in [0, 3]:
                    pid_output = pid.compute(pitch, imu_dt)
                    Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)
                elif i in [1, 2]:
                    pid_output = pid.compute(pitch, imu_dt)
                    Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
            elif pitch < 0:  # front side low: raise front, lower back
                if i in [0, 3]:
                    pid_output = pid.compute(-pitch, imu_dt)
                    Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
                elif i in [1, 2]:
                    pid_output = pid.compute(-pitch, imu_dt)
                    Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)

def pitch_roll_movement(Voltage, roll, pitch, pid_controllers, imu_dt, TOLERANCE, direction):
    """
    Move the drone in a specified direction by setting a target roll/pitch of ±60 degrees
    and applying PID control toward that target.
    """
    target_roll = 0
    target_pitch = 0
    if direction == 'forward':
        target_pitch = -60
    elif direction == 'backward':
        target_pitch = 60
    elif direction == 'left':
        target_roll = -60
    elif direction == 'right':
        target_roll = 60

    for i, pid in enumerate(pid_controllers):
        if target_roll != 0:
            error = target_roll - roll
            if abs(error) > TOLERANCE:
                if target_roll < 0:  # moving left: lower left [0,1], raise right [2,3]
                    if i in [0, 1]:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)
                    elif i in [2, 3]:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
                elif target_roll > 0:  # moving right: raise left [0,1], lower right [2,3]
                    if i in [0, 1]:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
                    elif i in [2, 3]:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)

        if target_pitch != 0:
            error = target_pitch - pitch
            if abs(error) > TOLERANCE:
                if target_pitch < 0:  # moving forward: lower front [0,3], raise back [1,2]
                    if i in [0, 3]:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)
                    elif i in [1, 2]:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
                elif target_pitch > 0:  # moving backward: raise front [0,3], lower back [1,2]
                    if i in [0, 3]:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] + pid_output, MAX_V), MIN_V)
                    elif i in [1, 2]:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = max(min(Voltage[i] - pid_output, MAX_V), MIN_V)

