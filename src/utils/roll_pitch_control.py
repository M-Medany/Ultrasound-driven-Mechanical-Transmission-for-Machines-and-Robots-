MAX_V = 1.5
MIN_V = 0.6
MAX_STABILITY_CORRECTION = 0.25


def _clamp(value, min_value=MIN_V, max_value=MAX_V):
    return max(min(value, max_value), min_value)


def _limited_pid(pid, error, imu_dt):
    output = pid.compute(error, imu_dt)
    return max(min(output, MAX_STABILITY_CORRECTION), -MAX_STABILITY_CORRECTION)


def pitch_roll_stability(Voltage, roll, pitch, pid_controllers, imu_dt, TOLERANCE, base_voltage=None):
    """
    Keep the drone level using IMU roll/pitch feedback.

    Actuator order is [front, back, right, left].

    Roll > 0: right side low -> raise right, lower left.
    Roll < 0: left side low -> raise left, lower right.
    Pitch > 0: back side low -> raise back, lower front.
    Pitch < 0: front side low -> raise front, lower back.
    """
    base = base_voltage if base_voltage is not None else Voltage

    if abs(roll) > TOLERANCE:
        roll_correction = _limited_pid(pid_controllers[0], roll, imu_dt)
    else:
        pid_controllers[0].reset()
        roll_correction = 0.0

    if abs(pitch) > TOLERANCE:
        pitch_correction = _limited_pid(pid_controllers[1], pitch, imu_dt)
    else:
        pid_controllers[1].reset()
        pitch_correction = 0.0

    roll_mix = [0.0, 0.0, roll_correction, -roll_correction]
    pitch_mix = [-pitch_correction, pitch_correction, 0.0, 0.0]

    for i in range(4):
        Voltage[i] = _clamp(base[i] + roll_mix[i] + pitch_mix[i])


def pitch_roll_movement(Voltage, roll, pitch, pid_controllers, imu_dt, TOLERANCE, direction):
    """
    Move the drone in a specified direction by setting a target roll/pitch of +/-60 degrees.

    Actuator order is [front, back, right, left].
    """
    target_roll = 0
    target_pitch = 0
    if direction == "forward":
        target_pitch = -60
    elif direction == "backward":
        target_pitch = 60
    elif direction == "left":
        target_roll = -60
    elif direction == "right":
        target_roll = 60

    for i, pid in enumerate(pid_controllers):
        if target_roll != 0:
            error = target_roll - roll
            if abs(error) > TOLERANCE:
                if target_roll < 0:  # moving left: lower right, raise left
                    if i == 2:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] - pid_output)
                    elif i == 3:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] + pid_output)
                elif target_roll > 0:  # moving right: raise right, lower left
                    if i == 2:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] + pid_output)
                    elif i == 3:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] - pid_output)

        if target_pitch != 0:
            error = target_pitch - pitch
            if abs(error) > TOLERANCE:
                if target_pitch < 0:  # moving forward: lower front, raise back
                    if i == 0:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] - pid_output)
                    elif i == 1:
                        pid_output = pid.compute(-error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] + pid_output)
                elif target_pitch > 0:  # moving backward: raise front, lower back
                    if i == 0:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] + pid_output)
                    elif i == 1:
                        pid_output = pid.compute(error, imu_dt)
                        Voltage[i] = _clamp(Voltage[i] - pid_output)
