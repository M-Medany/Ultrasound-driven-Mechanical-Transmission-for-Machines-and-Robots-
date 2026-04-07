PHYSICAL_ORDER = ("front_left", "back_left", "back_right", "front_right")

# Control code uses physical corner order everywhere:
#     index 0 -> front-left
#     index 1 -> back-left
#     index 2 -> back-right
#     index 3 -> front-right
#
# Hardware wiring reported from the camera/front view:
#     front-right -> function generator 1, channel 2
#     back-right  -> function generator 2, channel 2
#     front-left  -> function generator 2, channel 1
#     back-left   -> function generator 1, channel 1
#
# The function-generator write order is fixed as:
#     [FG1-CH1, FG1-CH2, FG2-CH1, FG2-CH2]
CORNER_TO_HW_SLOT = {
    "back_left": 0,
    "front_right": 1,
    "front_left": 2,
    "back_right": 3,
}

SIGNAL_LABELS = {
    1: "front-left",
    2: "back-left",
    3: "back-right",
    4: "front-right",
}


def physical_to_hardware(values):
    """Convert [front-left, back-left, back-right, front-right] into
    [FG1-CH1, FG1-CH2, FG2-CH1, FG2-CH2].
    """
    if len(values) != 4:
        raise ValueError(f"Expected 4 values, got {len(values)}")

    hardware_values = [None] * 4
    for index, corner in enumerate(PHYSICAL_ORDER):
        hardware_values[CORNER_TO_HW_SLOT[corner]] = values[index]
    return hardware_values


def signal_label(signal_number):
    return SIGNAL_LABELS.get(signal_number, f"signal {signal_number}")
