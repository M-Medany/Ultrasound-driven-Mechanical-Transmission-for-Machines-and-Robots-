PHYSICAL_ORDER = ("front", "back", "right", "left")

# Control code uses physical corner order everywhere:
#     index 0 -> front
#     index 1 -> back
#     index 2 -> right
#     index 3 -> left
#
# Hardware wiring from the side/front view:
#     front  -> function generator 2, channel 1
#     back   -> function generator 2, channel 2
#     right  -> function generator 1, channel 2
#     left   -> function generator 1, channel 1
#
# The function-generator write order is fixed as:
#     [FG1-CH1, FG1-CH2, FG2-CH1, FG2-CH2]
CORNER_TO_HW_SLOT = {
    "left": 0,
    "right": 1,
    "front": 2,
    "back": 3,
}

SIGNAL_LABELS = {
    1: "front",
    2: "back",
    3: "right",
    4: "left",
}


def physical_to_hardware(values):
    """Convert [front, back, right, left] into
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
