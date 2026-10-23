PHYSICAL_ORDER = ("front", "back", "right", "left")

# Control code uses physical corner order everywhere:
#     index 0 -> front
#     index 1 -> back
#     index 2 -> right
#     index 3 -> left
#
# Hardware wiring (verified 2026-04-30, looking from front camera):
#     back   -> FG1 channel 1
#     front  -> FG1 channel 2
#     left   -> FG2 channel 1
#     right  -> FG2 channel 2
#
# The function-generator write order is fixed as:
#     [FG1-CH1, FG1-CH2, FG2-CH1, FG2-CH2]
CORNER_TO_HW_SLOT = {
    "back":  0,   # FG1 CH1
    "front": 1,   # FG1 CH2
    "left":  2,   # FG2 CH1
    "right": 3,   # FG2 CH2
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
