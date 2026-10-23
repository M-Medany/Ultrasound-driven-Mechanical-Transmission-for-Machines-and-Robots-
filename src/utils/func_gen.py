import time

from utils.tektronix_func_gen import FuncGen
from utils.drone_map import physical_to_hardware, signal_label
from utils.keyboard import key_up, key_down, win32api

DEVICE_MIN_AMPLITUDE_VPP = 0.002
OUTPUT_ENABLE_STAGGER_SECONDS = 1.0
_last_output_states_hw = ["OFF", "OFF", "OFF", "OFF"]
_last_frequency_hw     = [None, None, None, None]
_last_voltage_hw       = [None, None, None, None]


def _safe_output_off(channels):
    for channel in channels:
        try:
            channel.set_output("OFF")
        except Exception:
            pass


def setFreqVoltPID(fgen_1, fgen_2, frequency: list, voltage: list, output_states: list):
    """Apply physical-corner values to the wired function-generator channels.

    The input order is always:
        [front, back, right, left]

    Only writes to hardware when a value has actually changed, cutting VISA
    round-trips from 8 per call down to only the changed channels.
    """
    frequency_hw = physical_to_hardware(frequency)
    voltage_hw = physical_to_hardware(voltage)
    output_states_hw = physical_to_hardware(output_states)
    global _last_output_states_hw, _last_frequency_hw, _last_voltage_hw

    channels = [fgen_1.ch1, fgen_1.ch2, fgen_2.ch1, fgen_2.ch2]
    desired_states_hw = [
        "OFF" if amp <= 0 else state
        for amp, state in zip(voltage_hw, output_states_hw)
    ]

    try:
        for i, (channel, freq, amp) in enumerate(zip(channels, frequency_hw, voltage_hw)):
            clamped_amp = max(amp, DEVICE_MIN_AMPLITUDE_VPP)
            if freq != _last_frequency_hw[i]:
                channel.set_frequency(freq)
                _last_frequency_hw[i] = freq
            if clamped_amp != _last_voltage_hw[i]:
                channel.set_amplitude(clamped_amp)
                _last_voltage_hw[i] = clamped_amp

        for channel, desired_state in zip(channels, desired_states_hw):
            if desired_state == "OFF":
                channel.set_output("OFF")

        for index, (channel, desired_state, previous_state) in enumerate(
            zip(channels, desired_states_hw, _last_output_states_hw)
        ):
            if desired_state != "ON":
                continue
            if previous_state == "ON":
                continue
            channel.set_output("ON")
            if index < len(channels) - 1 and any(
                state == "ON" and prev != "ON"
                for state, prev in zip(desired_states_hw[index + 1:], _last_output_states_hw[index + 1:])
            ):
                time.sleep(OUTPUT_ENABLE_STAGGER_SECONDS)

        _last_output_states_hw = desired_states_hw.copy()
    except Exception:
        _safe_output_off(channels)
        _last_output_states_hw = ["OFF", "OFF", "OFF", "OFF"]
        _last_frequency_hw     = [None, None, None, None]
        _last_voltage_hw       = [None, None, None, None]
        raise


# def SetFreqVolt(fgen_1, fgen_2, frequency: list, voltage: list, output_states: list, selected_signal: int):
#     """Set the frequency and voltage of the function generators"""
#     fgen = fgen_1 if selected_signal in [1, 2] else fgen_2
#     channel = fgen.ch1 if selected_signal in [1, 3] else fgen.ch2

#     channel.set_function("SQU")
#     channel.set_frequency(frequency[selected_signal - 1])
#     channel.set_amplitude(voltage[selected_signal - 1])
#     # Ensure the output state is correctly set
#     if output_states[selected_signal - 1] == "ON":
#         channel.set_output("ON")
#         print("Output is ON")
#     else:
#         channel.set_output("OFF")
#         print("Output is OFF")

def ControlSignal(Frequency, Voltage, Frequency_bool, Voltage_bool, selected_signal, initial_voltage):
    """Control the signal frequency and voltage"""
    
    # Must toggle on F or V in order to increase/decrease frequency or voltage, then can incremenet with arrow keys
    if Frequency_bool:
        if win32api.GetKeyState(key_up) < 0:
            print(f"Increasing frequency of {signal_label(selected_signal)}")
            Frequency[selected_signal - 1] = min(Frequency[selected_signal - 1] + 10000, 3000000)
            print(f"Increasing frequency to {Frequency[selected_signal - 1]}")
        elif win32api.GetKeyState(key_down) < 0:
            print(f"Decreasing frequency of {signal_label(selected_signal)}")
            Frequency[selected_signal - 1] -= 10000
            print(f"Decreasing frequency to {Frequency[selected_signal - 1]}")
    elif Voltage_bool:
        if win32api.GetKeyState(key_up) < 0:
            print(f"Increasing voltage of {signal_label(selected_signal)}")
            Voltage[selected_signal - 1] = Voltage[selected_signal - 1] + 0.1
            initial_voltage = Voltage.copy()
            print(f"Increasing voltage to {Voltage[selected_signal - 1]}")
        elif win32api.GetKeyState(key_down) < 0:
            print(f"Decreasing voltage of {signal_label(selected_signal)}")
            Voltage[selected_signal - 1] = Voltage[selected_signal - 1] - 0.1
            initial_voltage = Voltage.copy()
            print(f"Decreasing voltage to {Voltage[selected_signal - 1]}")

    return Frequency, Voltage, initial_voltage
