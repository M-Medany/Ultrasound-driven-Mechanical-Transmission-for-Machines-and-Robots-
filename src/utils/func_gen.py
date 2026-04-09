from utils.tektronix_func_gen import FuncGen
from utils.drone_map import physical_to_hardware, signal_label
from utils.keyboard import key_up, key_down, win32api

def setFreqVoltPID(fgen_1, fgen_2, frequency: list, voltage: list, output_states: list):
    """Apply physical-corner values to the wired function-generator channels.

    The input order is always:
        [front-left, back-left, back-right, front-right]
    """
    frequency_hw = physical_to_hardware(frequency)
    voltage_hw = physical_to_hardware(voltage)
    output_states_hw = physical_to_hardware(output_states)

    fgen_1.ch1.set_frequency(frequency_hw[0])
    fgen_1.ch2.set_frequency(frequency_hw[1])
    fgen_2.ch1.set_frequency(frequency_hw[2])
    fgen_2.ch2.set_frequency(frequency_hw[3])
    fgen_1.ch1.set_amplitude(voltage_hw[0])
    fgen_1.ch2.set_amplitude(voltage_hw[1])
    fgen_2.ch1.set_amplitude(voltage_hw[2])
    fgen_2.ch2.set_amplitude(voltage_hw[3])
    fgen_1.ch1.set_output(output_states_hw[0])
    fgen_1.ch2.set_output(output_states_hw[1])
    fgen_2.ch1.set_output(output_states_hw[2])
    fgen_2.ch2.set_output(output_states_hw[3])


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
