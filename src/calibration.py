# Code to try and calibrate the frequency to make sure it's at resonance
import time
import win32api
from utils.tektronix_func_gen import FuncGen
from utils.keyboard import CheckKeyPresses, key_terminate
from utils.func_gen import ControlSignal, setFreqVoltPID
from utils.pid_control import PIDController
from utils.object_tracking import object_tracking, data_lock, shared_data, stop_event 
import matplotlib.pyplot as plt
import threading

Address_1 = "USB0::0x0699::0x0353::2448039::INSTR"
Address_2 = "USB0::0x0699::0x0353::2425066::INSTR"
Frequency = [1750000, 1750000, 1750000, 1750000]  # List for 4 signals
prev_freq = Frequency.copy()
Voltage = [0.95, 0.95, 0.95, 0.95]  # Keep calibration inside the safe water-vehicle range.
prev_volt = Voltage.copy()
output_states = ["OFF", "OFF", "OFF", "OFF"]  # Start safe; enable outputs intentionally.
prev_output_states = output_states.copy()

start_time = time.time()

# Initialising parameters

max_height = 0
resonance_frequency = 0

# Initialize data for plotting
position_history = []  # List to store position (diff_y) history
frequency_history = []  # List to store frequency history

def plot_results(position_history, frequency_history):
    """Custom function to plot position and frequency history with dual y-axes and save the graph."""
    fig, ax1 = plt.subplots(figsize=(10, 5))

    # Plot position on the left y-axis
    ax1.set_xlabel("Time Step")
    ax1.set_ylabel("Position (|diff_y|)", color="blue")
    ax1.plot(position_history, label="Position (|diff_y|)", color="blue")
    ax1.tick_params(axis="y", labelcolor="blue")

    # Plot frequency on the right y-axis
    ax2 = ax1.twinx()
    ax2.set_ylabel("Frequency (Hz)", color="orange")
    ax2.plot(frequency_history, label="Frequency (Hz)", color="orange", linestyle="--")
    ax2.tick_params(axis="y", labelcolor="orange")

    # Add title and layout
    plt.title("Position and Frequency History")
    fig.tight_layout()

    # Save the graph to a file
    plt.savefig("frequency_position_graph.png")
    print("Graph saved as 'frequency_position_graph.png'.")

    plt.show()

def findResonanceFrequency():
    """Find the resonance frequency of a single actuator by sweeping down through a range of frequencies."""
    global max_height, resonance_frequency

    # Start object tracking in a separate thread immediately
    tracking_thread = threading.Thread(target=object_tracking, daemon=True)
    tracking_thread.start()

    # Wait for a specific button press (Spacebar) before starting the frequency sweep
    print("Press the 'Spacebar' key to start sweeping frequencies.")
    while True:
        if win32api.GetKeyState(0x20) < 0:  # 0x20 is the virtual key code for the Spacebar
            print("Spacebar detected. Starting frequency sweep...")
            break
        time.sleep(0.1)  # Avoid busy-waiting

    max_height = 0
    resonance_frequency = 0

    try:
        # Define frequency ranges
        frequency_ranges = [
            (1400000, 1800000),  # Start and end of range 1
            (2300000, 2650000)   # Start and end of range 2
        ]

        for start_freq, end_freq in frequency_ranges:
            step_size = 15000  # Initial step size (slightly faster increment)
            prev_diff_y = 0  # Track the previous position for dynamic step adjustment
            stability_counter = 0  # Counter to track stable position changes

            # Sweep frequencies down
            frequency = end_freq
            while frequency >= start_freq:
                # Check if ESC key is pressed to exit the sweep
                if win32api.GetKeyState(0x1B) < 0:  # 0x1B is the virtual key code for ESC
                    print("Exiting frequency sweep...")
                    break

                # Set the frequency on the function generator
                print(f"Setting frequency to {frequency} Hz...")
                setFreqVoltPID(fgen_1, fgen_2, [frequency] * 4, Voltage, output_states)  # Update all channels
                time.sleep(0.15)  # Wait for 150ms to stabilize before measuring position

                with data_lock:
                    diff_y = abs(shared_data["diff_y"])  # Use absolute value of "diff_y" for position tracking

                # Record data for plotting
                position_history.append(diff_y)
                frequency_history.append(frequency)

                # Adjust step size dynamically based on position change
                delta_position = abs(diff_y - prev_diff_y)
                if delta_position > 3:  # Reduced threshold for significant change
                    step_size = max(2000, step_size // 2)  # Reduce step size but keep it above 2000
                    stability_counter = 0  # Reset stability counter
                    print(f"Significant position change detected. Reducing step size to {step_size} Hz.")
                else:
                    stability_counter += 1
                    if stability_counter >= 3:  # Gradually increase step size after stability
                        step_size = min(10000, step_size + 1000)  # Increase step size slightly faster
                        print(f"Position stabilized. Increasing step size to {step_size} Hz.")

                prev_diff_y = diff_y  # Update previous position

                # Update max height and resonance frequency
                if diff_y >= max_height:
                    max_height = diff_y
                    resonance_frequency = frequency

                print(f"Frequency: {frequency}, Position: {diff_y}, Max Height: {max_height}")
                time.sleep(0.1)

                # Decrement frequency by the current step size
                frequency -= step_size

    finally:
        # Signal the object tracking thread to stop
        stop_event.set()
        tracking_thread.join()  # Wait for the thread to finish

    print(f"\nOverall Maximum Height: {max_height}")
    print(f"Frequency at Overall Maximum Height: {resonance_frequency} Hz")

if __name__ == "__main__":
    # Establishing connection with the two signal generators
    fgen_1 = FuncGen(Address_1)
    fgen_2 = FuncGen(Address_2)

    try:
        # Set initial frequency and voltage
        setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)

        # Notify user and find resonance frequency for a single actuator
        findResonanceFrequency()

        # Plot the position and frequency history
        plot_results(position_history, frequency_history)

        # Print the maximum height and its corresponding frequency
        print(f"\nFinal Results:")
        print(f"Maximum Height: {max_height}")
        print(f"Frequency at Maximum Height: {resonance_frequency} Hz")

    finally:
        # Turn off all outputs
        output_states = ["OFF", "OFF", "OFF", "OFF"]
        setFreqVoltPID(fgen_1, fgen_2, Frequency, Voltage, output_states)

        # Close the function generators
        fgen_1.close()
        fgen_2.close()
