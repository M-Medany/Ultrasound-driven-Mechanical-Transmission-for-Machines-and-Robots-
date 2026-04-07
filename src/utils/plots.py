import matplotlib.pyplot as plt
from matplotlib import rcParams

# Set global font and DPI settings
rcParams['font.size'] = 10  # Reduce font size for better scaling
rcParams['font.family'] = 'Arial'  # Keep font as Arial
rcParams['figure.dpi'] = 150  # Reduce DPI for better scaling

def plot_position_graphs(position_history, desired_position_history, roll_history, pitch_history, save_path="position_graphs.png"):
    """
    Plot graphs related to position, roll, and pitch in one window and save the graph.
    """
    fig, axs = plt.subplots(2, 1, figsize=(8, 8))  # Two subplots for position and roll/pitch

    # Plot position history
    axs[0].plot(position_history, label="Object Position", color="blue")
    axs[0].plot(desired_position_history, label="Desired Position", color="red", linestyle="--")
    axs[0].set_title("Object Position Over Time")
    axs[0].set_xlabel("Time (s)")
    axs[0].set_ylabel("Position (y)")
    axs[0].legend()
    axs[0].grid()

    # Plot roll and pitch angles
    axs[1].plot(roll_history, label="Roll Angle (°)", color="blue")
    axs[1].plot(pitch_history, label="Pitch Angle (°)", color="red")
    axs[1].set_title("Roll and Pitch Angles Over Time")
    axs[1].set_xlabel("Time (s)")
    axs[1].set_ylabel("Angle (°)")
    axs[1].legend()
    axs[1].grid()

    # Adjust layout and save the figure
    plt.tight_layout()
    plt.savefig(save_path)  # Save the graph to the specified path
    print(f"Position graphs saved to {save_path}")
    plt.close()  # Close the figure to free memory


def plot_pid_and_voltage_graphs(frequency_history, voltage_history, pid_history, save_path="pid_voltage_graphs.png"):
    """
    Plot graphs related to PID components, frequency, and voltage in another window and save the graph.
    """
    fig, axs = plt.subplots(2, 1, figsize=(8, 8))  # Two subplots for PID and frequency/voltage

    # Plot PID components (P, I, D)
    axs[0].plot(pid_history["P"], label="Proportional (P)", color="blue")
    axs[0].plot(pid_history["I"], label="Integral (I)", color="red")
    axs[0].plot(pid_history["D"], label="Derivative (D)", color="purple")
    axs[0].set_title("PID Components Over Time")
    axs[0].set_xlabel("Time (s)")
    axs[0].set_ylabel("PID Values")
    axs[0].legend()
    axs[0].grid()

    # Plot frequency and voltage on the same graph with dual y-axes
    ax1 = axs[1]
    ax2 = ax1.twinx()  # Create a twin y-axis

    # Plot voltages for all actuators
    for i, voltage in enumerate(voltage_history):
        ax1.plot(voltage, label=f"Voltage Actuator {i+1}", linestyle="-", alpha=0.7)

    # Plot frequencies for all actuators
    for i, frequency in enumerate(frequency_history):
        ax2.plot(frequency, label=f"Frequency Actuator {i+1}", linestyle="--", alpha=0.7)

    ax1.set_title("Voltage and Frequency History")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Voltage (V)", color="green")
    ax2.set_ylabel("Frequency (MHz)", color="orange")
    ax1.legend(loc="upper left")
    ax2.legend(loc="upper right")
    ax1.grid()

    # Adjust layout and save the figure
    plt.tight_layout()
    plt.savefig(save_path)  # Save the graph to the specified path
    print(f"PID and voltage graphs saved to {save_path}")
    plt.close()  # Close the figure to free memory
