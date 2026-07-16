import pandas as pd
import matplotlib.pyplot as plt

# Load the recorded sensor data
data = pd.read_csv("sensor_data.csv")

# Plot raw vs filtered Z-axis acceleration
plt.figure(figsize=(10, 5))
plt.plot(data["gZ"], label="Raw Z (g)")
plt.plot(data["gZ_filtered"], label="Filtered Z (g)")
plt.xlabel("Sample")
plt.ylabel("Acceleration (g)")
plt.title("Raw vs Filtered Accelerometer Z-Axis")
plt.legend()
plt.grid(True)
plt.savefig("accel_plot.png")
plt.show()

# Plot pitch angle from sensor fusion
plt.figure(figsize=(10, 5))
plt.plot(data["pitch"], label="Pitch (degrees)", color="orange")
plt.xlabel("Sample")
plt.ylabel("Angle (degrees)")
plt.title("Sensor Fusion: Pitch Angle Over Time")
plt.legend()
plt.grid(True)
plt.savefig("pitch_plot.png")
plt.show()