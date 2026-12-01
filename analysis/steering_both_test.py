
from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)

# Rack displacement in meters
travels = np.linspace(-0.010, 0.010, 101)

leftAngles = []
rightAngles = []

for travel in travels:
    result = steering.getWheelAngles(travel)

    leftAngles.append(result["LEFT"])
    rightAngles.append(result["RIGHT"])

plt.plot(travels * 1000, leftAngles, label="Left wheel")
plt.plot(travels * 1000, rightAngles, label="Right wheel")

plt.xlabel("Rack Displacement (mm)")
plt.ylabel("Wheel Angle (degrees)")
plt.title("2026 Front Steering Kinematics")
plt.axhline(0, color="gray", linestyle="--")
plt.axvline(0, color="gray", linestyle="--")
plt.legend()
plt.grid()
plt.tight_layout()
plt.show()
