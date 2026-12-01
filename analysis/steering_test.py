
from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt
steering = Steering(hardpoints, tireWidth=None)
"""
# Tire width is not needed for this particular test.

print(steering.getComponent("FL_TIE_INNER"))

angles = np.linspace(-30, 30, 121)

rackTravel = [
    steering.getRackTravel(angle) * 1000
    for angle in angles
]

plt.plot(angles, rackTravel)
plt.xlabel("Left Wheel Angle (degrees)")
plt.ylabel("Rack Displacement (mm)")
plt.title("2026 Steering Kinematics")
plt.axhline(0, color="gray", linestyle="--")
plt.axvline(0, color="gray", linestyle="--")
plt.grid()
plt.tight_layout()
plt.show()
"""
print("\nInverse Solver Validation")

for angle in range(-30, 31, 5):
    travel = steering.getRackTravel(angle)

    recovered = steering.getWheelAngleFromRackTravel(
        travel, -30, 30
    )

    error = abs(angle - recovered)

    print(
        f"Original: {angle:6.2f} deg | "
        f"Recovered: {recovered:9.5f} deg | "
        f"Error: {error:.8f} deg"
    )