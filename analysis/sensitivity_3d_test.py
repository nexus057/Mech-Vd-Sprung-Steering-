from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)

maxTravel = steering.getRackTravel3D(30, "FL")
h = 1e-5

travels = np.linspace(
    -maxTravel + 2*h,
    maxTravel - 2*h,
    201
)

left = []
right = []

for travel in travels:
    result = steering.getSteeringSensitivity3D(
        travel, h
    )

    left.append(result["LEFT"])
    right.append(result["RIGHT"])

maxSensitivity = max(
    np.max(np.abs(left)),
    np.max(np.abs(right))
)

print("3D Maximum sensitivity:",
      maxSensitivity, "deg/mm")

print("Allowable position error:",
      0.1 / maxSensitivity * 1000, "micrometers")

plt.plot(travels * 1000, left, label="Left wheel")
plt.plot(travels * 1000, right, label="Right wheel")

plt.xlabel("Rack Displacement (mm)")
plt.ylabel("Steering Sensitivity (deg/mm)")
plt.title("3D Steering Sensitivity Analysis")
plt.legend()
plt.grid()
plt.tight_layout()
plt.show()