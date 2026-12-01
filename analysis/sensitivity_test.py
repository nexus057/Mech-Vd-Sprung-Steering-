
from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)

maxTravel = steering.getRackTravel(30, "FL")

h = 1e-5

travels = np.linspace(
    -maxTravel + h,
    maxTravel - h,
    201
)

leftSensitivity = []
rightSensitivity = []

for travel in travels:
    result = steering.getSteeringSensitivity(travel)

    leftSensitivity.append(result["LEFT"])
    rightSensitivity.append(result["RIGHT"])

plt.plot(travels * 1000, leftSensitivity,
         label="Left wheel")

plt.plot(travels * 1000, rightSensitivity,
         label="Right wheel")

plt.xlabel("Rack Displacement (mm)")
plt.ylabel("Steering Sensitivity (deg/mm)")
plt.title("2026 Steering Sensitivity Analysis")
plt.axvline(0, color="gray", linestyle="--")
plt.legend()
plt.grid()
plt.tight_layout()
maxSensitivity = max(
    max(abs(s) for s in leftSensitivity),
    max(abs(s) for s in rightSensitivity)
)

targetAngleError = 0.1  # degrees

maxPositionError = targetAngleError / maxSensitivity

print(f"Maximum sensitivity: {maxSensitivity:.3f} deg/mm")

print(
    f"Allowable rack position error: "
    f"{maxPositionError * 1000:.2f} micrometers"
)
plt.show()
