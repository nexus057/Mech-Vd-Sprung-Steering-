
from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)
for side in ["FL", "FR"]:
    print(f"\n{side} displacement limits:")

    for angle in [-30, 30]:
        travel = steering.getRackTravel3D(angle, side)
        print(f"{angle} deg: {travel*1000:.8f} mm")
# Common displacement range for both models
maxTravel = min(
    abs(steering.getRackTravel3D(30, "FL")),
    abs(steering.getRackTravel3D(-30, "FR")),
    abs(steering.getRackTravel(30, "FL")),
    abs(steering.getRackTravel(-30, "FR"))
)

# Small margin to avoid numerical boundary issues
maxTravel -= 1e-6

travels = np.linspace(-maxTravel, maxTravel, 201)

leftErrors = []
rightErrors = []

for travel in travels:

    angles2D = steering.getWheelAngles(travel)
    angles3D = steering.getWheelAngles3D(travel)

    leftErrors.append(
        angles3D["LEFT"] - angles2D["LEFT"]
    )

    rightErrors.append(
        angles3D["RIGHT"] - angles2D["RIGHT"]
    )

print("Maximum left wheel difference:",
      max(abs(e) for e in leftErrors))

print("Maximum right wheel difference:",
      max(abs(e) for e in rightErrors))

plt.plot(travels * 1000, leftErrors,
         label="Left wheel")

plt.plot(travels * 1000, rightErrors,
         label="Right wheel")

plt.axhline(0.1, color="gray", linestyle="--",
            label="Proposed accuracy limits")

plt.axhline(-0.1, color="gray", linestyle="--")
plt.axhline(0, color="gray", linestyle=":")

plt.xlabel("Rack Displacement (mm)")
plt.ylabel("3D - 2D Wheel Angle (degrees)")
plt.title("2D vs 3D Steering Model Comparison")
plt.legend()
plt.grid()
plt.tight_layout()
plt.show()
