
from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)

L = 1.525
T = 1.227

maxTravel = steering.getRackTravel(30, "FL")
travels = np.linspace(0.002, maxTravel, 100)

innerRadii = []
outerRadii = []
equivalentRadii = []

for travel in travels:
    result = steering.getTurningRadius(travel, T, L)

    innerRadii.append(result["INNER"])
    outerRadii.append(result["OUTER"])
    equivalentRadii.append(result["EQUIVALENT"])

plt.plot(travels * 1000, innerRadii,
         label="Inner wheel prediction")

plt.plot(travels * 1000, outerRadii,
         label="Outer wheel prediction")

plt.plot(travels * 1000, equivalentRadii,
         linestyle="--", label="Equivalent radius")

plt.xlabel("Rack Displacement (mm)")
plt.ylabel("Turning Radius (m)")
plt.title("2026 Turning Radius Analysis")
plt.legend()
plt.grid()
plt.tight_layout()
plt.show()

print(steering.getTurningRadius(maxTravel, T, L))
