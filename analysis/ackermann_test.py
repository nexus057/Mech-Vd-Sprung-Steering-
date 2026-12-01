from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)

L = 1.525
T = 1.227

# Positive rack displacement, in meters.
# Avoid zero, where Ackermann percentage is undefined.
travels = np.linspace(0.001, 0.010, 100)

percentages = [
    steering.getAckermannFromRackTravel(travel, T, L)
    for travel in travels
]

plt.plot(travels * 1000, percentages,
         label="Actual steering geometry")

plt.axhline(100, color="gray", linestyle="--",
            label="Ideal Ackermann")

plt.xlabel("Rack Displacement (mm)")
plt.ylabel("Ackermann Percentage (%)")
plt.title("2026 Ackermann Steering Analysis")
plt.legend()
plt.grid()
plt.tight_layout()
plt.show()
