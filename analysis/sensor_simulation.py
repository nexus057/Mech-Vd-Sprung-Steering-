
from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)

# Proposed sensor and ADC specifications
sensorSpan = 0.030  # meters
Vref = 3.3
bits = 12
maxCode = 2**bits - 1

maxTravel = steering.getRackTravel(30, "FL")

travels = np.linspace(
    -maxTravel, maxTravel, 1001
)

leftErrors = []
rightErrors = []

for travel in travels:

    # Actual wheel angles in the model
    actual = steering.getWheelAngles(travel)

    # Linear position sensor
    voltage = Vref * (
        travel / sensorSpan + 0.5
    )

    # ADC conversion
    adcCode = round(voltage / Vref * maxCode)

    # Reconstruct the measured voltage
    measuredVoltage = adcCode / maxCode * Vref

    # Reconstruct rack displacement
    measuredTravel = sensorSpan * (
        measuredVoltage / Vref - 0.5
    )

    # Keep the estimate inside the modeled range
    measuredTravel = np.clip(
        measuredTravel, -maxTravel, maxTravel
    )

    # Estimate wheel angles
    measured = steering.getWheelAngles(
        measuredTravel
    )

    leftErrors.append(
        measured["LEFT"] - actual["LEFT"]
    )

    rightErrors.append(
        measured["RIGHT"] - actual["RIGHT"]
    )

print("ADC resolution:", bits, "bits")

print("Maximum left wheel error:",
      max(abs(e) for e in leftErrors))

print("Maximum right wheel error:",
      max(abs(e) for e in rightErrors))

plt.plot(travels * 1000, leftErrors,
         label="Left wheel error")

plt.plot(travels * 1000, rightErrors,
         label="Right wheel error")

plt.axhline(0.1, color="gray", linestyle="--")
plt.axhline(-0.1, color="gray", linestyle="--")

plt.xlabel("Rack Displacement (mm)")
plt.ylabel("Wheel Angle Error (degrees)")
plt.title("Steering Sensor Quantization Error")
plt.legend()
plt.grid()
plt.tight_layout()
plt.show()
