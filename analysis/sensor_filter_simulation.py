
from hardpoints_2026 import hardpoints
from steering import Steering
import numpy as np
import matplotlib.pyplot as plt

steering = Steering(hardpoints, tireWidth=None)

fs = 100           # Sampling frequency (Hz)
fc = 10            # Filter cutoff frequency (Hz)
duration = 10      # Seconds
noiseStd = 0.003   # 3 mV RMS noise

sensorSpan = 0.030
Vref = 3.3
bits = 12
maxCode = 2**bits - 1

rng = np.random.default_rng(42)

t = np.arange(0, duration, 1/fs)

# Simulated driver steering input
travels = 0.010 * np.sin(2*np.pi*0.5*t)

# Sensor voltage
idealVoltage = Vref * (
    travels / sensorSpan + 0.5
)

# Electrical noise
noisyVoltage = idealVoltage + rng.normal(
    0, noiseStd, len(t)
)

# ADC
adcCodes = np.round(
    np.clip(noisyVoltage, 0, Vref)
    / Vref * maxCode
)

measuredVoltage = adcCodes / maxCode * Vref

# Digital low-pass filter
alpha = 1 - np.exp(-2*np.pi*fc/fs)

filteredVoltage = np.zeros(len(t))
filteredVoltage[0] = measuredVoltage[0]

for i in range(1, len(t)):
    filteredVoltage[i] = (
        alpha * measuredVoltage[i]
        + (1-alpha) * filteredVoltage[i-1]
    )

# Convert voltages back to rack displacement
rawTravel = sensorSpan * (
    measuredVoltage / Vref - 0.5
)

filteredTravel = sensorSpan * (
    filteredVoltage / Vref - 0.5
)

rawError = (rawTravel - travels) * 1000
filteredError = (filteredTravel - travels) * 1000

print("Raw RMS position error (mm):",
      np.sqrt(np.mean(rawError**2)))

print("Filtered RMS position error (mm):",
      np.sqrt(np.mean(filteredError**2)))

plt.plot(t, rawError, label="Unfiltered error")
plt.plot(t, filteredError, label="Filtered error")

plt.xlabel("Time (s)")
plt.ylabel("Rack Position Error (mm)")
plt.title("Dynamic Steering Sensor Filter Analysis")
plt.legend()
plt.grid()
plt.tight_layout()
cutoffs = np.linspace(0.5, 45, 200)
rmsErrors = []

for cutoff in cutoffs:

    alpha = 1 - np.exp(-2*np.pi*cutoff/fs)

    filtered = np.zeros(len(t))
    filtered[0] = measuredVoltage[0]

    for i in range(1, len(t)):
        filtered[i] = (
            alpha * measuredVoltage[i]
            + (1-alpha) * filtered[i-1]
        )

    estimatedTravel = sensorSpan * (
        filtered / Vref - 0.5
    )

    error = (estimatedTravel - travels) * 1000

    rmsErrors.append(
        np.sqrt(np.mean(error**2))
    )

bestIndex = np.argmin(rmsErrors)

rawRMS = np.sqrt(np.mean(rawError**2))

print("Optimal cutoff:", cutoffs[bestIndex], "Hz")
print("Minimum filtered RMS error:",
      rmsErrors[bestIndex], "mm")
print("Unfiltered RMS error:", rawRMS, "mm")

plt.figure()

plt.plot(cutoffs, rmsErrors,
         label="Filtered RMS error")

plt.axhline(rawRMS, linestyle="--",
            label="Unfiltered RMS error")

plt.axhline(0.03133, linestyle=":",
            label="Position error budget")

plt.xlabel("Filter Frequency Parameter (Hz)")
plt.ylabel("RMS Position Error (mm)")
plt.title("Steering Sensor Filter Optimization")
plt.legend()
plt.grid()
plt.tight_layout()
plt.show()
plt.show()
