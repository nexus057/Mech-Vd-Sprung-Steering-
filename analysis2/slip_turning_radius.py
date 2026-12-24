import math
import numpy as np
import matplotlib.pyplot as plt

from vehicle_config import VEHICLE
from slip_model import SlipVehicleModel, ackermann_inner_angle

vehicle = SlipVehicleModel()
L = VEHICLE["wheelbase"]
T = VEHICLE["track_front"]
ack_ref = VEHICLE["reference_ackermann_pct"]

# Dense spacing at small angles so high-speed (14-18 m/s) limit curves stay smooth
outer_deg = np.concatenate([np.linspace(0.2, 6.0, 117), np.linspace(6.2, 25.0, 95)])
speeds = [5.0, 10.0, 14.0, 18.0]
colors = ["tab:blue", "tab:orange", "tab:green", "tab:red"]

kin_avg, kin_R = [], []
for d_out_deg in outer_deg:
    d_out = math.radians(d_out_deg)
    d_in = ackermann_inner_angle(d_out, ack_ref, T, L)
    if d_in is None:
        continue
    r_in = L / math.tan(d_in) + 0.5 * T
    r_out = L / math.tan(d_out) - 0.5 * T
    kin_avg.append(0.5 * (math.degrees(d_in) + d_out_deg))
    kin_R.append(0.5 * (r_in + r_out))

fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15, 5))
ax1.plot(kin_avg, kin_R, "k--", label="Kinematic (0 slip)")

for i, v in enumerate(speeds):
    avg_deg, dyn_R, ay_g, beta = [], [], [], []
    guess = None
    prev_ay = -1.0
    hit_limit = False

    for d_out_deg in outer_deg:
        d_fl, d_fr = vehicle.front_steer_pair(math.radians(d_out_deg), ack_ref)
        if d_fl is None:
            break
        st = vehicle.solve_from_steer_angles(d_fl, d_fr, v, initial_guess=guess)

        max_alpha = max(abs(a) for a in st["alpha_deg"].values())
        if not st["converged"] or st["ay_g"] < prev_ay or max_alpha >= 11.8:
            hit_limit = True
            break

        guess = (st["vy"], st["r"])
        prev_ay = st["ay_g"]

        avg_deg.append(0.5 * (st["delta_deg"]["LEFT"] + st["delta_deg"]["RIGHT"]))
        dyn_R.append(st["R"])
        ay_g.append(st["ay_g"])
        beta.append(st["beta_deg"])

    c = colors[i]
    label = f"v = {v:.0f} m/s"
    ax1.plot(avg_deg, dyn_R, color=c, label=label)
    ax2.plot(avg_deg, ay_g, color=c, label=label)
    ax3.plot(avg_deg, beta, color=c, label=label)

    if hit_limit and avg_deg:
        ax1.plot(avg_deg[-1], dyn_R[-1], "o", color=c)
        ax2.plot(avg_deg[-1], ay_g[-1], "o", color=c)
        ax3.plot(avg_deg[-1], beta[-1], "o", color=c)

for ax in (ax1, ax2, ax3):
    ax.set_xlabel(f"Average Front Steer Angle (deg) @ {ack_ref:.0f}% Ack")
    ax.legend()
    ax.grid(True)

ax1.set_title("Turning Radius: Kinematic vs Tire Slip")
ax1.set_ylabel("Turning Radius (m)")
ax1.set_ylim(0, 35)

ax2.set_title("Steady-State Lateral G (dots = stability / grip limit)")
ax2.set_ylabel("Lateral Acceleration (G)")

ax3.set_title("Chassis Sideslip vs Steer Angle")
ax3.set_ylabel("Sideslip Angle (deg)")
ax3.axhline(0, color="gray", linestyle="--")

plt.tight_layout()
plt.show()