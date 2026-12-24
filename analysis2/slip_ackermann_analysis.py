import math
import numpy as np
import matplotlib.pyplot as plt

from vehicle_config import VEHICLE
from slip_model import SlipVehicleModel

vehicle = SlipVehicleModel()
ack_ref = VEHICLE["reference_ackermann_pct"]
test_speed = 11.5  # m/s

outer_deg = np.concatenate([np.linspace(0.2, 8.0, 157), np.linspace(8.2, 22.0, 70)])

avg_steer = []
alpha_fl, alpha_fr = [], []
fy_fl, fy_fr, fy_rl, fy_rr = [], [], [], []
fz_fl, fz_fr, fz_rl, fz_rr = [], [], [], []
drag_f, drag_r, drag_tot = [], [], []
ay = []

guess = None
prev_ay = -1.0

for d_out_deg in outer_deg:
    d_fl, d_fr = vehicle.front_steer_pair(math.radians(d_out_deg), ack_ref)
    if d_fl is None:
        break
    st = vehicle.solve_from_steer_angles(d_fl, d_fr, test_speed, initial_guess=guess)

    max_alpha = max(abs(a) for a in st["alpha_deg"].values())
    if not st["converged"] or st["ay_g"] < prev_ay or max_alpha >= 11.8:
        break

    guess = (st["vy"], st["r"])
    prev_ay = st["ay_g"]

    avg_steer.append(0.5 * (st["delta_deg"]["LEFT"] + st["delta_deg"]["RIGHT"]))
    alpha_fl.append(st["alpha_deg"]["FL"])
    alpha_fr.append(st["alpha_deg"]["FR"])
    fy_fl.append(st["Fy"]["FL"])
    fy_fr.append(st["Fy"]["FR"])
    fy_rl.append(st["Fy"]["RL"])
    fy_rr.append(st["Fy"]["RR"])
    fz_fl.append(st["Fz"]["FL"])
    fz_fr.append(st["Fz"]["FR"])
    fz_rl.append(st["Fz"]["RL"])
    fz_rr.append(st["Fz"]["RR"])
    drag_f.append(st["drag_front"])
    drag_r.append(st["drag_rear"])
    drag_tot.append(st["drag_total"])
    ay.append(st["ay_g"])

peak_ay = ay[-1] if ay else 0.0
fig, axes = plt.subplots(2, 2, figsize=(12.5, 8.5))

axes[0, 0].plot(avg_steer, alpha_fl, label="Inner Front (FL)")
axes[0, 0].plot(avg_steer, alpha_fr, label="Outer Front (FR)")
axes[0, 0].set_title(f"Front Slip Angles @ {test_speed:.1f} m/s ({ack_ref:.0f}% Ack, peak {peak_ay:.2f}G)")
axes[0, 0].set_xlabel("Average Front Steer Angle (deg)")
axes[0, 0].set_ylabel("Slip Angle (deg)")

axes[0, 1].plot(avg_steer, fy_fr, label="Outer Front (FR)")
axes[0, 1].plot(avg_steer, fy_fl, label="Inner Front (FL)")
axes[0, 1].plot(avg_steer, fy_rr, "--", label="Outer Rear (RR)")
axes[0, 1].plot(avg_steer, fy_rl, "--", label="Inner Rear (RL)")
axes[0, 1].set_title(f"4-Wheel Lateral Forces @ {test_speed:.1f} m/s")
axes[0, 1].set_xlabel("Average Front Steer Angle (deg)")
axes[0, 1].set_ylabel("Lateral Force (N)")

axes[1, 0].plot(ay, fz_fr, label="Outer Front (FR)")
axes[1, 0].plot(ay, fz_fl, label="Inner Front (FL)")
axes[1, 0].plot(ay, fz_rr, "--", label="Outer Rear (RR)")
axes[1, 0].plot(ay, fz_rl, "--", label="Inner Rear (RL)")
axes[1, 0].axhline(vehicle.tire.fz_max, color="black", linestyle=":", label=f".tir FZMAX ({vehicle.tire.fz_max:.0f} N)")
axes[1, 0].axhline(vehicle.tire.fz_min, color="gray", linestyle=":", label=f".tir FZMIN ({vehicle.tire.fz_min:.0f} N)")
axes[1, 0].set_title("Tire Vertical Loads vs .tir Validity Bounds")
axes[1, 0].set_xlabel("Lateral Acceleration (G)")
axes[1, 0].set_ylabel("Vertical Load Fz (N)")

axes[1, 1].plot(ay, drag_tot, color="tab:red", label="Total 4-Wheel Drag")
axes[1, 1].plot(ay, drag_f, "--", color="tab:blue", label="Front Drag")
axes[1, 1].plot(ay, drag_r, ":", color="tab:green", label="Rear Drag")
if ay:
    axes[1, 1].plot(ay[-1], drag_tot[-1], "ro", label="Grip limit")
axes[1, 1].set_title(f"4-Wheel Induced Drag vs Lateral G @ {test_speed:.1f} m/s")
axes[1, 1].set_xlabel("Lateral Acceleration (G)")
axes[1, 1].set_ylabel("Induced Drag (N)")

for ax in axes.flat:
    ax.legend(fontsize=8)
    ax.grid(True)

plt.tight_layout()
plt.show()