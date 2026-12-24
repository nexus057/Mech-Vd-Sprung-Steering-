import numpy as np
import matplotlib.pyplot as plt

from vehicle_config import VEHICLE
from slip_model import SlipVehicleModel

vehicle = SlipVehicleModel()

ack_range = np.linspace(-40.0, 120.0, 65)
idx100 = int(np.argmin(np.abs(ack_range - 100.0)))

corners = [
    ("Tight Hairpin (R=4.5m)",   4.5,   1.20),
    ("FSAE Skidpad (R=9.125m)",  9.125, 1.30),
    ("Fast Sweeper (R=18.0m)",   18.0,  1.35),
]

colors = ["tab:blue", "tab:orange", "tab:green"]
fig, axes = plt.subplots(2, 2, figsize=(13, 9))

print("Hardpoint-Agnostic Ackermann Sweep (MFeval .tir Table)")
print(f"Car: m={VEHICLE['mass_total']}kg | F/R={VEHICLE['cg_front_frac']*100:.0f}/"
      f"{(1-VEHICLE['cg_front_frac'])*100:.0f} | Tr={VEHICLE['track_rear']}m | "
      f"LLTD={VEHICLE['front_lltd']*100:.2f}%\n")

for i, (label, R, op_g) in enumerate(corners):
    max_g = []
    limiters = []
    clamp_flags = set()

    drag_tot = []
    drag_front = []
    drag_rear = []
    slip_diff = []
    steer_avg = []

    for ack in ack_range:
        # 1. True steady-state cornering limit (dynamic Fz & camber)
        lim = vehicle.find_corner_limit(R, ack)
        if lim is not None:
            max_g.append(lim["ay_g"])
            limiters.append(lim["limiter"])
            for w, fl in lim["validity_flags"].items():
                clamp_flags.add(f"{w}:{','.join(fl)}")
        else:
            max_g.append(np.nan)
            limiters.append("None")

        # 2. Fixed operating corner (same R AND same ay_g across all Ackermann %)
        op = vehicle.solve_fixed_corner(R, op_g, ack)
        if op is not None:
            drag_tot.append(op["drag_total"])
            drag_front.append(op["drag_front"])
            drag_rear.append(op["drag_rear"])
            slip_diff.append(op["alpha_deg"]["FR"] - op["alpha_deg"]["FL"])
            steer_avg.append(0.5 * (op["delta_deg"]["LEFT"] + op["delta_deg"]["RIGHT"]))
        else:
            drag_tot.append(np.nan)
            drag_front.append(np.nan)
            drag_rear.append(np.nan)
            slip_diff.append(np.nan)
            steer_avg.append(np.nan)

    max_g = np.array(max_g)
    drag_tot = np.array(drag_tot)

    g_pct = (max_g / max_g[idx100] - 1.0) * 100.0
    spread = np.nanmax(g_pct) - np.nanmin(g_pct)
    idx_best_g = int(np.nanargmax(max_g))
    idx_min_d = int(np.nanargmin(drag_tot))
    dom_limiter = max(set(limiters), key=limiters.count)

    print(
        f"{label:24s} -> Max: {max_g[idx_best_g]:.3f}G @ {ack_range[idx_best_g]:5.1f}% Ack "
        f"(spread {spread:.2f}%, {dom_limiter})"
    )
    print(
        f"{'':24s}    @{op_g:.2f}G Min Drag: {drag_tot[idx_min_d]:.1f} N "
        f"(F:{drag_front[idx_min_d]:.0f} + R:{drag_rear[idx_min_d]:.0f}) @ {ack_range[idx_min_d]:5.1f}% Ack "
        f"| Clamps: {sorted(clamp_flags)}"
    )

    c = colors[i]
    axes[0, 0].plot(ack_range, g_pct, color=c, label=f"{label} [{dom_limiter}]")
    axes[0, 1].plot(ack_range, drag_tot, color=c, label=f"{label} @{op_g:.2f}G (Total)")
    axes[0, 1].plot(ack_range, drag_rear, color=c, linestyle=":", label=f"{label} (Rear)")
    axes[1, 0].plot(ack_range, slip_diff, color=c, label=f"{label} @{op_g:.2f}G")
    axes[1, 1].plot(ack_range, steer_avg, color=c, label=f"{label} @{op_g:.2f}G")

for ax in axes.flat:
    ax.axvline(0, color="gray", linestyle="--", alpha=0.6)
    ax.axvline(100, color="gray", linestyle="--", alpha=0.6)
    ax.set_xlabel("Ackermann (%)")
    ax.grid(True)

axes[0, 0].set_title("True Steady-State Cornering Limit vs 100% Ack")
axes[0, 0].set_ylabel("Max Lateral G Change (%)")
axes[0, 0].legend(fontsize=8)

axes[0, 1].set_title("4-Wheel Induced Cornering Drag (Fixed Operating G)")
axes[0, 1].set_ylabel("Induced Drag (N)")
axes[0, 1].legend(fontsize=7.5)

axes[1, 0].set_title("Front Slip Angle Balance (Fixed Operating G)")
axes[1, 0].set_ylabel("Outer - Inner Slip (deg)")
axes[1, 0].axhline(0, color="gray", linestyle="--", alpha=0.6)
axes[1, 0].legend(fontsize=8)

axes[1, 1].set_title("Required Average Front Steer Angle (Fixed Operating G)")
axes[1, 1].set_ylabel("Average Steer Angle (deg)")
axes[1, 1].legend(fontsize=8)

plt.tight_layout()
plt.show()