# outputs wheel steer angles and cornering limits

import math
from vehicle_config import VEHICLE
from slip_model import SlipVehicleModel, ackermann_inner_angle

vehicle = SlipVehicleModel()
L = VEHICLE["wheelbase"]
T = VEHICLE["track_front"]
ack_ref = VEHICLE["reference_ackermann_pct"]

scenarios = [
    ("Hairpin (1.00G)",  4.5,   1.00),
    ("Hairpin (1.25G)",  4.5,   1.25),
    ("FSAE Skidpad",     9.125, 1.30),
    ("Autocross Bend",  12.0,   1.35),
    ("Fast Sweeper",    18.0,   1.40),
]

print(f"Kinematic vs Slip-Compensated Wheel Steer Angles (@ {ack_ref:.0f}% Ack)")
for name, R, ay_g in scenarios:
    d_out_kin = math.atan(L / (R + 0.5 * T))
    d_in_kin = ackermann_inner_angle(d_out_kin, ack_ref, T, L)
    avg_kin = 0.5 * math.degrees(d_in_kin + d_out_kin)

    op = vehicle.solve_fixed_corner(R, ay_g, ack_ref)
    if op is None:
        print(f"{name:16s} (R={R:5.2f}m, {ay_g:.2f}G): saturated")
        continue

    d_in, d_out = op["delta_deg"]["LEFT"], op["delta_deg"]["RIGHT"]
    extra = 0.5 * (d_in + d_out) - avg_kin
    print(
        f"{name:16s} (R={R:5.2f}m, {ay_g:.2f}G, v={op['V']:4.1f}m/s) | "
        f"Kin avg: {avg_kin:5.2f} deg | Slip In/Out: {d_in:5.2f}/{d_out:5.2f} deg ({extra:+.2f} deg) | "
        f"Drag: {op['drag_total']:5.1f} N (F:{op['drag_front']:3.0f} R:{op['drag_rear']:3.0f})"
    )

print("\nTrue Cornering Limit Comparison Across Ackermann %  (F = Front-limited, R = Rear-limited)")
header = f"{'Corner':18s} | " + " | ".join(f"{a:4.0f}% Ack".center(14) for a in (0, 30, 50, 70, 100))
print(header)
print("-" * len(header))

for name, R in (("Hairpin (4.5m)", 4.5), ("Skidpad (9.125m)", 9.125), ("Sweeper (18.0m)", 18.0)):
    cols = []
    for ack in (0.0, 30.0, 50.0, 70.0, 100.0):
        lim = vehicle.find_corner_limit(R, ack)
        if lim is None:
            cols.append("N/A".center(14))
        else:
            tag = "F" if "Front" in lim["limiter"] else ("R" if "Rear" in lim["limiter"] else "L")
            cols.append(f"{lim['ay_g']:.3f}G ({tag})".center(14))
    print(f"{name:18s} | " + " | ".join(cols))