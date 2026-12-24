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

print(f"Steer angles at {ack_ref:.0f}% Ackermann:")
for name, R, ay_g in scenarios:
    d_out_kin = math.atan(L / (R + 0.5 * T))
    d_in_kin = ackermann_inner_angle(d_out_kin, ack_ref, T, L)
    avg_kin = 0.5 * math.degrees(d_in_kin + d_out_kin)

    op = vehicle.solve_fixed_corner(R, ay_g, ack_ref)
    if op is None:
        print(f"  {name} (R={R}m, {ay_g:.2f}G): saturated")
        continue

    d_in, d_out = op["delta_deg"]["LEFT"], op["delta_deg"]["RIGHT"]
    extra = 0.5 * (d_in + d_out) - avg_kin
    print(
        f"  {name} (R={R}m, {ay_g:.2f}G, v={op['V']:.1f} m/s): "
        f"kin avg={avg_kin:.2f} deg, slip in/out={d_in:.2f}/{d_out:.2f} deg ({extra:+.2f}), "
        f"drag={op['drag_total']:.1f} N (F={op['drag_front']:.0f}, R={op['drag_rear']:.0f})"
    )

print("\nCornering limits vs Ackermann % (F=front-limited, R=rear-limited):")
acks = (0.0, 30.0, 50.0, 70.0, 100.0)
print("Corner".ljust(18) + "".join(f"{int(a):>10d}%" for a in acks))

for name, R in (("Hairpin (4.5m)", 4.5), ("Skidpad (9.125m)", 9.125), ("Sweeper (18.0m)", 18.0)):
    row = name.ljust(18)
    for ack in acks:
        lim = vehicle.find_corner_limit(R, ack)
        if lim is None:
            row += f"{'N/A':>11s}"
        else:
            tag = "F" if "Front" in lim["limiter"] else ("R" if "Rear" in lim["limiter"] else "L")
            row += f"{lim['ay_g']:.3f}G({tag})".rjust(11)
    print(row)