from hardpoints_2026 import hardpoints
from steering import Steering

steering = Steering(hardpoints, tireWidth=None)
print("Left kingpin axis", steering.getKingpinAxis("FL"))
print("Right kingpin axis", steering.getKingpinAxis("FR"))

for angle in [-30, 0, 30]:
    point = steering.getRotatedTieRodOuter(
        angle, "FL"
    )
    print(f"Angle: {angle} deg | Position: {point}")

print("\n2D vs 3D Rack Displacement")

for angle in range(-30, 31, 10):

    travel2D = steering.getRackTravel(angle)
    travel3D = steering.getRackTravel3D(angle)

    print(
        f"Angle: {angle:3d} deg | "
        f"2D: {travel2D*1000:8.4f} mm | "
        f"3D: {travel3D*1000:8.4f} mm | "
        f"Difference: "
        f"{(travel3D-travel2D)*1000:8.4f} mm"
    )

print("\n3D Inverse Solver Validation")

for angle in range(-30, 31, 5):

    travel = steering.getRackTravel3D(angle, "FL")

    print(f"Testing angle: {angle}")
    print(f"Rack travel: {travel * 1000:.6f} mm")

    recovered = steering.getKingpinAngleFromRackTravel(
        travel, -30, 30, "FL"
    )

    print(
        f"Original: {angle:.6f} deg | "
        f"Recovered: {recovered:.6f} deg | "
        f"Error: {abs(angle-recovered):.8f} deg"
    )
print("\nKingpin Rotation vs Wheel Heading")

for angle in range(-30, 31, 10):

    heading = steering.getWheelHeading(angle, "FL")

    print(
        f"Kingpin: {angle:6.2f} deg | "
        f"Heading: {heading:9.5f} deg | "
        f"Difference: {heading-angle:9.5f} deg"
    )