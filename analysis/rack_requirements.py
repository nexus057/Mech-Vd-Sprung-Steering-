from hardpoints_2026 import hardpoints
from steering import Steering

steering = Steering(hardpoints, tireWidth=None)

print("Rack Travel Requirements")

for angle in range(5, 31, 5):
    travel = steering.getRackTravel(angle, "FL")

    result = steering.getWheelAngles(travel)

    print(
        f"Inner angle: {angle:3d} deg | "
        f"Outer angle: {result['RIGHT']:6.2f} deg | "
        f"Rack displacement: {travel*1000:6.3f} mm | "
        f"Total stroke: {2*abs(travel)*1000:6.3f} mm"
    )