import math
from chassis import Chassis
import numpy as np
class Steering(Chassis):
    def __init__(self, hardpoints, tireWidth, cg=None):
        super().__init__(hardpoints, tireWidth, cg)
    def getFrontWheelAngles(self, targetTurnRadius):
        T = self._frontTrackWidth()
        L = self._wheelbase()
        # Inner wheel steering angle
        delta_i = math.atan(L / (targetTurnRadius - T / 2))

        # Outer wheel steering angle
        delta_o = math.atan(L / (targetTurnRadius + T / 2))

        # Convert radians to degrees
        delta_i_deg = math.degrees(delta_i)
        delta_o_deg = math.degrees(delta_o)
        return {"INNER WHEEL ANGLE": delta_i_deg, "OUTER WHEEL ANGLE": delta_o_deg}
    
    def getRackTravel(self, wheel_angle, side="FL"):
        "Positive angle: left steer, negative angle: right steer"
        upper = self.hardpoints[f"{side}_UPPER_BALL_JOINT"]
        lower = self.hardpoints[f"{side}_LOWER_BALL_JOINT"]
        outer = self.hardpoints[f"{side}_TIE_OUTER"]
        t = (outer[2] - lower[2]) / (upper[2] - lower[2])
        kpX = lower[0] + t * (upper[0] - lower[0])
        kpY = lower[1] + t * (upper[1] - lower[1])
        kP = (kpX, kpY)
        TPO = self.hardpoints[f"{side}_TIE_OUTER"]
        TPI = self.hardpoints[f"{side}_TIE_INNER"]
        tieRodOuterPoint = (TPO[0], TPO[1])
        tieRodInnerPoint = (TPI[0], TPI[1])
        angleRad = math.radians(wheel_angle)
        cosAngle = math.cos(angleRad)
        sinAngle = math.sin(angleRad)

        armX = tieRodOuterPoint[0] - kP[0]
        armY = tieRodOuterPoint[1] - kP[1]
        outerX = kP[0] + armX * cosAngle - armY * sinAngle
        outerY = kP[1] + armX * sinAngle + armY * cosAngle

        tieRodLength = math.hypot(
            tieRodInnerPoint[0] - tieRodOuterPoint[0],
            tieRodInnerPoint[1] - tieRodOuterPoint[1],
        )

        offsetX = tieRodInnerPoint[0] - outerX
        reachSquared = tieRodLength ** 2 - offsetX ** 2
        if reachSquared < 0:
            raise ValueError("Invalid hardpoints - the tie cannot reach the rack at this angle")
        sideSign = 1.0 if tieRodInnerPoint[1] >= tieRodOuterPoint[1] else -1.0
        newRackY = outerY + sideSign * math.sqrt(reachSquared)
        return newRackY - TPI[1]
    def getWheelAngleFromRackTravel(self, rackTravel, minAngle, maxAngle, side="FL"):

        def error(angle):
            return self.getRackTravel(angle, side) - rackTravel
        low = minAngle
        high = maxAngle
        f_low = error(low)
        f_high = error(high)
        if f_low * f_high > 0:
            raise ValueError("Rack travel outside of range")
        for _ in range(len(self.hardpoints)):
            mid = (low + high) / 2
            f_mid = error(mid)
            if abs(f_mid) < 1e-8:
                return mid
            if f_low * f_mid <= 0:
                high = mid
            else:
                low = mid
                f_low = f_mid

        return (low + high) / 2
    
    def getAckermannPercentages(self, innerAngle, outerAngle, T, L):
        inner = math.radians(abs(innerAngle))
        outer = math.radians(abs(outerAngle))

        if abs(inner) < 1e-6 or abs(outer) < 1e-6:
            raise ValueError("Nonzero wheel angles needed")

        actual = 1 / math.tan(outer) - 1 / math.tan(inner)
        ideal = T / L

        return actual / ideal * 100
    def getWheelAngles(self, rackTravel):
        leftAngle = self.getWheelAngleFromRackTravel(
            rackTravel, -30, 30, "FL"
        )
        rightAngle = self.getWheelAngleFromRackTravel(
            rackTravel, -30, 30, "FR"
        )
        return {
            "LEFT": leftAngle,
            "RIGHT": rightAngle
        }
    def getAckermannFromRackTravel(self, rackTravel, T, L):
        angles = self.getWheelAngles(rackTravel)

        if rackTravel > 0:
            inner = angles["LEFT"]
            outer = angles["RIGHT"]

        elif rackTravel < 0:
            inner = angles["RIGHT"]
            outer = angles["LEFT"]

        else:
            raise ValueError("Nonzero rack displacement needed")

        return self.getAckermannPercentages(inner, outer, T, L)
    
    def getSteeringSensitivity(self, rackTravel, h=1e-5):
        anglesPlus = self.getWheelAngles(rackTravel + h)
        anglesMinus = self.getWheelAngles(rackTravel - h)

        leftSensitivity = (
            anglesPlus["LEFT"] - anglesMinus["LEFT"]
        ) / (2 * h * 1000)

        rightSensitivity = (
            anglesPlus["RIGHT"] - anglesMinus["RIGHT"]
        ) / (2 * h * 1000)

        return {
            "LEFT": leftSensitivity,
            "RIGHT": rightSensitivity
        }
    def getTurningRadius(self, rackTravel, T, L):
        angles = self.getWheelAngles(rackTravel)

        if rackTravel == 0:
            return {
                "INNER": math.inf,
                "OUTER": math.inf,
                "EQUIVALENT": math.inf
            }

        if rackTravel > 0:
            inner = abs(angles["LEFT"])
            outer = abs(angles["RIGHT"])
        else:
            inner = abs(angles["RIGHT"])
            outer = abs(angles["LEFT"])

        inner = math.radians(inner)
        outer = math.radians(outer)

        R_inner = L / math.tan(inner) + T / 2
        R_outer = L / math.tan(outer) - T / 2

        return {
            "INNER": R_inner,
            "OUTER": R_outer,
            "EQUIVALENT": (R_inner + R_outer) / 2
        }
    def getKingpinAxis(self, side="FL"):
        upper = np.array(
            self.hardpoints[f"{side}_UPPER_BALL_JOINT"]
        )
        lower = np.array(
            self.hardpoints[f"{side}_LOWER_BALL_JOINT"]
        )
        axis = upper - lower
        return axis / np.linalg.norm(axis)
    def getRotatedTieRodOuter(self, angle, side="FL"):
        lower = np.array(
            self.hardpoints[f"{side}_LOWER_BALL_JOINT"]
        )
        outer = np.array(
            self.hardpoints[f"{side}_TIE_OUTER"]
        )
        k = self.getKingpinAxis(side)
        r = outer - lower
        theta = math.radians(angle)
        rotated = (
            r * math.cos(theta)
            + np.cross(k, r) * math.sin(theta)
            + k * np.dot(k, r) * (1 - math.cos(theta))
        )
        return lower + rotated

    def getRackTravel3D(self, angle, side="FL"):
        inner = np.array(
            self.hardpoints[f"{side}_TIE_INNER"]
        )
        outer = np.array(self.hardpoints[f"{side}_TIE_OUTER"])
        length = np.linalg.norm(outer-inner)
        newOuter = self.getRotatedTieRodOuter(angle, side)
        dx = inner[0] - newOuter[0]
        dz = inner[2] - newOuter[2]
        reachSquared = length**2 - dx**2 - dz**2
        if reachSquared < 0:
            raise ValueError("Tie rod cannot reach rack")
        sideSign = 1 if inner[1] >= outer[1] else -1
        newRackY = (
            newOuter[1] + sideSign * math.sqrt(reachSquared)
        )
        return newRackY - inner[1]
    def getKingpinAngleFromRackTravel(
            self, rackTravel, minAngle=-30, maxAngle=30, side="FL"
    ):
        def error(angle):
            return self.getRackTravel3D(
                angle, side
            ) - rackTravel
        low = minAngle
        high = maxAngle
        f_low = error(low)
        f_high = error(high)
        if abs(f_low) < 1e-10:
            return low

        if abs(f_high) < 1e-10:
            return high

        if f_low * f_high > 0:
            raise ValueError("Rack travel outside of range")

        for _ in range(100):
            mid = (low + high) / 2
            f_mid = error(mid)

            if abs(f_mid) < 1e-10:
                return mid

            if f_low * f_mid <= 0:
                high = mid
            else:
                low = mid
                f_low = f_mid

        return (low + high) / 2
    def getWheelHeading(self, angle, side="FL"):
        k = self.getKingpinAxis(side)

        # Initial wheel plane normal
        n = np.array([0.0, 1.0, 0.0])

        theta = math.radians(angle)

        rotated = (
            n * math.cos(theta)
            + np.cross(k, n) * math.sin(theta)
            + k * np.dot(k, n) * (1 - math.cos(theta))
        )

        heading = math.atan2(
            -rotated[0], rotated[1]
        )

        return math.degrees(heading)
    def getWheelAngles3D(self, rackTravel):
        leftKingpin = self.getKingpinAngleFromRackTravel(
            rackTravel, side="FL"
        )

        rightKingpin = self.getKingpinAngleFromRackTravel(
            rackTravel, side="FR"
        )

        return {
            "LEFT": self.getWheelHeading(leftKingpin, "FL"),
            "RIGHT": self.getWheelHeading(rightKingpin, "FR")
        }
    def getSteeringSensitivity3D(self, rackTravel, h=1e-5):
        plus = self.getWheelAngles3D(rackTravel + h)
        minus = self.getWheelAngles3D(rackTravel - h)

        return {
            "LEFT": (
                plus["LEFT"] - minus["LEFT"]
            ) / (2 * h * 1000),

            "RIGHT": (
                plus["RIGHT"] - minus["RIGHT"]
            ) / (2 * h * 1000)
        }