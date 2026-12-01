
class Chassis:
    """
    Coordinate system:
        +x: forward
        +y: left
        +z: upward

    All distances in meters.
    """

    def __init__(self, hardpoints, tireWidth, cg=None):
        self.hardpoints = {}

        for name, point in hardpoints.items():
            if isinstance(point, dict):
                self.hardpoints[name] = (
                    point["x"],
                    point["y"],
                    point["z"]
                )
            else:
                self.hardpoints[name] = tuple(point)

        self.tireWidth = tireWidth
        self.cg = cg

    def addComponent(self, jointName, x, y, z):
        self.hardpoints[jointName] = (x, y, z)

    def getComponent(self, jointName):
        return self.hardpoints[jointName]

    def assignWheelCenters(
        self,
        frontLeftCoord,
        frontRightCoord,
        backLeftCoord,
        backRightCoord
    ):
        self.hardpoints["FRONT_TIRE_LEFT"] = tuple(frontLeftCoord)
        self.hardpoints["FRONT_TIRE_RIGHT"] = tuple(frontRightCoord)
        self.hardpoints["BACK_TIRE_LEFT"] = tuple(backLeftCoord)
        self.hardpoints["BACK_TIRE_RIGHT"] = tuple(backRightCoord)

    def _wheelbase(self):
        front = self._frontAxleCenter()
        back = self._backAxleCenter()
        return front[0] - back[0]

    def _frontTrackWidth(self):
        return (
            self.hardpoints["FRONT_TIRE_LEFT"][1]
            - self.hardpoints["FRONT_TIRE_RIGHT"][1]
        )

    def _backTrackWidth(self):
        return (
            self.hardpoints["BACK_TIRE_LEFT"][1]
            - self.hardpoints["BACK_TIRE_RIGHT"][1]
        )

    def _frontAxleCenter(self):
        left = self.hardpoints["FRONT_TIRE_LEFT"]
        right = self.hardpoints["FRONT_TIRE_RIGHT"]

        return [
            (left[i] + right[i]) / 2
            for i in range(3)
        ]

    def _backAxleCenter(self):
        left = self.hardpoints["BACK_TIRE_LEFT"]
        right = self.hardpoints["BACK_TIRE_RIGHT"]

        return [
            (left[i] + right[i]) / 2
            for i in range(3)
        ]
