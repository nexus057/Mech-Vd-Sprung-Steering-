import math
import os
import numpy as np
from scipy.io import loadmat
from scipy.interpolate import RegularGridInterpolator

class TireTable:
    def __init__(self, mat_file="hoosier_r20_10psi_table.mat"):
        if not os.path.isabs(mat_file):
            mat_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), mat_file)

        # read and load the tire info
        data = loadmat(mat_file)
        self.fz_grid = data["Fz_grid"].ravel()
        self.alpha_grid = data["alpha_grid"].ravel()
        self.gamma_grid = data["gamma_grid"].ravel()
        self.fy_table = data["Fy_table"]

        self.fz_min, self.fz_max = float(self.fz_grid[0]), float(self.fz_grid[-1])
        self.alpha_min, self.alpha_max = float(self.alpha_grid[0]), float(self.alpha_grid[-1])
        self.gamma_min, self.gamma_max = float(self.gamma_grid[0]), float(self.gamma_grid[-1])

        self._interp = RegularGridInterpolator(
            (self.fz_grid, self.alpha_grid, self.gamma_grid),
            self.fy_table,
            method="linear",
        )

    def lateral_force(self, alpha_veh_rad, Fz, gamma_iso_rad=0.0):
        if Fz <= 0.0:
            return 0.0

        # prevent extrapolation
        fz_c = min(max(Fz, self.fz_min), self.fz_max)
        a_iso_c = min(max(-alpha_veh_rad, self.alpha_min), self.alpha_max)
        g_iso_c = min(max(gamma_iso_rad, self.gamma_min), self.gamma_max)

        return float(self._interp((fz_c, a_iso_c, g_iso_c)).item())

    def check_validity(self, Fz, alpha_veh_rad, gamma_iso_rad=0.0):
        # checks and returns if any cases where extrapolation was needed occured
        flags = []
        if Fz < self.fz_min:
            flags.append(f"Fz<{self.fz_min:.0f}N")
        elif Fz > self.fz_max:
            flags.append(f"Fz>{self.fz_max:.0f}N")
        if not (self.alpha_min <= -alpha_veh_rad <= self.alpha_max):
            flags.append(f"|alpha|>{math.degrees(self.alpha_max):.1f}deg")
        if not (self.gamma_min <= gamma_iso_rad <= self.gamma_max):
            flags.append(f"|gamma|>{math.degrees(self.gamma_max):.1f}deg")
        return flags

# not required for analysis - only for my reference
if __name__ == "__main__":
    tire = TireTable()
    alphas = np.linspace(0.0, 11.8, 237)
    for fz in (250.0, 671.8, 1050.0):
        fys = [tire.lateral_force(math.radians(a), fz, 0.0) for a in alphas]
        i = int(np.argmax(fys))
        print(f"Fz={fz:6.1f} N | Peak Fy={fys[i]:7.1f} N (mu={fys[i]/fz:.3f}) @ alpha={alphas[i]:.2f} deg")

    print(f"Camber -2 deg -> Fy={tire.lateral_force(0.0, 671.8, math.radians(-2.0)):+.1f} N | "
          f"+2 deg -> Fy={tire.lateral_force(0.0, 671.8, math.radians(+2.0)):+.1f} N")