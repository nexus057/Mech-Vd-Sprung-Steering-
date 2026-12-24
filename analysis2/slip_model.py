import math
import numpy as np

from steering import Steering
from vehicle_config import VEHICLE, TIRE
from tire_table import TireTable

def ackermann_inner_angle(d_outer_rad, ack_pct, T, L):
    if d_outer_rad <= 1e-6:
        return d_outer_rad
    cot_inner = (1.0 / math.tan(d_outer_rad)) - (ack_pct / 100.0) * (T / L)
    if cot_inner <= 1e-4:
        return None
    return math.atan(1.0 / cot_inner)

class SlipVehicleModel:
    def __init__(self, hardpoints=None, vehicle_cfg=None, tire=None):
        cfg = VEHICLE if vehicle_cfg is None else vehicle_cfg
        self.steering = Steering(hardpoints, tireWidth=None) if hardpoints is not None else None
        self.tire = TireTable(TIRE["mat_file"]) if tire is None else tire

        self.g = 9.81
        self.m = cfg["mass_total"]
        self.L = cfg["wheelbase"]
        self.Tf = cfg["track_front"]
        self.Tr = cfg["track_rear"]
        self.b = cfg["cg_front_frac"] * self.L # distance from rear axel to CG
        self.a = self.L - self.b
        self.h_cg = cfg["cg_height"]
        self.chi_f = cfg["front_lltd"]

        self.toe_rad = math.radians(cfg["front_static_toe_out_deg"])
        self.rear_toe_rad = math.radians(cfg["rear_static_toe_in_deg"])

        self.camber_f0 = cfg["front_static_camber_deg"]
        self.camber_r0 = cfg["rear_static_camber_deg"]
        self.camber_gain_f = cfg["front_camber_gain_deg_per_g"]
        self.camber_gain_r = cfg["rear_camber_gain_deg_per_g"]

        self.Fz_f_static = self.m * self.g * (self.b / self.L)
        self.Fz_r_static = self.m * self.g * (self.a / self.L)

    def wheel_loads(self, ay):
        # calculate load on each wheel
        dFz_f = (self.m * ay * self.h_cg / self.Tf) * self.chi_f
        dFz_r = (self.m * ay * self.h_cg / self.Tr) * (1.0 - self.chi_f)
        return {
            "FL": max(0.0, 0.5 * self.Fz_f_static - dFz_f),
            "FR": max(0.0, 0.5 * self.Fz_f_static + dFz_f),
            "RL": max(0.0, 0.5 * self.Fz_r_static - dFz_r),
            "RR": max(0.0, 0.5 * self.Fz_r_static + dFz_r),
        }

    def _residuals(self, vx, vy, r, d_fl, d_fr):
        V = math.hypot(vx, vy)
        beta = math.atan2(vy, vx)
        ay_body = vx * r
        Fz = self.wheel_loads(ay_body)
        gamma = self.wheel_inclinations_rad(ay_body)

        wheels = {
            "FL": (self.a, +0.5 * self.Tf, d_fl),
            "FR": (self.a, -0.5 * self.Tf, d_fr),
            "RL": (-self.b, +0.5 * self.Tr, -self.rear_toe_rad),
            "RR": (-self.b, -0.5 * self.Tr, +self.rear_toe_rad),
        }

        alpha, Fy, drag_w = {}, {}, {}
        Fy_total, Mz_total, Fx_resist = 0.0, 0.0, 0.0

        for name, (x, y, delta) in wheels.items():
            vx_w = max(vx - r * y, 0.05)
            vy_w = vy + r * x
            v_w = math.hypot(vx_w, vy_w)

            alpha[name] = delta - math.atan2(vy_w, vx_w)
            Fy[name] = self.tire.lateral_force(alpha[name], Fz[name], gamma[name])

            # True path-frame induced drag per wheel = slip power / V
            drag_w[name] = Fy[name] * (v_w / max(V, 1e-6)) * math.sin(alpha[name])

            Fy_total += Fy[name] * math.cos(delta)
            Mz_total += x * Fy[name] * math.cos(delta) + y * Fy[name] * math.sin(delta)
            Fx_resist += Fy[name] * math.sin(delta)

        res = np.array([Fy_total - self.m * ay_body, Mz_total], dtype=float)
        drag_info = {
            "front": drag_w["FL"] + drag_w["FR"],
            "rear": drag_w["RL"] + drag_w["RR"],
            "total": sum(drag_w.values()),
            "energy_check": (Fx_resist - self.m * r * vy) * math.cos(beta),
        }
        return res, alpha, Fy, Fz, gamma, drag_info

    def solve_from_steer_angles(self, d_fl, d_fr, vx, initial_guess=None):
        d_avg = 0.5 * (d_fl + d_fr)
        if abs(d_avg) < 1e-9 or vx < 0.1:
            return {
                "converged": True, "V": vx, "R": math.inf, "ay": 0.0, "ay_g": 0.0,
                "r": 0.0, "vy": 0.0, "beta_deg": 0.0,
                "drag_front": 0.0, "drag_rear": 0.0, "drag_total": 0.0, "drag_energy_check": 0.0,
                "alpha_deg": {"FL": 0.0, "FR": 0.0, "RL": 0.0, "RR": 0.0},
                "Fy": {"FL": 0.0, "FR": 0.0, "RL": 0.0, "RR": 0.0},
                "Fz": self.wheel_loads(0.0),
                "gamma_deg": {k: math.degrees(v) for k, v in self.wheel_inclinations_rad(0.0).items()},
                "delta_deg": {"LEFT": math.degrees(d_fl), "RIGHT": math.degrees(d_fr)},
            }

        if initial_guess is not None:
            x = np.array(initial_guess, dtype=float)
        else:
            r_kin = (vx / self.L) * math.tan(d_avg)
            x = np.array([self.b * r_kin, r_kin], dtype=float)

        eps = 1e-6
        converged = False

        # find equilibrium
        for _ in range(60):
            res, alpha, Fy, Fz, gamma, drag_info = self._residuals(vx, x[0], x[1], d_fl, d_fr)
            norm_res = np.linalg.norm(res)
            if norm_res < 1e-4:
                converged = True
                break

            J = np.zeros((2, 2))
            for j in range(2):
                dx = np.zeros(2)
                dx[j] = eps
                res_p = self._residuals(vx, x[0] + dx[0], x[1] + dx[1], d_fl, d_fr)[0]
                J[:, j] = (res_p - res) / eps

            try:
                step = np.linalg.solve(J, -res)
            except np.linalg.LinAlgError:
                break

            step_norm = np.linalg.norm(step)
            if step_norm > 1.5:
                step *= 1.5 / step_norm

            accepted = False
            for scale in (1.0, 0.5, 0.25, 0.1, 0.05):
                x_try = x + scale * step
                res_try = self._residuals(vx, x_try[0], x_try[1], d_fl, d_fr)[0]
                if np.linalg.norm(res_try) < norm_res:
                    x = x_try
                    accepted = True
                    break
            if not accepted:
                break

        res, alpha, Fy, Fz, gamma, drag_info = self._residuals(vx, x[0], x[1], d_fl, d_fr)
        # car spun out or did not find equilibrium
        if max(abs(math.degrees(v)) for v in alpha.values()) > 22.0 or abs(x[1]) < 1e-6:
            converged = False

        vy, r = x[0], x[1]
        V = math.hypot(vx, vy)
        ay_c = V * r
        R = V / abs(r) if abs(r) > 1e-9 else math.inf

        return {
            "converged": converged,
            "V": V,
            "R": R,
            "ay": ay_c,
            "ay_g": ay_c / self.g,
            "r": r,
            "vy": vy,
            "beta_deg": math.degrees(math.atan2(vy, vx)),
            "drag_front": drag_info["front"],
            "drag_rear": drag_info["rear"],
            "drag_total": drag_info["total"],
            "drag_energy_check": drag_info["energy_check"],
            "alpha_deg": {k: math.degrees(v) for k, v in alpha.items()},
            "Fy": Fy,
            "Fz": Fz,
            "gamma_deg": {k: math.degrees(v) for k, v in gamma.items()},
            "delta_deg": {"LEFT": math.degrees(d_fl), "RIGHT": math.degrees(d_fr)},
        }

    # currently unused method (requires hardpoitns)
    def solve_from_rack(self, rack_travel, vx, use_3d=True, initial_guess=None, ack_pct=None):
        if abs(rack_travel) < 1e-9:
            return self.solve_from_steer_angles(self.toe_rad, -self.toe_rad, vx, initial_guess)

        angles = self.steering.getWheelAngles3D(rack_travel) if use_3d else self.steering.getWheelAngles(rack_travel)

        if ack_pct is None:
            d_fl = math.radians(angles["LEFT"]) + self.toe_rad
            d_fr = math.radians(angles["RIGHT"]) - self.toe_rad
        else:
            side = "RIGHT" if rack_travel > 0 else "LEFT"
            d_out = abs(math.radians(angles[side]))
            d_in = ackermann_inner_angle(d_out, ack_pct, self.Tf, self.L)
            if d_in is None:
                raise ValueError("Invalid inner wheel angle for requested ack_pct")
            if rack_travel > 0:
                d_fl = d_in + self.toe_rad
                d_fr = d_out - self.toe_rad
            else:
                d_fl = -d_out + self.toe_rad
                d_fr = -d_in - self.toe_rad

        return self.solve_from_steer_angles(d_fl, d_fr, vx, initial_guess=initial_guess)

    # currently unused method (requires hardpoints)
    def required_rack_for_corner(self, target_radius, vx, max_travel=None, use_3d=True, ack_pct=None):
        if max_travel is None:
            max_travel = abs(self.steering.getRackTravel3D(30, "FL")) - 1e-4

        travels = np.linspace(0.0005, max_travel, 120)
        prev_guess = None
        prev_tr = None
        prev_ay = -1.0

        for tr in travels:
            state = self.solve_from_rack(tr, vx, use_3d=use_3d, initial_guess=prev_guess, ack_pct=ack_pct)
            if not state["converged"] or state["ay_g"] < prev_ay - 1e-4:
                return None, None

            prev_guess = (state["vy"], state["r"])
            prev_ay = state["ay_g"]

            if state["R"] <= target_radius:
                if prev_tr is None:
                    return tr, state

                lo, hi = prev_tr, tr
                for _ in range(25):
                    mid = 0.5 * (lo + hi)
                    st = self.solve_from_rack(mid, vx, use_3d=use_3d, initial_guess=prev_guess, ack_pct=ack_pct)
                    if not st["converged"]:
                        hi = mid
                        continue
                    prev_guess = (st["vy"], st["r"])
                    if abs(st["R"] - target_radius) < 1e-4:
                        return mid, st
                    if st["R"] > target_radius:
                        lo = mid
                    else:
                        hi = mid

                mid = 0.5 * (lo + hi)
                return mid, self.solve_from_rack(mid, vx, use_3d=use_3d, initial_guess=prev_guess, ack_pct=ack_pct)

            prev_tr = tr

        return None, None

    def _eval_corner(self, R, V, beta, d_out, ack_pct):
        # evlauate _residuals at fixed R and V values (where yaw rate is constant) for trial chassis sideslip and outer steer angle
        d_fl, d_fr = self.front_steer_pair(d_out, ack_pct)
        if d_fl is None or d_fl > math.radians(45.0):
            return None
        r = V / R
        vx = V * math.cos(beta)
        vy = V * math.sin(beta)
        res, alpha, Fy, Fz, gamma, drag_info = self._residuals(vx, vy, r, d_fl, d_fr)
        return res, alpha, Fy, Fz, gamma, drag_info, d_fl, d_fr, vx, vy, r

    def _solve_corner_step(self, R, ay_g, ack_pct, initial_guess, max_steer_deg=35.0):
        # solve for sideslip and outer steer angle at fixed radius, G
        V = math.sqrt(ay_g * self.g * R)
        u = np.array(initial_guess, dtype=float)
        eps = 1e-5
        converged = False
        J = None
        out = None

        for _ in range(50):
            out = self._eval_corner(R, V, u[0], u[1], ack_pct)
            if out is None:
                return None
            res = out[0]
            norm_res = np.linalg.norm(res)

            # 2x2 finite-difference Jacobian with respect to [beta, d_out]
            J = np.zeros((2, 2))
            for j in range(2):
                du = np.zeros(2)
                du[j] = eps
                out_p = self._eval_corner(R, V, u[0] + du[0], u[1] + du[1], ack_pct)
                if out_p is None:
                    return None
                J[:, j] = (out_p[0] - res) / eps

            if norm_res < 1e-3:
                converged = True
                break

            try:
                step = np.linalg.solve(J, -res)
            except np.linalg.LinAlgError:
                return None

            # Limit angular step size to avoid jumping over the tire peak
            step_norm = np.linalg.norm(step)
            if step_norm > 0.08:
                step *= 0.08 / step_norm

            accepted = False
            for scale in (1.0, 0.5, 0.25, 0.1, 0.05):
                u_try = u + scale * step
                if abs(u_try[0]) > math.radians(45.0):
                    continue
                if u_try[1] <= 1e-5 or u_try[1] > math.radians(max_steer_deg):
                    continue
                out_try = self._eval_corner(R, V, u_try[0], u_try[1], ack_pct)
                if out_try is not None and np.linalg.norm(out_try[0]) < norm_res:
                    u = u_try
                    accepted = True
                    break
            if not accepted:
                return None

        if not converged or out is None or J is None:
            return None

        res, alpha, Fy, Fz, gamma, drag_info, d_fl, d_fr, vx, vy, r = out

        # Check if tires are at pre-peak conditions (front stiffness > 0 and det(J) < 0)
        S_f = float((self.b * J[0, 1] + J[1, 1]) / self.L)
        det_J = float(np.linalg.det(J))
        if S_f <= 0.0 or det_J >= 0.0 or math.degrees(d_fl) > max_steer_deg:
            return None

        # check rear axle cornering stiffness to check which axle runs out of stiffness first
        out_rp = self._eval_corner(R, V, u[0] + eps, u[1], ack_pct)
        out_rm = self._eval_corner(R, V, u[0] - eps, u[1], ack_pct)
        if out_rp is not None and out_rm is not None:
            fyr_p = (out_rp[2]["RL"] + out_rp[2]["RR"]) * math.cos(self.rear_toe_rad)
            fyr_m = (out_rm[2]["RL"] + out_rm[2]["RR"]) * math.cos(self.rear_toe_rad)
            C_r = float(-(fyr_p - fyr_m) / (2.0 * eps))
        else:
            C_r = float(-det_J / max(self.L * S_f, 1e-9))

        # Check .tir validity bounds on all 4 wheels
        flags = {}
        for w in ("FL", "FR", "RL", "RR"):
            w_flags = self.tire.check_validity(Fz[w], alpha[w], gamma[w])
            if w_flags:
                flags[w] = w_flags

        return {
            "V": V,
            "R": R,
            "r": r,
            "vx": vx,
            "vy": vy,
            "ay_g": ay_g,
            "beta_deg": math.degrees(u[0]),
            "d_out_rad": float(u[1]),
            "u": (float(u[0]), float(u[1])),
            "S_f": S_f,
            "C_r": C_r,
            "drag_front": drag_info["front"],
            "drag_rear": drag_info["rear"],
            "drag_total": drag_info["total"],
            "drag_energy_check": drag_info["energy_check"],
            "alpha_deg": {k: math.degrees(v) for k, v in alpha.items()},
            "Fy": Fy,
            "Fz": Fz,
            "gamma_deg": {k: math.degrees(v) for k, v in gamma.items()},
            "delta_deg": {"LEFT": math.degrees(d_fl), "RIGHT": math.degrees(d_fr)},
            "validity_flags": flags,
        }

    def solve_fixed_corner(self, R, ay_g, ack_pct, initial_guess=None, max_steer_deg=35.0):
        # solve fixed R, ay_g and ack_pct using a low-G continuation to stay in the pre-peak zone.
        if initial_guess is not None:
            return self._solve_corner_step(R, ay_g, ack_pct, initial_guess, max_steer_deg)

        guess = (math.atan2(self.b, R), math.atan2(self.L, R + 0.5 * self.Tf))
        if ay_g <= 0.45:
            return self._solve_corner_step(R, ay_g, ack_pct, guess, max_steer_deg)

        n_steps = max(2, int(math.ceil(ay_g / 0.35)))
        st = None
        for g_val in np.linspace(0.25, ay_g, n_steps):
            st = self._solve_corner_step(R, float(g_val), ack_pct, guess, max_steer_deg)
            if st is None:
                return None
            guess = st["u"]
        return st

    def find_corner_limit(self, R, ack_pct, step_g=0.05, max_g=2.4, max_steer_deg=35.0):
        # finds true maximum steady state G at fixed R
        # Move in steady state G at fixed radius until saturation occurs, then bisect
        g_curr = 0.20
        last_ok_g = None
        last_ok_st = None
        guess = (math.atan2(self.b, R), math.atan2(self.L, R + 0.5 * self.Tf))

        while g_curr <= max_g:
            st = self._solve_corner_step(R, g_curr, ack_pct, guess, max_steer_deg)
            if st is None:
                break
            last_ok_g = g_curr
            last_ok_st = st
            guess = st["u"]
            g_curr += step_g

        if last_ok_st is None:
            return None

        lo, hi = last_ok_g, g_curr
        for _ in range(14):
            mid = 0.5 * (lo + hi)
            st = self._solve_corner_step(R, mid, ack_pct, guess, max_steer_deg)
            if st is not None:
                lo = mid
                last_ok_st = st
                guess = st["u"]
            else:
                hi = mid

        if last_ok_st["delta_deg"]["LEFT"] >= max_steer_deg - 0.5:
            limiter = "Steering Lock"
        elif last_ok_st["S_f"] < last_ok_st["C_r"]:
            limiter = "Front (Understeer)"
        else:
            limiter = "Rear (Oversteer)"

        last_ok_st["limiter"] = limiter
        return last_ok_st
    
    def wheel_inclinations_rad(self, ay_body):
        # ISO inclination at any lateral G
        ay_g = ay_body / self.g
        return {
            "FL": math.radians(-self.camber_f0 + self.camber_gain_f * ay_g),
            "FR": math.radians(+self.camber_f0 + self.camber_gain_f * ay_g),
            "RL": math.radians(-self.camber_r0 + self.camber_gain_r * ay_g),
            "RR": math.radians(+self.camber_r0 + self.camber_gain_r * ay_g),
        }

    def front_steer_pair(self, d_out_rad, ack_pct):
        # returns front wheel angles using the outer steer angle and ackermann, does not use hardpoints
        if abs(d_out_rad) < 1e-9:
            return self.toe_rad, -self.toe_rad
        d_in = ackermann_inner_angle(abs(d_out_rad), ack_pct, self.Tf, self.L)
        if d_in is None:
            return None, None
        if d_out_rad > 0.0:  # Left turn: FL inner, FR outer
            return +d_in + self.toe_rad, +d_out_rad - self.toe_rad
        return d_out_rad + self.toe_rad, -d_in - self.toe_rad


# not required for analysis, written for my own reference
if __name__ == "__main__":
    veh = SlipVehicleModel()

    op = veh.solve_fixed_corner(R=9.125, ay_g=1.25, ack_pct=40.0)
    d_fl, d_fr = veh.front_steer_pair(op["d_out_rad"], ack_pct=40.0)
    chk = veh.solve_from_steer_angles(d_fl, d_fr, vx=op["vx"])
    print(f"Cross-check (Skidpad 1.25G): R={chk['R']:.4f} m (err={abs(chk['R']-9.125):.5f} m) | "
          f"Drag diff={abs(op['drag_total'] - chk['drag_total']):.5f} N\n")

    for name, R in (("Hairpin", 4.5), ("Skidpad", 9.125), ("Sweeper", 18.0)):
        lim = veh.find_corner_limit(R, ack_pct=40.0)
        print(
            f"{name:8s} (R={R:5.2f}m) | Max: {lim['ay_g']:.3f} G [{lim['limiter']}] | "
            f"Steer In/Out: {lim['delta_deg']['LEFT']:.1f}/{lim['delta_deg']['RIGHT']:.1f} deg | "
            f"Flags: {lim['validity_flags']}"
        )