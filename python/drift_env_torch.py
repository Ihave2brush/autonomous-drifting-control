"""Vectorized PyTorch 3-DOF Nonlinear Bicycle & 5D Polar Drift Environment.

Implements exact mathematical parity with the frozen Base-MATLAB S2 plant:
  - config/vehicle_params.json (zero hardcoded vehicle/tire constants)
  - config/test_protocol.json  (simulation step, skidpad geometry, termination)
  - models/vehicle_tire_axle.m (Option B separate front/rear Pacejka, smooth
    analytical extension beyond |alpha| > 0.3239 rad, physical Fx_r_eff
    saturation, smooth rear friction circle)
  - models/vehicle_dynamics.m  (3-DOF body dynamics with exact atan2 slip)
  - models/vehicle_kinematics.m (global planar [X, Y, psi] kinematics)
  - models/polar_error_kinematics.m (rotation-invariant 5D polar [e_r, e_chi])
  - models/rk4_step.m & models/simulate_open_loop.m (fixed-step RK4, dt=0.002 s)

Supports both torch.float64 (strict numerical parity) and torch.float32
(high-throughput batched GPU simulation on RTX 5090).
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Sequence, Tuple, Union

import torch


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_VEHICLE_PARAMS_PATH = REPO_ROOT / "config" / "vehicle_params.json"
DEFAULT_TEST_PROTOCOL_PATH = REPO_ROOT / "config" / "test_protocol.json"


@dataclass(frozen=True)
class AxleTireParams:
    """Single-axle Option B Pacejka surrogate parameters (SI units)."""

    Fz_w: float
    Fz_axle: float
    B: float
    C: float
    D_w: float
    D_axle: float
    E: float
    mu_nom: float
    C_alpha: float
    C_alpha_axle: float
    alpha_peak_rad: float
    alpha_peak_deg: float
    alpha_official_max_rad: float


@dataclass(frozen=True)
class VehicleParams:
    """Frozen vehicle, Option B tire, friction circle, and actuator parameters."""

    version: str
    freeze_date: str
    source_path: str

    # Mass, inertia, geometry, static loads (SI)
    m: float
    Iz: float
    g: float
    lf: float
    lr: float
    L: float
    Fz_f: float
    Fz_r: float
    Fz_fw: float
    Fz_rw: float
    Re_ref_m: float

    # Separate front/rear Option B tire surrogates
    front: AxleTireParams
    rear: AxleTireParams

    # Smooth friction circle & official alpha domain
    epsilon_F_ratio: float
    alpha_official_max_rad: float
    alpha_official_max_deg: float

    # Actuator limits (SI)
    delta_min_rad: float
    delta_max_rad: float
    delta_max_deg: float
    delta_rate_max_rad_s: float
    delta_rate_max_deg_s: float
    Fx_r_min_N: float
    Fx_r_max_cap_N: float
    Fx_r_max_mu_ratio: float
    Fx_r_max_nominal_N: float
    Fx_r_rate_max_N_s: float


def load_vehicle_params(
    json_path: Optional[Union[str, Path]] = None,
) -> VehicleParams:
    """Dynamically load frozen v1.0 vehicle and Option B tire parameters."""
    path = Path(json_path) if json_path is not None else DEFAULT_VEHICLE_PARAMS_PATH
    if not path.is_file():
        raise FileNotFoundError(f"Vehicle parameter file not found: {path}")

    with path.open("r", encoding="utf-8") as f:
        raw = json.load(f)

    v = raw["vehicle"]
    tf = raw["tire"]["front"]
    tr = raw["tire"]["rear"]
    op = raw["tire"]["operating_conditions"]
    fc = raw["tire"]["friction_circle"]
    act = raw["actuators"]

    front = AxleTireParams(
        Fz_w=float(tf["Fz_w"]),
        Fz_axle=float(tf["Fz_axle"]),
        B=float(tf["B"]),
        C=float(tf["C"]),
        D_w=float(tf["D_w"]),
        D_axle=float(tf["D_axle"]),
        E=float(tf["E"]),
        mu_nom=float(tf["mu_nom"]),
        C_alpha=float(tf["C_alpha"]),
        C_alpha_axle=float(tf["C_alpha_axle"]),
        alpha_peak_rad=float(tf["alpha_peak_rad"]),
        alpha_peak_deg=float(tf["alpha_peak_deg"]),
        alpha_official_max_rad=float(tf["alpha_official_max_rad"]),
    )
    rear = AxleTireParams(
        Fz_w=float(tr["Fz_w"]),
        Fz_axle=float(tr["Fz_axle"]),
        B=float(tr["B"]),
        C=float(tr["C"]),
        D_w=float(tr["D_w"]),
        D_axle=float(tr["D_axle"]),
        E=float(tr["E"]),
        mu_nom=float(tr["mu_nom"]),
        C_alpha=float(tr["C_alpha"]),
        C_alpha_axle=float(tr["C_alpha_axle"]),
        alpha_peak_rad=float(tr["alpha_peak_rad"]),
        alpha_peak_deg=float(tr["alpha_peak_deg"]),
        alpha_official_max_rad=float(tr["alpha_official_max_rad"]),
    )

    m = float(v["m"])
    Iz = float(v["Iz"])
    g = float(v["g"])
    lf = float(v["lf"])
    lr = float(v["lr"])
    L = float(v["L"])
    Fz_f = float(v["Fz_f"])
    Fz_r = float(v["Fz_r"])
    Fz_fw = float(v["Fz_fw"])
    Fz_rw = float(v["Fz_rw"])

    Fx_r_max_cap = float(act["Fx_r_max_cap_N"])
    Fx_r_max_mu_ratio = float(act["Fx_r_max_mu_ratio"])
    Fx_r_max_nominal = min(Fx_r_max_cap, Fx_r_max_mu_ratio * rear.mu_nom * Fz_r)

    # Identical physical self-consistency checks as models/load_vehicle_params.m
    if abs(L - (lf + lr)) >= 1e-12:
        raise ValueError(f"Geometry mismatch: L={L} != lf+lr={lf + lr}")
    if abs(Fz_f - m * g * lr / L) >= 1e-9:
        raise ValueError("Front axle static load mismatch.")
    if abs(Fz_r - m * g * lf / L) >= 1e-9:
        raise ValueError("Rear axle static load mismatch.")
    if abs(2.0 * front.D_w - front.mu_nom * Fz_f) >= 1e-9:
        raise ValueError("Front axle envelope mismatch: 2*D_w != mu_nom*Fz_f.")
    if abs(2.0 * rear.D_w - rear.mu_nom * Fz_r) >= 1e-9:
        raise ValueError("Rear axle envelope mismatch: 2*D_w != mu_nom*Fz_r.")

    return VehicleParams(
        version=str(raw["version"]),
        freeze_date=str(raw["freeze_date"]),
        source_path=str(path),
        m=m,
        Iz=Iz,
        g=g,
        lf=lf,
        lr=lr,
        L=L,
        Fz_f=Fz_f,
        Fz_r=Fz_r,
        Fz_fw=Fz_fw,
        Fz_rw=Fz_rw,
        Re_ref_m=float(v["Re_ref_m"]),
        front=front,
        rear=rear,
        epsilon_F_ratio=float(fc["epsilon_F_ratio"]),
        alpha_official_max_rad=float(op["alpha_official_max_rad"]),
        alpha_official_max_deg=float(op["alpha_official_max_deg"]),
        delta_min_rad=float(act["delta_min_rad"]),
        delta_max_rad=float(act["delta_max_rad"]),
        delta_max_deg=float(act["delta_max_deg"]),
        delta_rate_max_rad_s=float(act["delta_rate_max_rad_s"]),
        delta_rate_max_deg_s=float(act["delta_rate_max_deg_s"]),
        Fx_r_min_N=float(act["Fx_r_min_N"]),
        Fx_r_max_cap_N=Fx_r_max_cap,
        Fx_r_max_mu_ratio=Fx_r_max_mu_ratio,
        Fx_r_max_nominal_N=Fx_r_max_nominal,
        Fx_r_rate_max_N_s=float(act["Fx_r_rate_max_N_s"]),
    )


def load_test_protocol(
    json_path: Optional[Union[str, Path]] = None,
) -> Dict[str, Any]:
    """Dynamically load frozen v1.0 simulation and evaluation protocol."""
    path = Path(json_path) if json_path is not None else DEFAULT_TEST_PROTOCOL_PATH
    if not path.is_file():
        raise FileNotFoundError(f"Test protocol file not found: {path}")
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def wrap_angle(angle: torch.Tensor) -> torch.Tensor:
    """Wrap angle to (-pi, pi] identically to polar_error_kinematics.m."""
    return torch.atan2(torch.sin(angle), torch.cos(angle))


class VehiclePlantTorch:
    """Batched PyTorch 3-DOF nonlinear bicycle + global + 5D polar plant.

    All physical and protocol parameters are loaded dynamically from JSON.
    Every method supports arbitrary leading batch dimensions `(...)`.
    """

    def __init__(
        self,
        params: Optional[VehicleParams] = None,
        protocol: Optional[Dict[str, Any]] = None,
        params_path: Optional[Union[str, Path]] = None,
        protocol_path: Optional[Union[str, Path]] = None,
        device: Union[str, torch.device] = "cpu",
        dtype: torch.dtype = torch.float64,
    ) -> None:
        self.params = params if params is not None else load_vehicle_params(params_path)
        self.protocol = (
            protocol if protocol is not None else load_test_protocol(protocol_path)
        )
        self.device = torch.device(device)
        self.dtype = dtype

        sim_cfg = self.protocol["simulation"]
        skid_cfg = self.protocol["skidpad"]
        term_cfg = self.protocol["termination"]

        self.dt_sim = float(sim_cfg["dt_sim"])
        self.Ts_ctrl = float(sim_cfg["Ts_ctrl"])
        self.substeps = int(sim_cfg["substeps"])
        self.T_sim = float(sim_cfg["T_sim"])

        self.R_star_default = float(skid_cfg["R_star"])
        self.center_default = (
            float(skid_cfg["center_m"][0]),
            float(skid_cfg["center_m"][1]),
        )

        self.beta_max_rad = float(term_cfg["beta_max_rad"])
        self.e_r_max_m = float(term_cfg["e_r_max_m"])
        self.vx_min_m_s = float(term_cfg["vx_min_m_s"])

    def _as_tensor(self, value: Union[float, int, Sequence[Any], torch.Tensor]) -> torch.Tensor:
        if isinstance(value, torch.Tensor):
            return value.to(device=self.device, dtype=self.dtype)
        return torch.as_tensor(value, device=self.device, dtype=self.dtype)

    def tire_axle(
        self,
        alpha_f: torch.Tensor,
        alpha_r: torch.Tensor,
        Fx_r_cmd: torch.Tensor,
        mu_scale: Union[float, torch.Tensor] = 1.0,
        return_info: bool = False,
    ) -> Union[
        Tuple[torch.Tensor, torch.Tensor, torch.Tensor],
        Tuple[torch.Tensor, torch.Tensor, torch.Tensor, Dict[str, torch.Tensor]],
    ]:
        """Front/rear Option B Pacejka axle forces with floor-regularized friction circle.

        Matches models/vehicle_tire_axle.m exactly:
          - D_f = mu_scale * front.mu_nom * Fz_f
          - q_r = mu_scale * rear.mu_nom * Fz_r
          - Fx_r_eff = min(max(Fx_r_cmd, 0.0), q_r)
          - Fy_r_cap = sqrt(max(q_r^2 - Fx_r_eff^2, (epsilon_F_ratio * q_r)^2))
          - Smooth analytical Pacejka evaluation beyond |alpha| > 0.3239 rad.

        Returns:
          (Fy_f, Fy_r, Fx_r_eff) or (Fy_f, Fy_r, Fx_r_eff, info)
        """
        p = self.params
        if isinstance(mu_scale, (tuple, list)) and len(mu_scale) == 2:
            ms_f, ms_r = mu_scale[0], mu_scale[1]
        elif (
            isinstance(mu_scale, torch.Tensor)
            and mu_scale.ndim == alpha_f.ndim + 1
            and mu_scale.shape[-1] == 2
        ):
            ms_f = mu_scale[..., 0]
            ms_r = mu_scale[..., 1]
        else:
            ms_f = mu_scale
            ms_r = mu_scale
        mu_f = ms_f * p.front.mu_nom
        mu_r = ms_r * p.rear.mu_nom

        D_f = mu_f * p.Fz_f
        q_r = mu_r * p.Fz_r

        # Ensure q_r is a tensor of compatible dtype/device for torch.minimum
        if not isinstance(q_r, torch.Tensor):
            q_r_t = torch.full_like(Fx_r_cmd, q_r)
        else:
            q_r_t = q_r

        # Plant longitudinal force physical saturation: min(max(Fx_r_cmd, 0), q_r)
        Fx_r_eff = torch.minimum(torch.clamp(Fx_r_cmd, min=0.0), q_r_t)

        # Front axle pure lateral Pacejka (passive front axle: Fx_f = 0)
        zf = p.front.B * alpha_f
        Fy_f = D_f * torch.sin(
            p.front.C * torch.atan(zf - p.front.E * (zf - torch.atan(zf)))
        )

        # Rear axle floor-regularized friction-circle lateral capacity
        eps_F = p.epsilon_F_ratio * q_r_t
        Fy_r_cap = torch.sqrt(
            torch.maximum(q_r_t * q_r_t - Fx_r_eff * Fx_r_eff, eps_F * eps_F)
        )

        # Rear axle combined-slip lateral Pacejka
        zr = p.rear.B * alpha_r
        Fy_r = Fy_r_cap * torch.sin(
            p.rear.C * torch.atan(zr - p.rear.E * (zr - torch.atan(zr)))
        )

        if not return_info:
            return Fy_f, Fy_r, Fx_r_eff

        alpha_lim = p.alpha_official_max_rad
        out_f = torch.abs(alpha_f) > alpha_lim
        out_r = torch.abs(alpha_r) > alpha_lim
        info = {
            "mu_f": mu_f if isinstance(mu_f, torch.Tensor) else torch.full_like(Fx_r_cmd, mu_f),
            "mu_r": mu_r if isinstance(mu_r, torch.Tensor) else torch.full_like(Fx_r_cmd, mu_r),
            "D_f": D_f if isinstance(D_f, torch.Tensor) else torch.full_like(Fx_r_cmd, D_f),
            "q_r": q_r_t,
            "Fx_r_cmd": Fx_r_cmd,
            "Fx_r_eff": Fx_r_eff,
            "Fx_r_saturated_by_plant": (Fx_r_cmd > q_r_t) | (Fx_r_cmd < 0.0),
            "Fy_r_cap": Fy_r_cap,
            "alpha_f_out_of_domain": out_f,
            "alpha_r_out_of_domain": out_r,
        }
        return Fy_f, Fy_r, Fx_r_eff, info

    def dynamics_3dof(
        self,
        x3: torch.Tensor,
        u: torch.Tensor,
        mu_scale: Union[float, torch.Tensor] = 1.0,
        return_diag: bool = False,
    ) -> Union[torch.Tensor, Tuple[torch.Tensor, Dict[str, torch.Tensor]]]:
        """3-DOF nonlinear bicycle dynamics matching models/vehicle_dynamics.m.

        Args:
          x3: [..., 3] tensor of (vx, vy, r)
          u:  [..., 2] tensor of (delta, Fx_r_cmd)
          mu_scale: scalar or [...] tensor of friction multiplier
        """
        p = self.params
        vx = x3[..., 0]
        vy = x3[..., 1]
        r = x3[..., 2]

        delta = u[..., 0]
        Fx_r_cmd = u[..., 1]

        cd = torch.cos(delta)
        sd = torch.sin(delta)

        # Exact atan2 slip angles (no small-angle approximation)
        vy_front = vy + p.lf * r
        vxf_t = vx * cd + vy_front * sd
        vyf_t = -vx * sd + vy_front * cd
        alpha_f = -torch.atan2(vyf_t, vxf_t)
        alpha_r = -torch.atan2(vy - p.lr * r, vx)

        if return_diag:
            Fy_f, Fy_r, Fx_r_eff, tire_info = self.tire_axle(
                alpha_f, alpha_r, Fx_r_cmd, mu_scale=mu_scale, return_info=True
            )
        else:
            Fy_f, Fy_r, Fx_r_eff = self.tire_axle(
                alpha_f, alpha_r, Fx_r_cmd, mu_scale=mu_scale, return_info=False
            )

        # Rotate passive front axle lateral force into body frame (Fx_f = 0)
        Fx_f_body = -Fy_f * sd
        Fy_f_body = Fy_f * cd

        # 3-DOF body accelerations
        dvx = (Fx_f_body + Fx_r_eff) / p.m + r * vy
        dvy = (Fy_f_body + Fy_r) / p.m - r * vx
        dr = (p.lf * Fy_f_body - p.lr * Fy_r) / p.Iz

        dx3 = torch.stack((dvx, dvy, dr), dim=-1)

        if not return_diag:
            return dx3

        V2 = vx * vx + vy * vy
        V = torch.sqrt(V2)
        beta = torch.atan2(vy, vx)
        valid_V2 = V2 > 1e-12
        safe_V2 = torch.where(valid_V2, V2, torch.ones_like(V2))
        dbeta = torch.where(valid_V2, (vx * dvy - vy * dvx) / safe_V2, torch.zeros_like(V2))

        diag = {
            "alpha_f": alpha_f,
            "alpha_r": alpha_r,
            "Fy_f": Fy_f,
            "Fy_r": Fy_r,
            "Fy_r_cap": tire_info["Fy_r_cap"],
            "Fx_f_body": Fx_f_body,
            "Fy_f_body": Fy_f_body,
            "Fx_r_cmd": Fx_r_cmd,
            "Fx_r_eff": Fx_r_eff,
            "Fx_r_saturated_by_plant": tire_info["Fx_r_saturated_by_plant"],
            "V": V,
            "beta": beta,
            "dbeta": dbeta,
            "mu_f": tire_info["mu_f"],
            "mu_r": tire_info["mu_r"],
            "alpha_f_out_of_domain": tire_info["alpha_f_out_of_domain"],
            "alpha_r_out_of_domain": tire_info["alpha_r_out_of_domain"],
        }
        return dx3, diag

    @staticmethod
    def kinematics_global(pose: torch.Tensor, x3: torch.Tensor) -> torch.Tensor:
        """Global planar pose kinematics [dX, dY, dpsi] matching vehicle_kinematics.m."""
        psi = pose[..., 2]
        vx = x3[..., 0]
        vy = x3[..., 1]
        r = x3[..., 2]

        cp = torch.cos(psi)
        sp = torch.sin(psi)

        dX = vx * cp - vy * sp
        dY = vx * sp + vy * cp
        dpsi = r
        return torch.stack((dX, dY, dpsi), dim=-1)

    def polar_error_ode(
        self,
        err: torch.Tensor,
        x3: torch.Tensor,
        dx3: torch.Tensor,
        R_star: Optional[Union[float, torch.Tensor]] = None,
        check_singularity: bool = False,
    ) -> torch.Tensor:
        """Rotation-invariant 5D polar error ODE matching polar_error_kinematics.m."""
        R_use = self.R_star_default if R_star is None else R_star
        e_r = err[..., 0]
        e_chi = err[..., 1]

        vx = x3[..., 0]
        vy = x3[..., 1]
        r = x3[..., 2]
        dvx = dx3[..., 0]
        dvy = dx3[..., 1]

        V2 = vx * vx + vy * vy
        V = torch.sqrt(V2)
        valid_V2 = V2 > 1e-12
        safe_V2 = torch.where(valid_V2, V2, torch.ones_like(V2))
        dbeta = torch.where(
            valid_V2, (vx * dvy - vy * dvx) / safe_V2, torch.zeros_like(V2)
        )

        rho = R_use + e_r
        if check_singularity and bool(torch.any(torch.abs(rho) < 1e-6).item()):
            raise ValueError(
                "Radial distance rho = R_star + e_r is singular (|rho| < 1e-6 m)."
            )

        de_r = -V * torch.sin(e_chi)
        de_chi = r + dbeta - (V * torch.cos(e_chi)) / rho
        return torch.stack((de_r, de_chi), dim=-1)

    def global_to_polar(
        self,
        pose: torch.Tensor,
        x3: torch.Tensor,
        R_star: Optional[Union[float, torch.Tensor]] = None,
        center: Optional[Tuple[float, float]] = None,
    ) -> Tuple[torch.Tensor, torch.Tensor, Dict[str, torch.Tensor]]:
        """Convert global pose [X, Y, psi] and body velocities [vx, vy, ...] to (e_r, e_chi)."""
        R_use = self.R_star_default if R_star is None else R_star
        Xc, Yc = self.center_default if center is None else center

        X = pose[..., 0]
        Y = pose[..., 1]
        psi = pose[..., 2]
        vx = x3[..., 0]
        vy = x3[..., 1]

        dx_c = X - Xc
        dy_c = Y - Yc
        rho = torch.hypot(dx_c, dy_c)
        theta = torch.atan2(dy_c, dx_c)
        e_r = rho - R_use

        beta = torch.atan2(vy, vx)
        chi = psi + beta
        chi_tan = theta + 0.5 * math.pi
        e_chi = wrap_angle(chi - chi_tan)

        aux = {
            "rho": rho,
            "theta": theta,
            "beta": beta,
            "chi": chi,
            "chi_tan": chi_tan,
        }
        return e_r, e_chi, aux

    def polar_to_global(
        self,
        err: torch.Tensor,
        x3: torch.Tensor,
        R_star: Optional[Union[float, torch.Tensor]] = None,
        theta: Union[float, torch.Tensor] = 0.0,
        center: Optional[Tuple[float, float]] = None,
    ) -> Tuple[torch.Tensor, Dict[str, torch.Tensor]]:
        """Convert polar error [e_r, e_chi] and body velocities [vx, vy, ...] to [X, Y, psi]."""
        R_use = self.R_star_default if R_star is None else R_star
        Xc, Yc = self.center_default if center is None else center

        e_r = err[..., 0]
        e_chi = err[..., 1]
        vx = x3[..., 0]
        vy = x3[..., 1]

        rho = R_use + e_r
        theta_t = (
            theta.to(device=e_r.device, dtype=e_r.dtype)
            if isinstance(theta, torch.Tensor)
            else torch.full_like(e_r, float(theta))
        )
        X = Xc + rho * torch.cos(theta_t)
        Y = Yc + rho * torch.sin(theta_t)
        beta = torch.atan2(vy, vx)
        chi_tan = theta_t + 0.5 * math.pi
        psi = wrap_angle(chi_tan + e_chi - beta)

        pose = torch.stack((X, Y, psi), dim=-1)
        aux = {
            "rho": rho,
            "theta": theta_t,
            "beta": beta,
            "chi_tan": chi_tan,
        }
        return pose, aux

    def coupled_rhs(
        self,
        x: torch.Tensor,
        u: torch.Tensor,
        mu_scale: Union[float, torch.Tensor] = 1.0,
        R_star: Optional[Union[float, torch.Tensor]] = None,
        mode: str = "8d",
        check_singularity: bool = False,
    ) -> torch.Tensor:
        """Coupled state derivative for 3D, 5D polar, 6D global, or 8D coupled state."""
        x3 = x[..., 0:3]
        dx3 = self.dynamics_3dof(x3, u, mu_scale=mu_scale, return_diag=False)

        if mode == "3d":
            return dx3
        if mode == "5d":
            derr = self.polar_error_ode(
                x[..., 3:5], x3, dx3, R_star=R_star, check_singularity=check_singularity
            )
            return torch.cat((dx3, derr), dim=-1)
        if mode == "6d":
            dpose = self.kinematics_global(x[..., 3:6], x3)
            return torch.cat((dx3, dpose), dim=-1)
        if mode == "8d":
            dpose = self.kinematics_global(x[..., 3:6], x3)
            derr = self.polar_error_ode(
                x[..., 6:8], x3, dx3, R_star=R_star, check_singularity=check_singularity
            )
            return torch.cat((dx3, dpose, derr), dim=-1)
        raise ValueError(f"Unsupported state mode '{mode}'. Expected 3d, 5d, 6d, or 8d.")

    def rk4_step(
        self,
        x: torch.Tensor,
        u: torch.Tensor,
        dt: Optional[float] = None,
        mu_scale: Union[float, torch.Tensor] = 1.0,
        R_star: Optional[Union[float, torch.Tensor]] = None,
        mode: str = "8d",
        check_singularity: bool = False,
    ) -> torch.Tensor:
        """Single fixed-step RK4 integration with ZOH input (u, mu_scale)."""
        h = self.dt_sim if dt is None else float(dt)
        k1 = self.coupled_rhs(
            x, u, mu_scale=mu_scale, R_star=R_star, mode=mode, check_singularity=check_singularity
        )
        k2 = self.coupled_rhs(
            x + 0.5 * h * k1,
            u,
            mu_scale=mu_scale,
            R_star=R_star,
            mode=mode,
            check_singularity=check_singularity,
        )
        k3 = self.coupled_rhs(
            x + 0.5 * h * k2,
            u,
            mu_scale=mu_scale,
            R_star=R_star,
            mode=mode,
            check_singularity=check_singularity,
        )
        k4 = self.coupled_rhs(
            x + h * k3,
            u,
            mu_scale=mu_scale,
            R_star=R_star,
            mode=mode,
            check_singularity=check_singularity,
        )
        return x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    @staticmethod
    def rk4_step_nonautonomous(
        rhs_fn: Callable[[float, torch.Tensor], torch.Tensor],
        t: float,
        x: torch.Tensor,
        dt: float,
    ) -> torch.Tensor:
        """Single fixed-step non-autonomous RK4 step matching models/rk4_step.m."""
        k1 = rhs_fn(t, x)
        k2 = rhs_fn(t + 0.5 * dt, x + 0.5 * dt * k1)
        k3 = rhs_fn(t + 0.5 * dt, x + 0.5 * dt * k2)
        k4 = rhs_fn(t + dt, x + dt * k3)
        return x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    @staticmethod
    def infer_mode(state_dim: int) -> str:
        mapping = {3: "3d", 5: "5d", 6: "6d", 8: "8d"}
        if state_dim not in mapping:
            raise ValueError(
                f"Invalid state dimension {state_dim}. Expected 3, 5, 6, or 8."
            )
        return mapping[state_dim]

    @torch.no_grad()
    def simulate_open_loop(
        self,
        x0: Union[Sequence[float], torch.Tensor],
        u_spec: Union[Sequence[float], torch.Tensor, Callable[[float, torch.Tensor], torch.Tensor]],
        dt: Optional[float] = None,
        T: Optional[float] = None,
        mu_scale: Union[float, Sequence[float], torch.Tensor, Callable[[float], Union[float, torch.Tensor]]] = 1.0,
        R_star: Optional[Union[float, torch.Tensor]] = None,
        center: Optional[Tuple[float, float]] = None,
        mode: Optional[str] = None,
        zoh_per_step: bool = True,
        enable_termination: bool = False,
    ) -> Dict[str, Any]:
        """Fixed-step RK4 open-loop simulation matching models/simulate_open_loop.m.

        Supports unbatched x0 of shape (D,) or batched x0 of shape (B, D).
        """
        dt_use = self.dt_sim if dt is None else float(dt)
        T_use = self.T_sim if T is None else float(T)
        R_use = self.R_star_default if R_star is None else R_star
        center_use = self.center_default if center is None else center

        x0_t = self._as_tensor(x0)
        squeezed_batch = x0_t.ndim == 1
        if squeezed_batch:
            x = x0_t.unsqueeze(0).clone()
        elif x0_t.ndim == 2:
            x = x0_t.clone()
        else:
            raise ValueError(f"x0 must be 1D (D,) or 2D (B, D), got shape {tuple(x0_t.shape)}")

        B, dim = x.shape
        mode_use = self.infer_mode(dim) if mode is None else mode

        N = int(round(T_use / dt_use))
        if abs(N * dt_use - T_use) >= 1e-9:
            raise ValueError(f"T={T_use} must be an integer multiple of dt={dt_use}.")

        t_vec = torch.arange(N + 1, device=self.device, dtype=self.dtype) * dt_use

        # Normalize u_spec
        u_is_callable = callable(u_spec)
        u_tensor: Optional[torch.Tensor] = None
        if not u_is_callable:
            u_raw = self._as_tensor(u_spec)
            if u_raw.ndim == 1 and u_raw.shape[0] == 2:
                # Constant input [delta, Fx_r] broadcast across steps and batch
                u_tensor = u_raw.view(1, 1, 2).expand(N, B, 2)
            elif u_raw.ndim == 2 and u_raw.shape == (B, 2) and N != B:
                # Per-batch constant input (B, 2)
                u_tensor = u_raw.unsqueeze(0).expand(N, B, 2)
            elif u_raw.ndim == 2 and u_raw.shape[1] == 2 and u_raw.shape[0] in (N, N + 1):
                # Time-varying sequence (N, 2) or (N+1, 2) broadcast across batch
                u_tensor = u_raw.unsqueeze(1).expand(u_raw.shape[0], B, 2)
            elif u_raw.ndim == 3 and u_raw.shape[1:] == (B, 2) and u_raw.shape[0] in (N, N + 1):
                u_tensor = u_raw
            else:
                raise ValueError(
                    f"Unsupported u_spec shape {tuple(u_raw.shape)} for N={N}, B={B}."
                )

        # Normalize mu_scale
        mu_is_callable = callable(mu_scale)
        mu_tensor: Optional[torch.Tensor] = None
        if not mu_is_callable:
            mu_raw = self._as_tensor(mu_scale)
            if mu_raw.ndim == 0:
                mu_tensor = mu_raw.view(1, 1).expand(N, B)
            elif mu_raw.ndim == 1 and mu_raw.shape[0] == B and N != B:
                mu_tensor = mu_raw.unsqueeze(0).expand(N, B)
            elif mu_raw.ndim == 1 and mu_raw.shape[0] in (N, N + 1):
                mu_tensor = mu_raw.unsqueeze(1).expand(mu_raw.shape[0], B)
            elif mu_raw.ndim == 2 and mu_raw.shape[1] == B and mu_raw.shape[0] in (N, N + 1):
                mu_tensor = mu_raw
            else:
                raise ValueError(
                    f"Unsupported mu_scale shape {tuple(mu_raw.shape)} for N={N}, B={B}."
                )

        def eval_u(tk: float, x_cur: torch.Tensor, step_idx: int) -> torch.Tensor:
            if u_is_callable:
                u_val = self._as_tensor(u_spec(tk, x_cur))
                if u_val.ndim == 1:
                    u_val = u_val.unsqueeze(0).expand(B, 2)
                return u_val
            assert u_tensor is not None
            idx = min(step_idx, u_tensor.shape[0] - 1)
            return u_tensor[idx]

        def eval_mu(tk: float, step_idx: int) -> torch.Tensor:
            if mu_is_callable:
                m_val = self._as_tensor(mu_scale(tk))
                if m_val.ndim == 0:
                    m_val = m_val.expand(B)
                return m_val
            assert mu_tensor is not None
            idx = min(step_idx, mu_tensor.shape[0] - 1)
            return mu_tensor[idx]

        X_hist = torch.zeros((N + 1, B, dim), device=self.device, dtype=self.dtype)
        U_hist = torch.zeros((N + 1, B, 2), device=self.device, dtype=self.dtype)
        mu_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)

        V_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        beta_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        alpha_f_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        alpha_r_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        Fy_f_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        Fy_r_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        Fy_r_cap_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        Fx_r_eff_hist = torch.zeros((N + 1, B), device=self.device, dtype=self.dtype)
        out_f_hist = torch.zeros((N + 1, B), device=self.device, dtype=torch.bool)
        out_r_hist = torch.zeros((N + 1, B), device=self.device, dtype=torch.bool)

        terminated_early = False
        termination_reason = "none"
        last_idx = N + 1

        for k in range(N + 1):
            tk = float(k * dt_use)
            # Match MATLAB simulate_open_loop.m: eval at step min(k, N-1) for array inputs
            step_idx = min(k, N - 1)
            uk = eval_u(tk, x, step_idx)
            muk = eval_mu(tk, step_idx)

            _, diag = self.dynamics_3dof(x[:, 0:3], uk, mu_scale=muk, return_diag=True)

            X_hist[k] = x
            U_hist[k] = uk
            mu_hist[k] = muk
            V_hist[k] = diag["V"]
            beta_hist[k] = diag["beta"]
            alpha_f_hist[k] = diag["alpha_f"]
            alpha_r_hist[k] = diag["alpha_r"]
            Fy_f_hist[k] = diag["Fy_f"]
            Fy_r_hist[k] = diag["Fy_r"]
            Fy_r_cap_hist[k] = diag["Fy_r_cap"]
            Fx_r_eff_hist[k] = diag["Fx_r_eff"]
            out_f_hist[k] = diag["alpha_f_out_of_domain"]
            out_r_hist[k] = diag["alpha_r_out_of_domain"]

            if enable_termination:
                if not bool(torch.all(torch.isfinite(x)).item()):
                    terminated_early = True
                    termination_reason = "nonfinite"
                    last_idx = k + 1
                    break
                if bool(torch.any(torch.abs(diag["beta"]) > self.beta_max_rad).item()):
                    terminated_early = True
                    termination_reason = "beta_exceeded"
                    last_idx = k + 1
                    break
                if bool(torch.any(x[:, 0] < self.vx_min_m_s).item()):
                    terminated_early = True
                    termination_reason = "vx_too_low"
                    last_idx = k + 1
                    break
                if mode_use in ("6d", "8d"):
                    er_chk, _, _ = self.global_to_polar(
                        x[:, 3:6], x[:, 0:3], R_star=R_use, center=center_use
                    )
                elif mode_use == "5d":
                    er_chk = x[:, 3]
                else:
                    er_chk = None
                if er_chk is not None and bool(torch.any(torch.abs(er_chk) > self.e_r_max_m).item()):
                    terminated_early = True
                    termination_reason = "e_r_exceeded"
                    last_idx = k + 1
                    break

            if k < N:
                if zoh_per_step or not u_is_callable:
                    x = self.rk4_step(
                        x, uk, dt=dt_use, mu_scale=muk, R_star=R_use, mode=mode_use
                    )
                else:
                    def rhs_t(ts: float, xs: torch.Tensor) -> torch.Tensor:
                        return self.coupled_rhs(
                            xs,
                            eval_u(ts, xs, k),
                            mu_scale=eval_mu(ts, k),
                            R_star=R_use,
                            mode=mode_use,
                        )

                    x = self.rk4_step_nonautonomous(rhs_t, tk, x, dt_use)

        # Trim if terminated early
        t_vec = t_vec[:last_idx]
        X_hist = X_hist[:last_idx]
        U_hist = U_hist[:last_idx]
        mu_hist = mu_hist[:last_idx]
        V_hist = V_hist[:last_idx]
        beta_hist = beta_hist[:last_idx]
        alpha_f_hist = alpha_f_hist[:last_idx]
        alpha_r_hist = alpha_r_hist[:last_idx]
        Fy_f_hist = Fy_f_hist[:last_idx]
        Fy_r_hist = Fy_r_hist[:last_idx]
        Fy_r_cap_hist = Fy_r_cap_hist[:last_idx]
        Fx_r_eff_hist = Fx_r_eff_hist[:last_idx]
        out_f_hist = out_f_hist[:last_idx]
        out_r_hist = out_r_hist[:last_idx]

        def maybe_squeeze(t: torch.Tensor) -> torch.Tensor:
            return t[:, 0] if squeezed_batch else t

        sim: Dict[str, Any] = {
            "t": t_vec,
            "dt": dt_use,
            "state_dim": dim,
            "mode": mode_use,
            "x": maybe_squeeze(X_hist),
            "u": maybe_squeeze(U_hist),
            "mu_scale": maybe_squeeze(mu_hist),
            "vx": maybe_squeeze(X_hist[..., 0]),
            "vy": maybe_squeeze(X_hist[..., 1]),
            "r": maybe_squeeze(X_hist[..., 2]),
            "V": maybe_squeeze(V_hist),
            "beta": maybe_squeeze(beta_hist),
            "beta_deg": maybe_squeeze(torch.rad2deg(beta_hist)),
            "alpha_f": maybe_squeeze(alpha_f_hist),
            "alpha_r": maybe_squeeze(alpha_r_hist),
            "alpha_f_deg": maybe_squeeze(torch.rad2deg(alpha_f_hist)),
            "alpha_r_deg": maybe_squeeze(torch.rad2deg(alpha_r_hist)),
            "Fy_f": maybe_squeeze(Fy_f_hist),
            "Fy_r": maybe_squeeze(Fy_r_hist),
            "Fy_r_cap": maybe_squeeze(Fy_r_cap_hist),
            "Fx_r_eff": maybe_squeeze(Fx_r_eff_hist),
            "alpha_f_out_of_domain": maybe_squeeze(out_f_hist),
            "alpha_r_out_of_domain": maybe_squeeze(out_r_hist),
            "alpha_f_out_count": int(out_f_hist.sum().item()),
            "alpha_r_out_count": int(out_r_hist.sum().item()),
            "alpha_f_extrap_ratio": float(out_f_hist.to(torch.float64).mean().item()),
            "alpha_r_extrap_ratio": float(out_r_hist.to(torch.float64).mean().item()),
            "alpha_f_max_abs_deg": float(torch.rad2deg(torch.abs(alpha_f_hist)).max().item()),
            "alpha_r_max_abs_deg": float(torch.rad2deg(torch.abs(alpha_r_hist)).max().item()),
            "terminated_early": terminated_early,
            "termination_reason": termination_reason,
            "steps_completed": last_idx - 1,
        }

        if mode_use in ("6d", "8d"):
            sim["X"] = maybe_squeeze(X_hist[..., 3])
            sim["Y"] = maybe_squeeze(X_hist[..., 4])
            sim["psi"] = maybe_squeeze(X_hist[..., 5])
            e_r_glob, e_chi_glob, _ = self.global_to_polar(
                X_hist[..., 3:6], X_hist[..., 0:3], R_star=R_use, center=center_use
            )
            sim["e_r_from_global"] = maybe_squeeze(e_r_glob)
            sim["e_chi_from_global"] = maybe_squeeze(e_chi_glob)

        if mode_use == "5d":
            sim["e_r_ode"] = maybe_squeeze(X_hist[..., 3])
            sim["e_chi_ode"] = maybe_squeeze(X_hist[..., 4])
        elif mode_use == "8d":
            sim["e_r_ode"] = maybe_squeeze(X_hist[..., 6])
            sim["e_chi_ode"] = maybe_squeeze(X_hist[..., 7])
            sim["polar_er_max_diff"] = float(
                torch.abs(X_hist[..., 6] - e_r_glob).max().item()
            )
            sim["polar_echi_max_diff"] = float(
                torch.abs(wrap_angle(X_hist[..., 7] - e_chi_glob)).max().item()
            )

        return sim


class DriftEnvTorch:
    """Batched vectorized GPU PyTorch environment for 5D polar / 8D drift dynamics.

    Designed for both exact MATLAB S2 parity (float64) and high-throughput
    parallel rollouts on RTX 5090 (e.g., 4096 envs in float32).
    """

    def __init__(
        self,
        num_envs: int = 1,
        mode: str = "5d",
        device: Union[str, torch.device] = "cuda",
        dtype: torch.dtype = torch.float64,
        params_path: Optional[Union[str, Path]] = None,
        protocol_path: Optional[Union[str, Path]] = None,
        substeps: Optional[int] = None,
        dt_sim: Optional[float] = None,
    ) -> None:
        if mode not in ("5d", "8d"):
            raise ValueError(f"DriftEnvTorch supports mode '5d' or '8d', got '{mode}'.")
        self.num_envs = int(num_envs)
        self.mode = mode
        self.state_dim = 5 if mode == "5d" else 8
        self.device = torch.device(device)
        self.dtype = dtype

        self.plant = VehiclePlantTorch(
            params_path=params_path,
            protocol_path=protocol_path,
            device=self.device,
            dtype=self.dtype,
        )
        self.params = self.plant.params
        self.protocol = self.plant.protocol

        self.dt_sim = self.plant.dt_sim if dt_sim is None else float(dt_sim)
        self.substeps = self.plant.substeps if substeps is None else int(substeps)
        self.Ts_ctrl = self.dt_sim * self.substeps

        # State buffers on target device
        self.state = torch.zeros(
            (self.num_envs, self.state_dim), device=self.device, dtype=self.dtype
        )
        self.mu_scale = torch.ones(
            (self.num_envs,), device=self.device, dtype=self.dtype
        )
        self.R_star = torch.full(
            (self.num_envs,),
            self.plant.R_star_default,
            device=self.device,
            dtype=self.dtype,
        )
        self.u_prev = torch.zeros((self.num_envs, 2), device=self.device, dtype=self.dtype)
        self.step_count = torch.zeros((self.num_envs,), device=self.device, dtype=torch.int64)

        # Out-of-official-alpha-domain telemetry counters (zero CPU sync during step)
        self.alpha_f_out_count = torch.zeros((), device=self.device, dtype=torch.int64)
        self.alpha_r_out_count = torch.zeros((), device=self.device, dtype=torch.int64)
        self.alpha_samples_total = torch.zeros((), device=self.device, dtype=torch.int64)

    @torch.no_grad()
    def reset(
        self,
        env_ids: Optional[torch.Tensor] = None,
        x0: Optional[torch.Tensor] = None,
        mu_scale: Optional[Union[float, torch.Tensor]] = None,
        R_star: Optional[Union[float, torch.Tensor]] = None,
        u_init: Optional[torch.Tensor] = None,
        reset_alpha_telemetry: bool = True,
    ) -> torch.Tensor:
        """Reset all or selected environments."""
        if env_ids is None:
            if x0 is None:
                V_star = float(self.protocol["skidpad"]["V_star"])
                self.state.zero_()
                self.state[:, 0] = V_star
                if self.mode == "8d":
                    self.state[:, 3] = self.plant.R_star_default
                    self.state[:, 5] = 0.5 * math.pi
            else:
                x0_t = self.plant._as_tensor(x0)
                if x0_t.ndim == 1:
                    self.state.copy_(x0_t.unsqueeze(0).expand(self.num_envs, self.state_dim))
                else:
                    self.state.copy_(x0_t)

            if mu_scale is None:
                self.mu_scale.fill_(1.0)
            elif isinstance(mu_scale, torch.Tensor):
                self.mu_scale.copy_(mu_scale.to(device=self.device, dtype=self.dtype))
            else:
                self.mu_scale.fill_(float(mu_scale))

            if R_star is None:
                self.R_star.fill_(self.plant.R_star_default)
            elif isinstance(R_star, torch.Tensor):
                self.R_star.copy_(R_star.to(device=self.device, dtype=self.dtype))
            else:
                self.R_star.fill_(float(R_star))

            if u_init is None:
                self.u_prev.zero_()
            else:
                u_t = self.plant._as_tensor(u_init)
                if u_t.ndim == 1:
                    self.u_prev.copy_(u_t.unsqueeze(0).expand(self.num_envs, 2))
                else:
                    self.u_prev.copy_(u_t)

            self.step_count.zero_()
            if reset_alpha_telemetry:
                self.alpha_f_out_count.zero_()
                self.alpha_r_out_count.zero_()
                self.alpha_samples_total.zero_()
        else:
            idx = env_ids.to(device=self.device, dtype=torch.long)
            n = idx.shape[0]
            if x0 is not None:
                x0_t = self.plant._as_tensor(x0)
                if x0_t.ndim == 1:
                    self.state[idx] = x0_t.unsqueeze(0).expand(n, self.state_dim)
                else:
                    self.state[idx] = x0_t
            else:
                V_star = float(self.protocol["skidpad"]["V_star"])
                self.state[idx] = 0.0
                self.state[idx, 0] = V_star
                if self.mode == "8d":
                    self.state[idx, 3] = self.R_star[idx]
                    self.state[idx, 5] = 0.5 * math.pi
            if mu_scale is not None:
                if isinstance(mu_scale, torch.Tensor):
                    self.mu_scale[idx] = mu_scale.to(device=self.device, dtype=self.dtype)
                else:
                    self.mu_scale[idx] = float(mu_scale)
            if R_star is not None:
                if isinstance(R_star, torch.Tensor):
                    self.R_star[idx] = R_star.to(device=self.device, dtype=self.dtype)
                else:
                    self.R_star[idx] = float(R_star)
            if u_init is not None:
                u_t = self.plant._as_tensor(u_init)
                if u_t.ndim == 1:
                    self.u_prev[idx] = u_t.unsqueeze(0).expand(n, 2)
                else:
                    self.u_prev[idx] = u_t
            else:
                self.u_prev[idx] = 0.0
            self.step_count[idx] = 0

        return self.state

    def apply_actuator_limits(
        self, u_cmd: torch.Tensor, dt_ctrl: Optional[float] = None
    ) -> torch.Tensor:
        """Apply frozen steering and rear drive magnitude + rate limits."""
        p = self.params
        dt_c = self.Ts_ctrl if dt_ctrl is None else float(dt_ctrl)

        max_d_delta = p.delta_rate_max_rad_s * dt_c
        max_d_Fx = p.Fx_r_rate_max_N_s * dt_c

        delta_rate = torch.clamp(
            u_cmd[:, 0],
            min=self.u_prev[:, 0] - max_d_delta,
            max=self.u_prev[:, 0] + max_d_delta,
        )
        delta_lim = torch.clamp(delta_rate, min=p.delta_min_rad, max=p.delta_max_rad)

        Fx_rate = torch.clamp(
            u_cmd[:, 1],
            min=self.u_prev[:, 1] - max_d_Fx,
            max=self.u_prev[:, 1] + max_d_Fx,
        )
        Fx_lim = torch.clamp(Fx_rate, min=p.Fx_r_min_N, max=p.Fx_r_max_nominal_N)

        return torch.stack((delta_lim, Fx_lim), dim=-1)

    @torch.no_grad()
    def step(
        self,
        u_cmd: torch.Tensor,
        apply_actuator_limits: bool = False,
        track_alpha_domain: bool = True,
        wrap_polar_chi: bool = False,
    ) -> Tuple[torch.Tensor, torch.Tensor, Dict[str, torch.Tensor]]:
        """Advance all environments by one control step (substeps x RK4 dt_sim).

        Performs zero host-device synchronization so GPU rollouts run at full speed.
        """
        u = u_cmd.to(device=self.device, dtype=self.dtype)
        if u.ndim == 1:
            u = u.unsqueeze(0).expand(self.num_envs, 2)

        if apply_actuator_limits:
            u = self.apply_actuator_limits(u)
        self.u_prev.copy_(u)

        p = self.params
        delta = u[:, 0]
        cd = torch.cos(delta)
        sd = torch.sin(delta)

        x = self.state
        for _ in range(self.substeps):
            if track_alpha_domain:
                vx = x[:, 0]
                vy = x[:, 1]
                r = x[:, 2]
                vy_f = vy + p.lf * r
                alpha_f = -torch.atan2(-vx * sd + vy_f * cd, vx * cd + vy_f * sd)
                alpha_r = -torch.atan2(vy - p.lr * r, vx)
                self.alpha_f_out_count += (torch.abs(alpha_f) > p.alpha_official_max_rad).sum()
                self.alpha_r_out_count += (torch.abs(alpha_r) > p.alpha_official_max_rad).sum()
                self.alpha_samples_total += self.num_envs

            x = self.plant.rk4_step(
                x,
                u,
                dt=self.dt_sim,
                mu_scale=self.mu_scale,
                R_star=self.R_star,
                mode=self.mode,
            )

        if wrap_polar_chi:
            chi_col = 4 if self.mode == "5d" else 7
            x[:, chi_col] = wrap_angle(x[:, chi_col])

        self.state = x
        self.step_count += 1

        # Protocol termination check (all GPU tensor ops, zero CPU sync)
        vx = x[:, 0]
        vy = x[:, 1]
        beta = torch.atan2(vy, vx)
        e_r = x[:, 3] if self.mode == "5d" else x[:, 6]
        nonfinite = ~torch.all(torch.isfinite(x), dim=-1)
        term_beta = torch.abs(beta) > self.plant.beta_max_rad
        term_er = torch.abs(e_r) > self.plant.e_r_max_m
        term_vx = vx < self.plant.vx_min_m_s
        terminated = nonfinite | term_beta | term_er | term_vx

        info = {
            "beta": beta,
            "e_r": e_r,
            "term_beta": term_beta,
            "term_er": term_er,
            "term_vx": term_vx,
            "term_nonfinite": nonfinite,
        }
        return self.state, terminated, info

    def get_state_float32(self) -> torch.Tensor:
        """Return current state cast to float32 for NN policy observation input."""
        return self.state.to(dtype=torch.float32)

    def get_alpha_extrap_ratios(self) -> Tuple[float, float]:
        """Return (alpha_f_extrap_ratio, alpha_r_extrap_ratio) over tracked substeps."""
        total = int(self.alpha_samples_total.item())
        if total == 0:
            return 0.0, 0.0
        f_ratio = float(self.alpha_f_out_count.item()) / total
        r_ratio = float(self.alpha_r_out_count.item()) / total
        return f_ratio, r_ratio


def run_self_tests(device: str = "cpu") -> Dict[str, Any]:
    """Self-test core physics, polar equivalence, symmetry, and out-of-domain tracking."""
    plant = VehiclePlantTorch(device=device, dtype=torch.float64)
    p = plant.params

    # 1) Mirror symmetry test (matches test_vehicle_model.m)
    x0_L = torch.tensor([12.0, -1.2, 0.35, 5.0, 2.0, 0.4], device=device, dtype=torch.float64)
    x0_R = torch.tensor([12.0, 1.2, -0.35, 5.0, -2.0, -0.4], device=device, dtype=torch.float64)
    dt = plant.dt_sim
    T = 2.0
    N = int(round(T / dt))
    t_steps = torch.arange(N, device=device, dtype=torch.float64) * dt
    delta_L = torch.deg2rad(6.0 * torch.sin(2.0 * t_steps) - 4.0)
    Fx_seq = 3200.0 + 1000.0 * torch.cos(t_steps)
    u_L = torch.stack((delta_L, Fx_seq), dim=-1)
    u_R = torch.stack((-delta_L, Fx_seq), dim=-1)
    sim_L = plant.simulate_open_loop(x0_L, u_L, dt=dt, T=T)
    sim_R = plant.simulate_open_loop(x0_R, u_R, dt=dt, T=T)
    sym_err = max(
        float(torch.abs(sim_L["vx"] - sim_R["vx"]).max().item()),
        float(torch.abs(sim_L["vy"] + sim_R["vy"]).max().item()),
        float(torch.abs(sim_L["r"] + sim_R["r"]).max().item()),
        float(torch.abs(sim_L["X"] - sim_R["X"]).max().item()),
        float(torch.abs(sim_L["Y"] + sim_R["Y"]).max().item()),
        float(torch.abs(sim_L["psi"] + sim_R["psi"]).max().item()),
    )
    assert sym_err < 1e-11, f"Mirror symmetry failed: {sym_err}"

    # 2) Zero-steer straight acceleration analytical check
    vx0 = 10.0
    Fx_r = 3500.0
    sim_str = plant.simulate_open_loop(
        [vx0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, Fx_r], dt=dt, T=2.0
    )
    a_x = Fx_r / p.m
    vx_err = float(torch.abs(sim_str["vx"] - (vx0 + a_x * sim_str["t"])).max().item())
    X_err = float(
        torch.abs(sim_str["X"] - (vx0 * sim_str["t"] + 0.5 * a_x * sim_str["t"] ** 2))
        .max()
        .item()
    )
    assert vx_err < 1e-10 and X_err < 1e-9, f"Straight accel error: vx={vx_err}, X={X_err}"

    # 3) 8D polar vs global equivalence AND 5D standalone polar parity
    x3_0 = torch.tensor([11.5, -1.8, 0.42], device=device, dtype=torch.float64)
    err_0 = torch.tensor([1.2, 0.06], device=device, dtype=torch.float64)
    pose_0, _ = plant.polar_to_global(err_0, x3_0, R_star=plant.R_star_default, theta=0.0)
    x0_8d = torch.cat((x3_0, pose_0, err_0), dim=-1)
    x0_5d = torch.cat((x3_0, err_0), dim=-1)
    sim_8d = plant.simulate_open_loop(x0_8d, u_L, dt=dt, T=T, mode="8d")
    sim_5d = plant.simulate_open_loop(x0_5d, u_L, dt=dt, T=T, mode="5d")
    assert sim_8d["polar_er_max_diff"] < 1e-6
    assert sim_8d["polar_echi_max_diff"] < 1e-6
    diff_5d_8d = float(
        torch.abs(
            sim_5d["x"] - torch.cat((sim_8d["x"][:, 0:3], sim_8d["x"][:, 6:8]), dim=-1)
        )
        .max()
        .item()
    )
    assert diff_5d_8d < 1e-13, f"5D vs 8D mismatch: {diff_5d_8d}"

    # 4) Plant Fx_r saturation at mu_scale = 0.70 & friction-circle floor
    mu_sc = 0.70
    q_r = mu_sc * p.rear.mu_nom * p.Fz_r
    af = torch.tensor([0.1], device=device, dtype=torch.float64)
    ar = torch.tensor([0.45], device=device, dtype=torch.float64)  # > 0.3239 rad
    Fx_over = torch.tensor([1.3 * q_r], device=device, dtype=torch.float64)
    _, Fy_r_sat, Fx_eff, info_sat = plant.tire_axle(
        af, ar, Fx_over, mu_scale=mu_sc, return_info=True
    )
    assert abs(float(Fx_eff.item()) - q_r) < 1e-10
    assert abs(float(info_sat["Fy_r_cap"].item()) - p.epsilon_F_ratio * q_r) < 1e-10
    assert bool(info_sat["alpha_r_out_of_domain"].item()) is True
    assert bool(info_sat["alpha_f_out_of_domain"].item()) is False
    assert float(Fy_r_sat.item()) > 0.0

    # 5) Step-size convergence (dt=0.002 vs dt=0.0005)
    u_fine = u_L.repeat_interleave(4, dim=0)
    sim_fine = plant.simulate_open_loop(x0_8d, u_fine, dt=dt / 4.0, T=T, mode="8d")
    conv_err = float(torch.abs(sim_8d["x"] - sim_fine["x"][::4]).max().item())
    assert conv_err < 1e-4, f"Step convergence error {conv_err}"

    return {
        "device": str(device),
        "mirror_symmetry_max_err": sym_err,
        "straight_accel_vx_err": vx_err,
        "straight_accel_X_err": X_err,
        "polar_er_max_diff": sim_8d["polar_er_max_diff"],
        "polar_echi_max_diff": sim_8d["polar_echi_max_diff"],
        "polar_5d_vs_8d_max_diff": diff_5d_8d,
        "step_convergence_max_err": conv_err,
        "all_passed": True,
    }


@torch.no_grad()
def benchmark_gpu_throughput(
    num_envs: int = 4096,
    ctrl_steps: int = 200,
    warmup_steps: int = 20,
    dtype: torch.dtype = torch.float32,
    mode: str = "5d",
    device: str = "cuda",
) -> Dict[str, Any]:
    """Benchmark parallel RTX 5090 throughput (control steps/sec and RK4 substeps/sec)."""
    if device.startswith("cuda") and not torch.cuda.is_available():
        raise RuntimeError("CUDA requested for GPU benchmark but torch.cuda.is_available() is False.")

    env = DriftEnvTorch(num_envs=num_envs, mode=mode, device=device, dtype=dtype)
    x0 = torch.tensor(
        [11.5, -2.5, 0.48, 0.5, 0.02]
        if mode == "5d"
        else [11.5, -2.5, 0.48, 25.5, 0.0, 1.57, 0.5, 0.02],
        device=device,
        dtype=dtype,
    )
    env.reset(x0=x0)

    # Smooth countersteering & rear drive command tensor (zero per-step allocation)
    u_cmd = torch.empty((num_envs, 2), device=device, dtype=dtype)
    u_cmd[:, 0] = -0.18
    u_cmd[:, 1] = 4800.0

    for _ in range(warmup_steps):
        env.step(u_cmd, apply_actuator_limits=True, track_alpha_domain=True)

    env.reset(x0=x0)
    if device.startswith("cuda"):
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    for _ in range(ctrl_steps):
        env.step(u_cmd, apply_actuator_limits=True, track_alpha_domain=True)
    if device.startswith("cuda"):
        torch.cuda.synchronize()
    wall_s = time.perf_counter() - t0

    total_ctrl_env_steps = num_envs * ctrl_steps
    total_rk4_substeps = total_ctrl_env_steps * env.substeps
    alpha_f_ratio, alpha_r_ratio = env.get_alpha_extrap_ratios()

    return {
        "device": torch.cuda.get_device_name(0) if device.startswith("cuda") else "cpu",
        "dtype": str(dtype).replace("torch.", ""),
        "mode": mode,
        "num_envs": num_envs,
        "ctrl_steps": ctrl_steps,
        "substeps_per_ctrl_step": env.substeps,
        "dt_sim_s": env.dt_sim,
        "Ts_ctrl_s": env.Ts_ctrl,
        "wall_time_s": wall_s,
        "ctrl_env_steps_per_sec": total_ctrl_env_steps / wall_s,
        "rk4_substeps_per_sec": total_rk4_substeps / wall_s,
        "alpha_f_extrap_ratio": alpha_f_ratio,
        "alpha_r_extrap_ratio": alpha_r_ratio,
        "all_states_finite": bool(torch.all(torch.isfinite(env.state)).item()),
    }


if __name__ == "__main__":
    print("=== Running drift_env_torch.py self-tests (CPU float64) ===")
    cpu_res = run_self_tests("cpu")
    print(json.dumps(cpu_res, indent=2))
    if torch.cuda.is_available():
        print("=== Running drift_env_torch.py self-tests (CUDA float64) ===")
        cuda_res = run_self_tests("cuda")
        print(json.dumps(cuda_res, indent=2))
        print("=== Running RTX 5090 4096-env GPU throughput benchmark (float32, 5D) ===")
        bench = benchmark_gpu_throughput(num_envs=4096, ctrl_steps=200, dtype=torch.float32)
        print(json.dumps(bench, indent=2))
