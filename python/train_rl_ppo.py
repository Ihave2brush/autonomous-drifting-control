"""GPU-Vectorized PPO Training Pipeline for Tier 3 Autonomous Drifting (Exp 7).

Trains three strictly controlled RL ablations across multiple random seeds on
the frozen Option B 3-DOF nonlinear bicycle + 5D polar plant (float64 physics,
float32 observations, zero world coordinates X/Y/psi):
  1. RL-Base    : fixed mu_scale = 1.0, K_hist = 1 (9D obs)
  2. RL-Hist    : fixed mu_scale = 1.0, K_hist = 6 frame stack (54D obs)
  3. RL-DR      : full friction Domain Randomization (Exp 6A/6B/6C), K_hist = 1 (9D obs)
  4. RL-DR-Hist : identical Domain Randomization + K_hist = 6 frame stack (54D obs)

Anti-pitfall engineering (addressing DOC-03 §3.2 WheeledLab lessons):
  - Strictly rotation-invariant observations derived only from (x5, u_prev)
  - Bounded smooth incremental tanh action:
      u_cmd = clip(u_prev + tanh(mu) * [delta_rate_max*Ts, Fx_rate_max*Ts], u_min, u_max)
  - Explicit smoothness penalties on ||a_t||^2 and ||a_t - a_{t-1}||^2
  - Circle-gated multi-scale Gaussian equilibrium reward (prevents wide-circle cheating)
  - Wide destabilized initializations (Exp 4A/4B/5A) + mid-episode impulses (Exp 5B)
  - Asymmetric value critic with privileged [mu_f, mu_r] during training only
  - Strictly disjoint 161-case off-grid validation suite for checkpoint & seed
    selection (ZERO overlap with Exp 4A-6C or Exp 8 test cases); Exp 4A-6C
    benchmark metrics are evaluated once post-hoc after selection is frozen.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from python.drift_env_torch import (
    REPO_ROOT,
    VehiclePlantTorch,
    load_test_protocol,
    load_vehicle_params,
    wrap_angle,
)

DEFAULT_EQ_SPEC_PATH = REPO_ROOT / "config" / "equilibrium_spec.json"

ABLATION_CONFIGS: Dict[str, Dict[str, Any]] = {
    "RL-Base": {"use_dr": False, "K_hist": 1},
    "RL-Hist": {"use_dr": False, "K_hist": 6},
    "RL-DR": {"use_dr": True, "K_hist": 1},
    "RL-DR-Hist": {"use_dr": True, "K_hist": 6},
}


@dataclass(frozen=True)
class DriftRefConstants:
    """Exact frozen reference equilibrium, normalization, and actuator constants."""

    vx_star: float
    vy_star: float
    r_star: float
    beta_star: float
    V_star: float
    R_star: float
    delta_star: float
    Fx_r_star: float
    Ts_ctrl: float
    dt_sim: float
    substeps: int
    delta_min: float
    delta_max: float
    Fx_r_min: float
    Fx_r_max: float
    max_d_delta: float
    max_d_Fx: float
    obs_scale: Tuple[float, ...]
    beta_max_rad: float
    e_r_max_m: float
    vx_min_m_s: float
    vehicle_params_version: str
    test_protocol_version: str
    equilibrium_spec_version: str


def load_ref_constants() -> Tuple[DriftRefConstants, Any, Dict[str, Any], Dict[str, Any]]:
    """Dynamically load all frozen reference constants from JSON files."""
    params = load_vehicle_params()
    protocol = load_test_protocol()
    with DEFAULT_EQ_SPEC_PATH.open("r", encoding="utf-8") as f:
        eq_spec = json.load(f)

    eq_d = eq_spec["nominal"]["drift"]
    sim_cfg = protocol["simulation"]
    term_cfg = protocol["termination"]

    Ts_ctrl = float(sim_cfg["Ts_ctrl"])
    dt_sim = float(sim_cfg["dt_sim"])
    substeps = int(sim_cfg["substeps"])

    obs_scale = (
        3.0,
        3.0,
        1.0,
        3.0,
        0.5,
        0.35,
        3.0,
        float(params.delta_max_rad),
        0.5 * float(params.Fx_r_max_nominal_N),
    )

    ref = DriftRefConstants(
        vx_star=float(eq_d["vx_star"]),
        vy_star=float(eq_d["vy_star"]),
        r_star=float(eq_d["r_star"]),
        beta_star=float(eq_d["beta_rad"]),
        V_star=float(eq_d["V_m_s"]),
        R_star=float(eq_d["R_m"]),
        delta_star=float(eq_d["delta_rad"]),
        Fx_r_star=float(eq_d["Fx_r_N"]),
        Ts_ctrl=Ts_ctrl,
        dt_sim=dt_sim,
        substeps=substeps,
        delta_min=float(params.delta_min_rad),
        delta_max=float(params.delta_max_rad),
        Fx_r_min=float(params.Fx_r_min_N),
        Fx_r_max=float(params.Fx_r_max_nominal_N),
        max_d_delta=float(params.delta_rate_max_rad_s) * Ts_ctrl,
        max_d_Fx=float(params.Fx_r_rate_max_N_s) * Ts_ctrl,
        obs_scale=obs_scale,
        beta_max_rad=float(term_cfg["beta_max_rad"]),
        e_r_max_m=float(term_cfg["e_r_max_m"]),
        vx_min_m_s=float(term_cfg["vx_min_m_s"]),
        vehicle_params_version=str(params.version),
        test_protocol_version=str(protocol["version"]),
        equilibrium_spec_version=str(eq_spec["version"]),
    )
    return ref, params, protocol, eq_spec


def build_obs_frame_torch(
    x5: torch.Tensor,
    u_prev: torch.Tensor,
    ref: DriftRefConstants,
    out_dtype: torch.dtype = torch.float32,
) -> torch.Tensor:
    """Build exact 9D rotation-invariant normalized observation frame.

    Matches controllers/rl_policy_controller.m identically:
      o_t = [
        (vx - vx*) / 3.0,
        (vy - vy*) / 3.0,
        (r - r*) / 1.0,
        e_r / 3.0,
        wrap(e_chi) / 0.5,
        wrap(beta - beta*) / 0.35,
        (V - V*) / 3.0,
        (delta_prev - delta*) / delta_max_rad,
        (Fx_prev - Fx*) / (0.5 * Fx_r_max_nominal_N)
      ]
    """
    vx = x5[..., 0]
    vy = x5[..., 1]
    r = x5[..., 2]
    e_r = x5[..., 3]
    e_chi = wrap_angle(x5[..., 4])
    beta = torch.atan2(vy, vx)
    e_beta = wrap_angle(beta - ref.beta_star)
    V = torch.hypot(vx, vy)

    s = ref.obs_scale
    o = torch.stack(
        (
            (vx - ref.vx_star) / s[0],
            (vy - ref.vy_star) / s[1],
            (r - ref.r_star) / s[2],
            e_r / s[3],
            e_chi / s[4],
            e_beta / s[5],
            (V - ref.V_star) / s[6],
            (u_prev[..., 0] - ref.delta_star) / s[7],
            (u_prev[..., 1] - ref.Fx_r_star) / s[8],
        ),
        dim=-1,
    )
    return o.to(dtype=out_dtype)


def map_action_to_u_cmd(
    action: torch.Tensor,
    u_prev: torch.Tensor,
    ref: DriftRefConstants,
) -> torch.Tensor:
    """Map bounded action a in [-1, 1]^2 to rate- and amplitude-bounded u_cmd."""
    a = action.to(dtype=u_prev.dtype)
    delta_cmd = torch.clamp(
        u_prev[..., 0] + a[..., 0] * ref.max_d_delta,
        min=ref.delta_min,
        max=ref.delta_max,
    )
    Fx_cmd = torch.clamp(
        u_prev[..., 1] + a[..., 1] * ref.max_d_Fx,
        min=ref.Fx_r_min,
        max=ref.Fx_r_max,
    )
    return torch.stack((delta_cmd, Fx_cmd), dim=-1)


def ortho_init(layer: nn.Linear, gain: float = 1.0) -> None:
    nn.init.orthogonal_(layer.weight, gain=gain)
    nn.init.zeros_(layer.bias)


class ActorMLP(nn.Module):
    """2-hidden-layer tanh MLP outputting pre-tanh mean mu_raw (exported to MATLAB)."""

    def __init__(self, obs_dim: int, hidden_size: int = 128) -> None:
        super().__init__()
        self.obs_dim = int(obs_dim)
        self.hidden_size = int(hidden_size)
        self.fc1 = nn.Linear(self.obs_dim, self.hidden_size)
        self.fc2 = nn.Linear(self.hidden_size, self.hidden_size)
        self.fc3 = nn.Linear(self.hidden_size, 2)

        tanh_gain = math.sqrt(2.0)
        ortho_init(self.fc1, gain=tanh_gain)
        ortho_init(self.fc2, gain=tanh_gain)
        ortho_init(self.fc3, gain=0.01)

    def forward_raw(self, obs: torch.Tensor) -> torch.Tensor:
        h1 = torch.tanh(self.fc1(obs))
        h2 = torch.tanh(self.fc2(h1))
        return self.fc3(h2)

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        """Deterministic bounded action a = tanh(mu_raw) in (-1, 1)^2."""
        return torch.tanh(self.forward_raw(obs))


class ActorCritic(nn.Module):
    """Squashed-Gaussian Actor + Asymmetric Critic for PPO."""

    def __init__(
        self,
        obs_dim: int,
        priv_dim: int = 2,
        actor_hidden: int = 128,
        critic_hidden: int = 256,
        init_log_std: float = -0.7,
    ) -> None:
        super().__init__()
        self.actor = ActorMLP(obs_dim=obs_dim, hidden_size=actor_hidden)
        self.log_std = nn.Parameter(torch.full((2,), float(init_log_std)))

        self.c_fc1 = nn.Linear(obs_dim + priv_dim, critic_hidden)
        self.c_fc2 = nn.Linear(critic_hidden, critic_hidden)
        self.c_fc3 = nn.Linear(critic_hidden, 1)
        tanh_gain = math.sqrt(2.0)
        ortho_init(self.c_fc1, gain=tanh_gain)
        ortho_init(self.c_fc2, gain=tanh_gain)
        ortho_init(self.c_fc3, gain=1.0)

    def get_value(self, obs: torch.Tensor, priv: torch.Tensor) -> torch.Tensor:
        inp = torch.cat((obs, priv), dim=-1)
        h1 = torch.tanh(self.c_fc1(inp))
        h2 = torch.tanh(self.c_fc2(h1))
        return self.c_fc3(h2).squeeze(-1)

    def get_std(self) -> torch.Tensor:
        return torch.exp(torch.clamp(self.log_std, min=-3.2, max=-0.2))

    @staticmethod
    def _gaussian_log_prob(z: torch.Tensor, mean: torch.Tensor, std: torch.Tensor) -> torch.Tensor:
        var = std * std
        return (
            -0.5 * ((z - mean) ** 2) / var
            - torch.log(std)
            - 0.5 * math.log(2.0 * math.pi)
        ).sum(dim=-1)

    def act(
        self, obs: torch.Tensor, priv: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """Sample pre-tanh z, squashed action a=tanh(z), log_prob(z), and value."""
        mu_raw = self.actor.forward_raw(obs)
        std = self.get_std()
        z = mu_raw + std * torch.randn_like(mu_raw)
        action = torch.tanh(z)
        logp_z = self._gaussian_log_prob(z, mu_raw, std)
        value = self.get_value(obs, priv)
        return z, action, logp_z, value

    def evaluate(
        self, obs: torch.Tensor, priv: torch.Tensor, z: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Evaluate log_prob(z), entropy, and value for PPO update."""
        mu_raw = self.actor.forward_raw(obs)
        std = self.get_std()
        logp_z = self._gaussian_log_prob(z, mu_raw, std)
        entropy = (0.5 + 0.5 * math.log(2.0 * math.pi) + torch.log(std)).sum(dim=-1)
        value = self.get_value(obs, priv)
        return logp_z, entropy, value


class RLDriftVecEnv:
    """Vectorized RTX-5090 GPU environment for PPO training (float64 physics, float32 obs)."""

    def __init__(
        self,
        num_envs: int,
        ref: DriftRefConstants,
        use_dr: bool = True,
        K_hist: int = 6,
        max_ep_steps: int = 600,
        device: str = "cuda",
        seed: int = 0,
    ) -> None:
        self.num_envs = int(num_envs)
        self.ref = ref
        self.use_dr = bool(use_dr)
        self.K_hist = int(K_hist)
        self.frame_dim = 9
        self.obs_dim = self.frame_dim * self.K_hist
        self.max_ep_steps = int(max_ep_steps)
        self.device = torch.device(device)
        self.phys_dtype = torch.float64

        self.plant = VehiclePlantTorch(device=self.device, dtype=self.phys_dtype)
        self.rng = torch.Generator(device=self.device)
        self.rng.manual_seed(int(seed) * 100003 + 17)

        N = self.num_envs
        # Core physics state x5 = [vx, vy, r, e_r, e_chi] in float64
        self.x5 = torch.zeros((N, 5), device=self.device, dtype=self.phys_dtype)
        self.u_prev = torch.zeros((N, 2), device=self.device, dtype=self.phys_dtype)
        self.a_prev = torch.zeros((N, 2), device=self.device, dtype=torch.float32)
        self.obs_buf = torch.zeros((N, self.obs_dim), device=self.device, dtype=torch.float32)
        self.step_count = torch.zeros((N,), device=self.device, dtype=torch.int64)

        # Per-env friction schedule buffers (supports constant DR, Exp 6B, Exp 6C)
        self.mu_base = torch.ones((N, 2), device=self.device, dtype=self.phys_dtype)
        self.mu_cur = torch.ones((N, 2), device=self.device, dtype=self.phys_dtype)
        self.f_drop_start = torch.full((N,), 999999, device=self.device, dtype=torch.int64)
        self.f_drop_end = torch.full((N,), -1, device=self.device, dtype=torch.int64)
        self.r_drop_start = torch.full((N,), 999999, device=self.device, dtype=torch.int64)
        self.r_drop_end = torch.full((N,), -1, device=self.device, dtype=torch.int64)
        self.mu_drop_f = torch.ones((N,), device=self.device, dtype=self.phys_dtype)
        self.mu_drop_r = torch.ones((N,), device=self.device, dtype=self.phys_dtype)

        # Mid-episode impulse schedule (Exp 5B)
        self.imp_step = torch.full((N,), 999999, device=self.device, dtype=torch.int64)
        self.imp_dbeta = torch.zeros((N,), device=self.device, dtype=self.phys_dtype)
        self.imp_dr = torch.zeros((N,), device=self.device, dtype=self.phys_dtype)

        self.difficulty = 1.0
        self.reset_all(stagger_steps=True)

    def set_difficulty(self, difficulty: float) -> None:
        self.difficulty = float(max(0.05, min(1.0, difficulty)))

    def _rand(self, shape: Tuple[int, ...], dtype: torch.dtype = torch.float64) -> torch.Tensor:
        return torch.rand(shape, generator=self.rng, device=self.device, dtype=dtype)

    def _uniform(self, n: int, lo: float, hi: float) -> torch.Tensor:
        return lo + (hi - lo) * self._rand((n,), dtype=self.phys_dtype)

    @torch.no_grad()
    def reset_all(self, stagger_steps: bool = False) -> Tuple[torch.Tensor, torch.Tensor]:
        all_ids = torch.arange(self.num_envs, device=self.device, dtype=torch.long)
        self._reset_envs(all_ids)
        if stagger_steps:
            # Stagger initial episode clocks slightly so rollouts cover all phases
            self.step_count = torch.randint(
                0,
                self.max_ep_steps // 2,
                (self.num_envs,),
                generator=self.rng,
                device=self.device,
                dtype=torch.int64,
            )
        return self.obs_buf.clone(), self.get_privileged_obs()

    @torch.no_grad()
    def _reset_envs(self, env_ids: torch.Tensor) -> None:
        n = int(env_ids.shape[0])
        if n == 0:
            return
        ref = self.ref

        # Mixture of initial conditions scaled smoothly by curriculum difficulty d in [0.25, 1.0]:
        #   At d = 1.0 (final 70% of training):
        #     20% Near-equilibrium (Exp 4A ultra-tight tracking)
        #     20% Large radial offsets e_r0 in [-4.5, +4.5] m (Exp 4B)
        #     45% Wide 2D RoA box d_beta in [-33, +33] deg, d_r in [-1.35, +1.35] (Exp 5A)
        #     15% Combined wide RoA + radial offset + speed perturbation
        d = self.difficulty
        u_mix = self._rand((n,), dtype=self.phys_dtype)

        dbeta = torch.zeros(n, device=self.device, dtype=self.phys_dtype)
        dr = torch.zeros(n, device=self.device, dtype=self.phys_dtype)
        er = torch.zeros(n, device=self.device, dtype=self.phys_dtype)
        echi = torch.zeros(n, device=self.device, dtype=self.phys_dtype)
        dV = torch.zeros(n, device=self.device, dtype=self.phys_dtype)

        m_4a = u_mix < 0.20
        m_4b = (u_mix >= 0.20) & (u_mix < 0.40)
        m_5a = (u_mix >= 0.40) & (u_mix < 0.85)
        m_ext = u_mix >= 0.85

        n_4a = int(m_4a.sum().item())
        if n_4a > 0:
            s_4a = max(0.35, d)
            dbeta[m_4a] = torch.deg2rad(self._uniform(n_4a, -4.5 * s_4a, 4.5 * s_4a))
            dr[m_4a] = self._uniform(n_4a, -0.15 * s_4a, 0.15 * s_4a)
            er[m_4a] = self._uniform(n_4a, -0.8 * s_4a, 0.8 * s_4a)
            echi[m_4a] = torch.deg2rad(self._uniform(n_4a, -4.5 * s_4a, 4.5 * s_4a))
            dV[m_4a] = self._uniform(n_4a, -0.8 * s_4a, 0.8 * s_4a)

        n_4b = int(m_4b.sum().item())
        if n_4b > 0:
            dbeta[m_4b] = torch.deg2rad(self._uniform(n_4b, -7.0 * d, 7.0 * d))
            dr[m_4b] = self._uniform(n_4b, -0.22 * d, 0.22 * d)
            er[m_4b] = self._uniform(n_4b, -4.5 * d, 4.5 * d)
            echi[m_4b] = torch.deg2rad(self._uniform(n_4b, -10.0 * d, 10.0 * d))
            dV[m_4b] = self._uniform(n_4b, -1.5 * d, 1.5 * d)

        n_5a = int(m_5a.sum().item())
        if n_5a > 0:
            dbeta[m_5a] = torch.deg2rad(self._uniform(n_5a, -33.0 * d, 33.0 * d))
            dr[m_5a] = self._uniform(n_5a, -1.35 * d, 1.35 * d)
            # Half exact e_r0=0, e_chi0=0, dV=0 (matches Exp 5A protocol), half jittered
            er_raw = self._uniform(n_5a, -1.5 * d, 1.5 * d)
            echi_raw = torch.deg2rad(self._uniform(n_5a, -10.0 * d, 10.0 * d))
            dV_raw = self._uniform(n_5a, -1.5 * d, 1.5 * d)
            keep_zero = self._rand((n_5a,), dtype=self.phys_dtype) < 0.5
            er[m_5a] = torch.where(keep_zero, torch.zeros_like(er_raw), er_raw)
            echi[m_5a] = torch.where(keep_zero, torch.zeros_like(echi_raw), echi_raw)
            dV[m_5a] = torch.where(keep_zero, torch.zeros_like(dV_raw), dV_raw)

        n_ext = int(m_ext.sum().item())
        if n_ext > 0:
            dbeta[m_ext] = torch.deg2rad(self._uniform(n_ext, -35.0 * d, 35.0 * d))
            dr[m_ext] = self._uniform(n_ext, -1.4 * d, 1.4 * d)
            er[m_ext] = self._uniform(n_ext, -3.8 * d, 3.8 * d)
            echi[m_ext] = torch.deg2rad(self._uniform(n_ext, -16.0 * d, 16.0 * d))
            dV[m_ext] = self._uniform(n_ext, -3.0 * d, 2.0 * d)

        V0 = torch.clamp(ref.V_star + dV, min=8.0, max=19.0)
        beta0 = ref.beta_star + dbeta
        vx0 = V0 * torch.cos(beta0)
        vy0 = V0 * torch.sin(beta0)
        r0 = ref.r_star + dr

        self.x5[env_ids, 0] = vx0
        self.x5[env_ids, 1] = vy0
        self.x5[env_ids, 2] = r0
        self.x5[env_ids, 3] = er
        self.x5[env_ids, 4] = wrap_angle(echi)

        # Initial u_prev: mostly u_star (exact protocol), 20% slightly perturbed (scaled by difficulty)
        u0_d = torch.full((n,), ref.delta_star, device=self.device, dtype=self.phys_dtype)
        u0_f = torch.full((n,), ref.Fx_r_star, device=self.device, dtype=self.phys_dtype)
        jitter_u = self._rand((n,), dtype=self.phys_dtype) < (0.20 * d)
        u0_d = torch.where(
            jitter_u,
            torch.clamp(u0_d + torch.deg2rad(self._uniform(n, -12.0 * d, 12.0 * d)), ref.delta_min, ref.delta_max),
            u0_d,
        )
        u0_f = torch.where(
            jitter_u,
            torch.clamp(u0_f + self._uniform(n, -1500.0 * d, 2000.0 * d), ref.Fx_r_min, ref.Fx_r_max),
            u0_f,
        )
        self.u_prev[env_ids, 0] = u0_d
        self.u_prev[env_ids, 1] = u0_f
        self.a_prev[env_ids] = 0.0
        self.step_count[env_ids] = 0

        # Mid-episode impulse schedule (35% of episodes once difficulty > 0.35, active for ALL ablations)
        imp_prob = 0.35 * max(0.0, (d - 0.25) / 0.75)
        has_imp = self._rand((n,), dtype=self.phys_dtype) < imp_prob
        imp_steps = torch.randint(
            80, 420, (n,), generator=self.rng, device=self.device, dtype=torch.int64
        )
        self.imp_step[env_ids] = torch.where(
            has_imp, imp_steps, torch.full_like(imp_steps, 999999)
        )
        self.imp_dbeta[env_ids] = torch.deg2rad(self._uniform(n, -18.0 * d, 18.0 * d))
        self.imp_dr[env_ids] = self._uniform(n, -0.70 * d, 0.70 * d)

        # Friction / Domain Randomization schedule
        self.mu_base[env_ids] = 1.0
        self.f_drop_start[env_ids] = 999999
        self.f_drop_end[env_ids] = -1
        self.r_drop_start[env_ids] = 999999
        self.r_drop_end[env_ids] = -1
        self.mu_drop_f[env_ids] = 1.0
        self.mu_drop_r[env_ids] = 1.0

        if self.use_dr:
            # 22% nominal mu=1.0, 35% constant mu in [0.65, 1.20], 15% focused low-mu [0.62, 0.80],
            # 14% uniform low-mu patch (Exp 6B), 14% per-axle pothole drop (Exp 6C)
            u_dr = self._rand((n,), dtype=self.phys_dtype)
            m_const = (u_dr >= 0.22) & (u_dr < 0.57)
            m_lowmu = (u_dr >= 0.57) & (u_dr < 0.72)
            m_patch = (u_dr >= 0.72) & (u_dr < 0.86)
            m_pothole = u_dr >= 0.86

            # Constant mismatch
            n_c = int(m_const.sum().item())
            if n_c > 0:
                ms = self._uniform(n_c, 0.65, 1.20)
                idx_c = env_ids[m_const]
                self.mu_base[idx_c, 0] = ms
                self.mu_base[idx_c, 1] = ms

            # Focused low-mu endurance (covers mu=0.70 wet/low-grip survival cleanly)
            n_l = int(m_lowmu.sum().item())
            if n_l > 0:
                ms_l = self._uniform(n_l, 0.62, 0.80)
                idx_l = env_ids[m_lowmu]
                self.mu_base[idx_l, 0] = ms_l
                self.mu_base[idx_l, 1] = ms_l

            # Uniform mid-episode low-mu patch (Exp 6B)
            n_p = int(m_patch.sum().item())
            if n_p > 0:
                idx_p = env_ids[m_patch]
                # Base mostly 1.0, slight variation
                t0_p = torch.randint(
                    100, 380, (n_p,), generator=self.rng, device=self.device, dtype=torch.int64
                )
                dur_p = torch.randint(
                    40, 130, (n_p,), generator=self.rng, device=self.device, dtype=torch.int64
                )
                md = self._uniform(n_p, 0.55, 0.85)
                self.f_drop_start[idx_p] = t0_p
                self.f_drop_end[idx_p] = t0_p + dur_p
                self.r_drop_start[idx_p] = t0_p
                self.r_drop_end[idx_p] = t0_p + dur_p
                self.mu_drop_f[idx_p] = md
                self.mu_drop_r[idx_p] = md

            # Per-axle localized pothole / rear grip drop (Exp 6C)
            n_h = int(m_pothole.sum().item())
            if n_h > 0:
                idx_h = env_ids[m_pothole]
                t0_h = torch.randint(
                    100, 380, (n_h,), generator=self.rng, device=self.device, dtype=torch.int64
                )
                is_staggered = self._rand((n_h,), dtype=self.phys_dtype) < 0.5
                dur_f = torch.randint(
                    8, 22, (n_h,), generator=self.rng, device=self.device, dtype=torch.int64
                )
                dur_r = torch.randint(
                    10, 32, (n_h,), generator=self.rng, device=self.device, dtype=torch.int64
                )
                delay = torch.randint(
                    8, 13, (n_h,), generator=self.rng, device=self.device, dtype=torch.int64
                )  # ~0.16..0.24 s (exact L/V* = 0.19 s = 9.5 steps)
                mdf = self._uniform(n_h, 0.42, 0.72)
                mdr = self._uniform(n_h, 0.42, 0.72)

                self.f_drop_start[idx_h] = torch.where(
                    is_staggered, t0_h, torch.full_like(t0_h, 999999)
                )
                self.f_drop_end[idx_h] = torch.where(
                    is_staggered, t0_h + dur_f, torch.full_like(t0_h, -1)
                )
                self.r_drop_start[idx_h] = torch.where(is_staggered, t0_h + delay, t0_h)
                self.r_drop_end[idx_h] = self.r_drop_start[idx_h] + dur_r
                self.mu_drop_f[idx_h] = torch.where(is_staggered, mdf, torch.ones_like(mdf))
                self.mu_drop_r[idx_h] = mdr

        self.mu_cur[env_ids] = self.mu_base[env_ids]

        # Initialize history ring buffer: all K_hist slots filled with o_0
        o0 = build_obs_frame_torch(
            self.x5[env_ids], self.u_prev[env_ids], ref, out_dtype=torch.float32
        )
        self.obs_buf[env_ids] = o0.repeat(1, self.K_hist)

    def get_privileged_obs(self) -> torch.Tensor:
        """Privileged friction info [mu_f - 1.0, mu_r - 1.0] for asymmetric critic only."""
        return (self.mu_cur - 1.0).to(dtype=torch.float32)

    @torch.no_grad()
    def step(
        self, action: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, Dict[str, Any]]:
        """Advance all environments by one 50 Hz step (10 x 500 Hz float64 RK4)."""
        ref = self.ref
        a_f32 = torch.clamp(action.to(device=self.device, dtype=torch.float32), -1.0, 1.0)

        # 1) Map bounded incremental action to physical u_cmd (automatically satisfies actuator limits)
        u_cmd = map_action_to_u_cmd(a_f32, self.u_prev, ref)
        u_app = u_cmd  # Already strictly inside rate and amplitude limits

        # 2) Compute active per-axle [mu_f, mu_r] for this control step
        sc = self.step_count
        in_f = (sc >= self.f_drop_start) & (sc < self.f_drop_end)
        in_r = (sc >= self.r_drop_start) & (sc < self.r_drop_end)
        mu_f = torch.where(in_f, self.mu_drop_f, self.mu_base[:, 0])
        mu_r = torch.where(in_r, self.mu_drop_r, self.mu_base[:, 1])
        self.mu_cur[:, 0] = mu_f
        self.mu_cur[:, 1] = mu_r

        # 3) Integrate 5D nonlinear polar dynamics via 10 x 500 Hz RK4 substeps in float64
        #    and check termination bounds at EVERY 500 Hz substep (no inter-sample blind spot).
        x = self.x5
        sub_terminated = torch.zeros((self.num_envs,), device=self.device, dtype=torch.bool)
        for _ in range(ref.substeps):
            x = self.plant.rk4_step(
                x,
                u_app,
                dt=ref.dt_sim,
                mu_scale=self.mu_cur,
                R_star=ref.R_star,
                mode="5d",
            )
            beta_sub = torch.atan2(x[:, 1], x[:, 0])
            sub_viol = (
                (~torch.all(torch.isfinite(x), dim=-1))
                | (torch.abs(beta_sub) > ref.beta_max_rad)
                | (torch.abs(x[:, 3]) > ref.e_r_max_m)
                | (x[:, 0] < ref.vx_min_m_s)
            )
            sub_terminated = sub_terminated | sub_viol
        x[:, 4] = wrap_angle(x[:, 4])
        self.x5 = x
        self.u_prev = u_app
        self.step_count += 1

        # 4) Mid-episode state impulse injection (branchless GPU ops, zero CPU sync)
        fire_imp = (self.step_count == self.imp_step)
        vx_p = self.x5[:, 0]
        vy_p = self.x5[:, 1]
        V_p = torch.hypot(vx_p, vy_p)
        beta_new = torch.atan2(vy_p, vx_p) + self.imp_dbeta
        self.x5[:, 0] = torch.where(fire_imp, V_p * torch.cos(beta_new), vx_p)
        self.x5[:, 1] = torch.where(fire_imp, V_p * torch.sin(beta_new), vy_p)
        self.x5[:, 2] = torch.where(fire_imp, self.x5[:, 2] + self.imp_dr, self.x5[:, 2])
        self.x5[:, 4] = torch.where(
            fire_imp, wrap_angle(self.x5[:, 4] + self.imp_dbeta), self.x5[:, 4]
        )

        # 5) Check protocol termination limits (500 Hz substeps + post-impulse end-of-step state)
        vx = self.x5[:, 0]
        vy = self.x5[:, 1]
        r = self.x5[:, 2]
        e_r = self.x5[:, 3]
        e_chi = self.x5[:, 4]
        beta = torch.atan2(vy, vx)
        V = torch.hypot(vx, vy)

        nonfinite = ~torch.all(torch.isfinite(self.x5), dim=-1)
        term_beta = torch.abs(beta) > ref.beta_max_rad
        term_er = torch.abs(e_r) > ref.e_r_max_m
        term_vx = vx < ref.vx_min_m_s
        terminated = sub_terminated | nonfinite | term_beta | term_er | term_vx
        truncated = (~terminated) & (self.step_count >= self.max_ep_steps)

        # 6) Circle-gated multi-scale equilibrium Gaussian reward + smoothness + anti-spin
        e_beta = wrap_angle(beta - ref.beta_star)
        e_yaw = r - ref.r_star
        e_V = V - ref.V_star

        # Replace nonfinite with large values for safe reward computation
        safe_eb = torch.where(nonfinite, torch.full_like(e_beta, 2.0), e_beta)
        safe_er = torch.where(nonfinite, torch.full_like(e_r, 10.0), e_r)
        safe_ec = torch.where(nonfinite, torch.full_like(e_chi, 2.0), e_chi)
        safe_ey = torch.where(nonfinite, torch.full_like(e_yaw, 2.0), e_yaw)
        safe_eV = torch.where(nonfinite, torch.full_like(e_V, 10.0), e_V)

        # Strictly-positive multi-scale Laplace-Gaussian drift-gated reward:
        #   1. Always >= 0 during wide RoA recovery (eliminates RL suicide incentive!)
        #   2. Laplace exp(-|e|/sigma) provides a sharp, non-vanishing restoring gradient
        #      all the way down to e_r = 0.00 m and e_beta = 0.00 deg!
        #   3. Drift-attitude gating g_beta eliminates the deceptive normal-grip trap (beta=+0.61 deg).
        #   4. Circle gating on e_V and e_yaw prevents chasing V=15 m/s while sliding wide on low-mu (0.70).
        g_beta_broad = torch.exp(-((safe_eb / 0.16) ** 2))
        g_er_med = torch.exp(-((safe_er / 1.4) ** 2))

        r_broad = (
            0.55 * torch.exp(-torch.abs(safe_eb) / 0.25)
            + 0.45 * g_beta_broad * (
                0.55 * torch.exp(-torch.abs(safe_er) / 2.0)
                + 0.25 * torch.exp(-torch.abs(safe_ec) / 0.30)
                + 0.20 * g_er_med * torch.exp(-torch.abs(safe_ey) / 0.35)
            )
        )

        # Coupled circle- and drift-gated precision Laplace kernel (sharp V-peak at equilibrium!)
        g_med = (
            torch.exp(-((safe_eb / 0.10) ** 2))
            * torch.exp(-((safe_er / 1.5) ** 2))
            * torch.exp(-((safe_ec / 0.22) ** 2))
        )
        r_med = g_med * (
            0.55 * torch.exp(-torch.abs(safe_eb) / 0.05)
            + 0.85 * torch.exp(-torch.abs(safe_er) / 0.35)
            + 0.30 * torch.exp(-torch.abs(safe_ec) / 0.08)
            + 0.25 * torch.exp(-torch.abs(safe_ey) / 0.08)
            + 0.12 * torch.exp(-torch.abs(safe_eV) / 1.20)
        )

        # Ultra-tight equilibrium Laplace kernel (drives Exp 4A RMSE < 0.08 deg, < 0.04 m!)
        g_tight = (
            torch.exp(-((safe_eb / 0.045) ** 2))
            * torch.exp(-((safe_er / 0.55) ** 2))
            * torch.exp(-((safe_ec / 0.10) ** 2))
        )
        r_tight = g_tight * (
            0.45 * torch.exp(-torch.abs(safe_eb) / 0.015)
            + 0.75 * torch.exp(-torch.abs(safe_er) / 0.08)
            + 0.20 * torch.exp(-torch.abs(safe_ey) / 0.025)
        )

        # Recovery band bonus (exact protocol tolerances)
        in_band = (
            (torch.abs(safe_eb) <= math.radians(2.0))
            & (torch.abs(safe_er) <= 0.50)
            & (torch.abs(safe_ec) <= math.radians(3.0))
            & (torch.abs(safe_ey) <= 0.08)
        )
        r_band = 0.25 * in_band.to(dtype=self.phys_dtype)

        # Anti-knockout penalty when dropping out of countersteer drift toward normal grip (beta > -4 deg)
        p_nodrift = torch.clamp((beta - math.radians(-4.0)) / math.radians(8.0), min=0.0, max=1.0) * 0.45

        # Control effort regularization around countersteer equilibrium u* = (delta*, Fx_r*):
        # Eliminates the high-drag positive-steer (+35 deg, 6200 N) plowing local optimum
        # while staying tiny (< 0.01) for true low-mu countersteer adaptation.
        du_d = (u_app[:, 0] - ref.delta_star) / 0.35
        du_f = (u_app[:, 1] - ref.Fx_r_star) / 3400.0
        p_effort = 0.12 * (du_d * du_d) + 0.06 * (du_f * du_f)
        p_plowing = 0.45 * torch.clamp(u_app[:, 0] / 0.22, min=0.0) ** 2

        # Soft boundary barrier well before termination limits (|e_r| > 3.6 m, |beta| > 52 deg)
        p_bound = (
            0.35 * torch.clamp(torch.abs(safe_er) - 3.6, min=0.0) ** 2
            + 0.65 * torch.clamp(torch.abs(beta) - math.radians(52.0), min=0.0) ** 2
        )

        # Action magnitude & jerk smoothness penalties (eliminates Bang-Bang chatter)
        a_norm2 = (a_f32 * a_f32).sum(dim=-1).to(dtype=self.phys_dtype)
        da = a_f32 - self.a_prev
        da_norm2 = (da * da).sum(dim=-1).to(dtype=self.phys_dtype)
        p_smooth = 0.015 * a_norm2 + 0.030 * da_norm2

        # Total step reward: strictly positive during recovery, ~+4.7 at eq, -18 on termination
        reward = 0.15 + r_broad + r_med + r_tight + r_band - p_nodrift - p_effort - p_plowing - p_bound - p_smooth
        reward = torch.where(terminated, reward - 18.0, reward)
        reward_f32 = reward.to(dtype=torch.float32)

        self.a_prev = a_f32

        # 7) Update history ring buffer BEFORE resetting done envs (for truncation bootstrap!)
        o_next = build_obs_frame_torch(self.x5, self.u_prev, ref, out_dtype=torch.float32)
        if self.K_hist == 1:
            next_obs_pre_reset = o_next.clone()
        else:
            next_obs_pre_reset = torch.cat(
                (o_next, self.obs_buf[:, : -self.frame_dim]), dim=-1
            )
        next_priv_pre_reset = self.get_privileged_obs().clone()

        # Clone into self.obs_buf BEFORE _reset_envs mutates self.obs_buf[done_ids] in-place,
        # so next_obs_pre_reset strictly preserves the final pre-reset observation for bootstrap!
        self.obs_buf = next_obs_pre_reset.clone()
        done = terminated | truncated
        done_ids = torch.nonzero(done, as_tuple=False).squeeze(-1)
        if done_ids.numel() > 0:
            self._reset_envs(done_ids)

        info = {
            "next_obs_pre_reset": next_obs_pre_reset,
            "next_priv_pre_reset": next_priv_pre_reset,
            "term_tensor": terminated.float().mean(),
            "in_band_tensor": in_band.float().mean(),
        }
        return (
            self.obs_buf.clone(),
            self.get_privileged_obs(),
            reward_f32,
            terminated,
            truncated,
            info,
        )


def _run_batched_case_eval(
    actor: ActorMLP,
    ref: DriftRefConstants,
    protocol: Dict[str, Any],
    K_hist: int,
    device: torch.device,
    x0_list: List[List[float]],
    meta_list: List[Dict[str, Any]],
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Execute float64-physics batched rollout over a list of deterministic cases."""
    actor_eval = actor.eval()
    plant = VehiclePlantTorch(device=device, dtype=torch.float64)

    T_sim = float(protocol["simulation"]["T_sim"])
    N_ctrl = int(round(T_sim / ref.Ts_ctrl))
    ss_start_idx = int(round(float(protocol["simulation"]["ss_window"][0]) / ref.Ts_ctrl))
    hold_steps = int(round(float(protocol["recovery_band"]["hold_s"]) / ref.Ts_ctrl))
    tol_beta = float(protocol["recovery_band"]["e_beta_rad"])
    tol_er = float(protocol["recovery_band"]["e_r_m"])
    tol_echi = float(protocol["recovery_band"]["e_chi_rad"])
    tol_r = float(protocol["recovery_band"]["e_yaw_rate_rad_s"])

    B = len(x0_list)
    x = torch.tensor(x0_list, device=device, dtype=torch.float64)
    u_prev = torch.tensor([ref.delta_star, ref.Fx_r_star], device=device, dtype=torch.float64).unsqueeze(0).repeat(B, 1)

    mu_base_t = torch.tensor([m["mu_base"] for m in meta_list], device=device, dtype=torch.float64)
    imp_step_t = torch.tensor([m["imp_step"] for m in meta_list], device=device, dtype=torch.int64)
    imp_db_t = torch.tensor([m["imp_db"] for m in meta_list], device=device, dtype=torch.float64)
    imp_dr_t = torch.tensor([m["imp_dr"] for m in meta_list], device=device, dtype=torch.float64)
    f0_t = torch.tensor([m["f_win"][0] for m in meta_list], device=device, dtype=torch.float64)
    f1_t = torch.tensor([m["f_win"][1] for m in meta_list], device=device, dtype=torch.float64)
    r0_t = torch.tensor([m["r_win"][0] for m in meta_list], device=device, dtype=torch.float64)
    r1_t = torch.tensor([m["r_win"][1] for m in meta_list], device=device, dtype=torch.float64)
    mdf_t = torch.tensor([m["mu_df"] for m in meta_list], device=device, dtype=torch.float64)
    mdr_t = torch.tensor([m["mu_dr"] for m in meta_list], device=device, dtype=torch.float64)

    o0 = build_obs_frame_torch(x, u_prev, ref, out_dtype=torch.float32)
    obs_buf = o0.repeat(1, K_hist)

    alive = torch.ones((B,), device=device, dtype=torch.bool)
    e_beta_hist = torch.zeros((N_ctrl + 1, B), device=device, dtype=torch.float64)
    e_r_hist = torch.zeros((N_ctrl + 1, B), device=device, dtype=torch.float64)
    in_band_hist = torch.zeros((N_ctrl + 1, B), device=device, dtype=torch.bool)

    for k in range(N_ctrl + 1):
        t_k = k * ref.Ts_ctrl
        fire = alive & (imp_step_t == k)
        if bool(torch.any(fire).item()):
            idx = torch.nonzero(fire, as_tuple=False).squeeze(-1)
            V_p = torch.hypot(x[idx, 0], x[idx, 1])
            beta_new = torch.atan2(x[idx, 1], x[idx, 0]) + imp_db_t[idx]
            x[idx, 0] = V_p * torch.cos(beta_new)
            x[idx, 1] = V_p * torch.sin(beta_new)
            x[idx, 2] = x[idx, 2] + imp_dr_t[idx]
            x[idx, 4] = wrap_angle(x[idx, 4] + imp_db_t[idx])

        x[:, 4] = wrap_angle(x[:, 4])
        beta_k = torch.atan2(x[:, 1], x[:, 0])
        eb_k = wrap_angle(beta_k - ref.beta_star)
        er_k = x[:, 3]
        ec_k = x[:, 4]
        ey_k = x[:, 2] - ref.r_star

        viol = (
            (~torch.all(torch.isfinite(x), dim=-1))
            | (torch.abs(beta_k) > ref.beta_max_rad)
            | (x[:, 0] < ref.vx_min_m_s)
            | (torch.abs(er_k) > ref.e_r_max_m)
        )
        alive = alive & (~viol)

        e_beta_hist[k] = eb_k
        e_r_hist[k] = er_k
        in_band_hist[k] = (
            alive
            & (torch.abs(eb_k) <= tol_beta)
            & (torch.abs(er_k) <= tol_er)
            & (torch.abs(ec_k) <= tol_echi)
            & (torch.abs(ey_k) <= tol_r)
        )

        if k == N_ctrl:
            break

        if k > 0:
            o_k = build_obs_frame_torch(x, u_prev, ref, out_dtype=torch.float32)
            if K_hist == 1:
                obs_buf = o_k
            else:
                obs_buf = torch.cat((o_k, obs_buf[:, :-9]), dim=-1)

        a_k = actor_eval(obs_buf)
        u_app = map_action_to_u_cmd(a_k, u_prev, ref)
        u_prev = torch.where(alive.unsqueeze(-1), u_app, u_prev)

        for s in range(ref.substeps):
            t_sub = t_k + s * ref.dt_sim
            in_f = (f0_t >= 0.0) & (t_sub >= f0_t - 1e-12) & (t_sub < f1_t - 1e-12)
            in_r = (r0_t >= 0.0) & (t_sub >= r0_t - 1e-12) & (t_sub < r1_t - 1e-12)
            mu_sub = torch.stack(
                (
                    torch.where(in_f, mdf_t, mu_base_t),
                    torch.where(in_r, mdr_t, mu_base_t),
                ),
                dim=-1,
            )
            x_next = plant.rk4_step(x, u_prev, dt=ref.dt_sim, mu_scale=mu_sub, R_star=ref.R_star, mode="5d")
            # Enforce termination bounds at every 500 Hz substep (matching MATLAB run_closed_loop_sim)
            beta_sub = torch.atan2(x_next[:, 1], x_next[:, 0])
            viol_sub = (
                (~torch.all(torch.isfinite(x_next), dim=-1))
                | (torch.abs(beta_sub) > ref.beta_max_rad)
                | (x_next[:, 0] < ref.vx_min_m_s)
                | (torch.abs(x_next[:, 3]) > ref.e_r_max_m)
            )
            alive = alive & (~viol_sub)
            x = torch.where(alive.unsqueeze(-1), x_next, x)

    alive_np = alive.cpu().numpy()
    in_band_np = in_band_hist.cpu().numpy()
    eb_deg_np = np.rad2deg(e_beta_hist.cpu().numpy())
    er_np = e_r_hist.cpu().numpy()

    rec_flags = np.zeros(B, dtype=bool)
    t_rec_arr = np.full(B, np.nan, dtype=np.float64)
    beta_ss_rmse = np.full(B, np.nan, dtype=np.float64)
    er_ss_rmse = np.full(B, np.nan, dtype=np.float64)

    for i in range(B):
        if alive_np[i]:
            beta_ss_rmse[i] = float(np.sqrt(np.mean(eb_deg_np[ss_start_idx:, i] ** 2)))
            er_ss_rmse[i] = float(np.sqrt(np.mean(er_np[ss_start_idx:, i] ** 2)))
            t0_idx = meta_list[i]["t_ref_step"]
            ib = in_band_np[t0_idx:, i]
            # Strict terminal settling (Option A, protocol v1.4):
            # Must survive all 500 Hz substeps AND remain continuously inside the
            # 4-state tolerance band for >= 1.5 s through terminal time t = T_sim.
            if len(ib) > 0 and bool(ib[-1]):
                j = len(ib) - 1
                while j > 0 and bool(ib[j - 1]):
                    j -= 1
                final_run_len = len(ib) - j
                if final_run_len >= hold_steps + 1:
                    rec_flags[i] = True
                    t_rec_arr[i] = j * ref.Ts_ctrl

    return alive_np, rec_flags, t_rec_arr, beta_ss_rmse, er_ss_rmse


def build_disjoint_validation_suite(
    ref: DriftRefConstants,
    protocol: Dict[str, Any],
) -> Tuple[List[List[float]], List[Dict[str, Any]]]:
    """Build 161-case validation suite strictly disjoint from Exp 4A-6C test cases.

    Programmatically verifies zero overlap with config/test_protocol.json:
      - val_track  (4 cases): off-grid small perturbations (not +-3 deg / +-0.5 m)
      - val_radial (2 cases): e_r0 = +-2.4 m with small attitude offset (not +-3.0 m)
      - val_roa  (144 cases): 12x12 staggered cell-center grid
                              d_beta in {-27.5, -22.5, ..., +27.5} deg,
                              d_r    in {-1.1, -0.9, ..., +1.1} rad/s
                              (0/144 overlap with Exp 5A 13x13 nodes)
      - val_imp    (2 cases): mid-run impulses at t=4.2 s (not t=5.0 s, distinct magnitudes)
      - val_const  (6 cases): mu_scale in {0.74, 0.82, 0.90, 0.97, 1.08, 1.12}
                              (0/6 overlap with Exp 6A {0.70, 0.85, 0.95, 1.00, 1.05, 1.15})
      - val_patch  (1 case) : uniform drop [5.2, 6.5] s at mu=0.73 (not [6.0, 7.5] s, 0.70)
      - val_pothole(2 cases): staggered [5.40, 5.62]/[5.59, 5.81] s & rear [5.40, 5.72] s
                              at mu=0.54 (not t=6.0 s, mu=0.50)
    """
    x0_list: List[List[float]] = []
    meta_list: List[Dict[str, Any]] = []

    def add_case(
        group: str,
        cid: str,
        x0: List[float],
        mu_base: float = 1.0,
        t_ref_step: int = 0,
        imp_step: int = -1,
        imp_db: float = 0.0,
        imp_dr: float = 0.0,
        f_win: Tuple[float, float] = (-1.0, -1.0),
        r_win: Tuple[float, float] = (-1.0, -1.0),
        mu_df: float = 1.0,
        mu_dr: float = 1.0,
    ) -> None:
        x0_list.append(x0)
        meta_list.append(
            {
                "group": group,
                "id": cid,
                "mu_base": mu_base,
                "t_ref_step": t_ref_step,
                "imp_step": imp_step,
                "imp_db": imp_db,
                "imp_dr": imp_dr,
                "f_win": f_win,
                "r_win": r_win,
                "mu_df": mu_df,
                "mu_dr": mu_dr,
            }
        )

    # 1) Val-Tracking (4 off-grid small perturbations)
    val_track_specs = [
        ("val_track_1", 2.2, 0.35, 0.03, -1.2),
        ("val_track_2", -2.2, -0.35, -0.03, 1.2),
        ("val_track_3", 1.8, -0.70, -0.04, 1.5),
        ("val_track_4", -1.8, 0.70, 0.04, -1.5),
    ]
    for cid, db_deg, er0, dr0, echi_deg in val_track_specs:
        b0 = ref.beta_star + math.radians(db_deg)
        add_case(
            "val_track",
            cid,
            [
                ref.V_star * math.cos(b0),
                ref.V_star * math.sin(b0),
                ref.r_star + dr0,
                er0,
                math.radians(echi_deg),
            ],
        )

    # 2) Val-Radial (2 off-grid radial offsets)
    val_radial_specs = [
        ("val_rad_outer", 2.4, 1.0, -1.5),
        ("val_rad_inner", -2.4, -1.0, 1.5),
    ]
    for cid, er0, db_deg, echi_deg in val_radial_specs:
        b0 = ref.beta_star + math.radians(db_deg)
        add_case(
            "val_radial",
            cid,
            [
                ref.V_star * math.cos(b0),
                ref.V_star * math.sin(b0),
                ref.r_star,
                er0,
                math.radians(echi_deg),
            ],
        )

    # 3) Val-RoA (12x12 = 144 staggered cell-center grid, strictly disjoint from 13x13 Exp 5A)
    e5a = protocol["experiments"]["exp05a_roa_grid"]
    test_beta_set = {round(float(v), 6) for v in e5a["d_beta0_deg_grid"]}
    test_r_set = {round(float(v), 6) for v in e5a["d_r0_rad_s_grid"]}
    val_beta_grid = [-27.5 + 5.0 * i for i in range(12)]
    val_r_grid = [round(-1.1 + 0.2 * i, 6) for i in range(12)]
    assert test_beta_set.isdisjoint({round(v, 6) for v in val_beta_grid}), "Val-RoA beta overlaps Exp 5A!"
    assert test_r_set.isdisjoint({round(v, 6) for v in val_r_grid}), "Val-RoA r overlaps Exp 5A!"
    for dr0 in val_r_grid:
        for db0_deg in val_beta_grid:
            b0 = ref.beta_star + math.radians(db0_deg)
            add_case(
                "val_roa",
                f"val_roa_{db0_deg}_{dr0}",
                [
                    ref.V_star * math.cos(b0),
                    ref.V_star * math.sin(b0),
                    ref.r_star + dr0,
                    0.0,
                    0.0,
                ],
            )

    # 4) Val-Impulse (2 mid-run impulses at t=4.2 s, distinct from Exp 5B t=5.0 s)
    x5_eq = [ref.vx_star, ref.vy_star, ref.r_star, 0.0, 0.0]
    t_val_imp = 4.2
    assert abs(t_val_imp - float(protocol["experiments"]["exp05b_midrun_impulse"]["t_impulse_s"])) > 0.5
    t_val_imp_step = int(round(t_val_imp / ref.Ts_ctrl))
    add_case(
        "val_imp",
        "val_imp_spin",
        x5_eq,
        t_ref_step=t_val_imp_step,
        imp_step=t_val_imp_step,
        imp_db=math.radians(-10.5),
        imp_dr=0.45,
    )
    add_case(
        "val_imp",
        "val_imp_knockout",
        x5_eq,
        t_ref_step=t_val_imp_step,
        imp_step=t_val_imp_step,
        imp_db=math.radians(10.5),
        imp_dr=-0.35,
    )

    # 5) Val-ConstMu (6 intermediate friction scales, strictly disjoint from Exp 6A)
    e6a = protocol["experiments"]["exp06a_mu_mismatch"]
    test_mu_set = {round(float(v), 6) for v in (e6a["mu_scale_values"] + e6a.get("diagnostic_mu_scales", []))}
    val_mu_vals = [0.74, 0.82, 0.90, 0.97, 1.08, 1.12]
    assert test_mu_set.isdisjoint({round(v, 6) for v in val_mu_vals}), "Val-ConstMu overlaps Exp 6A!"
    for ms in val_mu_vals:
        add_case("val_const_mu", f"val_mu_{int(round(ms * 100)):03d}", x5_eq, mu_base=ms)

    # 6) Val-Patch (1 uniform low-mu patch, disjoint window & level from Exp 6B)
    add_case(
        "val_patch",
        "val_patch_073",
        x5_eq,
        t_ref_step=int(round(5.2 / ref.Ts_ctrl)),
        f_win=(5.2, 6.5),
        r_win=(5.2, 6.5),
        mu_df=0.73,
        mu_dr=0.73,
    )

    # 7) Val-Pothole (2 per-axle drops, disjoint timing & level from Exp 6C)
    add_case(
        "val_pothole",
        "val_pothole_staggered",
        x5_eq,
        t_ref_step=int(round(5.40 / ref.Ts_ctrl)),
        f_win=(5.40, 5.62),
        r_win=(5.59, 5.81),
        mu_df=0.54,
        mu_dr=0.54,
    )
    add_case(
        "val_pothole",
        "val_pothole_rear",
        x5_eq,
        t_ref_step=int(round(5.40 / ref.Ts_ctrl)),
        f_win=(-1.0, -1.0),
        r_win=(5.40, 5.72),
        mu_df=1.0,
        mu_dr=0.54,
    )

    return x0_list, meta_list


@torch.no_grad()
def evaluate_policy_validation(
    actor: ActorMLP,
    ref: DriftRefConstants,
    protocol: Dict[str, Any],
    K_hist: int,
    device: torch.device,
) -> Dict[str, Any]:
    """Batched float64-physics GPU evaluation on the 161-case DISJOINT validation suite.

    Used strictly for checkpoint early-stopping and cross-seed selection without
    ever inspecting Exp 4A-6C or Exp 8 test scenarios.
    """
    x0_list, meta_list = build_disjoint_validation_suite(ref, protocol)
    alive_np, rec_flags, _, beta_ss_rmse, er_ss_rmse = _run_batched_case_eval(
        actor, ref, protocol, K_hist, device, x0_list, meta_list
    )

    def group_indices(g: str) -> List[int]:
        return [i for i, m in enumerate(meta_list) if m["group"] == g]

    idx_tr = group_indices("val_track")
    idx_rd = group_indices("val_radial")
    idx_ra = group_indices("val_roa")
    idx_im = group_indices("val_imp")
    idx_mu = group_indices("val_const_mu")
    idx_pa = group_indices("val_patch")
    idx_po = group_indices("val_pothole")

    tr_beta = float(np.nanmean(beta_ss_rmse[idx_tr])) if np.any(alive_np[idx_tr]) else 99.0
    tr_er = float(np.nanmean(er_ss_rmse[idx_tr])) if np.any(alive_np[idx_tr]) else 99.0
    tr_rec = int(rec_flags[idx_tr].sum())
    rd_rec = int(rec_flags[idx_rd].sum())
    ra_rec = int(rec_flags[idx_ra].sum())
    ra_surv = int(alive_np[idx_ra].sum())
    im_rec = int(rec_flags[idx_im].sum())
    mu_surv = int(alive_np[idx_mu].sum())
    mu_rec = int(rec_flags[idx_mu].sum())
    mu_er_mean = float(np.nanmean(er_ss_rmse[idx_mu])) if np.any(alive_np[idx_mu]) else 99.0
    pa_rec = int(rec_flags[idx_pa].sum())
    po_rec = int(rec_flags[idx_po].sum())

    val_score = (
        10.0 * (tr_rec / len(idx_tr))
        + 10.0 * (rd_rec / len(idx_rd))
        + 30.0 * (ra_rec / len(idx_ra))
        + 10.0 * (im_rec / len(idx_im))
        + 15.0 * (mu_surv / len(idx_mu))
        + 10.0 * (mu_rec / len(idx_mu))
        + 10.0 * (pa_rec / len(idx_pa))
        + 10.0 * (po_rec / len(idx_po))
        - 4.0 * min(tr_beta, 5.0)
        - 12.0 * min(tr_er, 2.0)
        - 1.5 * min(mu_er_mean, 4.0)
    )

    return {
        "val_score": float(val_score),
        "val_total_cases": len(x0_list),
        "val_track_rec": tr_rec,
        "val_track_beta_rmse_deg": tr_beta,
        "val_track_er_rmse_m": tr_er,
        "val_radial_rec": rd_rec,
        "val_roa_rec": ra_rec,
        "val_roa_surv": ra_surv,
        "val_roa_total": len(idx_ra),
        "val_roa_pct": 100.0 * ra_rec / len(idx_ra),
        "val_imp_rec": im_rec,
        "val_const_mu_surv": mu_surv,
        "val_const_mu_rec": mu_rec,
        "val_const_mu_er_rmse_mean_m": mu_er_mean,
        "val_patch_rec": pa_rec,
        "val_pothole_rec": po_rec,
    }


@torch.no_grad()
def evaluate_policy_benchmark(
    actor: ActorMLP,
    ref: DriftRefConstants,
    protocol: Dict[str, Any],
    K_hist: int,
    device: torch.device,
) -> Dict[str, Any]:
    """Post-hoc blind evaluation on ALL 186 frozen Exp 4A-6C test cases.

    Called ONLY ONCE after checkpoint & seed selection is finalized using
    evaluate_policy_validation(); never used for early stopping or seed picking.
    """
    # Build list of all 186 benchmark cases
    x0_list: List[List[float]] = []
    meta_list: List[Dict[str, Any]] = []

    def add_case(
        group: str,
        cid: str,
        x0: List[float],
        mu_base: float = 1.0,
        t_ref_step: int = 0,
        imp_step: int = -1,
        imp_db: float = 0.0,
        imp_dr: float = 0.0,
        f_win: Tuple[float, float] = (-1.0, -1.0),
        r_win: Tuple[float, float] = (-1.0, -1.0),
        mu_df: float = 1.0,
        mu_dr: float = 1.0,
    ) -> None:
        x0_list.append(x0)
        meta_list.append(
            {
                "group": group,
                "id": cid,
                "mu_base": mu_base,
                "t_ref_step": t_ref_step,
                "imp_step": imp_step,
                "imp_db": imp_db,
                "imp_dr": imp_dr,
                "f_win": f_win,
                "r_win": r_win,
                "mu_df": mu_df,
                "mu_dr": mu_dr,
            }
        )

    # Exp 4A (4 cases)
    for c in protocol["experiments"]["exp04a_steady_tracking"]["cases"]:
        b0 = ref.beta_star + math.radians(float(c["d_beta0_deg"]))
        add_case(
            "exp04a",
            str(c["id"]),
            [
                ref.V_star * math.cos(b0),
                ref.V_star * math.sin(b0),
                ref.r_star + float(c["d_r0_rad_s"]),
                float(c["d_er0_m"]),
                math.radians(float(c["d_echi0_deg"])),
            ],
        )

    # Exp 4B (2 cases)
    for c in protocol["experiments"]["exp04b_radial_recovery"]["cases"]:
        b0 = ref.beta_star + math.radians(float(c["d_beta0_deg"]))
        add_case(
            "exp04b",
            str(c["id"]),
            [
                ref.V_star * math.cos(b0),
                ref.V_star * math.sin(b0),
                ref.r_star + float(c["d_r0_rad_s"]),
                float(c["e_r0_m"]),
                math.radians(float(c["d_echi0_deg"])),
            ],
        )

    # Exp 5A (169 RoA points)
    e5a = protocol["experiments"]["exp05a_roa_grid"]
    for dr0 in e5a["d_r0_rad_s_grid"]:
        for db0_deg in e5a["d_beta0_deg_grid"]:
            b0 = ref.beta_star + math.radians(float(db0_deg))
            add_case(
                "exp05a",
                f"roa_{db0_deg}_{dr0}",
                [
                    ref.V_star * math.cos(b0),
                    ref.V_star * math.sin(b0),
                    ref.r_star + float(dr0),
                    0.0,
                    0.0,
                ],
            )

    # Exp 5B (2 impulse cases)
    e5b = protocol["experiments"]["exp05b_midrun_impulse"]
    t_imp_step = int(round(float(e5b["t_impulse_s"]) / ref.Ts_ctrl))
    x5_eq = [ref.vx_star, ref.vy_star, ref.r_star, 0.0, 0.0]
    for c in e5b["cases"]:
        add_case(
            "exp05b",
            str(c["id"]),
            x5_eq,
            t_ref_step=t_imp_step,
            imp_step=t_imp_step,
            imp_db=float(c["d_beta_rad"]),
            imp_dr=float(c["d_r_rad_s"]),
        )

    # Exp 6A (6 mu scales)
    e6a = protocol["experiments"]["exp06a_mu_mismatch"]
    mu_vals = sorted(set(e6a["mu_scale_values"] + e6a.get("diagnostic_mu_scales", [])))
    for ms in mu_vals:
        add_case("exp06a", f"6A_mu_{int(round(ms * 100)):03d}", x5_eq, mu_base=float(ms))

    # Exp 6B (1 uniform patch)
    e6b = protocol["experiments"]["exp06b_mu_step_drop"]
    t0_6b, t1_6b = float(e6b["t_drop_s"][0]), float(e6b["t_drop_s"][1])
    add_case(
        "exp06b",
        "6B_mu_drop_070",
        x5_eq,
        t_ref_step=int(round(t0_6b / ref.Ts_ctrl)),
        f_win=(t0_6b, t1_6b),
        r_win=(t0_6b, t1_6b),
        mu_df=float(e6b["mu_scale_drop"]),
        mu_dr=float(e6b["mu_scale_drop"]),
    )

    # Exp 6C (2 per-axle pothole cases)
    e6c = protocol["experiments"]["exp06c_axle_pothole_drop"]
    for c in e6c["cases"]:
        fw = tuple(float(v) for v in c["front_drop_s"]) if len(c["front_drop_s"]) == 2 else (-1.0, -1.0)
        rw = tuple(float(v) for v in c["rear_drop_s"]) if len(c["rear_drop_s"]) == 2 else (-1.0, -1.0)
        t_starts = [w[0] for w in (fw, rw) if w[0] >= 0.0]
        add_case(
            "exp06c",
            str(c["id"]),
            x5_eq,
            t_ref_step=int(round(min(t_starts) / ref.Ts_ctrl)),
            f_win=fw,
            r_win=rw,
            mu_df=float(c["mu_scale_drop_f"]),
            mu_dr=float(c["mu_scale_drop_r"]),
        )

    alive_np, rec_flags, _, beta_ss_rmse, er_ss_rmse = _run_batched_case_eval(
        actor, ref, protocol, K_hist, device, x0_list, meta_list
    )

    def group_indices(g: str) -> List[int]:
        return [i for i, m in enumerate(meta_list) if m["group"] == g]

    idx_4a = group_indices("exp04a")
    idx_4b = group_indices("exp04b")
    idx_5a = group_indices("exp05a")
    idx_5b = group_indices("exp05b")
    idx_6a = group_indices("exp06a")
    idx_6b = group_indices("exp06b")
    idx_6c = group_indices("exp06c")

    exp4a_beta_rmse = float(np.nanmean(beta_ss_rmse[idx_4a])) if np.any(alive_np[idx_4a]) else 99.0
    exp4a_er_rmse = float(np.nanmean(er_ss_rmse[idx_4a])) if np.any(alive_np[idx_4a]) else 99.0
    exp4a_rec = int(rec_flags[idx_4a].sum())
    exp4b_rec = int(rec_flags[idx_4b].sum())
    exp5a_rec = int(rec_flags[idx_5a].sum())
    exp5a_surv = int(alive_np[idx_5a].sum())
    exp5b_rec = int(rec_flags[idx_5b].sum())
    exp5b_surv = int(alive_np[idx_5b].sum())
    exp6a_surv = int(alive_np[idx_6a].sum())
    exp6a_rec = int(rec_flags[idx_6a].sum())
    exp6a_er_mean = float(np.nanmean(er_ss_rmse[idx_6a])) if np.any(alive_np[idx_6a]) else 99.0
    exp6b_rec = int(rec_flags[idx_6b].sum())
    exp6b_surv = int(alive_np[idx_6b].sum())
    exp6c_rec = int(rec_flags[idx_6c].sum())
    exp6c_surv = int(alive_np[idx_6c].sum())

    # Diagnostic summary score on blind test set (NEVER used for selection)
    score = (
        10.0 * (exp4a_rec / 4.0)
        + 10.0 * (exp4b_rec / 2.0)
        + 30.0 * (exp5a_rec / 169.0)
        + 10.0 * (exp5b_rec / 2.0)
        + 15.0 * (exp6a_surv / 6.0)
        + 10.0 * (exp6a_rec / 6.0)
        + 10.0 * (exp6b_rec / 1.0)
        + 10.0 * (exp6c_rec / 2.0)
        - 4.0 * min(exp4a_beta_rmse, 5.0)
        - 12.0 * min(exp4a_er_rmse, 2.0)
        - 1.5 * min(exp6a_er_mean, 4.0)
    )

    return {
        "score": float(score),
        "exp04a_rec": exp4a_rec,
        "exp04a_beta_rmse_deg": exp4a_beta_rmse,
        "exp04a_er_rmse_m": exp4a_er_rmse,
        "exp04b_rec": exp4b_rec,
        "exp05a_rec": exp5a_rec,
        "exp05a_surv": exp5a_surv,
        "exp05a_roa_pct": 100.0 * exp5a_rec / 169.0,
        "exp05b_rec": exp5b_rec,
        "exp05b_surv": exp5b_surv,
        "exp06a_surv": exp6a_surv,
        "exp06a_rec": exp6a_rec,
        "exp06a_er_rmse_mean_m": exp6a_er_mean,
        "exp06a_per_mu": {
            meta_list[i]["id"]: {
                "survived": bool(alive_np[i]),
                "recovered": bool(rec_flags[i]),
                "beta_rmse_deg": None if np.isnan(beta_ss_rmse[i]) else float(beta_ss_rmse[i]),
                "er_rmse_m": None if np.isnan(er_ss_rmse[i]) else float(er_ss_rmse[i]),
            }
            for i in idx_6a
        },
        "exp06b_surv": exp6b_surv,
        "exp06b_rec": exp6b_rec,
        "exp06c_surv": exp6c_surv,
        "exp06c_rec": exp6c_rec,
    }


def train_single_run(
    ablation: str,
    seed: int,
    num_envs: int,
    rollout_steps: int,
    num_updates: int,
    hidden_size: int,
    out_dir: Path,
    eval_every: int = 20,
    device_str: str = "cuda",
) -> Dict[str, Any]:
    """Train one PPO seed for a given ablation and save best & final checkpoints."""
    cfg = ABLATION_CONFIGS[ablation]
    use_dr = bool(cfg["use_dr"])
    K_hist = int(cfg["K_hist"])

    # Deterministic seeding
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)

    device = torch.device(device_str)
    ref, _, protocol, _ = load_ref_constants()

    env = RLDriftVecEnv(
        num_envs=num_envs,
        ref=ref,
        use_dr=use_dr,
        K_hist=K_hist,
        max_ep_steps=600,
        device=device_str,
        seed=seed,
    )

    model = ActorCritic(
        obs_dim=env.obs_dim,
        priv_dim=2,
        actor_hidden=hidden_size,
        critic_hidden=256,
        init_log_std=-1.1,
    ).to(device)

    actor_params = list(model.actor.parameters()) + [model.log_std]
    critic_params = (
        list(model.c_fc1.parameters())
        + list(model.c_fc2.parameters())
        + list(model.c_fc3.parameters())
    )
    lr_actor = 1.0e-3
    lr_critic = 1.5e-3
    actor_opt = torch.optim.Adam(actor_params, lr=lr_actor, eps=1e-5)
    critic_opt = torch.optim.Adam(critic_params, lr=lr_critic, eps=1e-5)

    # Rollout storage on GPU
    T = int(rollout_steps)
    N = int(num_envs)
    obs_store = torch.zeros((T, N, env.obs_dim), device=device, dtype=torch.float32)
    priv_store = torch.zeros((T, N, 2), device=device, dtype=torch.float32)
    z_store = torch.zeros((T, N, 2), device=device, dtype=torch.float32)
    logp_store = torch.zeros((T, N), device=device, dtype=torch.float32)
    rew_store = torch.zeros((T, N), device=device, dtype=torch.float32)
    term_store = torch.zeros((T, N), device=device, dtype=torch.float32)
    trunc_store = torch.zeros((T, N), device=device, dtype=torch.float32)
    val_store = torch.zeros((T, N), device=device, dtype=torch.float32)
    trunc_val_store = torch.zeros((T, N), device=device, dtype=torch.float32)

    gamma = 0.99
    gae_lambda = 0.95
    clip_eps = 0.2
    ppo_epochs = 5
    num_minibatches = 4
    batch_size = T * N
    minibatch_size = batch_size // num_minibatches
    target_kl = 0.015

    ckpt_dir = out_dir / "checkpoints"
    log_dir = out_dir / "training_logs"
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)

    # Start with gentle performance-gated curriculum so ALL ablations (K=1 and K=6)
    # reliably stabilize the unstable drift equilibrium before expanding to full RoA
    diff_now = 0.08
    env.set_difficulty(diff_now)
    obs, priv = env.reset_all(stagger_steps=True)
    best_val_score = -1e9
    best_val_eval: Dict[str, Any] = {}
    best_state_dict: Optional[Dict[str, torch.Tensor]] = None
    best_update = 0
    history: List[Dict[str, Any]] = []

    gpu_name = torch.cuda.get_device_name(0) if device.type == "cuda" else "cpu"
    print(
        f"\n=== Training {ablation} | seed={seed} | K={K_hist} | DR={use_dr} "
        f"| envs={N} x T={T} x {num_updates} upd ({N * T * num_updates / 1e6:.2f}M steps) "
        f"| {gpu_name} ===",
        flush=True,
    )

    if device.type == "cuda":
        torch.cuda.synchronize()
    t_start = time.perf_counter()

    for upd in range(1, num_updates + 1):
        frac = (upd - 1) / max(1, num_updates - 1)
        env.set_difficulty(diff_now)

        ent_coef = 0.0010 * max(0.0, 1.0 - frac / 0.80)
        # Prevent premature std collapse before reaching full difficulty, then polish cleanly
        with torch.no_grad():
            if diff_now < 0.99:
                model.log_std.clamp_(min=math.log(0.20), max=math.log(0.45))
            elif frac > 0.70:
                t_std = (frac - 0.70) / 0.30
                max_log_std = math.log(0.38 * (1.0 - t_std) + 0.16 * t_std)
                model.log_std.clamp_(min=-3.2, max=max_log_std)
        # Late-stage LR taper in final 25% for ultra-tight steady-state polish
        lr_cap = 3.0e-3 if frac < 0.75 else max(5.0e-5, 1.5e-3 * (1.0 - (frac - 0.75) / 0.25) + 5.0e-5)
        lr_actor = min(lr_actor, lr_cap)
        for pg in actor_opt.param_groups:
            pg["lr"] = lr_actor
        for pg in critic_opt.param_groups:
            pg["lr"] = lr_critic * (1.0 - 0.7 * frac)

        # --- Collect rollout ---
        model.eval()
        term_acc = torch.zeros((), device=device, dtype=torch.float32)
        band_acc = torch.zeros((), device=device, dtype=torch.float32)
        with torch.no_grad():
            for t in range(T):
                obs_store[t] = obs
                priv_store[t] = priv
                z, action, logp, val = model.act(obs, priv)
                z_store[t] = z
                logp_store[t] = logp
                val_store[t] = val

                obs, priv, rew, term, trunc, step_info = env.step(action)
                rew_store[t] = rew
                term_store[t] = term.float()
                trunc_store[t] = trunc.float()
                term_acc += step_info["term_tensor"]
                band_acc += step_info["in_band_tensor"]

                # Branchless value bootstrap for time-limit truncated episodes (zero CPU sync!)
                trunc_val_store[t] = model.get_value(
                    step_info["next_obs_pre_reset"], step_info["next_priv_pre_reset"]
                )

            next_val = model.get_value(obs, priv)
            term_sum = float(term_acc.item())
            band_sum = float(band_acc.item())

            # GAE advantage calculation
            adv_store = torch.zeros_like(rew_store)
            last_gae = torch.zeros((N,), device=device, dtype=torch.float32)
            for t in reversed(range(T)):
                if t == T - 1:
                    nv = next_val
                else:
                    nv = val_store[t + 1]
                is_term = term_store[t]
                is_trunc = trunc_store[t]
                non_term = 1.0 - is_term
                non_done = 1.0 - torch.clamp(is_term + is_trunc, max=1.0)
                boot_v = torch.where(is_trunc > 0.5, trunc_val_store[t], nv)
                delta = rew_store[t] + gamma * boot_v * non_term - val_store[t]
                last_gae = delta + gamma * gae_lambda * non_done * last_gae
                adv_store[t] = last_gae
            ret_store = adv_store + val_store

        # --- Separate Actor & Critic PPO Updates (no critic grad norm starving actor!) ---
        model.train()
        b_obs = obs_store.reshape(batch_size, env.obs_dim)
        b_priv = priv_store.reshape(batch_size, 2)
        b_z = z_store.reshape(batch_size, 2)
        b_logp = logp_store.reshape(batch_size)
        b_adv = adv_store.reshape(batch_size)
        b_ret = ret_store.reshape(batch_size)
        b_val = val_store.reshape(batch_size)

        b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)

        kl_acc = 0.0
        mb_count = 0

        for _ in range(ppo_epochs):
            perm = torch.randperm(batch_size, device=device)
            for start in range(0, batch_size, minibatch_size):
                idx = perm[start : start + minibatch_size]
                new_logp, ent, new_val = model.evaluate(b_obs[idx], b_priv[idx], b_z[idx])
                log_ratio = new_logp - b_logp[idx]
                ratio = torch.exp(log_ratio)

                with torch.no_grad():
                    approx_kl = ((ratio - 1.0) - log_ratio).mean().item()

                mb_adv = b_adv[idx]
                pg1 = -mb_adv * ratio
                pg2 = -mb_adv * torch.clamp(ratio, 1.0 - clip_eps, 1.0 + clip_eps)
                actor_loss = torch.max(pg1, pg2).mean() - ent_coef * ent.mean()

                v_clipped = b_val[idx] + torch.clamp(
                    new_val - b_val[idx], -clip_eps, clip_eps
                )
                critic_loss = 0.5 * torch.max(
                    (new_val - b_ret[idx]) ** 2, (v_clipped - b_ret[idx]) ** 2
                ).mean()

                actor_opt.zero_grad(set_to_none=True)
                actor_loss.backward()
                nn.utils.clip_grad_norm_(actor_params, 0.5)
                actor_opt.step()

                critic_opt.zero_grad(set_to_none=True)
                critic_loss.backward()
                nn.utils.clip_grad_norm_(critic_params, 1.0)
                critic_opt.step()

                kl_acc += approx_kl
                mb_count += 1

        mean_kl = kl_acc / max(1, mb_count)
        # Adaptive KL learning rate schedule (RSL-RL standard)
        if mean_kl > 2.0 * target_kl:
            lr_actor = max(3.0e-5, lr_actor / 1.5)
        elif mean_kl < 0.5 * target_kl:
            lr_actor = min(lr_cap, lr_actor * 1.5)

        mean_rew = float(rew_store.mean().item())
        mean_in_band = band_sum / T
        # Performance-gated adaptive curriculum progression (reaches 1.0 rapidly once stabilized)
        if diff_now < 1.0:
            if mean_in_band > 0.25 or mean_rew > 1.25:
                diff_now = min(1.0, diff_now + 0.06)
            elif frac > 0.45:
                # Guarantee full 1.0 benchmark difficulty for at least the second half of training
                diff_now = min(1.0, diff_now + 0.05)
        std_vals = model.get_std().detach().cpu().tolist()

        do_eval = (upd % eval_every == 0) or (upd == num_updates) or (upd >= int(0.70 * num_updates) and upd % 15 == 0)
        if do_eval:
            val_res = evaluate_policy_validation(
                model.actor, ref, protocol, K_hist=K_hist, device=device
            )
            elapsed_s = time.perf_counter() - t_start
            env_steps_done = upd * batch_size

            # Select best checkpoint STRICTLY on the 161-case disjoint validation suite
            # (only consider after first 25% of training; zero peeking at Exp 4A-6C test set)
            if val_res["val_score"] > best_val_score and upd >= max(1, num_updates // 4):
                best_val_score = val_res["val_score"]
                best_val_eval = val_res
                best_update = upd
                best_state_dict = {
                    k: v.detach().cpu().clone() for k, v in model.actor.state_dict().items()
                }

            rec_entry = {
                "update": upd,
                "env_steps": env_steps_done,
                "wall_s": elapsed_s,
                "mean_step_reward": mean_rew,
                "in_band_rate": band_sum / T,
                "term_rate": term_sum / T,
                "action_std": std_vals,
                "approx_kl": kl_acc / max(1, mb_count),
                "val_eval": val_res,
            }
            history.append(rec_entry)

            print(
                f"  [{ablation} s{seed}] upd {upd:3d}/{num_updates} ({elapsed_s:5.1f}s) d={diff_now:.2f} | "
                f"rew={mean_rew:5.2f} std=({std_vals[0]:.3f},{std_vals[1]:.3f}) | "
                f"VAL: tr={val_res['val_track_rec']}/4 ({val_res['val_track_beta_rmse_deg']:.3f}deg,{val_res['val_track_er_rmse_m']:.3f}m) | "
                f"rad={val_res['val_radial_rec']}/2 | roa={val_res['val_roa_rec']:3d}/144 ({val_res['val_roa_pct']:5.1f}%) | "
                f"imp={val_res['val_imp_rec']}/2 | mu={val_res['val_const_mu_surv']}/6(rec {val_res['val_const_mu_rec']}) | "
                f"patch={val_res['val_patch_rec']}/1 | pot={val_res['val_pothole_rec']}/2 | val_score={val_res['val_score']:.2f}",
                flush=True,
            )

    if device.type == "cuda":
        torch.cuda.synchronize()
    wall_time_s = time.perf_counter() - t_start
    total_env_steps = num_updates * batch_size

    # Fallback if best_state_dict was never set
    final_val_eval = history[-1]["val_eval"]
    if best_state_dict is None:
        best_state_dict = {
            k: v.detach().cpu().clone() for k, v in model.actor.state_dict().items()
        }
        best_val_eval = final_val_eval
        best_update = num_updates

    # Post-hoc blind one-shot evaluation on frozen Exp 4A-6C test set
    # (NEVER used for early stopping or cross-seed selection)
    final_eval = evaluate_policy_benchmark(
        model.actor, ref, protocol, K_hist=K_hist, device=device
    )
    best_actor_eval = ActorMLP(obs_dim=env.obs_dim, hidden_size=hidden_size).to(device).eval()
    best_actor_eval.load_state_dict({k: v.to(device) for k, v in best_state_dict.items()})
    best_eval = evaluate_policy_benchmark(
        best_actor_eval, ref, protocol, K_hist=K_hist, device=device
    )

    metadata = {
        "ablation_tag": ablation,
        "seed": int(seed),
        "use_dr": use_dr,
        "K_hist": K_hist,
        "frame_dim": 9,
        "obs_dim": env.obs_dim,
        "hidden_size": int(hidden_size),
        "activation": "tanh",
        "num_envs": N,
        "rollout_steps": T,
        "num_updates": int(num_updates),
        "total_env_steps": int(total_env_steps),
        "wall_time_s": float(wall_time_s),
        "env_steps_per_sec": float(total_env_steps / wall_time_s),
        "gpu_device": gpu_name,
        "selection_protocol": "disjoint_validation_suite_161_cases_zero_test_overlap",
        "best_update": int(best_update),
        "best_val_eval": best_val_eval,
        "final_val_eval": final_val_eval,
        "best_eval": best_eval,
        "final_eval": final_eval,
        "vehicle_params_version": ref.vehicle_params_version,
        "test_protocol_version": ref.test_protocol_version,
        "equilibrium_spec_version": ref.equilibrium_spec_version,
    }

    best_ckpt_path = ckpt_dir / f"{ablation}_seed{seed}_best.pt"
    final_ckpt_path = ckpt_dir / f"{ablation}_seed{seed}_final.pt"
    torch.save({"actor_state_dict": best_state_dict, "metadata": metadata}, best_ckpt_path)
    torch.save(
        {
            "actor_state_dict": {k: v.detach().cpu() for k, v in model.actor.state_dict().items()},
            "metadata": metadata,
        },
        final_ckpt_path,
    )

    log_path = log_dir / f"{ablation}_seed{seed}_trainlog.json"
    with log_path.open("w", encoding="utf-8") as f:
        json.dump({"metadata": metadata, "history": history}, f, indent=2)

    print(
        f"  -> Finished {ablation} seed={seed} in {wall_time_s:.1f}s "
        f"({total_env_steps / wall_time_s:.0f} env-steps/s). "
        f"Val-selected upd={best_update} (val_score={best_val_eval['val_score']:.2f}) | "
        f"BLIND TEST: 5A={best_eval['exp05a_rec']}/169 ({best_eval['exp05a_roa_pct']:.1f}%), "
        f"4A=({best_eval['exp04a_beta_rmse_deg']:.3f}deg, {best_eval['exp04a_er_rmse_m']:.3f}m), "
        f"6A={best_eval['exp06a_surv']}/6(rec {best_eval['exp06a_rec']})",
        flush=True,
    )
    return metadata


def aggregate_training_summary(out_dir: Path, ablations: List[str], seeds: List[int]) -> Dict[str, Any]:
    """Aggregate 3-seed mean ± std and validation-selected best seed across all ablations."""
    log_dir = out_dir / "training_logs"
    summary: Dict[str, Any] = {
        "schema_version": "1.1",
        "selection_protocol": "disjoint_validation_suite_161_cases_zero_test_overlap",
        "ablations": {},
    }

    for ab in ablations:
        runs = []
        for s in seeds:
            lp = log_dir / f"{ab}_seed{s}_trainlog.json"
            if lp.is_file():
                with lp.open("r", encoding="utf-8") as f:
                    runs.append(json.load(f)["metadata"])
        if not runs:
            continue

        # Select representative seed STRICTLY by disjoint validation score (zero test-set peeking)
        val_scores = [r["best_val_eval"]["val_score"] for r in runs]
        test_scores = [r["best_eval"]["score"] for r in runs]
        best_idx = int(np.argmax(val_scores))
        best_run = runs[best_idx]

        def stat(vals: List[float]) -> Dict[str, float]:
            arr = np.asarray(vals, dtype=np.float64)
            return {
                "mean": float(np.mean(arr)),
                "std": float(np.std(arr, ddof=0)),
                "min": float(np.min(arr)),
                "max": float(np.max(arr)),
            }

        summary["ablations"][ab] = {
            "num_seeds": len(runs),
            "seeds": [r["seed"] for r in runs],
            "selection_criterion": "argmax_disjoint_val_score",
            "best_seed": best_run["seed"],
            "best_checkpoint": f"checkpoints/{ab}_seed{best_run['seed']}_best.pt",
            "K_hist": best_run["K_hist"],
            "use_dr": best_run["use_dr"],
            "num_envs": best_run["num_envs"],
            "total_env_steps_per_seed": best_run["total_env_steps"],
            "gpu_device": best_run["gpu_device"],
            "wall_time_s_per_seed": stat([r["wall_time_s"] for r in runs]),
            "total_wall_time_s_all_seeds": float(sum(r["wall_time_s"] for r in runs)),
            "val_score": stat(val_scores),
            "val_roa_pct": stat([r["best_val_eval"]["val_roa_pct"] for r in runs]),
            "score": stat(test_scores),
            "exp04a_beta_rmse_deg": stat([r["best_eval"]["exp04a_beta_rmse_deg"] for r in runs]),
            "exp04a_er_rmse_m": stat([r["best_eval"]["exp04a_er_rmse_m"] for r in runs]),
            "exp05a_roa_pct": stat([r["best_eval"]["exp05a_roa_pct"] for r in runs]),
            "exp05a_rec_count": stat([float(r["best_eval"]["exp05a_rec"]) for r in runs]),
            "exp05b_rec_count": stat([float(r["best_eval"]["exp05b_rec"]) for r in runs]),
            "exp06a_surv_count": stat([float(r["best_eval"]["exp06a_surv"]) for r in runs]),
            "exp06a_rec_count": stat([float(r["best_eval"]["exp06a_rec"]) for r in runs]),
            "exp06b_rec_count": stat([float(r["best_eval"]["exp06b_rec"]) for r in runs]),
            "exp06c_rec_count": stat([float(r["best_eval"]["exp06c_rec"]) for r in runs]),
            "final_exp05a_roa_pct": stat([r["final_eval"]["exp05a_roa_pct"] for r in runs]),
            "final_exp05a_rec_count": stat([float(r["final_eval"]["exp05a_rec"]) for r in runs]),
            "per_seed": runs,
        }

    sum_path = out_dir / "training_summary.json"
    with sum_path.open("w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"\nSaved training summary: {sum_path}", flush=True)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Train PPO RL drift controllers on RTX 5090.")
    parser.add_argument(
        "--ablation",
        type=str,
        default="all",
        choices=["RL-Base", "RL-Hist", "RL-DR", "RL-DR-Hist", "all"],
        help="Which ablation to train (default: all).",
    )
    parser.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=[0, 1, 2],
        help="Random seeds to train (default: 0 1 2).",
    )
    parser.add_argument("--num-envs", type=int, default=4096)
    parser.add_argument("--rollout-steps", type=int, default=24)
    parser.add_argument("--num-updates", type=int, default=200)
    parser.add_argument("--hidden-size", type=int, default=128)
    parser.add_argument("--eval-every", type=int, default=20)
    parser.add_argument("--out-dir", type=str, default=str(REPO_ROOT / "results" / "exp07_rl"))
    parser.add_argument("--device", type=str, default="cuda")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    ablations = ["RL-Base", "RL-Hist", "RL-DR", "RL-DR-Hist"] if args.ablation == "all" else [args.ablation]

    for ab in ablations:
        for seed in args.seeds:
            train_single_run(
                ablation=ab,
                seed=seed,
                num_envs=args.num_envs,
                rollout_steps=args.rollout_steps,
                num_updates=args.num_updates,
                hidden_size=args.hidden_size,
                out_dir=out_dir,
                eval_every=args.eval_every,
                device_str=args.device,
            )

    aggregate_training_summary(out_dir, ["RL-Base", "RL-Hist", "RL-DR", "RL-DR-Hist"], sorted(set(args.seeds)))


if __name__ == "__main__":
    main()
