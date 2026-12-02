#!/usr/bin/env python3
"""Unit tests for PPO truncation bootstrap integrity and 500 Hz substep checks.

Verifies:
  1. When an episode hits max_ep_steps (truncation), info["next_obs_pre_reset"]
     and info["next_priv_pre_reset"] preserve the EXACT pre-reset terminal
     observation rather than being overwritten in-place by _reset_envs().
  2. Works for both K_hist=1 (RL-Base/RL-DR) and K_hist=5 (RL-DR-Hist).
  3. info["next_obs_pre_reset"] does NOT alias env.obs_buf storage.
  4. 500 Hz substep termination catches states that exceed limits inside RK4.
"""

from __future__ import annotations

import sys
from pathlib import Path

import torch

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from python.train_rl_ppo import (  # noqa: E402
    RLDriftVecEnv,
    build_obs_frame_torch,
    load_ref_constants,
    map_action_to_u_cmd,
    wrap_angle,
)


def _check_truncation_for_k(K_hist: int, use_dr: bool) -> None:
    device = torch.device("cpu")
    ref, _, _, _ = load_ref_constants()
    N = 16
    env = RLDriftVecEnv(
        num_envs=N,
        ref=ref,
        use_dr=use_dr,
        K_hist=K_hist,
        max_ep_steps=3,
        device=str(device),
        seed=1234,
    )
    env.set_difficulty(1.0)
    obs, _ = env.reset_all()

    # Force every env to start near equilibrium with distinct radial offsets so
    # all N envs survive 3 steps and truncate simultaneously, while reset states
    # are distinct from the final pre-reset state.
    env.x5[:, 0] = ref.vx_star
    env.x5[:, 1] = ref.vy_star
    env.x5[:, 2] = ref.r_star
    env.x5[:, 3] = torch.linspace(-0.4, 0.4, N, dtype=torch.float64)
    env.x5[:, 4] = 0.0
    env.u_prev[:, 0] = ref.delta_star
    env.u_prev[:, 1] = ref.Fx_r_star
    env.step_count.zero_()
    env.imp_step.fill_(999999)
    o0 = build_obs_frame_torch(env.x5, env.u_prev, ref, out_dtype=torch.float32)
    env.obs_buf = o0.repeat(1, K_hist)

    zero_action = torch.zeros((N, 2), dtype=torch.float32)
    # Advance 2 steps (step_count -> 2, no truncation yet)
    for step_idx in range(2):
        obs, _, _, term, trunc, _ = env.step(zero_action)
        assert not bool(torch.any(term).item()), f"Unexpected termination at step {step_idx}"
        assert not bool(torch.any(trunc).item()), f"Unexpected early truncation at step {step_idx}"

    # Snapshot state and obs buffer right before the 3rd (truncating) step
    x_before = env.x5.clone()
    u_before = env.u_prev.clone()
    mu_before = env.mu_cur.clone()
    obs_buf_before = env.obs_buf.clone()

    # Independently integrate 1 control step (10 x 500 Hz RK4) to compute exact expected pre-reset obs
    u_app = map_action_to_u_cmd(zero_action, u_before, ref)
    x_exp = x_before.clone()
    for _ in range(ref.substeps):
        x_exp = env.plant.rk4_step(x_exp, u_app, dt=ref.dt_sim, mu_scale=mu_before, R_star=ref.R_star, mode="5d")
    x_exp[:, 4] = wrap_angle(x_exp[:, 4])
    o_exp = build_obs_frame_torch(x_exp, u_app, ref, out_dtype=torch.float32)
    if K_hist == 1:
        expected_pre_reset_obs = o_exp
    else:
        expected_pre_reset_obs = torch.cat((o_exp, obs_buf_before[:, :-9]), dim=-1)

    # Step 3: MUST trigger truncation and reset all N envs
    post_reset_obs, _, _, term, trunc, info = env.step(zero_action)
    assert not bool(torch.any(term).item()), "Envs should truncate, not terminate"
    assert bool(torch.all(trunc).item()), "All envs should truncate at max_ep_steps=3"

    pre_obs = info["next_obs_pre_reset"]
    pre_priv = info["next_priv_pre_reset"]

    # 1) Memory independence: pre_obs must NOT share storage with env.obs_buf
    assert pre_obs.data_ptr() != env.obs_buf.data_ptr(), (
        f"K_hist={K_hist}: next_obs_pre_reset aliases env.obs_buf!"
    )

    # 2) Numerical exactness against manually propagated pre-reset observation
    max_err = float(torch.max(torch.abs(pre_obs - expected_pre_reset_obs)).item())
    assert max_err < 1e-6, (
        f"K_hist={K_hist}: next_obs_pre_reset corrupted! max_err={max_err:.3e}"
    )

    # 3) Post-reset obs MUST differ from pre-reset obs (confirming _reset_envs actually ran)
    diff_reset = float(torch.max(torch.abs(pre_obs - post_reset_obs)).item())
    assert diff_reset > 1e-2, (
        f"K_hist={K_hist}: pre-reset and post-reset obs unexpectedly identical ({diff_reset:.3e})"
    )

    # 4) Privileged pre-reset obs must match mu_before - 1.0
    expected_priv = (mu_before - 1.0).to(dtype=torch.float32)
    priv_err = float(torch.max(torch.abs(pre_priv - expected_priv)).item())
    assert priv_err < 1e-6, (
        f"K_hist={K_hist}: next_priv_pre_reset mismatch ({priv_err:.3e})"
    )

    print(
        f"[PASS] K_hist={K_hist} use_dr={use_dr}: "
        f"pre_reset_err={max_err:.2e}, diff_vs_post_reset={diff_reset:.3f}, priv_err={priv_err:.2e}"
    )


def _check_substep_termination() -> None:
    """Verify 500 Hz substep termination flags states exceeding limits."""
    device = torch.device("cpu")
    ref, _, _, _ = load_ref_constants()
    env = RLDriftVecEnv(num_envs=4, ref=ref, use_dr=False, K_hist=1, max_ep_steps=10, device=str(device), seed=7)
    env.reset_all()
    # Set env 0 just at edge of radial bound heading outward so a substep crosses |e_r| > 6.0 m
    env.x5[:, 0] = ref.vx_star
    env.x5[:, 1] = ref.vy_star
    env.x5[:, 2] = ref.r_star
    env.x5[:, 3] = 0.0
    env.x5[:, 4] = 0.0
    env.x5[0, 3] = 5.99
    env.x5[0, 4] = -0.5  # e_r_dot = -V*sin(e_chi) > 0 -> crosses 6.0 m on substep 1
    env.imp_step.fill_(999999)
    _, _, _, term, _, _ = env.step(torch.zeros((4, 2), dtype=torch.float32))
    assert bool(term[0].item()), "Env 0 crossing e_r_max during substep must terminate"
    assert not bool(term[1].item()), "Nominal env 1 must survive"
    print("[PASS] 500 Hz substep termination check verified.")


def main() -> None:
    _check_truncation_for_k(K_hist=1, use_dr=False)
    _check_truncation_for_k(K_hist=6, use_dr=False)
    _check_truncation_for_k(K_hist=1, use_dr=True)
    _check_truncation_for_k(K_hist=6, use_dr=True)
    _check_substep_termination()
    print("ALL PPO TRUNCATION & SUBSTEP TESTS PASSED.")


if __name__ == "__main__":
    main()
