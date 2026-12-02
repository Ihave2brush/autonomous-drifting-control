"""Dependency-Free PyTorch-to-MATLAB/JSON Policy Exporter (Exp 7 / Tier 3).

Exports trained PPO ActorMLP checkpoints for RL-Base, RL-DR, and RL-DR-Hist
to pure numeric Level-5 `.mat` files AND human-readable `.json` files under
`results/exp07_rl/policies/` with ZERO external SciPy/Deep Learning Toolbox
dependency.

Each exported file contains:
  - MLP weights & biases in IEEE-754 float64: W1, b1, W2, b2, W3, b3
  - Exact frozen normalization & equilibrium references:
      K_hist, frame_dim, obs_dim, x5_star, u_star, beta_star, V_star, R_star,
      obs_scale, action_scale, u_min, u_max, Ts_ctrl
  - Training metadata (ablation_tag, seed, num_envs, total_env_steps,
      wall_time_s, gpu_device, num_seeds, frozen config versions)
  - 50 sequential PyTorch reference test vectors `(x5, u_prev, reset) -> u_cmd`
      evaluated in both float64 (bit-exact parity) and float32 for strict
      MATLAB verification (`tests/test_rl_policy.m`).
"""

from __future__ import annotations

import argparse
import json
import math
import struct
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

import numpy as np
import torch

from python.drift_env_torch import REPO_ROOT
from python.train_rl_ppo import (
    ActorMLP,
    DriftRefConstants,
    build_obs_frame_torch,
    load_ref_constants,
    map_action_to_u_cmd,
)

# MATLAB Level 5 MAT-file constants
_MI_INT8 = 1
_MI_UINT16 = 4
_MI_INT32 = 5
_MI_UINT32 = 6
_MI_DOUBLE = 9
_MI_MATRIX = 14

_MX_CHAR_CLASS = 4
_MX_DOUBLE_CLASS = 6


def _pad8(data: bytes) -> bytes:
    rem = len(data) % 8
    return data if rem == 0 else data + b"\x00" * (8 - rem)


def _mat_element(data_type: int, payload: bytes) -> bytes:
    return struct.pack("<II", data_type, len(payload)) + _pad8(payload)


def _encode_mat_double(name: str, value: Union[float, int, np.ndarray]) -> bytes:
    arr = np.asarray(value, dtype=np.float64)
    if arr.ndim == 0:
        arr = arr.reshape(1, 1)
    elif arr.ndim == 1:
        arr = arr.reshape(-1, 1)
    elif arr.ndim != 2:
        raise ValueError(f"MAT-v5 exporter expects 0D/1D/2D arrays, got shape {arr.shape} for '{name}'.")

    m, n = arr.shape
    flags = _mat_element(_MI_UINT32, struct.pack("<II", _MX_DOUBLE_CLASS, 0))
    dims = _mat_element(_MI_INT32, struct.pack("<ii", m, n))
    name_el = _mat_element(_MI_INT8, name.encode("ascii"))
    real_el = _mat_element(_MI_DOUBLE, arr.astype("<f8").tobytes(order="F"))
    return _mat_element(_MI_MATRIX, flags + dims + name_el + real_el)


def _encode_mat_char(name: str, text: str) -> bytes:
    raw = text.encode("ascii", errors="replace")
    flags = _mat_element(_MI_UINT32, struct.pack("<II", _MX_CHAR_CLASS, 0))
    dims = _mat_element(_MI_INT32, struct.pack("<ii", 1, len(raw)))
    name_el = _mat_element(_MI_INT8, name.encode("ascii"))
    chars_u16 = np.frombuffer(raw, dtype=np.uint8).astype("<u2").tobytes()
    data_el = _mat_element(_MI_UINT16, chars_u16)
    return _mat_element(_MI_MATRIX, flags + dims + name_el + data_el)


def write_mat_v5(path: Path, variables: Dict[str, Any]) -> None:
    """Write flat numeric arrays and ASCII strings to a standard Level-5 .mat file."""
    header_text = (
        "MATLAB 5.0 MAT-file, Platform: posix, Created by export_rl_policy.py"
    ).encode("ascii")
    header = header_text.ljust(116, b" ")[:116] + b"\x00" * 8 + struct.pack("<H", 0x0100) + b"IM"
    assert len(header) == 128

    chunks: List[bytes] = [header]
    for name, val in variables.items():
        if isinstance(val, str):
            chunks.append(_encode_mat_char(name, val))
        elif isinstance(val, (bool, int, float, np.number, np.ndarray, list, tuple)):
            chunks.append(_encode_mat_double(name, val))
        else:
            raise TypeError(f"Unsupported MAT variable type for '{name}': {type(val)}")

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        for c in chunks:
            f.write(c)


@torch.no_grad()
def generate_reference_vectors(
    actor_f64: ActorMLP,
    actor_f32: ActorMLP,
    ref: DriftRefConstants,
    K_hist: int,
    num_samples: int = 50,
    seed: int = 2026,
) -> Dict[str, np.ndarray]:
    """Generate 50 sequential (x5, u_prev, reset) -> u_cmd reference test vectors."""
    rng = np.random.default_rng(seed)

    ref_x5 = np.zeros((num_samples, 5), dtype=np.float64)
    ref_u_prev = np.zeros((num_samples, 2), dtype=np.float64)
    ref_reset = np.zeros((num_samples, 1), dtype=np.float64)

    obs_dim = 9 * K_hist
    ref_obs_flat = np.zeros((num_samples, obs_dim), dtype=np.float64)
    ref_action_f64 = np.zeros((num_samples, 2), dtype=np.float64)
    ref_u_cmd_f64 = np.zeros((num_samples, 2), dtype=np.float64)
    ref_u_cmd_f32 = np.zeros((num_samples, 2), dtype=np.float64)

    buf_f64: Optional[torch.Tensor] = None
    buf_f32: Optional[torch.Tensor] = None

    for i in range(num_samples):
        do_reset = (i == 0) or (i == num_samples // 2)
        ref_reset[i, 0] = 1.0 if do_reset else 0.0

        if i == 0:
            # Exact equilibrium test case
            x5_i = np.array([ref.vx_star, ref.vy_star, ref.r_star, 0.0, 0.0], dtype=np.float64)
            u_prev_i = np.array([ref.delta_star, ref.Fx_r_star], dtype=np.float64)
        else:
            # Diverse states spanning Exp 4A, 4B, 5A, near actuator bounds
            dbeta = math.radians(float(rng.uniform(-30.0, 30.0)))
            V = float(rng.uniform(10.0, 17.5))
            beta = ref.beta_star + dbeta
            r = ref.r_star + float(rng.uniform(-1.2, 1.2))
            e_r = float(rng.uniform(-4.5, 4.5))
            e_chi = float(rng.uniform(-0.8, 0.8))
            x5_i = np.array([V * math.cos(beta), V * math.sin(beta), r, e_r, e_chi], dtype=np.float64)
            u_prev_i = np.array(
                [
                    float(rng.uniform(ref.delta_min, ref.delta_max)),
                    float(rng.uniform(ref.Fx_r_min, ref.Fx_r_max)),
                ],
                dtype=np.float64,
            )

        ref_x5[i] = x5_i
        ref_u_prev[i] = u_prev_i

        # Float64 exact PyTorch path
        x5_t64 = torch.tensor(x5_i, dtype=torch.float64)
        up_t64 = torch.tensor(u_prev_i, dtype=torch.float64)
        o_t64 = build_obs_frame_torch(x5_t64, up_t64, ref, out_dtype=torch.float64)
        if do_reset or buf_f64 is None:
            buf_f64 = o_t64.repeat(K_hist)
        else:
            if K_hist == 1:
                buf_f64 = o_t64
            else:
                buf_f64 = torch.cat((o_t64, buf_f64[:-9]), dim=0)

        a_t64 = actor_f64(buf_f64)
        u_cmd_t64 = map_action_to_u_cmd(a_t64, up_t64, ref)

        # Float32 PyTorch path (matching GPU rollout dtype)
        o_t32 = build_obs_frame_torch(x5_t64, up_t64, ref, out_dtype=torch.float32)
        if do_reset or buf_f32 is None:
            buf_f32 = o_t32.repeat(K_hist)
        else:
            if K_hist == 1:
                buf_f32 = o_t32
            else:
                buf_f32 = torch.cat((o_t32, buf_f32[:-9]), dim=0)
        a_t32 = actor_f32(buf_f32)
        u_cmd_t32 = map_action_to_u_cmd(a_t32, up_t64, ref)

        ref_obs_flat[i] = buf_f64.numpy()
        ref_action_f64[i] = a_t64.numpy()
        ref_u_cmd_f64[i] = u_cmd_t64.numpy()
        ref_u_cmd_f32[i] = u_cmd_t32.numpy()

    return {
        "ref_x5": ref_x5,
        "ref_u_prev": ref_u_prev,
        "ref_reset": ref_reset,
        "ref_obs_flat": ref_obs_flat,
        "ref_action_f64": ref_action_f64,
        "ref_u_cmd_f64": ref_u_cmd_f64,
        "ref_u_cmd_f32": ref_u_cmd_f32,
    }


def export_checkpoint(
    ckpt_path: Path,
    out_dir: Path,
    num_seeds_total: int = 3,
    ablation_summary: Optional[Dict[str, Any]] = None,
) -> Tuple[Path, Path]:
    """Export one trained checkpoint to pure numeric .mat and .json policy files."""
    ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    meta = ckpt["metadata"]
    state_dict = ckpt["actor_state_dict"]

    ablation = str(meta["ablation_tag"])
    K_hist = int(meta["K_hist"])
    obs_dim = int(meta["obs_dim"])
    hidden_size = int(meta["hidden_size"])

    ref, _, _, _ = load_ref_constants()

    # Load weights into float32 and float64 ActorMLP copies for exact reference vectors
    actor_f32 = ActorMLP(obs_dim=obs_dim, hidden_size=hidden_size).eval()
    actor_f32.load_state_dict(state_dict)

    actor_f64 = ActorMLP(obs_dim=obs_dim, hidden_size=hidden_size).double().eval()
    actor_f64.load_state_dict({k: v.double() for k, v in state_dict.items()})

    W1 = actor_f64.fc1.weight.detach().numpy().astype(np.float64)
    b1 = actor_f64.fc1.bias.detach().numpy().astype(np.float64).reshape(-1, 1)
    W2 = actor_f64.fc2.weight.detach().numpy().astype(np.float64)
    b2 = actor_f64.fc2.bias.detach().numpy().astype(np.float64).reshape(-1, 1)
    W3 = actor_f64.fc3.weight.detach().numpy().astype(np.float64)
    b3 = actor_f64.fc3.bias.detach().numpy().astype(np.float64).reshape(-1, 1)

    refs = generate_reference_vectors(actor_f64, actor_f32, ref, K_hist=K_hist, num_samples=50)

    x5_star = np.array([[ref.vx_star], [ref.vy_star], [ref.r_star], [0.0], [0.0]], dtype=np.float64)
    u_star = np.array([[ref.delta_star], [ref.Fx_r_star]], dtype=np.float64)
    obs_scale = np.array(ref.obs_scale, dtype=np.float64).reshape(-1, 1)
    action_scale = np.array([[ref.max_d_delta], [ref.max_d_Fx]], dtype=np.float64)
    u_min = np.array([[ref.delta_min], [ref.Fx_r_min]], dtype=np.float64)
    u_max = np.array([[ref.delta_max], [ref.Fx_r_max]], dtype=np.float64)

    # Pure numeric & string variables for Level-5 .mat file
    mat_vars: Dict[str, Any] = {
        "W1": W1,
        "b1": b1,
        "W2": W2,
        "b2": b2,
        "W3": W3,
        "b3": b3,
        "K_hist": float(K_hist),
        "frame_dim": 9.0,
        "obs_dim": float(obs_dim),
        "hidden_size": float(hidden_size),
        "x5_star": x5_star,
        "u_star": u_star,
        "beta_star": float(ref.beta_star),
        "V_star": float(ref.V_star),
        "R_star": float(ref.R_star),
        "Ts_ctrl": float(ref.Ts_ctrl),
        "obs_scale": obs_scale,
        "action_scale": action_scale,
        "u_min": u_min,
        "u_max": u_max,
        "ablation_tag": ablation,
        "activation": "tanh",
        "solver_backend": "pytorch_exported",
        "seed": float(meta["seed"]),
        "num_envs": float(meta["num_envs"]),
        "total_env_steps": float(meta["total_env_steps"]),
        "wall_time_s": float(meta["wall_time_s"]),
        "num_seeds": float(num_seeds_total),
        "gpu_device": str(meta["gpu_device"]),
        "vehicle_params_version": str(ref.vehicle_params_version),
        "test_protocol_version": str(ref.test_protocol_version),
        "equilibrium_spec_version": str(ref.equilibrium_spec_version),
        "ref_x5": refs["ref_x5"],
        "ref_u_prev": refs["ref_u_prev"],
        "ref_reset": refs["ref_reset"],
        "ref_obs_flat": refs["ref_obs_flat"],
        "ref_action_f64": refs["ref_action_f64"],
        "ref_u_cmd_f64": refs["ref_u_cmd_f64"],
        "ref_u_cmd_f32": refs["ref_u_cmd_f32"],
    }

    policies_dir = out_dir / "policies"
    policies_dir.mkdir(parents=True, exist_ok=True)
    mat_path = policies_dir / f"{ablation}_policy.mat"
    json_path = policies_dir / f"{ablation}_policy.json"

    write_mat_v5(mat_path, mat_vars)

    json_payload: Dict[str, Any] = {
        "schema_version": "1.0",
        "ablation_tag": ablation,
        "solver_backend": "pytorch_exported",
        "activation": "tanh",
        "K_hist": K_hist,
        "frame_dim": 9,
        "obs_dim": obs_dim,
        "hidden_size": hidden_size,
        "Ts_ctrl": ref.Ts_ctrl,
        "x5_star": x5_star.ravel().tolist(),
        "u_star": u_star.ravel().tolist(),
        "beta_star": ref.beta_star,
        "V_star": ref.V_star,
        "R_star": ref.R_star,
        "obs_scale": obs_scale.ravel().tolist(),
        "action_scale": action_scale.ravel().tolist(),
        "u_min": u_min.ravel().tolist(),
        "u_max": u_max.ravel().tolist(),
        "weights": {
            "W1": W1.tolist(),
            "b1": b1.ravel().tolist(),
            "W2": W2.tolist(),
            "b2": b2.ravel().tolist(),
            "W3": W3.tolist(),
            "b3": b3.ravel().tolist(),
        },
        "training_metadata": {
            "seed": int(meta["seed"]),
            "num_seeds": int(num_seeds_total),
            "num_envs": int(meta["num_envs"]),
            "total_env_steps": int(meta["total_env_steps"]),
            "wall_time_s": float(meta["wall_time_s"]),
            "gpu_device": str(meta["gpu_device"]),
            "selection_protocol": str(meta.get("selection_protocol", "disjoint_validation_suite_161_cases_zero_test_overlap")),
            "best_update": int(meta["best_update"]),
            "best_val_eval": meta.get("best_val_eval"),
            "best_eval": meta["best_eval"],
            "vehicle_params_version": ref.vehicle_params_version,
            "test_protocol_version": ref.test_protocol_version,
            "equilibrium_spec_version": ref.equilibrium_spec_version,
            "source_checkpoint": str(ckpt_path.relative_to(REPO_ROOT)),
        },
        "reference_vectors": {
            "num_samples": int(refs["ref_x5"].shape[0]),
            "ref_x5": refs["ref_x5"].tolist(),
            "ref_u_prev": refs["ref_u_prev"].tolist(),
            "ref_reset": refs["ref_reset"].ravel().tolist(),
            "ref_obs_flat": refs["ref_obs_flat"].tolist(),
            "ref_action_f64": refs["ref_action_f64"].tolist(),
            "ref_u_cmd_f64": refs["ref_u_cmd_f64"].tolist(),
            "ref_u_cmd_f32": refs["ref_u_cmd_f32"].tolist(),
        },
    }
    if ablation_summary is not None:
        json_payload["ablation_3seed_summary"] = {
            k: v for k, v in ablation_summary.items() if k != "per_seed"
        }

    with json_path.open("w", encoding="utf-8") as f:
        json.dump(json_payload, f, indent=2)

    max_f32_f64_delta = float(np.max(np.abs(refs["ref_u_cmd_f64"][:, 0] - refs["ref_u_cmd_f32"][:, 0])))
    max_f32_f64_fx = float(np.max(np.abs(refs["ref_u_cmd_f64"][:, 1] - refs["ref_u_cmd_f32"][:, 1])))
    print(
        f"Exported {ablation} (seed={meta['seed']}, K={K_hist}, obs_dim={obs_dim}) -> "
        f"{mat_path.name} & {json_path.name} | max|f64-f32|: delta={max_f32_f64_delta:.3e} rad, Fx_r={max_f32_f64_fx:.3e} N",
        flush=True,
    )
    return mat_path, json_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Export trained RL policies to .mat and .json.")
    parser.add_argument("--out-dir", type=str, default=str(REPO_ROOT / "results" / "exp07_rl"))
    parser.add_argument(
        "--ablation",
        type=str,
        default="all",
        choices=["RL-Base", "RL-Hist", "RL-DR", "RL-DR-Hist", "all"],
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    sum_path = out_dir / "training_summary.json"
    if not sum_path.is_file():
        raise FileNotFoundError(f"Training summary not found: {sum_path}")

    with sum_path.open("r", encoding="utf-8") as f:
        summary = json.load(f)

    ablations = ["RL-Base", "RL-Hist", "RL-DR", "RL-DR-Hist"] if args.ablation == "all" else [args.ablation]
    for ab in ablations:
        if ab not in summary["ablations"]:
            raise KeyError(f"Ablation '{ab}' not found in {sum_path}")
        ab_sum = summary["ablations"][ab]
        ckpt_path = out_dir / ab_sum["best_checkpoint"]
        export_checkpoint(
            ckpt_path=ckpt_path,
            out_dir=out_dir,
            num_seeds_total=int(ab_sum["num_seeds"]),
            ablation_summary=ab_sum,
        )


if __name__ == "__main__":
    main()
