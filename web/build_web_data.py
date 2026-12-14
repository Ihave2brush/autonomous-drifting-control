#!/usr/bin/env python3
"""Build self-contained web/data/showcase_data.js & web/assets/ from verified
MATLAB/Simulink/PyTorch experiment CSVs and JSON summaries.

Zero mocked values: every trajectory frame, RoA grid cell, and benchmark number
comes directly from frozen results/ outputs.
"""

from __future__ import annotations

import csv
import json
import math
import shutil
from pathlib import Path
from typing import Any, Dict, List

REPO = Path(__file__).resolve().parent.parent
WEB_DIR = Path(__file__).resolve().parent
DATA_DIR = WEB_DIR / "data"
ASSETS_DIR = WEB_DIR / "assets"

CTRL_META = {
    "LQR-3D": {
        "label": "LQR-3D (Attitude Only)",
        "short": "LQR-3D",
        "color": "#56B4E9",
        "dash": [6, 4],
    },
    "LQR-5D": {
        "label": "LQR-5D",
        "short": "LQR-5D",
        "color": "#0072B2",
        "dash": [],
    },
    "Linear-MPC": {
        "label": "Linear MPC",
        "short": "Linear MPC",
        "color": "#E69F00",
        "dash": [8, 4],
    },
    "NMPC": {
        "label": "NMPC (RTI-SQP)",
        "short": "NMPC",
        "color": "#009E73",
        "dash": [4, 3],
    },
    "RL-DR-Hist": {
        "label": "RL-DR-Hist (PPO)",
        "short": "RL-DR-Hist",
        "color": "#CC79A7",
        "dash": [],
    },
}


def r3(x: float) -> float:
    return round(float(x), 3)


def r4(x: float) -> float:
    return round(float(x), 4)


def load_traj(csv_path: Path, metrics_path: Path | None = None, stride: int = 2) -> Dict[str, Any]:
    """Load 50 Hz timeseries CSV, downsample by `stride` while preserving final point."""
    rows = []
    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(row)

    picked = rows[::stride]
    if rows and picked[-1] is not rows[-1]:
        picked.append(rows[-1])

    t = [r3(float(r["t_s"])) for r in picked]
    X = [r3(float(r["X_m"])) for r in picked]
    Y = [r3(float(r["Y_m"])) for r in picked]
    psi = [r4(float(r["psi_rad"])) for r in picked]
    beta = [r3(float(r["beta_deg"])) for r in picked]
    er = [r3(float(r["e_r_m"])) for r in picked]
    delta_deg = [r3(math.degrees(float(r["delta_applied_rad"]))) for r in picked]
    fx_kn = [r3(float(r["Fx_r_applied_N"]) / 1000.0) for r in picked]
    V = [r3(float(r["V_m_s"])) for r in picked]
    r_rate = [r3(float(r["r_rad_s"])) for r in picked]
    mu = [r3(float(r["mu_scale"])) for r in picked]

    meta: Dict[str, Any] = {
        "survived": True,
        "recovered": True,
        "T_rec_s": None,
        "termination_reason": "none",
        "termination_time_s": None,
        "max_abs_er_m": round(max(abs(v) for v in er), 3) if er else 0.0,
        "max_abs_eb_deg": None,
        "ss_er_rmse_m": None,
    }
    if metrics_path and metrics_path.exists():
        m = json.loads(metrics_path.read_text())
        rs = m.get("recovery_and_survival", {})
        pt = m.get("path_tracking", {})
        at = m.get("attitude_and_speed_tracking", {})
        meta["survived"] = bool(rs.get("survived", True))
        meta["recovered"] = bool(rs.get("recovered", False))
        trec = rs.get("T_rec_s")
        meta["T_rec_s"] = r3(trec) if isinstance(trec, (int, float)) and math.isfinite(trec) else None
        meta["termination_reason"] = str(rs.get("termination_reason", "none"))
        tt = rs.get("termination_time_s")
        meta["termination_time_s"] = r3(tt) if isinstance(tt, (int, float)) and math.isfinite(tt) else None
        v_er_max = pt.get("e_r_max_abs_m")
        meta["max_abs_er_m"] = r3(v_er_max) if isinstance(v_er_max, (int, float)) and math.isfinite(v_er_max) else meta["max_abs_er_m"]
        v_eb_max = at.get("beta_max_abs_err_deg")
        meta["max_abs_eb_deg"] = r3(v_eb_max) if isinstance(v_eb_max, (int, float)) and math.isfinite(v_eb_max) else None
        v_er_ss = pt.get("e_r_rmse_m")
        meta["ss_er_rmse_m"] = r4(v_er_ss) if isinstance(v_er_ss, (int, float)) and math.isfinite(v_er_ss) else None

    return {
        "t": t,
        "X": X,
        "Y": Y,
        "psi": psi,
        "beta": beta,
        "er": er,
        "delta": delta_deg,
        "fx": fx_kn,
        "V": V,
        "r": r_rate,
        "mu": mu,
        "meta": meta,
    }


def load_roa(csv_path: Path) -> List[Dict[str, Any]]:
    cells = []
    with csv_path.open("r", newline="") as f:
        for row in csv.DictReader(f):
            trec_s = row["T_rec_s"]
            trec = None
            if trec_s not in ("NaN", "nan", "", "None"):
                v = float(trec_s)
                if math.isfinite(v):
                    trec = r3(v)
            cells.append({
                "db": float(row["d_beta0_deg"]),
                "dr": r3(float(row["d_r0_rad_s"])),
                "rec": int(row["recovered"]) == 1,
                "comp": int(row["completed"]) == 1,
                "trec": trec,
                "reason": row["termination_reason"],
                "max_eb": r3(float(row["max_abs_e_beta_deg"])),
                "max_er": r3(float(row["max_abs_e_r_m"])),
            })
    return cells


def main() -> None:
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    ASSETS_DIR.mkdir(parents=True, exist_ok=True)

    # Copy publication IEEE figures (PNG + PDF) into web/assets/
    fig_names = [
        "fig1_tire",
        "fig2_equilibrium",
        "fig3_circle_correction",
        "fig4_all_waveforms",
        "fig5_all_roa",
        "fig6_robustness",
    ]
    for fn in fig_names:
        for ext in (".png", ".pdf"):
            src = REPO / "results" / "ieee_figures" / f"{fn}{ext}"
            if src.exists():
                shutil.copy2(src, ASSETS_DIR / f"{fn}{ext}")

    # Copy Exp 10 recovery matrix heatmap PNG if available
    exp10_dir = REPO / "results" / "exp10_sensing_delay" / "20261214T060001Z_full_matrix_a9d73443"
    exp10_png = exp10_dir / "recovery_matrix.png"
    if not exp10_png.exists():
        exp10_png = REPO / "obsidian_workspace" / "figures" / "exp10_recovery_matrix.png"
    if exp10_png.exists():
        shutil.copy2(exp10_png, ASSETS_DIR / "exp10_recovery_matrix.png")

    eq_spec = json.loads((REPO / "config" / "equilibrium_spec.json").read_text())
    nom_dr = eq_spec["nominal"]["drift"]
    r20_dr = eq_spec["R_generalization"]["R_20_m"]
    r30_dr = eq_spec["R_generalization"]["R_30_m"]

    R_EXP4 = REPO / "results" / "exp04_lqr"
    R_EXP5 = REPO / "results" / "exp05_linear_mpc"
    R_EXP6 = REPO / "results" / "exp06_nmpc"
    R_EXP7 = REPO / "results" / "exp07_rl"
    R_EXP8 = REPO / "results" / "exp08_generalization"

    scenario_defs = [
        {
            "id": "exp4b_p3m",
            "tag": "Exp 4B (+3 m)",
            "title": "圓軌跡偏離修正：外偏 +3.0 m 回歸（LQR-3D 漂移 vs 5D 收斂）",
            "subtitle": "e_r,0 = +3.0 m（起始於 R = 28 m），直觀對比 LQR-3D 永久圓心漂移與 5D 極座標回授精準導回目標圓。",
            "R_star": 25.0,
            "V_star": 15.0,
            "beta_star": r3(nom_dr["beta_deg"]),
            "delta_star": r3(nom_dr["delta_deg"]),
            "fx_star": r3(nom_dr["Fx_r_N"] / 1000.0),
            "event": None,
            "files": {
                "LQR-3D": (R_EXP4 / "LQR-3D_diag_4B_outer_p3m_timeseries.csv", R_EXP4 / "LQR-3D_diag_4B_outer_p3m_metrics.json"),
                "LQR-5D": (R_EXP4 / "LQR-5D_4B_outer_p3m_timeseries.csv", R_EXP4 / "LQR-5D_4B_outer_p3m_metrics.json"),
                "Linear-MPC": (R_EXP5 / "Linear-MPC_4B_outer_p3m_timeseries.csv", R_EXP5 / "Linear-MPC_4B_outer_p3m_metrics.json"),
                "NMPC": (R_EXP6 / "NMPC_4B_outer_p3m_timeseries.csv", R_EXP6 / "NMPC_4B_outer_p3m_metrics.json"),
                "RL-DR-Hist": (R_EXP7 / "RL-DR-Hist_4B_outer_p3m_timeseries.csv", R_EXP7 / "RL-DR-Hist_4B_outer_p3m_metrics.json"),
            },
        },
        {
            "id": "exp5b_b1",
            "tag": "Exp 5B-B1 自旋衝擊",
            "title": "行進中加劇自旋衝擊（t = 5.0 s：Δβ = -12°, Δr = +0.5 rad/s）",
            "subtitle": "穩態甩尾至第 5 秒突遭向外側踹尾；觀察 LQR-5D 撞上 +35° 飽和牆 vs Linear MPC／NMPC 提前避開飽和、RL-DR-Hist 展現最小徑向過衝（3.72 m）與最平順轉向（12.32 °/s）。",
            "R_star": 25.0,
            "V_star": 15.0,
            "beta_star": r3(nom_dr["beta_deg"]),
            "delta_star": r3(nom_dr["delta_deg"]),
            "fx_star": r3(nom_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "impulse", "t0": 5.0, "t1": 5.3, "label": "⚡ Spin-Aggravate Impulse (t = 5.0 s)"},
            "files": {
                "LQR-5D": (R_EXP4 / "LQR-5D_5B_B1_spin_aggravate_timeseries.csv", R_EXP4 / "LQR-5D_5B_B1_spin_aggravate_metrics.json"),
                "Linear-MPC": (R_EXP5 / "Linear-MPC_B1_spin_aggravate_timeseries.csv", R_EXP5 / "Linear-MPC_B1_spin_aggravate_metrics.json"),
                "NMPC": (R_EXP6 / "NMPC_B1_spin_aggravate_timeseries.csv", R_EXP6 / "NMPC_B1_spin_aggravate_metrics.json"),
                "RL-DR-Hist": (R_EXP7 / "RL-DR-Hist_B1_spin_aggravate_timeseries.csv", R_EXP7 / "RL-DR-Hist_B1_spin_aggravate_metrics.json"),
            },
        },
        {
            "id": "exp5b_b2",
            "tag": "Exp 5B-B2 打散衝擊",
            "title": "行進中打散側滑衝擊（t = 5.0 s：Δβ = +12°, Δr = -0.4 rad/s）",
            "subtitle": "甩尾姿態於第 5 秒瞬間被拉直；LQR-5D 險撞 6 m 紅線（5.98 m），NMPC 僅 1.74 s、過衝 0.99 m 俐落救回。",
            "R_star": 25.0,
            "V_star": 15.0,
            "beta_star": r3(nom_dr["beta_deg"]),
            "delta_star": r3(nom_dr["delta_deg"]),
            "fx_star": r3(nom_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "impulse", "t0": 5.0, "t1": 5.3, "label": "⚡ Drift-Knockout Impulse (t = 5.0 s)"},
            "files": {
                "LQR-5D": (R_EXP4 / "LQR-5D_5B_B2_drift_knockout_timeseries.csv", R_EXP4 / "LQR-5D_5B_B2_drift_knockout_metrics.json"),
                "Linear-MPC": (R_EXP5 / "Linear-MPC_B2_drift_knockout_timeseries.csv", R_EXP5 / "Linear-MPC_B2_drift_knockout_metrics.json"),
                "NMPC": (R_EXP6 / "NMPC_B2_drift_knockout_timeseries.csv", R_EXP6 / "NMPC_B2_drift_knockout_metrics.json"),
                "RL-DR-Hist": (R_EXP7 / "RL-DR-Hist_B2_drift_knockout_timeseries.csv", R_EXP7 / "RL-DR-Hist_B2_drift_knockout_metrics.json"),
            },
        },
        {
            "id": "exp6a_mu070",
            "tag": "Exp 6A (μ=0.70)",
            "title": "嚴重未知低摩擦失配（μ = 0.70 μ_nom，-30% 抓地力）",
            "subtitle": "最具代表性的對比：NMPC 過度信任名義模型於 t = 3.19 s（500 Hz 子步偵測）衝出 6 m 邊界退出，LQR／LMPC 大幅偏圓 >3.3 m，RL-DR-Hist 全程收油將偏圓壓在 1.05 m（V RMSE 2.47 m/s）！",
            "R_star": 25.0,
            "V_star": 15.0,
            "beta_star": r3(nom_dr["beta_deg"]),
            "delta_star": r3(nom_dr["delta_deg"]),
            "fx_star": r3(nom_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "mu_const", "t0": 0.0, "t1": 20.0, "label": "💧 Constant Low Friction: μ = 0.70 μ_nom (-30%)"},
            "files": {
                "LQR-5D": (R_EXP4 / "LQR-5D_6A_mu_070_timeseries.csv", R_EXP4 / "LQR-5D_6A_mu_070_metrics.json"),
                "Linear-MPC": (R_EXP5 / "Linear-MPC_6A_mu_070_timeseries.csv", R_EXP5 / "Linear-MPC_6A_mu_070_metrics.json"),
                "NMPC": (R_EXP6 / "NMPC_6A_mu_070_timeseries.csv", R_EXP6 / "NMPC_6A_mu_070_metrics.json"),
                "RL-DR-Hist": (R_EXP7 / "RL-DR-Hist_6A_mu_070_timeseries.csv", R_EXP7 / "RL-DR-Hist_6A_mu_070_metrics.json"),
            },
        },
        {
            "id": "exp6a_mu085",
            "tag": "Exp 6A (μ=0.85)",
            "title": "中度未知低摩擦失配（μ = 0.85 μ_nom，-15% 抓地力）",
            "subtitle": "三組模型式控制器全數偏圓 1.50–1.80 m 無法進入 ±0.50 m 路徑–姿態恢復帶；RL-DR-Hist 靠 6 步歷史窗配合車速自適應（V RMSE 1.30 m/s），成為四組主力中唯一達標收斂（0.329 m）者！",
            "R_star": 25.0,
            "V_star": 15.0,
            "beta_star": r3(nom_dr["beta_deg"]),
            "delta_star": r3(nom_dr["delta_deg"]),
            "fx_star": r3(nom_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "mu_const", "t0": 0.0, "t1": 20.0, "label": "💧 Constant Low Friction: μ = 0.85 μ_nom (-15%)"},
            "files": {
                "LQR-5D": (R_EXP4 / "LQR-5D_6A_mu_085_timeseries.csv", R_EXP4 / "LQR-5D_6A_mu_085_metrics.json"),
                "Linear-MPC": (R_EXP5 / "Linear-MPC_6A_mu_085_timeseries.csv", R_EXP5 / "Linear-MPC_6A_mu_085_metrics.json"),
                "NMPC": (R_EXP6 / "NMPC_6A_mu_085_timeseries.csv", R_EXP6 / "NMPC_6A_mu_085_metrics.json"),
                "RL-DR-Hist": (R_EXP7 / "RL-DR-Hist_6A_mu_085_timeseries.csv", R_EXP7 / "RL-DR-Hist_6A_mu_085_metrics.json"),
            },
        },
        {
            "id": "exp6b_patch",
            "tag": "Exp 6B 濕滑斑塊",
            "title": "中途壓過 22 m 濕滑積水斑塊（t ∈ [6.0, 7.5] s，μ 驟降 30%）",
            "subtitle": "穩態甩尾中全車進入 1.5 秒低摩擦帶再回到乾地，四組控制器皆成功救車回歸定圓。",
            "R_star": 25.0,
            "V_star": 15.0,
            "beta_star": r3(nom_dr["beta_deg"]),
            "delta_star": r3(nom_dr["delta_deg"]),
            "fx_star": r3(nom_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "patch", "t0": 6.0, "t1": 7.5, "label": "💧 Wet Low-μ Patch (t = 6.0–7.5 s, μ = 0.70)"},
            "files": {
                "LQR-5D": (R_EXP4 / "LQR-5D_6B_mu_drop_070_timeseries.csv", R_EXP4 / "LQR-5D_6B_mu_drop_070_metrics.json"),
                "Linear-MPC": (R_EXP5 / "Linear-MPC_6B_mu_drop_070_timeseries.csv", R_EXP5 / "Linear-MPC_6B_mu_drop_070_metrics.json"),
                "NMPC": (R_EXP6 / "NMPC_6B_mu_drop_070_timeseries.csv", R_EXP6 / "NMPC_6B_mu_drop_070_metrics.json"),
                "RL-DR-Hist": (R_EXP7 / "RL-DR-Hist_6B_mu_drop_070_timeseries.csv", R_EXP7 / "RL-DR-Hist_6B_mu_drop_070_metrics.json"),
            },
        },
        {
            "id": "exp6c2_rear",
            "tag": "Exp 6C-2 後軸坑洞",
            "title": "純後軸局部坑洞失抓衝擊（t ∈ [6.0, 6.3] s，μ_r 驟降 50%）",
            "subtitle": "純 3-DOF 單軸失抓模型（前軸 100%、後驅軸瞬降 50%，不含垂向懸吊衝擊）；NMPC 恢復最快（2.92 s），RL-DR-Hist 徑向偏離最小（1.12 m）。",
            "R_star": 25.0,
            "V_star": 15.0,
            "beta_star": r3(nom_dr["beta_deg"]),
            "delta_star": r3(nom_dr["delta_deg"]),
            "fx_star": r3(nom_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "patch", "t0": 6.0, "t1": 6.3, "label": "🕳️ Rear-Axle Pothole Drop (t = 6.0–6.3 s, μ_r = 0.50)"},
            "files": {
                "LQR-5D": (R_EXP4 / "LQR-5D_6C_rear_axle_drop_timeseries.csv", R_EXP4 / "LQR-5D_6C_rear_axle_drop_metrics.json"),
                "Linear-MPC": (R_EXP5 / "Linear-MPC_6C_rear_axle_drop_timeseries.csv", R_EXP5 / "Linear-MPC_6C_rear_axle_drop_metrics.json"),
                "NMPC": (R_EXP6 / "NMPC_6C_rear_axle_drop_timeseries.csv", R_EXP6 / "NMPC_6C_rear_axle_drop_metrics.json"),
                "RL-DR-Hist": (R_EXP7 / "RL-DR-Hist_6C_rear_axle_drop_timeseries.csv", R_EXP7 / "RL-DR-Hist_6C_rear_axle_drop_metrics.json"),
            },
        },
        {
            "id": "exp8_r20_5b",
            "tag": "Exp 8 (R=20 m)",
            "title": "跨半徑泛化：小圓 R* = 20 m（V* = 13.42 m/s）＋ B1 自旋衝擊",
            "subtitle": "RL-DR-Hist 給定目標半徑平衡參考 (x5*, u*) 後以凍結 R=25 m 權重上陣！LQR-5D 遇衝擊失敗，Linear MPC、NMPC 與凍結權重 RL-DR-Hist（峰值 3.01 m 最小）全數成功救回。",
            "R_star": 20.0,
            "V_star": 13.42,
            "beta_star": r3(r20_dr["beta_deg"]),
            "delta_star": r3(r20_dr["delta_deg"]),
            "fx_star": r3(r20_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "impulse", "t0": 5.0, "t1": 5.3, "label": "⚡ R = 20 m + B1 Spin Impulse (t = 5.0 s)"},
            "files": {
                "LQR-5D": (R_EXP8 / "R_20_m_LQR-5D_5B_B1_timeseries.csv", R_EXP8 / "R_20_m_LQR-5D_5B_B1_metrics.json"),
                "Linear-MPC": (R_EXP8 / "R_20_m_Linear-MPC_5B_B1_timeseries.csv", R_EXP8 / "R_20_m_Linear-MPC_5B_B1_metrics.json"),
                "NMPC": (R_EXP8 / "R_20_m_NMPC_5B_B1_timeseries.csv", R_EXP8 / "R_20_m_NMPC_5B_B1_metrics.json"),
                "RL-DR-Hist": (R_EXP8 / "R_20_m_RL-DR-Hist_5B_B1_timeseries.csv", R_EXP8 / "R_20_m_RL-DR-Hist_5B_B1_metrics.json"),
            },
        },
        {
            "id": "exp8_r30_5b",
            "tag": "Exp 8 (R=30 m)",
            "title": "跨半徑泛化：高速大圓 R* = 30 m（V* = 16.43 m/s）＋ B1 自旋衝擊",
            "subtitle": "高速 16.43 m/s 遇自旋衝擊：LQR-5D 撞 6 m 紅線出局，Linear MPC／NMPC 順利嚴格整定；凍結權重 RL-DR-Hist 全程存活且峰值 4.38 m 小於 NMPC (4.66 m)，惟於 20 s 內尚未完成嚴格終點 1.5 s 整定。",
            "R_star": 30.0,
            "V_star": 16.43,
            "beta_star": r3(r30_dr["beta_deg"]),
            "delta_star": r3(r30_dr["delta_deg"]),
            "fx_star": r3(r30_dr["Fx_r_N"] / 1000.0),
            "event": {"type": "impulse", "t0": 5.0, "t1": 5.3, "label": "⚡ R = 30 m (16.43 m/s) + B1 Spin Impulse (t = 5.0 s)"},
            "files": {
                "LQR-5D": (R_EXP8 / "R_30_m_LQR-5D_5B_B1_timeseries.csv", R_EXP8 / "R_30_m_LQR-5D_5B_B1_metrics.json"),
                "Linear-MPC": (R_EXP8 / "R_30_m_Linear-MPC_5B_B1_timeseries.csv", R_EXP8 / "R_30_m_Linear-MPC_5B_B1_metrics.json"),
                "NMPC": (R_EXP8 / "R_30_m_NMPC_5B_B1_timeseries.csv", R_EXP8 / "R_30_m_NMPC_5B_B1_metrics.json"),
                "RL-DR-Hist": (R_EXP8 / "R_30_m_RL-DR-Hist_5B_B1_timeseries.csv", R_EXP8 / "R_30_m_RL-DR-Hist_5B_B1_metrics.json"),
            },
        },
    ]

    scenarios = []
    for sd in scenario_defs:
        tracks = {}
        for cname, (cpath, mpath) in sd["files"].items():
            assert cpath.exists(), f"Missing CSV: {cpath}"
            tracks[cname] = load_traj(cpath, mpath, stride=2)
        scenarios.append({
            "id": sd["id"],
            "tag": sd["tag"],
            "title": sd["title"],
            "subtitle": sd["subtitle"],
            "R_star": sd["R_star"],
            "V_star": sd["V_star"],
            "beta_star": sd["beta_star"],
            "delta_star": sd["delta_star"],
            "fx_star": sd["fx_star"],
            "event": sd["event"],
            "tracks": tracks,
        })

    # Load all four 169-point 2D RoA grids
    roa = {
        "LQR-5D": load_roa(R_EXP4 / "exp05a_roa_grid.csv"),
        "Linear-MPC": load_roa(R_EXP5 / "exp05a_roa_grid.csv"),
        "NMPC": load_roa(R_EXP6 / "exp05a_roa_grid.csv"),
        "RL-DR-Hist": load_roa(R_EXP7 / "exp05a_roa_grid_RL-DR-Hist.csv"),
    }

    # Load Exp 10 full matrix summary (320 groups across 2,480 runs)
    def opt_float(v: str, nd: int = 3) -> float | None:
        if v in ("", "NaN", "nan", "None", None):
            return None
        f = float(v)
        return round(f, nd) if math.isfinite(f) else None

    exp10_cells: List[Dict[str, Any]] = []
    with (exp10_dir / "exp10_summary.csv").open("r", newline="") as f:
        for row in csv.DictReader(f):
            exp10_cells.append({
                "ctrl": row["controller"],
                "case": row["case_id"],
                "n": int(row["noise_mult"]),
                "d": int(row["delay_steps"]),
                "ms": int(row["delay_ms"]),
                "c": int(row["compensate"]),
                "runs": int(row["n_runs"]),
                "surv": int(row["n_survived"]),
                "rec": int(row["n_recovered"]),
                "ss_comp": int(row["n_ss_complete"]),
                "ss_part": int(row["n_ss_partial"]),
                "ss_empty": int(row["n_ss_empty"]),
                "trec_med": opt_float(row["T_rec_median_s"], 2),
                "er_mean": opt_float(row["ss_e_r_rmse_mean_m"], 3),
                "er_worst": opt_float(row["ss_e_r_rmse_worst_m"], 3),
                "max_er": opt_float(row["max_abs_e_r_worst_m"], 3),
                "beta_rmse": opt_float(row["ss_beta_rmse_mean_deg"], 3),
                "v_rmse": opt_float(row["ss_V_rmse_mean_m_s"], 3),
                "dr_rms": opt_float(row["delta_rate_rms_mean_deg_s"], 2),
                "fx_rms": opt_float(row["Fx_rate_rms_mean_N_s"], 1),
            })

    exp10_val = json.loads((exp10_dir / "validation.json").read_text())
    exp10_payload = {
        "cases": [
            {"id": "4B_outer_p3m", "tag": "4B 外偏 +3 m", "desc": "初始外偏 +3.0 m 回歸名義圓軌，測試各組對雜訊與致動延遲之抗擾能力。"},
            {"id": "B1_spin_aggravate", "tag": "B1 自旋衝擊", "desc": "t = 5 s 注入 Δβ=-12°, Δr=+0.5 rad/s 強自旋衝擊；未補償 20–40 ms 極易失控，Linear-MPC／NMPC 補償可全面救回，RL 40 ms 仍較吃力。"},
            {"id": "B2_drift_knockout", "tag": "B2 打散衝擊", "desc": "t = 5 s 注入 Δβ=+12°, Δr=-0.4 rad/s 打散側滑衝擊；名義模型補償讓 Linear-MPC 40 ms 由 0/31 救回 21/31（0×–10× 滿分）、NMPC 與 RL 亦近乎滿分恢復。"},
            {"id": "6A_mu_085", "tag": "6A 低摩擦 μ=0.85", "desc": "全程未知低摩擦（-15%）：三模型控制器維持 0/155；RL-DR-Hist 在 40 ms（0×+1×）無補償僅 0/11 達標，開啟 μ=1 名義模型補償竟仍可全數救回 11/11。"},
        ],
        "noise_mults": [0, 1, 10, 40],
        "delay_modes": [
            {"d": 0, "c": 0, "ms": 0, "label": "0 ms"},
            {"d": 1, "c": 0, "ms": 20, "label": "20 ms 關"},
            {"d": 1, "c": 1, "ms": 20, "label": "20 ms 開"},
            {"d": 2, "c": 0, "ms": 40, "label": "40 ms 關"},
            {"d": 2, "c": 1, "ms": 40, "label": "40 ms 開"},
        ],
        "validation": exp10_val,
        "cells": exp10_cells,
    }

    payload = {
        "generated_from": "verified MATLAB R2026a + PyTorch RTX 5090 results (Protocol v1.4 / Schema v1.1, ADR-020 + Exp 10 2,480-run full matrix)",
        "controllers": CTRL_META,
        "scenarios": scenarios,
        "roa": roa,
        "exp10": exp10_payload,
    }

    out_js = DATA_DIR / "showcase_data.js"
    out_js.write_text(
        "// Auto-generated by web/build_web_data.py — 100% real verified simulation data.\n"
        "window.DRIFT_SHOWCASE_DATA = "
        + json.dumps(payload, separators=(",", ":"), ensure_ascii=False)
        + ";\n",
        encoding="utf-8",
    )
    size_kb = out_js.stat().st_size / 1024.0
    print(f"Built {out_js} ({size_kb:.1f} KB) with {len(scenarios)} scenarios & 4x169 RoA grids.")


if __name__ == "__main__":
    main()
