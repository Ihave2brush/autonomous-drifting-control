# Autonomous Drifting Control

[Interactive demo](https://ihave2brush.github.io/autonomous-drifting-control/) · [Final project report · PDF, 13 pages](docs/Autonomous_Drifting_Final_Report.pdf) · [繁體中文](README.zh-TW.md)

Can a rear-wheel-drive car hold a steady drift after a sudden disturbance or a loss of grip? At the nominal operating point (25 m radius, 15 m/s), the drift equilibrium is an **unstable saddle point**. Even with constant steering and drive force, small deviations in some directions grow.

This simulation benchmark compares four controllers on the same nonlinear single-track vehicle model, with identical actuator limits, 50 Hz control and 500 Hz RK4 integration. **NMPC recovered from the widest range of initial states. PPO handled more friction levels and required less online computation than either MPC controller.**

## Benchmark highlights

| Test | LQR-5D | Linear MPC | NMPC (adaptive RTI-SQP) | PPO (RL-DR-Hist) |
| :--- | ---: | ---: | ---: | ---: |
| 5A · Initial states recovered | 27/169 (16.0%) | 59/169 (34.9%) | **146/169 (86.4%)** | 127/169 (75.1%) |
| 5B · Recovery time after straightening impulse B2 | 8.30 s | 5.42 s | **1.74 s** | 12.08 s |
| 6A · Friction levels recovered | 3/6 | 3/6 | 2/6 | **5/6** |
| 8 · Cases recovered at 20 m and 30 m | 16/20 | **20/20** | **20/20** | 18/20 |
| Mean desktop time per control step, 17 matched cases | **1.6 µs** | 87.2 µs | 2,300 µs | 7.0 µs |

**Recovery** requires completing 20 s and staying within radial, course, sideslip and yaw-rate error limits throughout the final 1.5 s. Speed is scored separately. The 13 × 13 sideslip/yaw-rate grid samples finite-time recovery. Each radius in Exp 8 has its own reference equilibrium. PPO finished all 20 runs there.

![Four controllers responding to an impulse](media/impulse-en.gif)

At 5 s an impulse straightens the car. NMPC returns to the drift first. In the demo, click any of the six charts to inspect all four vehicles at the same instant.

<details>
<summary>Watch two more scenarios</summary>

**Starting 3 m outside the target circle**

![Initial radial offset](media/offset-en.gif)

**15% less grip than expected**

![Reduced grip](media/grip-en.gif)

</details>

## What changes the outcome?

- **Grip.** With 15% less grip, all four finished. Only PPO recovered, at a lower speed. Its training randomized friction and its policy used six observation frames. NMPC kept the nominal friction coefficient fixed and overestimated available grip. The table uses the selected PPO policy. Across three training seeds it averaged 4.3/6 friction levels.
- **Observation history (Exp 7).** With friction randomization, switching from one to six frames raised mean grid recovery from **0.6 ± 0.8% to 75.7 ± 1.7%**. With fixed friction during training the corresponding scores were 47.3 ± 33.5% and 75.3 ± 1.7% (mean ± SD, three seeds).
- **Actuation delay (Exp 10).** Of 2,480 runs, the zero and nominal sensing-noise subset pooled across controllers yielded **80.7%** recovery without delay (142/176), **18.2%** with 40 ms delay (32/176) and **68.2%** with the same delay and a shared forward predictor (120/176). With compensation 173/176 survived. Across all noise levels, recovery was 53.4%, 7.7% and 45.8%, respectively.
- **Compute.** NMPC solves a constrained nonlinear control problem online. PPO runs one small neural network forward pass per step. Desktop timings exclude training and do not establish real-time performance on a vehicle. All results are simulated.

## Solver and implementation checks

Exp 9 measured mean step times separately from the 17-case comparison above.

| Comparison | Custom | MATLAB baseline | Speedup |
| :--- | ---: | ---: | ---: |
| Linear MPC · custom QP vs `quadprog` | 0.0405 ms | 5.668 ms | 140× |
| NMPC · inner QP solver swap vs `quadprog` | 1.611 ms | 7.171 ms | 4.45× |
| Full NMPC vs `nlmpc` · two cases | 1.687 ms | 267.902 ms | 159× |

Linear MPC agreed on all 169 recovery labels. The NMPC solver swap changed the radial trace by at most 8.19 mm. The full controllers differed in implementation and `nlmpc` failed case 4A, so the 159× ratio compares different closed-loop behavior.

Appendix C reports maximum absolute state differences of about 5 × 10⁻¹¹ for MATLAB vs PyTorch (float64, four Exp 2 trajectories) and 2.49 × 10⁻¹³ for MATLAB vs Simulink (5 s, identical open-loop inputs).

## Quick start

Run the plant experiment and tests from a fresh clone. The MATLAB suite was checked with R2026a and uses Simulink and Symbolic Math Toolbox. The Python test needs NumPy and PyTorch. See [test notes](tests/README.md) and the [experiment plan](docs/research_plan.md) for scope and dependencies.

```bash
git clone https://github.com/Ihave2brush/autonomous-drifting-control.git
cd autonomous-drifting-control
matlab -batch "addpath(genpath(pwd)); run_exp02(); out=runtests('tests'); assertSuccess(out)"
python3 tests/test_ppo_truncation_bootstrap.py
```

## Experiments

| Experiment | Question |
| --- | --- |
| [exp01_tire](experiments/exp01_tire/) | How does tire force saturate? |
| [exp02_plant](experiments/exp02_plant/) | How does the vehicle respond to open-loop inputs? |
| [exp03_equilibrium](experiments/exp03_equilibrium/) | Where is the drift equilibrium and is it stable? |
| [exp04_lqr](experiments/exp04_lqr/) | How well does local LQR feedback work? |
| [exp05_linear_mpc](experiments/exp05_linear_mpc/) | How much does constrained linear prediction help? |
| [exp06_nmpc](experiments/exp06_nmpc/) | When does nonlinear prediction improve recovery? |
| [exp07_rl](experiments/exp07_rl/) | How do randomized friction and history affect PPO? |
| [exp08_generalization](experiments/exp08_generalization/) | Can the controllers handle different radii? |
| [exp09_toolbox_audit](experiments/exp09_toolbox_audit/) | How do custom solvers compare with MATLAB solvers? |
| [exp10_sensing_delay](experiments/exp10_sensing_delay/) | How much recovery does delay compensation restore under noise? |

Course project by Chen-Shuo Hsu and Jun-Yu Yang, Department of Mechanical Engineering, National Taiwan University.
