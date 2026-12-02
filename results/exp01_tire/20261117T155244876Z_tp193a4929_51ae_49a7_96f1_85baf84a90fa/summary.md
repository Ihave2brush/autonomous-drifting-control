# Experiment 1 run summary

Run `20261117T155244876Z_tp193a4929_51ae_49a7_96f1_85baf84a90fa`

Status **passed**

Official source `Mid-size passenger car 235/45R18`, MF52, single tire at 4300 N. MATLAB 26.1.0.3346908 (R2026a) Update 5.

Raw official zero-angle Fy -204.540984 N. Configured simplified RMSE 130.288461 N and maximum error 204.915049 N.

Numerical tests passed 14 / 14, failed 0, incomplete 0.

| Metric | Value | Unit | Threshold | Status |
| --- | ---: | --- | ---: | --- |
| official_rmse | 130.288461144 | N | 172 | pass |
| official_max_error | 204.915049447 | N | 258 | pass |
| validation_rmse | 130.291864453 | N | 172 | pass |
| validation_max_error | 204.915049447 | N | 258 | pass |
| slope_relative_error | 0.00244401123923 | 1 | 0.01 | pass |
| official_slope_convergence | 3.19013739178e-11 | 1 | 1e-06 | pass |
| coefficient_reproduction | 0 | 1 | 1e-05 | pass |
| linear_small_angle_error | 0.00342691483615 | 1 | 0.02 | pass |
| dense_rmse_change | 0.00170079028811 | N | 0.5 | pass |
| dense_max_error_change | 0.00083651309393 | N | 0.5 | pass |
| friction_circle_excess | 0 | N^2 | 6.22500312278e-07 | pass |
| pure_envelope_excess | -0.00492183259485 | N | 6.65066218431e-11 | pass |
| pressure_api_discrepancy | 0 | N | 6.65066218431e-11 | pass |
| peak_force | 0 | N | 0.00046799874586 | pass |

## Reproduce

```matlab
addpath('/data/autonomous-drifting/experiments/exp01_tire'); run_exp01
```

See [settings](config.json), [metadata](metadata.json), [metrics](metrics.json), [tests](tests.csv), [numeric arrays](results.mat).

- [Figure 1](figures/exp01a_pure_lateral.png)
- [Figure 2](figures/exp01b_combined_slip.png)
- [Figure 3](figures/exp01c_friction_circle.png)

## Limitations

- Single tire at Fz=4300 N only
- Odd four-coefficient fit omits official offset and asymmetry
- Isotropic force circle assumes longitudinal capacity equals fitted lateral D
- IP documentation uses inconsistent units; MF52 input invariance checked
- No physical measurement or vehicle/controller validation

Termination passed. Prior commit `b1de0a7fb11f3781ed82f1944dd56cf8ab5d4879`; exact run source is preserved in source_snapshot and source_manifest.json.
