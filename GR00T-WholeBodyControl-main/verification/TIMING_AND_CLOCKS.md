# Inference Timing and Clock Alignment

This note is the active reference for SONIC and HoloMotion inference timing,
phase time, wall time, and MuJoCo simulation time in the comparison artifacts.

## Clock Definitions

- **Phase time** is the motion clip clock. For 50 Hz references it advances by
  `0.02s` per policy frame, so a `626`-frame clip has phase duration
  `(626 - 1) / 50 = 12.50s`.
- **Wall time** is host elapsed time during playback, measured from the policy
  runner logs.
- **Sim time** is MuJoCo `data.time`, measured from the simulator bridge logs.
- **Sim window** is the subset of simulator samples that correspond to active
  playback. RMSE and clock checks must use this window, not the full process
  lifetime including initialization, root support, idle hold, or shutdown.

For a valid 50 Hz comparison, phase time, wall time, and sim time must agree.
The current strict gate is `phase_wall_sim_aligned_50ms=true`, meaning the
playback duration error is below `50 ms`. If a `12.50s` clip completes in
`9.54s`, the clip is being played at the wrong rate and the run is invalid for
comparison.

## RMSE Timing Rule

RMSE is calculated on measured joints sampled from the simulator at MuJoCo sim
time and compared against the reference at the same phase time. The comparison
must not stretch either side to hide speed errors. A run can have a low
frame-index RMSE while still being invalid if wall/sim duration does not match
phase duration.

## SONIC Timing

SONIC deploy inference is not the bottleneck in the strict runs. The stock
deploy logs record policy timing in `analysis_summary.json` under
`deploy_timing`.

| Artifact | Phase | Sim | Wall | Policy Mean | Obs-to-Motor Mean | Clock Gate |
|---|---:|---:|---:|---:|---:|---|
| `timesync_20260516_sonic_macarena_001__A545_M_neutral2s` | `31.520s` | `31.521s` | `31.520s` | `0.121 ms` | `1.281 ms` | pass |
| `timesync_20260516_sonic_squat_isolated_confirm` | `12.500s` | `12.500s` | `12.500s` | `0.121 ms` | `1.342 ms` | pass |
| `timesync_20260516_sonic_forward_lunge_R_001__A359_M_neutral2s` | `12.000s` | `12.001s` | `12.000s` | `0.122 ms` | `1.321 ms` | pass |

Interpretation: SONIC's neural policy call is about `0.12 ms`, and the
observed obs-to-motor path is about `1.3 ms`. Those numbers are far below the
`20 ms` frame budget for 50 Hz control. When SONIC clock alignment is wrong,
the first suspect should be playback/windowing/bridge cadence, not policy
inference speed.

## HoloMotion CUDA Timing

HoloMotion CUDA-only ONNX Runtime can be fast enough on short/easy clips, but it
can miss 50 Hz on longer or more expensive clips because repeated tail-latency
spikes exceed the `20 ms` frame budget.

| Artifact | Backend | Steps | Effective Rate | Mean | Median | p95 | p99 | Max | Steps >20 ms | Clock Gate |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `holomotion_timesync_20260516_macarena_hold5` | CUDA | `1577` | `46.27 Hz` | `15.59 ms` | `12.99 ms` | `31.12 ms` | `38.12 ms` | `75.72 ms` | `259` | fail |
| `holomotion_timesync_20260516_chicken_c03` | CUDA | `452` | `50.04 Hz` | `12.85 ms` | `12.73 ms` | `15.62 ms` | `16.25 ms` | `71.14 ms` | `1` | pass |

The CUDA-only macarena run has `phase=31.520s`, `sim=34.057s`, and
`wall=34.058s`, so it is about `2.54s` slow over the clip. This is not a
correct 50 Hz playback even though mean inference is below `20 ms`; p95 and p99
latency are over budget, and the loop accumulates delay.

## HoloMotion TensorRT Timing

TensorRT reduces HoloMotion tail latency enough for the long macarena clip to
meet the strict clock gate.

| Artifact | Backend | Steps | Effective Rate | Mean | Median | p95 | p99 | Max | Steps >20 ms | Clock Gate |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `holomotion_timesync_20260516_macarena_trt_hold5` | TensorRT | `1577` | `50.03 Hz` | `13.62 ms` | `13.56 ms` | `14.49 ms` | `15.69 ms` | `32.31 ms` | `1` | pass |

The TensorRT macarena run has `phase=31.520s`, `sim=31.500s`, and
`wall=31.500s`, which is within the `50 ms` tolerance. The important
improvement is not only the mean latency; it is the tail. CUDA-only had `259`
over-budget steps, while TensorRT had `1`.

## Practical Conclusion

- SONIC inference is effectively negligible relative to the 50 Hz budget.
- HoloMotion CUDA-only is not universally invalid, but it is not reliable for
  every clip because tail latency can make wall/sim time slower than phase time.
- HoloMotion TensorRT is the required backend for long clips where CUDA-only
  fails the phase/wall/sim gate.
- Final comparison evidence must report both RMSE and clock alignment. RMSE
  without phase/wall/sim agreement is not sufficient.
