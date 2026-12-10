# Simulation validation — 10 December 2026

The experiments below use ROS 2 Jazzy and Gazebo Harmonic on a Linux host with Docker. All numerical results are reported by the recorded logs and analysis scripts; the raw MCAP bags are retained separately in the experimenter's recordings directory. Derived CSVs and JSON, when included, are not a substitute for the original bags. The tests do not establish physical safety or statistical generalization.

## Evidence index

| Directory | Analysis / procedure | Scope |
|---|---|---|
| `campus_v2/analysis/` | `scripts/analyze_campus_bag.py` | Mock mission navigation, odometry and last in-mission AMCL estimate |
| `pedestrian_ground_truth/` | `scripts/check_actor_ground_truth.py` | Named actor and robot world poses, sample continuity and movement |
| `pedestrian_prediction/prediction_offline_v1/` and `prediction_live_20261210_205707/` | `scripts/pedestrian_prediction_experiment.py` | Forecast position error against observed simulator poses |
| `pedestrian_interaction/` | `scripts/analyze_pedestrian_interaction.py` | Synchronized actor–robot proximity and offline risk classification |
| `emergency_stop/` | `scripts/analyze_estop_bag.py` | E-stop command suppression and sampled settled motion; manual cancellation |
| `watchdog/` | `scripts/test_watchdog_runtime.py` | Three isolated ROS trials with synthetic sensors |
| `automatic_estop/` | Runtime event logs | Automatic Nav2 goal cancellation; precise request-to-actuator timing not established |
| `predictive_benchmark/shadow/` and `active/` | `scripts/pedestrian_benchmark.py`, `scripts/analyze_pedestrian_interaction.py` | One comparable starting-phase trial per mode |
| `static_obstacle/` | `scripts/analyze_static_obstacle.py`, `unexpected_crate.sdf` | Unmapped crate with physical collision geometry, nominal clearance |
| `watchdog_sim_motion/` | `scripts/test_watchdog_sim_motion.py` | Actual simulated motion followed by loss of raw commands |
| `lidar_tracking/` | `scripts/lidar_pedestrian_tracking.py` | Offline stationary robot foreground tracking |

Some runtime logs may be withheld or redacted before public release; check individual directories for the published evidence. Missing files must not be interpreted as successful tests.

## Methodological notes

- Navigation starts near the origin and uses a seeded charging approach goal at (5.2, 5.2) m. Mission duration is measured between recorded mission start/end events, unless explicitly described as a log interval. No physical docking is tested. The campus map is generated from static colliders; the unexpected crate is intentionally absent from that map.
- The animated `campus_pedestrian` follows a scripted 11 s loop between x = -0.5 and 3.1 m at y = 2.2 m. The actor is not a physical collision body. Actor-root to robot-model-origin separation is not body-surface clearance. The 0.8 m threshold is experimental only. The mesh is an external Fuel asset and must be obtained separately: https://fuel.gazebosim.org/1.0/Mingfei/models/actor . Check asset terms before redistribution. The tested mesh SHA256 was `49af0df3a319d1cb8ca2cebf02dbd00f625e5d5bec820bc5e109925b18b65c6e`.
- Forecasting uses past poses with a 0.5 s velocity window; forecasts at 0.5 s intervals through 3 s are compared on common complete horizons with a stationary baseline. Short-term prediction improved, but 3 s FDE was worse in the live test. Overlapping forecast origins are correlated.
- In the matched-phase shadow/active pair, both missions succeeded. Active control reduced 153 moving-command samples (141 proximity-related, 12 invalid/stale). Minimum sampled separation fell from 0.1753 to 0.1373 m and mission duration increased from 40.66 to 49.07 s. Slowing alone does not guarantee avoidance of an approaching actor. The recovered shadow MCAP lacked an index according to the reader warning; it was analyzed after reindexing. No repeated-trial benefit is claimed.
- Static obstacle test: crate center (1.7, 2.2) m, size 0.6 m cubed, robot radius proxy 0.30 m. The nominal clearance is signed point-to-rectangle distance minus radius. 331 world-pose samples, 0.1 s maximum source-stamp gap, 0.2319 m minimum nominal clearance and zero sampled overlap/touch. This is not a contact sensor test, and the LiDAR minimum cannot be attributed to the crate alone.
- Emergency-stop hold test: the first true request was not recorded at onset due to discovery. 39.15 ms is an approximate log-to-zero receipt offset, not request-to-stop latency. Hold scoring excludes first 0.25 s; settled motion excludes first 1 s. The separate automatic cancellation trial had an E-stop log to terminal action result log interval of 48.71 ms; controller stopping log followed later. Automatic rejection of new requests during E-stop and cancellation races have not been independently demonstrated here.
- Simulated watchdog uses a 0.5 s simulation clock timeout. The measured 0.513 s uses latest locally received clock values, and 0.633 s uses wall time. This is not exact input-to-actuator delay. The test stopped upstream publication, observed zero output and settled pose, and applied precautionary E-stop only after scoring. Paused-clock behavior is unvalidated.
- LiDAR tracking uses an empty stationary background (90 calibration, 39 holdout scans) and a separate actor run (424 scans). Ground truth only checks stationarity and scores the LiDAR estimate in the sensor frame. 409 scans match truth within 0.12 s, 406 have estimates all within 0.5 m, and 15 are unmatched. Mean centroid error 0.1765 m; RMSE 0.1980 m. All are sample-level results from one scripted actor, not semantic human detection or multi-target/moving-base performance.

## Reproduction

Use the root README for setup. Each script documents its CLI via `--help`. Record bags under the persistent recording Compose override, wait for subscription discovery before starting an experiment, terminate the recorder with SIGINT and verify `ros2 bag info` before analysis. Keep failed trials and original bags. Use new output directory names for reanalysis. For the comparison reset to origin and respawn the actor before each mode; `pedestrian_benchmark.py start --mode shadow` (or `active`) synchronizes mission dispatch to a positive-x crossing near x=0. Governor modes use simulator ground truth and are off by default. The stationary LiDAR experiment must record the empty scene first and then the actor scene in the same simulation session with no robot movement.

Generate figures from the derived data (not from manually entered metrics):

```bash
python3 scripts/plot_validation.py --root docs/validation
```

Requires matplotlib. The plotting script does not read MCAP directly, and does not perform new ROS experiments. A missing, malformed or inconsistent input is an error; do not replace it with fabricated data.
