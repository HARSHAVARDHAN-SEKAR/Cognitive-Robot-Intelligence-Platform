# CRIP — Cognitive Robot Intelligence Platform

[![CI](https://github.com/HARSHAVARDHAN-SEKAR/Cognitive-Robot-Intelligence-Platform/actions/workflows/ci.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/Cognitive-Robot-Intelligence-Platform/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-blue) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-blue)

A simulation-first mobile-robot autonomy research workspace integrating grounded natural-language mission execution, Nav2 navigation, semantic memory, perception, motion prediction, and a deterministic command safety layer. Developed and tested with ROS 2 Jazzy, Gazebo Harmonic and Docker on Linux. The campus demonstration is a simulated differential-drive robot, not a physical deployment.

## Validated capabilities

- Industrial campus world and matching occupancy map; LiDAR, RGB camera, odometry and TF.
- Natural-language charging-station approach using the deterministic mock planning backend and seeded semantic landmark; real Nav2 action result determines mission success.
- NavFn global planner, DWB local controller, AMCL localization and velocity smoothing.
- Collision-enabled unmapped crate navigation; emergency-stop priority, automatic cancellation of the mission's active Nav2 goal and command watchdog.
- C++ Gazebo actor/robot ground-truth publisher; timestamp-aware constant-velocity forecasting; experimental predictive speed reduction with off/shadow/active modes.
- Offline stationary single-target LiDAR foreground tracking; ground truth used separately for scoring and stationary-frame verification.

## Architecture

```mermaid
flowchart TD
  M[Mission request] --> B[Grounded task planner / mock backend]
  W[Semantic world model] --> B
  B --> N[Nav2 NavigateToPose]
  S[LiDAR / odometry / TF] --> N
  N --> V[Velocity smoother]
  V -->|/cmd_vel_raw| G[Deterministic safety supervisor]
  S --> G
  E[E-stop / watchdog] --> G
  T[Experimental Gazebo pose predictor] -. optional reduction .-> G
  G -->|/cmd_vel| R[Gazebo differential-drive robot]
  G -->|E-stop state| B
  S --> P[Offline LiDAR tracking experiment]
  A[Gazebo ground truth] -. evaluation only .-> Q[Tracking metrics]
  P --> Q
```

The predictive governor is off by default. Active mode is a simulator-only experiment; it cannot increase the command allowed by the existing safety rules. The separately evaluated LiDAR tracker is not yet a live input to that governor.

## Measured results (10 December 2026)

See [validation evidence and methods](docs/validation/README.md) for definitions, raw derived traces and limitations. Figures are generated from saved experiment files using `scripts/plot_validation.py`.

| Experiment | Recorded result |
|---|---|
| Campus charging approach | Successful, 39.31 s receipt-time interval; last in-mission AMCL estimate 0.204 m from goal |
| Unmapped collision-enabled crate | Successful, 42.47 s; 0.232 m sampled nominal clearance; 0/331 nominal overlaps |
| Emergency-stop hold | 0/1,320 nonzero final command samples over 83.96 s of sampled hold |
| Automatic cancellation | E-stop engagement log to Nav2 CANCELED result log: 48.71 ms |
| Isolated ROS watchdog | 3/3 trials passed; mean last-publication-to-zero-receipt observation 531.76 ms |
| Gazebo watchdog motion | 0.513 s approximate simulation-clock response; zero sampled settled drift |
| Constant-velocity forecast | 0.923 m ADE over 3 s versus stationary baseline 1.130 m; FDE 1.986 m versus 1.889 m |
| Predictive governor comparison | Both missions succeeded; minimum sampled center separation worsened from 0.175 m to 0.137 m (one matched-phase pair) |
| Stationary LiDAR tracking | 406/409 matched scans tracked within 0.5 m; centroid RMSE 0.198 m; 0/39 empty-scene false track outputs |
| Safety logic tests | 34/34 passed locally (before final release CI) |

These are sampled simulation observations, not safety certification, independent-trial statistics, physical braking latency or general person-detection accuracy. The predictive comparison is a negative safety-performance result, not an improvement claim.

## Run the campus demonstration

Prerequisites: Linux with Docker Engine and Compose, X11-compatible display for Gazebo/RViz, and sufficient resources for software rendering. Use an isolated local simulation environment, not a robot's ROS domain. Commands assume the repository root and a fresh checkout. The default mock LLM/VLM backends need no model API credentials.

```bash
mkdir -p "$HOME/CRIP_RECORDINGS"
xhost +SI:localuser:root
docker compose build crip
docker compose up -d postgres
```

Wait until `docker exec crip_pg pg_isready -U crip -d crip_world` reports ready. Create the separate campus database once (skip if it already exists):

```bash
docker exec crip_pg psql -U crip -d postgres -tc "SELECT 1 FROM pg_database WHERE datname='crip_campus'"
# If the result is empty:
docker exec crip_pg psql -U crip -d postgres -c 'CREATE DATABASE crip_campus;'
docker compose -f docker-compose.yml -f docker-compose.campus.yml -f docker-compose.recording.yml up -d
```

Wait for `Managed nodes are active` in `docker logs -f crip` and verify the mission stack is ready. In a separate terminal:

```bash
docker exec crip bash -lc 'source /crip_ws/install/setup.bash && ros2 service call /llm_brain/plan_mission crip_interfaces/srv/PlanMission "{mission: \"go to the charging station\"}"'
```

Watch Gazebo, RViz, the local dashboard at `http://localhost:8088` (when available), and `/brain/explanation`. The goal is the mapped charging-station approach position (5.2, 5.2), not a physical charging/docking demonstration. A service response accepting the mission is not proof of completed navigation; inspect the terminal Nav2 action outcome.

Emergency stop (simulation only):

```bash
docker exec crip bash -lc 'source /crip_ws/install/setup.bash && ros2 topic pub -r 5 /safety/estop std_msgs/msg/Bool "{data: true}"'
```

Stop the publisher with Ctrl+C after engagement is confirmed. The supervisor retains the state until explicit clear or restart. Do not clear while a goal or another source is still requesting motion. Stop containers in order when finished:

```bash
docker stop -t 30 crip
docker stop -t 30 crip_pg
xhost -SI:localuser:root
```

For the reactive non-Nav2 demo use `autonomy.launch.py`; for sensor-only simulation use `simulation.launch.py`. Never run alternate velocity publishers alongside the mission stack. The campus override uses software rendering and may require display-specific adjustment. PostgreSQL credentials in Compose are local development defaults, not production credentials.

## Repository guide

| Path | Role |
|---|---|
| `src/crip_bringup`, `src/crip_description` | Simulation launch, robot, worlds, sensor bridges, RViz |
| `src/crip_navigation` | Nav2 configuration and synchronized maps |
| `src/crip_llm_brain`, `src/crip_world_model` | Grounded mission orchestration and semantic entities |
| `src/crip_safety` | Rule engine, watchdog, E-stop, experimental predictor |
| `src/crip_gazebo_plugins` | C++ actor and robot world-pose publisher |
| `src/crip_perception`, `src/crip_vlm` | Obstacle monitoring and optional VLM adapters |
| `src/crip_prediction`, `src/crip_rl_nav` | Tracking/forecasting and RL research modules |
| `src/crip_memory`, `src/crip_learning`, `src/crip_fleet` | Memory, learning and fleet prototypes |
| `src/crip_dashboard`, `src/crip_explain` | Operator and explanation interfaces |
| `scripts/` | Reproducible experiments, offline analyzers and plotting |
| `docs/validation/` | Experiment evidence and limitations |

## Verification boundaries and future work

The validated mission uses the mock LLM backend, Nav2/DWB and predefined semantic landmarks. Optional real LLM/VLM backends, RL/ONNX controller, learning and fleet modules are implemented research extensions, not evidence of live learned control or multi-robot deployment. The legacy dynamic-pose bridge was not a reliable source of named actor tracks in the tested setup; use the separate ground-truth publisher for simulator experiments. Memory may fall back to a local hashing/NumPy implementation when pgvector is unavailable. The dashboard is not an independent localization reference. Some older reports in `docs/` describe earlier implementation stages and are historical, not the current validation record.

Future work: repeated controlled pedestrian trials and space-time planning, live ego-motion-compensated multi-target sensor tracking, watchdog under paused or discontinuous simulation clocks, contact sensing, hardware tests and real backend evaluation. The system is not safety-certified.

## License

See [LICENSE](LICENSE). Third-party simulator assets are subject to their own terms; the walking mesh is downloaded separately, not redistributed here.
