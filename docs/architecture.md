# Hermes RoboSim — System Architecture

## 1. Monorepo Layout (`robolab-suite/`)
- **`packages/core-math`**: Seeded Mulberry32 PRNG, SE(3) & homogeneous matrix algebra, DH forward kinematics, 3×N / 6×N geometric Jacobians, Yoshikawa manipulability & condition number, Joseph-stabilized 3-state EKF + `2σ` covariance ellipse, and a 60 Hz fixed-timestep physics accumulator.
- **`packages/algorithms`**:
  - `slam/`: Analytic 2D/8-channel 3D LiDAR raycaster, 6 environment presets + dynamic obstacles & patrol workers, Differential / Ackermann / Holonomic kinematics, Bayesian Log-Odds occupancy grid (`80×80`), `A*` / `Dijkstra` / `Bug2` / `FrontierExplorer`, and `ParticleFilter` (MCL + ESS resampling).
  - `nexus/`: 5 industrial arm presets (`UR5`, `UR10`, `KUKA KR6`, `ABB IRB 1200`, `Fanuc M-10iA`), `DLS Null-Space` & `Damped CCD` IK solvers, `Quintic C²` & `LSPB` trajectory builders, goal-biased 3D `RRT*` planner, recursive Newton-Euler joint torques, Coulomb friction grasp stability (`ε`), safe robotics DSL parser, `G-code`/`URScript`/`ROS 2` exporters, and 5-challenge curriculum.
  - `hive/`: `36×36` multi-scenario warehouse grid (`warehouse`, `assembly`, `mapping`), priority min-heap `4D Space-Time A* (x, y, t)` with `SpaceTimeReservations`, 4 allocation strategies (`Nearest`, `Battery`, `Priority`, `Auction`), ISO 3691-4 human worker safety braking & detours, and automated 4-strategy sweep benchmarking.
- **`packages/ui-kit`**: Original aerospace dark/light tokens (`tokens.css`), Canvas2D `SparklineChart` & `CompactBarChart`, responsive `SuiteTopBar`, and `RoboSimBridgeClient` (`pg.1.0` WebSocket bridge).
- **`apps/hub`, `apps/slam`, `apps/nexus`, `apps/hive`**: Standalone multi-page Vite applications (`base: './'`) exporting reusable React workspace components and built with zero runtime CDN dependencies.

## 2. Hermes WebSocket & ROS 2 Integration (`jarvis-os`)
- **Backend (`src/jarvis_os/robosim/`)**:
  - `GET /api/robosim/health` & `GET /api/robosim/topics`
  - `GET /robosim-static/...` serving the compiled self-contained bundle
  - `WS /ws/robosim` (`pg.1.0` envelope relaying `/slam/odom`, `/slam/scan`, `/slam/map`, `/slam/goal_pose`, `/nexus/joint_states`, `/hive/fleet_state`, `/hive/tasks`)
  - `WS /ws/robosim/rosbridge` (`rosbridge` JSON WebSocket compatibility with graceful `rclpy` optional detection)
- **Mounted Routes**:
  - Registered in `src/jarvis_os/server/app.py` (with remote auth exemption `/api/robosim/`) and `src/hermes_agent/server/websocket_server.py` (before wildcard `/ws/{section}`).
- **Frontend**: Dedicated **"Hermes RoboSim Suite"** sidebar section (`web/src/components/RoboSimSection.tsx` + `web/src/App.tsx`), routing to `/robosim` or `?page=robosim`.
