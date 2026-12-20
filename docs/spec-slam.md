# Engine 1 Specification: SLAM Perception Simulator

> **Scope**: Reconstructed behavioral specification for our original SLAM simulator (`apps/slam`), built atop shared `packages/core-math` and `packages/algorithms`.
> **Legend**: Items observed from the reference structure/UI are stated directly; runtime parameters we design/infer for clean-room fidelity are explicitly marked **`ASSUMED`**.

---

## 1. Purpose & Viewport Modes
> **Live Observation Update**: In the hosted VectraSim `/slam.html`, live controls expose `A*` and `Dijkstra` (not `Bug2`), `MCL` on/off toggle (without a particle-count slider), no in-sim LiDAR Range slider (only on its landing lab), and no Loop Closure UI toggle; it also threw `ReferenceError: EKFCovarianceVisualizer3D is not defined` in console. Our rebuild preserves clean parity while optionally restoring Bug2 / Particle Count / Loop Closure without runtime errors.

Real-time 2D + 3D Simultaneous Localization & Mapping workbench demonstrating:
- Wheel odometry dead-reckoning drift vs EKF sensor fusion (`2σ` covariance ellipse) & Monte Carlo Localization (particle filter + resampling).
- 2D planar & optional 8-channel 3D LiDAR raycasting with configurable Gaussian noise and FOV (`360°` / `180°`).
- Bayesian log-odds occupancy mapping (with 2D minimap + optional 3D voxel extrusion).
- Autonomous waypoint navigation (`A*` vs `Dijkstra` + reactive collision handling) and Frontier Auto-Exploration.
- Interactive ground-truth vs odometry vs EKF pose comparison table and rolling 120-frame RMSE chart.

---

## 2. Controls, Defaults, Ranges & Shortcuts

### 2.1 Top Action Bar
- **Back to Hub** link/button (direct zero-login navigation).
- **Launch / Pause Sim** (`btnStartStop`): toggles paused <-> running. Default on load: `Stopped` (`Launch Sim` overlay hint active until started — or auto-start option via query param `ASSUMED`).
- **Reset Sim**: restores robot pose, clears occupancy/RMSE buffers, keeps current map layout.
- **New Map**: regenerates active preset map with fresh seed.
- **Clear Map**: empties learned occupancy grid without moving walls.
- **Status Indicator**: live badge (`Stopped` / `Running` / `Frontier Complete` / `Waypoint Reached`).

### 2.2 Left Sidebar Controls
| Control Group | Control / Option | Type | Range / Values | Default |
| :--- | :--- | :--- | :--- | :--- |
| **Map Preset** | `Random`, `Maze`, `Warehouse`, `Office`, `L-Shape`, `Open` | Selector buttons | 6 presets | `Random` |
| **Drive Model** | `Differential`, `Ackermann`, `Holonomic` | Selector buttons | 3 kinematics | `Differential` |
| **LiDAR Rays** | Ray count slider | Range | `20` – `360` (`step 1`) | `90` |
| **LiDAR Noise %** | Gaussian range noise % | Range | `0` – `20` (`step 1`) | `2` |
| **LiDAR Scan FOV** | Field of view toggle | Buttons | `360°`, `180°` | `360°` |
| **Odometry Drift** | Wheel slip / yaw bias % | Range | `0` – `100` (`step 1`) | `0` |
| **Robot Speed** | Linear speed multiplier/scale | Range | `1` – `15` (`step 1`) | `5` |
| **Render Layers** | Occupancy Map (`chkMap`) | Toggle | On / Off | **On** |
| | LiDAR Rays (`chkLidar`) | Toggle | On / Off | **On** |
| | Trajectory Trail (`chkTrail`) | Toggle | On / Off | **On** |
| | Particle Filter MCL (`chkParticles`) | Toggle | On / Off | **Off** |
| | EKF Sensor Fusion (`chkEKF`) | Toggle | On / Off | **On** |
| | 2σ Covariance Ellipse (`chkCovarianceEllipse`) | Toggle | On / Off | **On** |
| | Dynamic Obstacles (`chkObstacles`) | Toggle | On / Off | **Off** |
| | Dynamic Humans (`chkHumans`) | Toggle | On / Off | **Off** |
| | Auto-Explore Frontier (`chkFrontier`) | Toggle | On / Off | **Off** |
| **3D Controls** | Camera Mode (`cam-*`) | Buttons | `Top-Down`, `Follow`, `Free` | `Top-Down` |
| | 3D Voxel Map (`chkVoxels`) | Toggle | On / Off | **Off** (perf warning shown) |
| | 3D LiDAR Channels (`chkLidar3D`) | Toggle | On / Off | **Off** (8 channels) |
| **Pathfinding** | Planner algorithm | Buttons | `A*`, `Dijkstra` | `A*` |
| **Draw / Build Wall** (`ASSUMED` improvement) | Interactive wall sketch tool | Toggle (`ASSUMED`) | On / Off | **Off** |

### 2.3 Keyboard & Mouse Shortcuts
- `W` / `A` / `S` / `D` (and Arrow keys `ASSUMED`): Manual drive commands (forward/reverse, yaw or strafe in Holonomic mode).
- `Q` / `E`: 3D Free-camera elevation up / down (`Q↑`, `E↓`).
- `C`: Cycle Camera Mode (`Top-Down` -> `Follow` -> `Free`).
- `Tab`: Toggle split / full 3D vs 2D occupancy view (`view toggle`).
- `V`: Toggle 3D Voxel extrusion (`V☐` badge shown in controls list).
- `Space` (`ASSUMED`): Quick Pause / Resume toggle.
- **Click on 3D ground plane**: Sets navigation target waypoint and plans path using active planner (`A*` or `Dijkstra`).

---

## 3. Core Mathematics & Simulation Behavior (`packages/core-math` & `packages/algorithms`)

1. **Kinematics (`dt = 1/60s` fixed accumulator)**:
   - *Differential*: `(v, ω)` integrates unicycle pose with collision circle slide/stop against walls.
   - *Ackermann* (`ASSUMED` wheelbase `L = 0.45 m`, max steer `35°`): curvature-constrained motion; cannot turn in place cleanly without forward/reverse velocity.
   - *Holonomic*: allows orthogonal strafe velocity (`A`/`D` lateral or rotational with Shift `ASSUMED`).
2. **2D / 3D LiDAR Raycasting**:
   - Analytic ray-segment intersection across static walls + dynamic obstacles + dynamic humans up to max range (`ASSUMED: 12 m` world units, mapped cleanly across grid).
   - Multi-channel 3D option sweeps 8 vertical pitch angles (`ASSUMED: -10°` to `+15°`).
   - Adds zero-mean Gaussian range noise proportional to `noisePct`.
3. **Bayesian Log-Odds Occupancy Grid**:
   - Integer `Int8Array` / `Float32Array` grid (e.g., `80 × 80` or `100 × 100` cells `ASSUMED`).
   - Bresenham / Amanatides-Woo grid traversal decrements free log-odds along rays and increments occupied log-odds at hit cells clamped to `[-4.0, +4.0]` (`ASSUMED`).
   - Shannon entropy readout `H = -Σ (p log2 p + (1-p) log2(1-p))` tracks map certainty.
4. **EKF Localization & 2σ Covariance Ellipse**:
   - 3-state pose `[x, y, θ]` propagated with Jacobian `F_x` and drift-scaled process noise `Q`.
   - Landmark / scan-feature correction step computes innovation covariance `S = H P Hᵀ + R`, Kalman gain `K`, updated state `μ`, and updated covariance `P`.
   - Extracts eigen-axes of `P[0..1, 0..1]` scaled by `2.4477` (`χ²(2, 0.954)` ≈ 2σ ellipse `ASSUMED`) to render the 3D ground ellipse & display `±X.XX m` uncertainty.
5. **Monte Carlo Localization (Particle Filter)**:
   - Configurable particle set (e.g. `250`–`500` particles `ASSUMED`), motion update with odometry noise, beam-endpoint likelihood scoring, Effective Sample Size (`ESS = 1 / Σ w_i²`) computation, and low-variance systematic resampling when `ESS < N/2`, incrementing the `RESAMPLE` event counter.
6. **Planners & Exploration**:
   - **A\*** with octile/Euclidean heuristic + wall-clearance proximity cost map.
   - **Dijkstra** (zero heuristic baseline) so users visually see expanded nodes/paths or compare route optimality/compute cost.
   - **Frontier Exploration**: clusters boundary cells (known-free adjacent to unknown), picks utility-scored nearest reachable centroid, and auto-plans with active pathfinder.

---

## 4. Telemetry, HUD & Charts
- **Statistics Card**: `Explored %`, `Distance (m)`, `Collisions`, `Time (mm:ss)`, `EKF 2σ Uncertainty (±m)`.
- **Pose Comparison Card**:
  - 3-row table comparing `TRUTH`, `ODOM`, `EKF` across `(X, Y, θ)`.
  - Progress bars + numerical readouts: `RMSE Odom`, `RMSE EKF`, `Map Entropy`, `Particle ESS`, and `RESAMPLE` event counter.
  - **Rolling 120-Frame RMSE Sparkline** comparing `Odom` vs `EKF` localization error curves.
- **Legend** & **MiniMap** (`120px` 2D occupancy grid canvas + click-to-navigate support `ASSUMED` enhancement).
- **Right Panel**: What-to-Try-First onboarding card, Active Algorithm summary, Keyboard Shortcuts card, Robot State readout (`X, Y, Z, θ, v, CAM`), and Event Log.

---

## 5. Performance Targets & Improvements
- **60 FPS target** with zero allocations inside the `requestAnimationFrame` physics/raycast hot path (preallocated typed arrays for rays, log-odds grid, voxel instances using `THREE.InstancedMesh`).
- **True `InstancedMesh` 3D Voxels**: Avoids hundreds of individual Three.js meshes when `3D Voxel Map` is toggled on.
- **HERMES / ROS 2 Bridge Hooks (Section 9)**: Publishes `/slam/odom`, `/slam/scan` (`LaserScan`), `/slam/map` (`OccupancyGrid`), `/tf`; subscribes to `/slam/cmd_vel` and `/slam/goal_pose`.
