# Engine 2 Specification: NEXUS 6-DOF Manipulator Lab

> **Scope**: Reconstructed behavioral specification for our original 2–6 DOF manipulator kinematics, planning, grasp, and dynamics engine (`apps/nexus`).
> **Legend**: UI elements observed in reference study are listed directly; solver defaults and internal tuning constants we define for our clean-room engine are marked **`ASSUMED`**.

---

## 1. Purpose & Viewport Layout
> **Live Observation Update**: Live hosted `/nexus.html` exposes 2 IK solvers (`DLS` and `Damped CCD`), dynamically switches `2–6` DOFs, renders a 1,400-sample Monte Carlo reachability cloud, executes Heavy Box pick-and-place with live `/joint_states` streaming, exports `G-code`/`URScript`/`ROS2`, and plots `Velocity` & `Acceleration` profiles in Analytics (`Curriculum` threw a `TypeError` reading `.from` in live console, which we will eliminate cleanly).

Interactive 2–6 DOF articulated robotic manipulator studio combining 3D WebGL visualization (with interactive end-effector gizmo / drag teach mode, lighting, grid, reachability cloud, and camera orbit) with live analytical robotics engineering tools:
- **Forward & Inverse Kinematics** (`Damped Least Squares Jacobian` vs `Singularity-Damped CCD` + Null-Space Limit Avoidance + Downward Tool Pitch Lock).
- **DH Parameter Editor** with instant robot rebuild, industrial robot presets, and local persistent custom configs (`localStorage`, no external DB/login needed).
- **Trajectory & Motion Planning** (`LSPB Joint` / `Cartesian`, optional `Quintic C²` profile, and 3D `RRT*` obstacle avoidance path planner with shortcut smoothing).
- **Industrial Pick-and-Place Task Engine** + **Grasp Stability Metric (`ε`, friction cone `μ = 0.65`)** + **Code Export** (`G-code`, `URScript`, `ROS 2`).
- **Recursive Newton-Euler Inverse Dynamics** + live `Velocity / Acceleration` and `Joint Torque` charts + **Monte Carlo Reachable Workspace** (1,400 samples) + **Python-like Scripting IDE** + **Interactive 5-Challenge Curriculum**.

---

## 2. Controls, Tabs, Defaults & Ranges

### 2.1 Top Header Bar
- **Back to Hub** link.
- **Analytics Modal / Panel Toggle** (`btn-toggle-charts`).
- **Robotics Curriculum Modal** (`5` interactive challenges with live criterion verification & Progress `0/5`).
- **UI Shortcut Hints**: `H` (toggle UI chrome `ASSUMED`), `P` (Snapshot/screenshot), `T` (Teach Mode).
- **FPS Counter**, **Day / Night Theme Toggle**, **Fullscreen Toggle**, **Snap Screenshot**, **Online Status**.

### 2.2 Left Control Sidebar (4 Main Tabs)
1. **Tab `KINE` (Sub-tabs: `JOG` & `DH EDIT`)**:
   - *Forward Kinematics (`JOG`)*:
     - Dynamic `J1`..`JN` range sliders (`min = joint.lmin`, `max = joint.lmax`, default `0°`), plus `HOME` quick reset.
     - **Preset Poses**: `HOME`, `READY`, `PICK`, `CARRY`, `STRETCH`, plus `CLEAR` end-effector trail.
     - **Live $T_0^N$ Homogeneous Transform Matrix**: $4 \times 4$ pose readout updated every tick.
   - *Inverse Kinematics (`JOG`)*:
     - Target `(X, Y, Z)` numeric inputs (default `X: 12.0, Y: 8.0, Z: 0.0`).
     - Solver selector: `DLS (JACOBIAN)` (default) vs `DAMPED CCD`.
     - Checkboxes: `Null-Space Posture Bias (Limit Avoidance)` (default **On**), `Downward Tool Pitch (-Y Grip)` (default **Off**).
     - `SOLVE IK` button + solver convergence telemetry (`error`, iterations, latency ms).
   - *DH Editor (`DH EDIT`)*:
     - **Robot Presets**: `Custom 6-DOF`, `UR5 (Universal)`, `UR10 (Universal)`, `KUKA KR6 R700`, `ABB IRB 1200`, `Fanuc M-10iA` (`APPLY`).
     - Per-joint editable DH table rows: `θ_off (°)`, `d`, `a`, `α (°)`, `l_min (°)`, `l_max (°)`. Model rebuilds immediately on change.
     - **Saved Configs** (replaces "Cloud Configs" cleanly with `localStorage` persistence): `Save`, dropdown `Load`, `Del`.

2. **Tab `PATH` (Trajectory, Teach, Pick & Place, Code Export)**:
   - *Trajectory Engine*:
     - Space toggle: `LSPB JOINT` (default) vs `CARTESIAN`.
     - `Quintic (C²)` checkbox (default **Off**, uses cubic/LSPB when off).
     - `Blend tb` slider: `0.05` – `0.45`, `step 0.05`, default `0.25`.
     - `Duration` slider: `0.5s` – `5.0s`, `step 0.5s`, default `2.0s`.
     - Action buttons: `▶ RUN PATH`, `⚡ RRT* PLAN`, `CLR`.
     - `HARD SAFETY STOP` checkbox (default **On** — halts motion if link-obstacle or self/floor collision detected).
     - Double-click 3D viewport places a waypoint.
   - *Teach Mode*:
     - `TEACH MODE` toggle (`T` shortcut): enables 3D TransformControls drag gizmo on end-effector (`Shift` = vertical, `Alt` = horizontal `ASSUMED`); click/button records waypoint list with per-item play (`►`) and delete (`✕`), `COMMIT PATH`, `CLEAR`.
   - *Industrial Tasks & Grasp Metric*:
     - Task object selector: `Heavy Box (8.0 kg ASSUMED)`, `Gear (4.5 kg)`, `Canister (6.0 kg)`, `Welding` (`ASSUMED` torch path mode).
     - `RUN` task sequence + `RESET SCENE` + status badge + **Grasp Metric (`ε`)** readout (`ε`, `μ = 0.65`, Force-closure `VALID` / `SLIP` indicator).
   - *Code Generator*:
     - Formats: `G-code`, `URScript`, `ROS 2`, opens modal with Copy & Download file export (`robot_trajectory.*`).

3. **Tab `DYN` (DOF, Dynamics, Workspace)**:
   - **DOF Selector**: segmented `2 | 3 | 4 | 5 | 6` (default `6`) — immediately reconfigures robot chain and sliders.
   - **Gravity Vector Toggle**: cycles gravity direction / magnitude (default `Y: -9.81 m/s²`, e.g., Earth `-9.81`, Moon `-1.62`, Zero-G `0.0` `ASSUMED`).
   - **Dynamic Load Tag**: shows `0.0 kg (UNLOADED)` or carried payload mass.
   - **Live Joint Torque Bar/Line Chart** across active joints.
   - **Workspace Reachability Toggle**: generates 1,400 Monte Carlo sampled FK points color-graded by reach radius / manipulability (`THREE.Points` buffer).
   - **Active Robot Summary Box**: Name, DOF, Max Reach, Active Solver.

4. **Tab `IDE` (Scripting Sandbox)**:
   - Safe AST/line-parsed sandbox (NO `eval` on arbitrary JS; parsed robotics DSL mimicking Python calls):
     - Supported commands: `robot.speed(val)`, `robot.moveTo(target="box"|"pallet"|"home"|{x,y,z})`, `robot.grip(close=True|False)`, `robot.wait(sec)` (`ASSUMED`).
   - Buttons: `▶ RUN`, `👁 GHOST` (previews planned end-effector path before moving), `CLR`.

---

## 3. Core Algorithms & Telemetry

1. **Standard / Modified DH Forward Kinematics (`packages/core-math`)**:
   - Computes every joint frame $T_0^i$, link origins $\mathbf{p}_i$, and joint axes $\mathbf{z}_i$ plus $T_0^N$.
2. **Geometric Jacobian & Manipulability**:
   - $3 \times N$ linear Jacobian $\mathbf{J}_v[:, i] = \mathbf{z}_i \times (\mathbf{p}_e - \mathbf{p}_i)$ (and $6 \times N$ with angular columns for orientation lock).
   - Yoshikawa Manipulability $w = \sqrt{\det(\mathbf{J}_v \mathbf{J}_v^T)}$ and condition number $\kappa = \sigma_{\max} / \sigma_{\min}$.
   - HUD gauge warns red (`SINGULARITY RISK`) when $w < 0.15$ (`ASSUMED`).
3. **Dual IK Solvers**:
   - **DLS (Levenberg-Marquardt)**: $\Delta \mathbf{q} = \mathbf{J}^T (\mathbf{J}\mathbf{J}^T + \lambda^2 \mathbf{I})^{-1} \mathbf{e} + (\mathbf{I} - \mathbf{J}^\#\mathbf{J}) \nabla h(\mathbf{q})$ where null-space $\nabla h(\mathbf{q})$ pushes joints toward mid-range (or enforces `-Y` tool pitch when enabled). Target `< 1.2 ms` per solve.
   - **Singularity-Damped CCD**: iterative backward joint-to-effector rotation with joint limit clamping.
4. **RRT\* / RRT Path Planner + Shortcut Smoothing**:
   - Goal-biased sampling in Cartesian / configuration space avoiding workspace boxes/floor `z/y >= floor`, followed by greedy segment shortcutting.
5. **HUD Overlays & Bottom Charts**:
   - Floating Safety Monitor badge, Axis Orientation Gizmo, Manipulability Gauge (`w`, `det(JJ^T)`, `κ`), ROS 2 `/joint_states` terminal log ticker, collapsible bottom strip (`VELOCITY PROFILE J1-J3` and `ACCELERATION PROFILE J1-J3`), status footer (`EFF X/Y/Z`, `IK`, `MANIP`, `COLLISION`, `TEACH`, `ROBOT`).

---

## 4. Hermes / ROS 2 Bridge Hooks (Section 9)
- Publishes `/nexus/joint_states` (`sensor_msgs/JointState`), `/nexus/ee_pose` (`PoseStamped`), `/nexus/manipulability`.
- Subscribes to `/nexus/joint_trajectory` / `/nexus/ik_target`.
