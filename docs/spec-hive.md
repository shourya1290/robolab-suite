# Engine 3 Specification: HIVE 3D Multi-AMR Swarm Logistics Simulator

> **Scope**: Reconstructed behavioral specification for our original multi-robot warehouse automation & conflict-free space-time pathfinding engine (`apps/hive`).
> **Legend**: UI elements & metrics observed in reference study are listed directly; exact internal tuning thresholds not yet verified dynamically are marked **`ASSUMED`**.

---

## 1. Purpose & Scene Overview
Industrial 3D multi-AMR fleet orchestration simulator (inspired by Gazebo & ROS 2 Nav2) modeling 4 autonomous mobile robots operating across a warehouse grid with dynamic human workers, conflict-free 4D Space-Time A\* pathfinding, charging stations, scissor-lift pallet/tote handling, multi-camera monitoring, and live dispatch strategy benchmarking.

- **Default Fleet (`4` AMRs)**: `R-01 ATLAS`, `R-02 NEXUS` (`R-02 VECTOR` or equivalent original callsign `ASSUMED` to avoid trademark/branding confusion — let's use distinct callsigns like `AMR-01 ATLAS`, `AMR-02 TITAN`, `AMR-03 FORGE`, `AMR-04 ECHO`), each featuring chassis, drive wheels, spinning 360° LiDAR turret, stereo mast, LED status bar/underglow, and animated scissor lift + carried SKU crate.
- **3 Warehouse Scenarios**:
  1. `WAREHOUSE INVENTORY` (default): 8 pallet racking aisles, inbound/shelf pick stations, 3 outbound conveyor bays, 4 inductive charging pads.
  2. `CONVEYOR ASSEMBLY` (`ASSUMED` layout): high-cadence component feeder -> assembly stations loop.
  3. `MAPPING EXPLORATION` (`ASSUMED` layout): unknown floor occupancy fog cleared collaboratively as the 4 AMRs explore with LiDAR beams.

---

## 2. Controls, Camera Modes, Shortcuts & Panels

### 2.1 Top Telemetry & Control Bar
- **Scenario Selector**: `Warehouse Inventory`, `Conveyor Assembly`, `Mapping Exploration`.
- **Live Fleet KPIs**: `FLEET: 4`, `DONE: N`, `BATT: avg%`, `YIELDS: N`, `TIME: mm:ss`.
- **Camera Mode Selector**: `CHASE CAM (3RD)`, `SENSOR EYE (1ST)`, `FREE ORBIT`, `OVERHEAD (TOP)`.
- **4-Cam Grid Toggle** (`⊞ 4-CAM GRID`): opens floating 2×2 quad-camera drawer streaming onboard views of all 4 AMRs simultaneously; clicking any cam box locks the main chase/sensor camera to that AMR.
- **Simulation Speed Selector**: `0.5×`, `1.0×` (default), `2.0×`, `4.0×` (note: in our implementation, store clean actual speed multiplier `0.5 | 1 | 2 | 4` rather than inverted interval values!).
- **Pause / Resume (`P`)**, **Reset Simulation**, **Sensor PiP Toggle** (floating draggable/cycleable 1st-person sensor monitor with bounding-box detection reticle & speed readout), **Strategies Scorecard Modal**, **Report / Export**, **Help**.

### 2.2 Left Collapsible Panel: Task Dispatch & Swarm Modes
| Control | Options / Action | Default |
| :--- | :--- | :--- |
| **Allocation Strategy** | `NEAREST` (Manhattan distance), `BATTERY` (`dist × (1 + 3.0 × ((100 - SOC)/100)²) + pen`), `PRIORITY` (urgent SKU weighted), `AUCTION` (Contract Net Protocol bid combining distance, SOC, queue load, urgency) | `NEAREST` |
| **Auto-Orders Toggle** | Automatically generates logistics pick/drop jobs | **On** |
| **Queue Actions** | `+ ORDER`, `⚡ URGENT` (`Space`), `⊕×3` (bulk 3 orders) | — |
| **Compare Button** | Switches right panel / modal to 4-Strategy Scorecard | — |
| **Swarm Navigation Modes** | `WORKERS` (dynamic walking human safety obstacles) | **On** |
| | `MAPF` (4D Space-Time A\* reservation table; toggling off falls back to naive/reactive routing `ASSUMED`) | **On** |
| | `3D PATHS` (laser path ribbons ahead of each robot) | **On** |
| | `WALL DRAW` (click warehouse cells to place/remove ad-hoc obstacles & trigger dynamic replanning) | **Off** |
| **Compact Stats Grid** | `DONE`, `AVG(s)`, `QUEUE`, `AVOIDS` (human safety yields), `RESOLVED` (MAPF vertex/edge deconflicts), `PER/MIN` throughput | Live |
| **Task Queue Feed** | Live list of queued & active SKU orders with priority badges | Live |

### 2.3 Right Collapsible Panel (3 Tabs)
1. **`STATUS`**: Per-robot cards (`ID`, state badge `IDLE / NAVIGATING / PICKING / CARRYING / DEPOSITING / CHARGING / YIELDING`, Battery %, Odometer, Current Target).
2. **`ANALYTICS`**: 4 live charts:
   - Battery Levels (%) bar chart
   - Task Distribution bar chart
   - Robot Odometer (m) chart
   - Fleet State Breakdown doughnut/stacked chart
3. **`STRATEGIES` (`compare`)**:
   - Live recorded comparison table + fast automated **4-Strategy Sweep Benchmark** (`⚡ TEST ALL`) comparing `NEAREST`, `BATTERY`, `PRIORITY`, and `AUCTION` across `Throughput (tasks/min)`, `Fleet Idle %`, `Deadlocks`, `Yield Counts`, `Completed`, plus per-AMR breakdown.

### 2.4 Keyboard Shortcuts
- `1`–`4`: Select / focus `AMR-01` through `AMR-04`.
- `C`: Cycle Camera Mode.
- `G`: Toggle `4-CAM GRID` drawer.
- `[` / `]`: Toggle Left / Right collapsible sidebars.
- `H`: Toggle Dynamic Human Workers (`WORKERS: ON/OFF`).
- `Space`: Inject `⚡ URGENT` logistics task.
- `P`: Pause / Resume simulation.

### 2.5 Bottom Telemetry Ticker
- 34px single-line scrolling status readout with `EXPAND TERMINAL` (drawer showing timestamped multi-line dispatch/deconflict/yield logs) + `CLEAR`.

---

## 3. Core Algorithms & Physics (`packages/algorithms`)

1. **Grid Coordinate Mapping**:
   - Discrete `36 × 36` warehouse cell grid (`(gx, gy) ∈ [0, 35]` mapped symmetrically to metric 3D floor coordinates `wx, wz` `ASSUMED: e.g., 1 cell = 1.0–1.5 m`).
2. **4D Space-Time A\* (`SpaceTimeReservations`)**:
   - Search state `(x, y, t)` with Wait-in-Place action + 4-neighbor moves + min-heap priority queue.
   - Tracks `vertexReserved(x, y, t)` and `edgeReserved(x1, y1, x2, y2, t)` to prevent vertex collisions and head-on cell swaps.
   - Enforces deterministic priority tie-breaking (`Carrying Cargo > Urgent Task > Lower Robot ID`), incrementing `RESOLVED` counter whenever a secondary robot yields or detours.
3. **Human Worker Safety Zones (ISO 3691-4 behavior)**:
   - Walking human worker agents patrol designated cross-aisles.
   - Zone checks per tick:
     - `< 3.5 m`: Caution slowdown (`ASSUMED: 0.45×` nominal speed).
     - `< 1.8 m`: Emergency stop (`YIELDING` state), hazard visual + `AVOIDS` counter increment, triggering Space-Time A\* detour around worker cell once clear/blocked.
4. **Battery & Charging Finite State Machine**:
   - Moving/lifting drains battery SOC faster than idle; when `SOC < threshold` (`ASSUMED: 25%`) and idle (or urgent threshold `< 15%`), AMR routes to nearest free charging pad until `95–100%`.

---

## 4. Hermes / ROS 2 Bridge Hooks (Section 9)
- Namespaced per robot `/hive/amr_01..04/{odom,scan,cmd_vel}` + `/hive/fleet_state` + `/hive/tasks` (`dispatch` / `urgent` / `strategy`).
