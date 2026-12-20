# Reference Repository & Architecture Analysis (Milestone 1)

> **Reference Studied**: `github.com/Yashs2024/Slam-lidar-simulator` (cloned read-only into gitignored `reference/yashs-slam`) and live deployment inspection.
> **Clean-Room Rule**: Behavioral & architectural analysis only. Zero source code, bundles, styling sheets, images, logos, QR assets, or copy were or will be copied.

---

## 1. License Check

- **Repository root `LICENSE` file**: **Absent** (no `LICENSE` / `LICENSE.md` file in `reference/yashs-slam/`).
- **`package.json` metadata**: Lists `"license": "ISC"`, while `README.md` / `PROJECT_CONTEXT.md` include personal attribution and `public/donate.jpeg` assets.
- **Policy Applied**: Because no root `LICENSE` file exists, we treat the entire reference repository strictly as **all-rights-reserved (ideas & behavior only, copy nothing)** per Section 1 of the project specification.

---

## 2. Structural & Technical Stack Observations

### 2.1 Multi-Page Layout & Entry Routing
The reference app uses a 10-entry Vite multi-page build (`vite.config.js`):
1. `index.html`: Unified marketing page + optional Supabase / mock Auth gate overlay + 3-card Simulator Hub (`#hub`).
2. `src/slam_landing.html`, `src/nexus_landing.html`, `src/hive_landing.html`: Dedicated landing pages for each engine.
3. `slam.html`, `nexus.html`, `hive.html`: Three standalone simulator workbenches.
4. `privacy.html`, `terms.html`, `404.html`: Legal and client-side fuzzy-search recovery pages.

### 2.2 Library & Code Organization Findings
Inspection of the three simulator entry points reveals a fractured architecture accumulated across development waves:
1. **`slam.html` vs `src/*.js` split**:
   - The `src/` folder contains 21 modular 2D Canvas ES modules (`Environment.js`, `Robot.js`, `Lidar.js`, `Mapper.js`, `ParticleFilter.js`, `AStar.js`, `Dijkstra.js`, `BugAlgorithm.js`, `FrontierExplorer.js`, `LoopClosureDetector.js`, `PointCloudViewer.js`, etc.).
   - However, `slam.html` (4,328 lines, ~176 KB) was rebuilt as an inline 3D WebGL engine loading `three@0.184.0` + `EffectComposer` + `UnrealBloomPass` via CDN `importmap`, leaving much of `src/` unbundled relative to the live 3D workspace.
2. **Monolithic inline engines**:
   - `nexus.html` is 6,735 lines (~316 KB) of inline HTML + CSS + JavaScript loading `three@r128` UMD globals, `OrbitControls`, `TransformControls`, `Chart.js@3.9.1`, and `gsap@3.12.2` from CDNs.
   - `hive.html` is 4,159 lines (~184 KB) of inline HTML + CSS + JavaScript loading `three@0.184.0` (ESM CDN) and `Chart.js@3.9.1` from CDNs.
3. **Version drift**:
   - `package.json` declares `"three": "^0.183.1"`, while HTML files hardcode `r128` (`nexus.html`) and `0.184.0` (`slam.html`, `hive.html`), plus CDN dependency on `cdnjs`/`jsdelivr` (blocking offline/hermetic execution without mocked routes).
4. **No TypeScript & No Unit Tests on Core Math**:
   - All kinematics, EKF linearization, occupancy grid updates, DLS Jacobian IK, Newton-Euler dynamics, and Space-Time A* live inside UI DOM files with zero unit-test isolation (`smoke/` only has Playwright browser checks).

---

## 3. UX & Runtime Weaknesses Identified (Opportunities to Improve)

| Area | Reference Weakness | Planned Improvement in Our Rebuild (`robolab-suite`) |
| :--- | :--- | :--- |
| **Access Friction** | Requires clicking past landing -> Login/Guest modal before entering the Hub (`LOGIN REQUIRED` badges before guest sign-in). | **Zero-login instant access**: Hub opens directly to all 3 engines and quick-launch presets (`No Auth Required`). |
| **Live Runtime Errors** | Hosted live site showed `404` on `/src/ui_enhancements.js` (broken FAQ accordions), `ReferenceError: EKFCovarianceVisualizer3D is not defined` in SLAM, `TypeError` reading `.from` in NEXUS curriculum, raw `$...$` LaTeX text, and narrow-width navbar button clipping. | **Strict TypeScript + CI E2E**: Zero console/pageerror invariant + responsive topbar wrapping/overflow tests (`320px–1440px`) + KaTeX or clean HTML math formatting. |
| **Code Maintainability** | 4k–6.7k-line single-HTML files mixing DOM, state, shaders, math, and timers. | **Strict TypeScript Monorepo**: Pure math (`packages/core-math`) & robotics solvers (`packages/algorithms`) decoupled cleanly from React/DOM & Three.js/Canvas renderers. |
| **Dependency Pinning** | Mixed Three.js `r128` / `0.183` / `0.184` + CDN `<script>` tags fail offline/CSP-strictly. | **100% bundled local deps**: Single pinned `three` version + Vite bundling + zero external JS/CDN runtime requirement. |
| **Simulation Determinism** | `requestAnimationFrame` variable dt + inline `Math.random()` makes runs non-reproducible. | **Fixed-timestep accumulator (`dt = 1/60s`)** + injectable seeded PRNG for deterministic regression tests & headless verification. |
| **Testability** | No unit tests for EKF covariance, DH FK/DLS IK, LSPB/Quintic profiles, or 4D Space-Time A*. | **Vitest suite** verifying math invariants, singularity damping, collision avoidance, plus **Playwright E2E** across desktop & mobile (`320px–1440px`). |
| **Telemetry & Charting** | Heavy external `Chart.js` instances inside DOM render loops. | Lightweight custom Canvas2D sparkline/time-series oscilloscope widgets (`packages/ui-kit`) with ring buffers at zero GC churn. |
| **Hermes / ROS 2 Integration** | Pure client-side only; future roadmap item in reference (`WebSocket API`). | Optional isolated Hermes WebSocket + ROS 2 bridge module exposing `cmd_vel`, `odom`, `scan`, `map`, `tf`, `joint_states`, and fleet tasks over versioned `pg.*`-compatible frames. |

---

## 4. Reference QA Ideas Worth Adopting (Re-engineered Cleanly)

- **Multi-viewport layout guard**: Automated Playwright check across `320px`, `375px`, `768px`, `1024px`, and `1440px` verifying `scrollWidth <= clientWidth` and unobstructed primary action controls.
- **Console/pageerror zero-tolerance gate** in Playwright smoke specs across Hub, SLAM, NEXUS, and HIVE.
- **Side-by-side algorithmic proof widgets**: Truth vs Odom vs EKF table (`SLAM`), Live Jacobian/Manipulability + Collision guard (`NEXUS`), and Multi-Strategy Allocation Scorecard (`HIVE`).
