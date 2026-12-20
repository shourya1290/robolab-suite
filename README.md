# RoboLab Suite (`hermes-robosim`)

Unified 3-engine WebGL/Canvas robotics suite (Browser Digital Twin) mounted into Jarvis-OS over authenticated `hermes-ws-v1` / `pg.1.0` WebSockets.

- **Apps (`apps/`):** `hub` (Portal), `slam` (Atlas — Mine/Tunnel SLAM), `nexus` (Precision Assembly Arm IK/RRT*), `hive` (E-Commerce Fulfilment Warehouse AMR Fleet, ISO 3691-4).
- **Packages (`packages/`):** `core-math`, `algorithms`, `ui-kit`.
- **Commands:** `npm install` · `npm run typecheck` · `npm test -- --run` · `npm run build` · `npm run test:e2e`.
- **ROS 2 Mode:** Browser twin relays over `/ws/robosim` and `/ws/robosim/rosbridge` (native `rclpy` in Linux CI; `json_ws_fallback` on macOS).
