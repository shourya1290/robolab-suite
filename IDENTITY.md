# IDENTITY.md — RoboLab Suite: E-Commerce Fulfilment Warehouse & Mine/Tunnel SLAM

- **Scenario:** `Hive` AMR fleet fulfilment warehouse (ISO 3691-4 safety braking), `Atlas` underground mine/tunnel EKF-SLAM mapping, and `Nexus` precision assembly arm.
- **Standards:** ISO 3691-4 driverless industrial trucks, ROS 2 Jazzy `pg.1.0` / `rosbridge`.
- **KPIs:** Orders/hour, near-miss count (`0`), SLAM ATE error (`m`), placement accuracy (`mm`).
- **Visual Identity:** Clean industrial teal/graphite zero-CDN WebGL suite with Canvas2D telemetry sparklines.
- **Showpiece Script:** `npm run typecheck && npm test -- --run` (12/12 unit checks across `core-math` & `algorithms`).
- **Validation Dataset:** Seeded 36×36 warehouse fleet scenarios & Joseph-stabilized EKF reference trajectories.
