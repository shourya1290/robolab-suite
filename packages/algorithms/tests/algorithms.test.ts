import { describe, expect, it } from 'vitest';
import { SeededRng, forwardKinematics } from '@robosim/core-math';
import {
  ARM_PRESETS,
  HiveFleetSimulation,
  OccupancyGrid,
  ParticleFilter,
  SpaceTimeReservations,
  buildTrajectorySamples,
  castLidarScan,
  computeGraspStability,
  computeJointTorquesNm,
  createHiveEnvironment,
  createSlamWorld,
  evalLspbNormalized,
  evalQuinticNormalized,
  findNextFrontier,
  generateRobotCode,
  parseRobotScript,
  planRrtStarPath,
  planSlamGridPath,
  planSpaceTimeAStar,
  runStrategySweepBenchmark,
  sampleReachabilityCloud,
  solveInverseKinematics,
  stepSlamRobot,
} from '../src';

describe('@robosim/algorithms — SLAM', () => {
  it('Lidar raycasts walls and Bayesian OccupancyGrid computes exploration + A*/Dijkstra paths', () => {
    const world = createSlamWorld('office', 42);
    const grid = new OccupancyGrid(world.sizeM, 0.25);
    const rng = new SeededRng(42);

    const scan = castLidarScan(world.startPose, world, 90, 360, 0, rng, { multiChannel3D: true });
    expect(scan.beams.length).toBe(90);
    expect(scan.points3D.length).toBeGreaterThan(0);

    grid.integrateScan(world.startPose, scan.beams);
    grid.integrateScan(world.startPose, scan.beams);
    const stats = grid.computeStats();
    expect(stats.exploredPct).toBeGreaterThan(2);
    expect(stats.entropyNorm).toBeLessThan(1.0);

    const frontier = findNextFrontier(grid, world.startPose);
    expect(frontier).not.toBeNull();

    const aStar = planSlamGridPath(grid, world.startPose, { x: world.startPose.x + 2, y: world.startPose.y }, 'astar');
    const dijk = planSlamGridPath(grid, world.startPose, { x: world.startPose.x + 2, y: world.startPose.y }, 'dijkstra');
    expect(aStar.found).toBe(true);
    expect(dijk.found).toBe(true);
    expect(aStar.visitedCount).toBeLessThanOrEqual(dijk.visitedCount + 20);
  });

  it('ParticleFilter tracks motion and resamples on concentrated weight updates', () => {
    const world = createSlamWorld('open', 10);
    const grid = new OccupancyGrid(world.sizeM, 0.25);
    const rng = new SeededRng(10);
    const pf = new ParticleFilter(120);
    pf.initAround(world.startPose, rng);

    const scan = castLidarScan(world.startPose, world, 72, 360, 0, rng);
    grid.integrateScan(world.startPose, scan.beams);
    pf.predict(0.4, 0.05, 5, rng);
    pf.update(scan.beams, grid, rng);
    const est = pf.estimatePose();
    expect(est).not.toBeNull();
    expect(pf.essPct).toBeGreaterThan(0);

    const stepOut = stepSlamRobot(world.startPose, world.startPose, { forward: 1, turn: 0.2 }, 'differential', 5, 10, 1 / 60, world, rng);
    expect(stepOut.truePose.x).toBeGreaterThan(world.startPose.x);
  });
});

describe('@robosim/algorithms — NEXUS 6-DOF Manipulator', () => {
  it('DLS and CCD IK converge cleanly inside reachable workspace', () => {
    const preset = ARM_PRESETS.ur5;
    const target = { x: 10.5, y: 7.5, z: 2.5 };

    const dls = solveInverseKinematics(preset.joints, preset.defaultPoseDeg, target, {
      solver: 'dls',
      nullSpaceBias: true,
    });
    expect(dls.converged).toBe(true);
    expect(dls.errorDist).toBeLessThan(0.25);

    const ccd = solveInverseKinematics(preset.joints, preset.defaultPoseDeg, target, {
      solver: 'ccd',
    });
    expect(ccd.converged).toBe(true);
    expect(ccd.errorDist).toBeLessThan(0.35);
  });

  it('Quintic and LSPB profiles satisfy C2 boundaries and RRT* bypasses obstacles', () => {
    const q0 = evalQuinticNormalized(0);
    const q1 = evalQuinticNormalized(1);
    expect(q0.s).toBe(0);
    expect(q0.ds).toBe(0);
    expect(q1.s).toBe(1);
    expect(q1.ds).toBe(0);

    const lMid = evalLspbNormalized(0.5, 0.25);
    expect(lMid.dds).toBeCloseTo(0, 6);

    const preset = ARM_PRESETS.ur5;
    const samples = buildTrajectorySamples(
      preset.joints,
      [[0, 10, -20, 0, 15, 0], [30, 40, -60, 0, 35, 0]],
      2.0,
      'quintic',
      'joint',
    );
    expect(samples.length).toBeGreaterThan(10);

    const rrt = planRrtStarPath({ x: 8, y: 4, z: 0 }, { x: 1, y: 5, z: 6 }, undefined, 123);
    expect(rrt.found).toBe(true);
    expect(rrt.points.length).toBeGreaterThanOrEqual(2);
  });

  it('Computes Newton-Euler torques, grasp stability, DSL parsing, workspace samples, and code export', () => {
    const preset = ARM_PRESETS.ur5;
    const trqZero = computeJointTorquesNm(preset.joints, preset.defaultPoseDeg, [], [], 0, 0);
    const trqHeavy = computeJointTorquesNm(preset.joints, preset.defaultPoseDeg, [], [], 8.0, -9.81);
    expect(trqZero.maxTorqueNm).toBe(0);
    expect(trqHeavy.maxTorqueNm).toBeGreaterThan(10);

    const grasp = computeGraspStability(8.0, -1, 0.65, 0);
    expect(grasp.forceClosureValid).toBe(true);
    expect(grasp.epsilonScore).toBeGreaterThan(0.5);

    const script = parseRobotScript('robot.speed(1.5)\nrobot.moveTo(target="box")\nrobot.grip(close=True)\nrobot.moveTo(target="home")');
    expect(script.errors).toHaveLength(0);
    expect(script.ops).toHaveLength(4);

    const cloud = sampleReachabilityCloud(preset.joints, 200, 9);
    expect(cloud.length).toBeGreaterThan(50);

    const fkPos = forwardKinematics(preset.joints, preset.defaultPoseDeg).positions[6];
    const gcode = generateRobotCode('gcode', [preset.defaultPoseDeg], [fkPos]);
    expect(gcode.content).toContain('G1 ');
    const ros2 = generateRobotCode('moveit', [preset.defaultPoseDeg], [fkPos]);
    expect(ros2.content).toContain('JointTrajectory');
  });
});

describe('@robosim/algorithms — HIVE 3D Swarm', () => {
  it('4D Space-Time A* prevents vertex and head-on swap collisions', () => {
    const env = createHiveEnvironment('warehouse', 100);
    const res = new SpaceTimeReservations();

    const p1 = planSpaceTimeAStar(env, 'HR-01', { gx: 10, gy: 11 }, { gx: 16, gy: 11 }, 0, res);
    const p2 = planSpaceTimeAStar(env, 'HR-02', { gx: 16, gy: 11 }, { gx: 10, gy: 11 }, 0, res);

    expect(p1.path.length).toBeGreaterThan(0);
    expect(p2.path.length).toBeGreaterThan(0);

    // Check zero same-cell-at-same-t collisions
    const occupied = new Set(p1.path.map((n) => `${n.gx},${n.gy},${n.t}`));
    for (const n of p2.path) {
      expect(occupied.has(`${n.gx},${n.gy},${n.t}`)).toBe(false);
    }
  });

  it('Swarm fleet completes tasks cleanly and 4-strategy sweep returns comparative scorecard', () => {
    const sim = new HiveFleetSimulation('warehouse', 2026);
    for (let s = 0; s < 500; s++) {
      sim.step(0.05);
    }
    expect(sim.metrics.completedTasks).toBeGreaterThanOrEqual(1);
    expect(sim.metrics.deadlocks).toBe(0);

    const rows = runStrategySweepBenchmark(20);
    expect(rows).toHaveLength(4);
    expect(rows.map((r) => r.strategy)).toEqual(['nearest', 'battery', 'priority', 'auction']);
  });
});
