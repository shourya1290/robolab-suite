import { DhJointParam, SeededRng, Vec3, clamp, dist3, forwardKinematics } from '@robosim/core-math';
import { DEFAULT_ARM_OBSTACLES, WorkspaceObstacle, solveInverseKinematics } from './ik';

export type TrajectoryProfileKind = 'lspb' | 'quintic';
export type TrajectorySpaceKind = 'joint' | 'cartesian';

export interface TrajectorySample {
  timeSec: number;
  qDeg: number[];
  velDegPerSec: number[];
  accDegPerSecSq: number[];
  eePos: Vec3;
}

/** Normalized LSPB scalar position/velocity/acceleration s(u) in [0, 1] for u = t/T in [0, 1]. */
export function evalLspbNormalized(uRaw: number, blendRatioRaw = 0.25): { s: number; ds: number; dds: number } {
  const u = clamp(uRaw, 0, 1);
  const tb = clamp(blendRatioRaw, 0.05, 0.45);
  const vCruise = 1 / (1 - tb);
  const accel = vCruise / tb;

  if (u <= tb) {
    return { s: 0.5 * accel * u * u, ds: accel * u, dds: accel };
  }
  if (u >= 1 - tb) {
    const rem = 1 - u;
    return { s: 1 - 0.5 * accel * rem * rem, ds: accel * rem, dds: -accel };
  }
  return { s: 0.5 * accel * tb * tb + vCruise * (u - tb), ds: vCruise, dds: 0 };
}

/** Normalized Quintic C^2 minimum-jerk polynomial s(u) = 10u^3 - 15u^4 + 6u^5. */
export function evalQuinticNormalized(uRaw: number): { s: number; ds: number; dds: number } {
  const u = clamp(uRaw, 0, 1);
  const u2 = u * u;
  const u3 = u2 * u;
  const s = 10 * u3 - 15 * u3 * u + 6 * u3 * u2;
  const ds = 30 * u2 - 60 * u3 + 30 * u3 * u;
  const dds = 60 * u - 180 * u2 + 120 * u3;
  return { s, ds, dds };
}

/** Samples smooth joint-space or Cartesian trajectory through ordered joint waypoints. */
export function buildTrajectorySamples(
  joints: readonly DhJointParam[],
  waypointsDeg: readonly number[][],
  durationSec: number,
  profile: TrajectoryProfileKind,
  space: TrajectorySpaceKind,
  lspbBlend = 0.25,
  samplesPerSegment = 24,
): TrajectorySample[] {
  if (waypointsDeg.length < 2) return [];
  const segCount = waypointsDeg.length - 1;
  const segDur = Math.max(0.2, durationSec) / segCount;
  const samples: TrajectorySample[] = [];
  const n = joints.length;

  let prevQ = [...waypointsDeg[0]];

  for (let seg = 0; seg < segCount; seg++) {
    const qA = waypointsDeg[seg];
    const qB = waypointsDeg[seg + 1];
    const pA = forwardKinematics(joints, qA).positions[n];
    const pB = forwardKinematics(joints, qB).positions[n];

    const startIdx = seg === 0 ? 0 : 1;
    for (let step = startIdx; step <= samplesPerSegment; step++) {
      const u = step / samplesPerSegment;
      const evalP = profile === 'quintic' ? evalQuinticNormalized(u) : evalLspbNormalized(u, lspbBlend);
      const timeSec = seg * segDur + u * segDur;

      let qCurr: number[];
      let vel: number[];
      let acc: number[];

      if (space === 'joint') {
        qCurr = qA.map((v, j) => v + (qB[j] - v) * evalP.s);
        vel = qA.map((v, j) => ((qB[j] - v) * evalP.ds) / segDur);
        acc = qA.map((v, j) => ((qB[j] - v) * evalP.dds) / (segDur * segDur));
      } else {
        const tgt: Vec3 = {
          x: pA.x + (pB.x - pA.x) * evalP.s,
          y: pA.y + (pB.y - pA.y) * evalP.s,
          z: pA.z + (pB.z - pA.z) * evalP.s,
        };
        const sol = solveInverseKinematics(joints, prevQ, tgt, {
          solver: 'dls',
          maxIterations: 20,
          tolerance: 0.1,
          nullSpaceBias: true,
        });
        qCurr = sol.qDeg;
        const dtSample = segDur / samplesPerSegment;
        vel = qCurr.map((v, j) => (v - prevQ[j]) / Math.max(1e-4, dtSample));
        acc = vel.map(() => 0);
      }

      prevQ = qCurr;
      const eePos = forwardKinematics(joints, qCurr).positions[n];
      samples.push({ timeSec, qDeg: qCurr, velDegPerSec: vel, accDegPerSecSq: acc, eePos });
    }
  }

  return samples;
}

function segmentCollides(a: Vec3, b: Vec3, obstacles: readonly WorkspaceObstacle[], margin = 0.65): boolean {
  const steps = 10;
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const p: Vec3 = {
      x: a.x + (b.x - a.x) * t,
      y: a.y + (b.y - a.y) * t,
      z: a.z + (b.z - a.z) * t,
    };
    if (p.y < 0.7) return true;
    for (const obs of obstacles) {
      if (
        Math.abs(p.x - obs.center.x) <= obs.halfExtents.x + margin &&
        Math.abs(p.y - obs.center.y) <= obs.halfExtents.y + margin &&
        Math.abs(p.z - obs.center.z) <= obs.halfExtents.z + margin
      ) {
        return true;
      }
    }
  }
  return false;
}

/**
 * 3D Goal-biased RRT* Cartesian path planner with greedy shortcut smoothing.
 */
export function planRrtStarPath(
  startPos: Vec3,
  goalPos: Vec3,
  obstacles: readonly WorkspaceObstacle[] = DEFAULT_ARM_OBSTACLES,
  seed = 101,
  maxNodes = 450,
): { points: Vec3[]; found: boolean } {
  const rng = new SeededRng(seed);
  interface Node {
    pos: Vec3;
    parent: number;
    cost: number;
  }

  const nodes: Node[] = [{ pos: { ...startPos }, parent: -1, cost: 0 }];
  let goalNodeIdx = -1;
  const stepSize = 1.6;
  const rewireRadius = 2.8;

  for (let i = 0; i < maxNodes; i++) {
    const sample: Vec3 =
      rng.next() < 0.22
        ? { ...goalPos }
        : {
            x: rng.range(-15, 15),
            y: rng.range(1.2, 16),
            z: rng.range(-15, 15),
          };

    // Nearest neighbor
    let nearestIdx = 0;
    let nearestDist = Infinity;
    for (let k = 0; k < nodes.length; k++) {
      const d = dist3(nodes[k].pos, sample);
      if (d < nearestDist) {
        nearestDist = d;
        nearestIdx = k;
      }
    }

    const from = nodes[nearestIdx].pos;
    const steerRatio = Math.min(1, stepSize / Math.max(1e-6, nearestDist));
    const candidate: Vec3 = {
      x: from.x + (sample.x - from.x) * steerRatio,
      y: from.y + (sample.y - from.y) * steerRatio,
      z: from.z + (sample.z - from.z) * steerRatio,
    };

    if (segmentCollides(from, candidate, obstacles)) continue;

    // Best parent inside rewire radius
    let bestParent = nearestIdx;
    let bestCost = nodes[nearestIdx].cost + dist3(from, candidate);
    const nearby: number[] = [];

    for (let k = 0; k < nodes.length; k++) {
      const d = dist3(nodes[k].pos, candidate);
      if (d <= rewireRadius) {
        nearby.push(k);
        const c = nodes[k].cost + d;
        if (c < bestCost && !segmentCollides(nodes[k].pos, candidate, obstacles)) {
          bestCost = c;
          bestParent = k;
        }
      }
    }

    const newIdx = nodes.length;
    nodes.push({ pos: candidate, parent: bestParent, cost: bestCost });

    // Rewire neighbors through newIdx if cheaper
    for (const k of nearby) {
      const d = dist3(candidate, nodes[k].pos);
      if (bestCost + d < nodes[k].cost && !segmentCollides(candidate, nodes[k].pos, obstacles)) {
        nodes[k].parent = newIdx;
        nodes[k].cost = bestCost + d;
      }
    }

    if (dist3(candidate, goalPos) <= stepSize && !segmentCollides(candidate, goalPos, obstacles)) {
      goalNodeIdx = nodes.length;
      nodes.push({ pos: { ...goalPos }, parent: newIdx, cost: bestCost + dist3(candidate, goalPos) });
      break;
    }
  }

  if (goalNodeIdx === -1) {
    return { points: [startPos, goalPos], found: false };
  }

  const rawPath: Vec3[] = [];
  let trace = goalNodeIdx;
  while (trace !== -1) {
    rawPath.push(nodes[trace].pos);
    trace = nodes[trace].parent;
  }
  rawPath.reverse();

  // Greedy shortcut smoothing
  const smoothed: Vec3[] = [rawPath[0]];
  let anchor = 0;
  while (anchor < rawPath.length - 1) {
    let furthest = anchor + 1;
    for (let test = rawPath.length - 1; test > anchor + 1; test--) {
      if (!segmentCollides(rawPath[anchor], rawPath[test], obstacles)) {
        furthest = test;
        break;
      }
    }
    smoothed.push(rawPath[furthest]);
    anchor = furthest;
  }

  return { points: smoothed, found: true };
}
