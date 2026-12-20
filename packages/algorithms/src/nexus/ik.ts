import {
  DEG_TO_RAD,
  DhJointParam,
  RAD_TO_DEG,
  SeededRng,
  Vec3,
  clamp,
  computeLinearJacobian,
  computeManipulability,
  createMatrix,
  cross3,
  dist3,
  dot3,
  forwardKinematics,
  normalize3,
  solveLinearSystem,
  sub3,
  yAxisOf,
} from '@robosim/core-math';

export type IkSolverKind = 'dls' | 'ccd';

export interface WorkspaceObstacle {
  id: string;
  center: Vec3;
  halfExtents: Vec3;
}

export const DEFAULT_ARM_OBSTACLES: WorkspaceObstacle[] = [
  { id: 'pillar-obstacle', center: { x: 4.5, y: 3.2, z: 3.2 }, halfExtents: { x: 1.0, y: 3.2, z: 1.0 } },
];

export interface IkSolveOptions {
  solver: IkSolverKind;
  nullSpaceBias?: boolean;
  downwardToolPitch?: boolean;
  maxIterations?: number;
  dampingLambda?: number;
  tolerance?: number;
  obstacles?: readonly WorkspaceObstacle[];
  safetyStop?: boolean;
}

export interface IkSolveResult {
  qDeg: number[];
  converged: boolean;
  errorDist: number;
  iterations: number;
  solveTimeMs: number;
  collided: boolean;
}

/** Tests whether point p lies inside axis-aligned box expanded by margin. */
function pointInExpandedBox(p: Vec3, box: WorkspaceObstacle, margin: number): boolean {
  return (
    Math.abs(p.x - box.center.x) <= box.halfExtents.x + margin &&
    Math.abs(p.y - box.center.y) <= box.halfExtents.y + margin &&
    Math.abs(p.z - box.center.z) <= box.halfExtents.z + margin
  );
}

/** Checks manipulator links (from joint 2 onward) against floor plane (y < 0.35) and obstacles. */
export function checkArmCollisions(
  joints: readonly DhJointParam[],
  qDeg: readonly number[],
  obstacles: readonly WorkspaceObstacle[] = DEFAULT_ARM_OBSTACLES,
): { collided: boolean; reasons: string[] } {
  const fk = forwardKinematics(joints, qDeg);
  const reasons: string[] = [];

  for (let i = 2; i < fk.positions.length; i++) {
    const pPrev = fk.positions[i - 1];
    const pCurr = fk.positions[i];
    if (pCurr.y < 0.35) {
      reasons.push(`Link ${i} floor violation (y=${pCurr.y.toFixed(2)})`);
    }
    // Sample 4 points along each link capsule
    for (let s = 1; s <= 4; s++) {
      const t = s / 4;
      const sample: Vec3 = {
        x: pPrev.x + (pCurr.x - pPrev.x) * t,
        y: pPrev.y + (pCurr.y - pPrev.y) * t,
        z: pPrev.z + (pCurr.z - pPrev.z) * t,
      };
      if (sample.y < 0.35 && i > 2) {
        reasons.push(`Segment ${i} intersects workbench floor`);
        break;
      }
      for (const box of obstacles) {
        if (pointInExpandedBox(sample, box, 0.45)) {
          reasons.push(`Segment ${i} hits ${box.id}`);
          break;
        }
      }
    }
  }

  return { collided: reasons.length > 0, reasons: Array.from(new Set(reasons)) };
}

export function clampJointsDeg(joints: readonly DhJointParam[], qDeg: number[]): number[] {
  return joints.map((j, i) => clamp(qDeg[i] ?? 0, j.minDeg, j.maxDeg));
}

/**
 * Solves 3D Inverse Kinematics using Damped Least Squares (Levenberg-Marquardt)
 * with analytical Null-Space limit avoidance & optional downward (-Y) tool orientation objective.
 */
export function solveInverseKinematics(
  joints: readonly DhJointParam[],
  initialQDeg: readonly number[],
  targetPos: Vec3,
  opts: IkSolveOptions,
): IkSolveResult {
  const t0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
  const n = joints.length;
  let q = clampJointsDeg(joints, [...initialQDeg]);
  const maxIter = opts.maxIterations ?? (opts.solver === 'dls' ? 75 : 90);
  const tol = opts.tolerance ?? 0.08;
  const lambdaSq = (opts.dampingLambda ?? 0.55) ** 2;

  let finalErr = Infinity;
  let iterUsed = 0;

  if (opts.solver === 'ccd') {
    for (let it = 0; it < maxIter; it++) {
      iterUsed = it + 1;
      const fkCurr = forwardKinematics(joints, q);
      const ee = fkCurr.positions[n];
      finalErr = dist3(ee, targetPos);
      if (finalErr <= tol) break;

      for (let jIdx = n - 1; jIdx >= 0; jIdx--) {
        const fkJ = forwardKinematics(joints, q);
        const pivot = fkJ.positions[jIdx];
        const axis = fkJ.zAxes[jIdx];
        const eePos = fkJ.positions[n];

        const toEe = sub3(eePos, pivot);
        const toTgt = sub3(targetPos, pivot);
        // Project onto plane orthogonal to joint z-axis
        const projEe = normalize3(sub3(toEe, { x: axis.x * dot3(toEe, axis), y: axis.y * dot3(toEe, axis), z: axis.z * dot3(toEe, axis) }));
        const projTgt = normalize3(sub3(toTgt, { x: axis.x * dot3(toTgt, axis), y: axis.y * dot3(toTgt, axis), z: axis.z * dot3(toTgt, axis) }));

        const dot = clamp(dot3(projEe, projTgt), -1, 1);
        const crossVec = cross3(projEe, projTgt);
        const sinAngle = dot3(crossVec, axis);
        const deltaRad = Math.atan2(sinAngle, dot) * 0.72; // damped step for stability
        q[jIdx] = clamp(q[jIdx] + deltaRad * RAD_TO_DEG, joints[jIdx].minDeg, joints[jIdx].maxDeg);
      }

      if (opts.downwardToolPitch && n >= 5) {
        // Gentle bias keeping wrist vertical
        const idx = n - 2;
        q[idx] = clamp(q[idx] + (Math.sin(q[idx] * DEG_TO_RAD) * -2.0), joints[idx].minDeg, joints[idx].maxDeg);
      }
    }
  } else {
    // DLS Jacobian + optional Null-Space secondary objective
    for (let it = 0; it < maxIter; it++) {
      iterUsed = it + 1;
      const { jacobian: J, fk } = computeLinearJacobian(joints, q);
      const ee = fk.positions[n];
      const errVec = sub3(targetPos, ee);
      finalErr = Math.hypot(errVec.x, errVec.y, errVec.z);
      if (finalErr <= tol) break;

      // Adaptive gain near target avoids overshoot
      const gain = finalErr > 2.0 ? 0.85 : 0.95;
      const eScaled = [errVec.x * gain, errVec.y * gain, errVec.z * gain];

      // Build A = J * J^T + lambda^2 * I (3x3)
      const A = createMatrix(3, 3);
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
          let sum = r === c ? lambdaSq : 0;
          for (let k = 0; k < n; k++) {
            sum += J.data[r * n + k] * J.data[c * n + k];
          }
          A.data[r * 3 + c] = sum;
        }
      }

      const rhsSolve = solveLinearSystem(A, eScaled);
      if (!rhsSolve) break;

      // Primary step dq_primary = J^T * rhsSolve (radians)
      const dqPrimary = new Float64Array(n);
      for (let k = 0; k < n; k++) {
        dqPrimary[k] =
          J.data[0 * n + k] * rhsSolve[0] +
          J.data[1 * n + k] * rhsSolve[1] +
          J.data[2 * n + k] * rhsSolve[2];
      }

      // Optional Null-Space secondary gradient (limit avoidance + downward pitch)
      const dqTotal = new Float64Array(dqPrimary);
      if ((opts.nullSpaceBias ?? true) || opts.downwardToolPitch) {
        const gradH = new Float64Array(n);
        if (opts.nullSpaceBias ?? true) {
          for (let k = 0; k < n; k++) {
            const j = joints[k];
            const mid = 0.5 * (j.minDeg + j.maxDeg);
            const span = Math.max(10, j.maxDeg - j.minDeg);
            gradH[k] += -0.18 * ((q[k] - mid) / span);
          }
        }
        if (opts.downwardToolPitch && n >= 5) {
          // Align end-effector axis toward world -Y
          const toolDir = yAxisOf(fk.endEffector);
          gradH[n - 2] += clamp((-1 - toolDir.y) * 0.25, -0.2, 0.2);
        }

        // Compute J * gradH (3x1), solve A * y = J * gradH, subtract J^T * y to project into ker(J)
        const jGrad = [0, 0, 0];
        for (let r = 0; r < 3; r++) {
          for (let k = 0; k < n; k++) jGrad[r] += J.data[r * n + k] * gradH[k];
        }
        const yNull = solveLinearSystem(A, jGrad);
        if (yNull) {
          for (let k = 0; k < n; k++) {
            const proj =
              J.data[0 * n + k] * yNull[0] +
              J.data[1 * n + k] * yNull[1] +
              J.data[2 * n + k] * yNull[2];
            dqTotal[k] += gradH[k] - proj;
          }
        }
      }

      // Clamp max per-iteration joint step to 14 deg for smooth tracking
      for (let k = 0; k < n; k++) {
        const stepDeg = clamp(dqTotal[k] * RAD_TO_DEG, -14, 14);
        q[k] = clamp(q[k] + stepDeg, joints[k].minDeg, joints[k].maxDeg);
      }
    }
  }

  const endFk = forwardKinematics(joints, q);
  finalErr = dist3(endFk.positions[n], targetPos);
  const colCheck = checkArmCollisions(joints, q, opts.obstacles);
  const t1 = typeof performance !== 'undefined' ? performance.now() : Date.now();

  return {
    qDeg: q,
    converged: finalErr <= tol * 2.5,
    errorDist: finalErr,
    iterations: iterUsed,
    solveTimeMs: t1 - t0,
    collided: Boolean(opts.safetyStop && colCheck.collided),
  };
}

export interface WorkspaceSamplePoint {
  pos: Vec3;
  radialDist: number;
  manipulability: number;
}

/**
 * Generates Monte Carlo reachable workspace point cloud (1,400 samples) colored by dexterity & radius.
 */
export function sampleReachabilityCloud(
  joints: readonly DhJointParam[],
  sampleCount = 1400,
  seed = 777,
): WorkspaceSamplePoint[] {
  const rng = new SeededRng(seed);
  const out: WorkspaceSamplePoint[] = [];

  for (let s = 0; s < sampleCount; s++) {
    const q = joints.map((j) => rng.range(j.minDeg, j.maxDeg));
    const { jacobian, fk } = computeLinearJacobian(joints, q);
    const pos = fk.positions[joints.length];
    if (pos.y < 0.1) continue; // Keep above bench plane
    const radialDist = Math.hypot(pos.x, pos.y, pos.z);
    const manip = computeManipulability(jacobian).w;
    out.push({ pos, radialDist, manipulability: manip });
  }
  return out;
}
