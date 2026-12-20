import {
  DEG_TO_RAD,
  Mat4,
  Vec3,
  cross3,
  identity4,
  mul4,
  normalize3,
  sub3,
  translationOf,
  zAxisOf,
} from './vec';
import {
  DenseMatrix,
  createMatrix,
  determinant,
  matmul,
  symmetricEigenvalues,
  transposeMatrix,
} from './matrix';

export interface DhJointParam {
  /** Joint angle offset in degrees. */
  thetaOffsetDeg: number;
  /** Link offset d along Z (scene units). */
  d: number;
  /** Link length a along X (scene units). */
  a: number;
  /** Link twist alpha in degrees. */
  alphaDeg: number;
  /** Lower joint limit in degrees. */
  minDeg: number;
  /** Upper joint limit in degrees. */
  maxDeg: number;
  /** Link mass in kg for Newton-Euler torque calculation. */
  massKg?: number;
}

export interface ForwardKinematicsResult {
  /** Frame transforms [T0_0 (I), T0_1, ..., T0_N]. Length = joints.length + 1. */
  frames: Mat4[];
  /** World origin of each frame (index 0 = base origin, index N = end-effector). */
  positions: Vec3[];
  /** Z-axis unit vector of each joint frame in world coordinates. */
  zAxes: Vec3[];
  /** End-effector transform T0_N. */
  endEffector: Mat4;
}

export interface ManipulabilityReport {
  /** Yoshikawa w = sqrt(max(0, det(Jv * Jv^T))). */
  w: number;
  detJJt: number;
  /** Condition number sigma_max / sigma_min of Jv (capped at 999 for near-singular poses). */
  conditionNumber: number;
  singular: boolean;
}

/**
 * Standard Denavit-Hartenberg homogeneous transform A_i = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha).
 * Uses robotics standard Z-up convention internally, OR scene Y-up convention if base transform is applied.
 */
export function dhTransform(thetaRad: number, d: number, a: number, alphaRad: number): Mat4 {
  const ct = Math.cos(thetaRad);
  const st = Math.sin(thetaRad);
  const ca = Math.cos(alphaRad);
  const sa = Math.sin(alphaRad);

  return [
    ct, -st * ca, st * sa, a * ct,
    st, ct * ca, -ct * sa, a * st,
    0, sa, ca, d,
    0, 0, 0, 1,
  ];
}

/** Base rotation converting standard DH Z-up into Three.js Y-up workspace coordinates (rotate -90 deg around X). */
export const Y_UP_BASE_TRANSFORM: Mat4 = [
  1, 0, 0, 0,
  0, 0, 1, 0,
  0, -1, 0, 0,
  0, 0, 0, 1,
];

/**
 * Computes Forward Kinematics for an N-DOF serial revolute manipulator.
 * @param joints DH parameters per joint (length 2..6).
 * @param qDeg Joint variables in degrees (same length as joints).
 * @param baseTransform Optional base frame (defaults to Three.js Y-up transform).
 */
export function forwardKinematics(
  joints: readonly DhJointParam[],
  qDeg: readonly number[],
  baseTransform: Mat4 = Y_UP_BASE_TRANSFORM,
): ForwardKinematicsResult {
  const n = joints.length;
  const frames: Mat4[] = [baseTransform];
  const positions: Vec3[] = [translationOf(baseTransform)];
  const zAxes: Vec3[] = [normalize3(zAxisOf(baseTransform))];

  let acc = baseTransform;
  for (let i = 0; i < n; i++) {
    const j = joints[i];
    const theta = ((qDeg[i] ?? 0) + j.thetaOffsetDeg) * DEG_TO_RAD;
    const alpha = j.alphaDeg * DEG_TO_RAD;
    acc = mul4(acc, dhTransform(theta, j.d, j.a, alpha));
    frames.push(acc);
    positions.push(translationOf(acc));
    zAxes.push(normalize3(zAxisOf(acc)));
  }

  return {
    frames,
    positions,
    zAxes,
    endEffector: frames[n] ?? identity4(),
  };
}

/**
 * Computes analytical 3xN linear positional geometric Jacobian Jv(q) with respect to radians!
 * Column i = z_i x (p_e - p_i).
 */
export function computeLinearJacobian(
  joints: readonly DhJointParam[],
  qDeg: readonly number[],
  baseTransform: Mat4 = Y_UP_BASE_TRANSFORM,
): { jacobian: DenseMatrix; fk: ForwardKinematicsResult } {
  const fk = forwardKinematics(joints, qDeg, baseTransform);
  const n = joints.length;
  const pe = fk.positions[n];
  const J = createMatrix(3, n);

  for (let i = 0; i < n; i++) {
    const zi = fk.zAxes[i];
    const pi = fk.positions[i];
    const col = cross3(zi, sub3(pe, pi));
    J.data[0 * n + i] = col.x;
    J.data[1 * n + i] = col.y;
    J.data[2 * n + i] = col.z;
  }
  return { jacobian: J, fk };
}

/**
 * Computes analytical 6xN spatial geometric Jacobian [Jv; Jw] with respect to radians.
 */
export function computeSpatialJacobian(
  joints: readonly DhJointParam[],
  qDeg: readonly number[],
  baseTransform: Mat4 = Y_UP_BASE_TRANSFORM,
): { jacobian: DenseMatrix; fk: ForwardKinematicsResult } {
  const fk = forwardKinematics(joints, qDeg, baseTransform);
  const n = joints.length;
  const pe = fk.positions[n];
  const J = createMatrix(6, n);

  for (let i = 0; i < n; i++) {
    const zi = fk.zAxes[i];
    const pi = fk.positions[i];
    const vCol = cross3(zi, sub3(pe, pi));
    J.data[0 * n + i] = vCol.x;
    J.data[1 * n + i] = vCol.y;
    J.data[2 * n + i] = vCol.z;
    J.data[3 * n + i] = zi.x;
    J.data[4 * n + i] = zi.y;
    J.data[5 * n + i] = zi.z;
  }
  return { jacobian: J, fk };
}

/**
 * Computes Yoshikawa manipulability and condition number from positional Jacobian Jv (3xN).
 */
export function computeManipulability(Jv: DenseMatrix): ManipulabilityReport {
  const Jt = transposeMatrix(Jv);
  const JJt = matmul(Jv, Jt);
  const detRaw = determinant(JJt);
  const detJJt = Math.max(0, detRaw);
  const w = Math.sqrt(detJJt);

  const eig = symmetricEigenvalues(JJt);
  const minEig = Math.max(1e-9, eig[0]);
  const maxEig = Math.max(1e-9, eig[eig.length - 1]);
  const cond = Math.min(999, Math.sqrt(maxEig / minEig));

  return {
    w,
    detJJt,
    conditionNumber: cond,
    singular: w < 0.25 || cond > 45,
  };
}
