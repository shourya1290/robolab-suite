import { DEG_TO_RAD, DhJointParam, Vec3, clamp, cross3, dot3, forwardKinematics, scale3, sub3 } from '@robosim/core-math';

export interface TorqueReport {
  torquesNm: number[];
  maxTorqueNm: number;
  totalLoadKg: number;
}

export interface GraspStabilityReport {
  epsilonScore: number;
  frictionCoeff: number;
  forceClosureValid: boolean;
  normalForceN: number;
  slipRatio: number;
}

/**
 * Computes static + dynamic joint torques via recursive outward kinematics + backward wrench projection:
 * tau_i = z_i^T * sum_{k=i..N} ( (r_{k,com} - p_i) x (-m_k * g_vec) ) + I_eff * qdd_i + damping * qd_i.
 */
export function computeJointTorquesNm(
  joints: readonly DhJointParam[],
  qDeg: readonly number[],
  qdDegPerSec: readonly number[] = [],
  qddDegPerSecSq: readonly number[] = [],
  payloadMassKg = 0,
  gravityY = -9.81,
): TorqueReport {
  const n = joints.length;
  const fk = forwardKinematics(joints, qDeg);
  const gVec: Vec3 = { x: 0, y: gravityY, z: 0 };
  const torquesNm = new Array<number>(n).fill(0);
  const linkLengthScale = 0.08; // Convert abstract scene units (~10 units -> ~0.8 m industrial arm)

  for (let i = 0; i < n; i++) {
    const pi = fk.positions[i];
    const zi = fk.zAxes[i];
    let wrenchMoment: Vec3 = { x: 0, y: 0, z: 0 };

    // Link weights downstream of joint i
    for (let k = i; k < n; k++) {
      const m = joints[k].massKg ?? 2.5;
      const pkStart = fk.positions[k];
      const pkEnd = fk.positions[k + 1];
      const com: Vec3 = {
        x: 0.5 * (pkStart.x + pkEnd.x),
        y: 0.5 * (pkStart.y + pkEnd.y),
        z: 0.5 * (pkStart.z + pkEnd.z),
      };
      const r = scale3(sub3(com, pi), linkLengthScale);
      const force = scale3(gVec, m); // Force vector pointing along gravity
      // Reaction torque must oppose gravity: tau = - r x F_grav
      const mVec = cross3(r, force);
      wrenchMoment = {
        x: wrenchMoment.x - mVec.x,
        y: wrenchMoment.y - mVec.y,
        z: wrenchMoment.z - mVec.z,
      };
    }

    // Carried payload wrench at TCP
    if (payloadMassKg > 0) {
      const rPayload = scale3(sub3(fk.positions[n], pi), linkLengthScale);
      const fPayload = scale3(gVec, payloadMassKg);
      const mp = cross3(rPayload, fPayload);
      wrenchMoment = {
        x: wrenchMoment.x - mp.x,
        y: wrenchMoment.y - mp.y,
        z: wrenchMoment.z - mp.z,
      };
    }

    const qd = (qdDegPerSec[i] ?? 0) * DEG_TO_RAD;
    const qdd = (qddDegPerSecSq[i] ?? 0) * DEG_TO_RAD;
    const inertiaEff = (joints[i].massKg ?? 2.5) * 0.14 + payloadMassKg * (i < 3 ? 0.18 : 0.03);
    const tau = dot3(zi, wrenchMoment) + inertiaEff * qdd + 1.2 * qd;
    torquesNm[i] = Number(tau.toFixed(2));
  }

  let maxTorqueNm = 0;
  for (const t of torquesNm) maxTorqueNm = Math.max(maxTorqueNm, Math.abs(t));

  return { torquesNm, maxTorqueNm, totalLoadKg: payloadMassKg };
}

/**
 * Evaluates Coulomb friction cone & grasp quality metric epsilon for carried industrial payloads.
 */
export function computeGraspStability(
  payloadMassKg: number,
  toolUpAlignmentDot: number, // dot(endEffectorY, worldDown) in [-1, 1]
  frictionCoeff = 0.65,
  eeAccelMag = 0,
): GraspStabilityReport {
  const gravityForce = Math.max(0.5, payloadMassKg * (9.81 + eeAccelMag * 0.4));
  const gripClampingN = Math.max(40, payloadMassKg * 24);
  const availableFriction = 2 * frictionCoeff * gripClampingN;
  const slipRatio = gravityForce / availableFriction;
  const orientationPenalty = 1 - Math.max(0, 1 - Math.abs(toolUpAlignmentDot)) * 0.25;
  const epsilonScore = clamp((1 - slipRatio * 0.6) * orientationPenalty, 0.05, 0.96);
  const forceClosureValid = slipRatio < 0.85 && epsilonScore >= 0.45;

  return {
    epsilonScore: Number(epsilonScore.toFixed(2)),
    frictionCoeff,
    forceClosureValid,
    normalForceN: Number(gripClampingN.toFixed(1)),
    slipRatio: Number(slipRatio.toFixed(3)),
  };
}
