import { describe, expect, it } from 'vitest';
import {
  DEG_TO_RAD,
  FixedTimestepLoop,
  SeededRng,
  computeLinearJacobian,
  computeManipulability,
  covarianceEllipse2Sigma,
  createInitialEkfState,
  dhTransform,
  ekfPredict,
  ekfUpdateLandmarks,
  forwardKinematics,
  identity4,
  invertSE3,
  mul4,
} from '../src';

describe('@robosim/core-math', () => {
  it('SeededRng produces deterministic sequences and finite gaussians', () => {
    const a = new SeededRng(99);
    const b = new SeededRng(99);
    const seqA = Array.from({ length: 10 }, () => a.next());
    const seqB = Array.from({ length: 10 }, () => b.next());
    expect(seqA).toEqual(seqB);

    const g = a.gaussian(0.5);
    expect(Number.isFinite(g)).toBe(true);
  });

  it('SE(3) transform inversion satisfies T * T^-1 = I', () => {
    const t = dhTransform(35 * DEG_TO_RAD, 2.4, 5.1, -90 * DEG_TO_RAD);
    const tInv = invertSE3(t);
    const prod = mul4(t, tInv);
    const id = identity4();
    for (let i = 0; i < 16; i++) {
      expect(prod[i]).toBeCloseTo(id[i], 9);
    }
  });

  it('Analytical 3xN linear Jacobian matches finite-difference derivatives', () => {
    const joints = [
      { thetaOffsetDeg: 0, d: 3, a: 0, alphaDeg: 90, minDeg: -180, maxDeg: 180 },
      { thetaOffsetDeg: 90, d: 0, a: 7, alphaDeg: 0, minDeg: -120, maxDeg: 120 },
      { thetaOffsetDeg: 0, d: 0, a: 6, alphaDeg: 0, minDeg: -140, maxDeg: 140 },
      { thetaOffsetDeg: 0, d: 1.5, a: 0, alphaDeg: 90, minDeg: -180, maxDeg: 180 },
    ];
    const q = [18, 25, -45, 12];
    const { jacobian, fk } = computeLinearJacobian(joints, q);
    const baseEe = fk.positions[joints.length];
    const epsRad = 1e-5;
    const epsDeg = (epsRad * 180) / Math.PI;

    for (let i = 0; i < joints.length; i++) {
      const qPlus = [...q];
      qPlus[i] += epsDeg;
      const eePlus = forwardKinematics(joints, qPlus).positions[joints.length];
      const fdX = (eePlus.x - baseEe.x) / epsRad;
      const fdY = (eePlus.y - baseEe.y) / epsRad;
      const fdZ = (eePlus.z - baseEe.z) / epsRad;

      expect(jacobian.data[0 * joints.length + i]).toBeCloseTo(fdX, 3);
      expect(jacobian.data[1 * joints.length + i]).toBeCloseTo(fdY, 3);
      expect(jacobian.data[2 * joints.length + i]).toBeCloseTo(fdZ, 3);
    }

    const manip = computeManipulability(jacobian);
    expect(manip.w).toBeGreaterThan(0);
    expect(manip.conditionNumber).toBeGreaterThanOrEqual(1);
  });

  it('EKF prediction grows covariance and landmark measurement reduces it', () => {
    let ekf = createInitialEkfState({ x: 0, y: 0, theta: 0 }, 0.05);
    const initialRad = covarianceEllipse2Sigma(ekf).uncertaintyRadiusM;

    for (let i = 0; i < 10; i++) {
      ekf = ekfPredict(ekf, 0.25, 0.02, 0.4);
    }
    const afterPredictRad = covarianceEllipse2Sigma(ekf).uncertaintyRadiusM;
    expect(afterPredictRad).toBeGreaterThan(initialRad);

    const updated = ekfUpdateLandmarks(ekf, [
      { landmarkX: 5, landmarkY: 0, measuredRange: Math.hypot(5 - ekf.pose.x, -ekf.pose.y), measuredBearing: Math.atan2(-ekf.pose.y, 5 - ekf.pose.x) - ekf.pose.theta },
      { landmarkX: 0, landmarkY: 5, measuredRange: Math.hypot(-ekf.pose.x, 5 - ekf.pose.y), measuredBearing: Math.atan2(5 - ekf.pose.y, -ekf.pose.x) - ekf.pose.theta },
    ]);
    const afterUpdateRad = covarianceEllipse2Sigma(updated).uncertaintyRadiusM;
    expect(afterUpdateRad).toBeLessThan(afterPredictRad);
  });

  it('FixedTimestepLoop steps deterministically regardless of jitter', () => {
    const loop = new FixedTimestepLoop(60);
    let ticks = 0;
    loop.advance(0.05, () => { ticks++; }, 1);
    expect(ticks).toBe(3); // 0.05 / (1/60) = 3 exact steps
  });
});
