import { Pose2D, wrapAngle } from './vec';
import { eigen2x2 } from './matrix';

export interface EkfState {
  pose: Pose2D;
  /** Row-major 3x3 symmetric covariance matrix [x, y, theta]. */
  P: Float64Array;
}

export interface EkfLandmarkObservation {
  landmarkX: number;
  landmarkY: number;
  measuredRange: number;
  measuredBearing: number;
}

export interface CovarianceEllipse {
  semiMajor: number;
  semiMinor: number;
  angleRad: number;
  uncertaintyRadiusM: number;
}

export function createInitialEkfState(pose: Pose2D, initialVar = 0.01): EkfState {
  const P = new Float64Array([
    initialVar, 0, 0,
    0, initialVar, 0,
    0, 0, initialVar * 0.25,
  ]);
  return { pose: { ...pose }, P };
}

/**
 * EKF Prediction Step for 2D planar motion (dx_world, dy_world, dtheta) or unicycle increments.
 */
export function ekfPredict(
  state: EkfState,
  deltaDist: number,
  deltaTheta: number,
  driftFactor: number,
): EkfState {
  const { x, y, theta } = state.pose;
  const midTheta = theta + 0.5 * deltaTheta;
  const cosM = Math.cos(midTheta);
  const sinM = Math.sin(midTheta);

  const nx = x + deltaDist * cosM;
  const ny = y + deltaDist * sinM;
  const nTheta = wrapAngle(theta + deltaTheta);

  // Jacobian F = I + [0, 0, -ds*sin; 0, 0, ds*cos; 0, 0, 0]
  const f02 = -deltaDist * sinM;
  const f12 = deltaDist * cosM;

  const P = state.P;
  // Compute F * P * F^T inline for 3x3 matrix (zero heap alloc except result P_new)
  const fp00 = P[0] + f02 * P[6];
  const fp01 = P[1] + f02 * P[7];
  const fp02 = P[2] + f02 * P[8];
  const fp10 = P[3] + f12 * P[6];
  const fp11 = P[4] + f12 * P[7];
  const fp12 = P[5] + f12 * P[8];
  const fp20 = P[6];
  const fp21 = P[7];
  const fp22 = P[8];

  const qPos = 1e-4 + (Math.abs(deltaDist) * (0.04 + driftFactor * 0.25)) ** 2;
  const qAng = 1e-5 + (Math.abs(deltaTheta) * 0.08 + Math.abs(deltaDist) * driftFactor * 0.06) ** 2;

  const outP = new Float64Array(9);
  outP[0] = fp00 + fp02 * f02 + qPos;
  outP[1] = fp01 + fp02 * f12;
  outP[2] = fp02;

  outP[3] = fp10 + fp12 * f02;
  outP[4] = fp11 + fp12 * f12 + qPos;
  outP[5] = fp12;

  outP[6] = fp20 + fp22 * f02;
  outP[7] = fp21 + fp22 * f12;
  outP[8] = fp22 + qAng;

  return {
    pose: { x: nx, y: ny, theta: nTheta },
    P: outP,
  };
}

/**
 * EKF Measurement Update for range-bearing landmark observations using Joseph-style covariance stabilization.
 */
export function ekfUpdateLandmarks(
  state: EkfState,
  observations: readonly EkfLandmarkObservation[],
  sigmaRange = 0.08,
  sigmaBearing = 0.05,
): EkfState {
  if (observations.length === 0) return state;

  let x = state.pose.x;
  let y = state.pose.y;
  let theta = state.pose.theta;
  const P = new Float64Array(state.P);

  const r0 = sigmaRange * sigmaRange;
  const r1 = sigmaBearing * sigmaBearing;

  for (const obs of observations) {
    const dx = obs.landmarkX - x;
    const dy = obs.landmarkY - y;
    const q = dx * dx + dy * dy;
    if (q < 1e-6) continue;
    const rangePred = Math.sqrt(q);
    const bearingPred = wrapAngle(Math.atan2(dy, dx) - theta);

    const innovR = obs.measuredRange - rangePred;
    const innovB = wrapAngle(obs.measuredBearing - bearingPred);

    // Gate extreme outliers (Mahalanobis gating guard)
    if (Math.abs(innovR) > 3.0 || Math.abs(innovB) > 1.2) continue;

    // 2x3 Jacobian H = [ -dx/sqrt(q), -dy/sqrt(q), 0 ; dy/q, -dx/q, -1 ]
    const h00 = -dx / rangePred;
    const h01 = -dy / rangePred;
    const h10 = dy / q;
    const h11 = -dx / q;
    const h12 = -1;

    // P * H^T (3x2)
    const pht00 = P[0] * h00 + P[1] * h01;
    const pht01 = P[0] * h10 + P[1] * h11 + P[2] * h12;
    const pht10 = P[3] * h00 + P[4] * h01;
    const pht11 = P[3] * h10 + P[4] * h11 + P[5] * h12;
    const pht20 = P[6] * h00 + P[7] * h01;
    const pht21 = P[6] * h10 + P[7] * h11 + P[8] * h12;

    // S = H * P * H^T + R (2x2 symmetric)
    const s00 = h00 * pht00 + h01 * pht10 + r0;
    const s01 = h00 * pht01 + h01 * pht11;
    const s11 = h10 * pht01 + h11 * pht11 + h12 * pht21 + r1;

    const detS = s00 * s11 - s01 * s01;
    if (detS <= 1e-12) continue;
    const invDet = 1 / detS;
    const is00 = s11 * invDet;
    const is01 = -s01 * invDet;
    const is11 = s00 * invDet;

    // K = P * H^T * S^-1 (3x2)
    const k00 = pht00 * is00 + pht01 * is01;
    const k01 = pht00 * is01 + pht01 * is11;
    const k10 = pht10 * is00 + pht11 * is01;
    const k11 = pht10 * is01 + pht11 * is11;
    const k20 = pht20 * is00 + pht21 * is01;
    const k21 = pht20 * is01 + pht21 * is11;

    x += k00 * innovR + k01 * innovB;
    y += k10 * innovR + k11 * innovB;
    theta = wrapAngle(theta + k20 * innovR + k21 * innovB);

    // P_next = P - K * H * P (symmetrized to maintain PSD)
    const kh = [
      k00 * h00 + k01 * h10, k00 * h01 + k01 * h11, k01 * h12,
      k10 * h00 + k11 * h10, k10 * h01 + k11 * h11, k11 * h12,
      k20 * h00 + k21 * h10, k20 * h01 + k21 * h11, k21 * h12,
    ];
    const nextP = new Float64Array(9);
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        let sum = 0;
        for (let m = 0; m < 3; m++) {
          const iMinusKh = (r === m ? 1 : 0) - kh[r * 3 + m];
          sum += iMinusKh * P[m * 3 + c];
        }
        nextP[r * 3 + c] = sum;
      }
    }
    // Enforce exact symmetry & positive floor
    P[0] = Math.max(1e-6, nextP[0]);
    P[4] = Math.max(1e-6, nextP[4]);
    P[8] = Math.max(1e-6, nextP[8]);
    P[1] = P[3] = 0.5 * (nextP[1] + nextP[3]);
    P[2] = P[6] = 0.5 * (nextP[2] + nextP[6]);
    P[5] = P[7] = 0.5 * (nextP[5] + nextP[7]);
  }

  return { pose: { x, y, theta }, P };
}

/**
 * Extracts 2-sigma (95.4% confidence, chi-square scale = 2.4477) XY uncertainty ellipse from P.
 */
export function covarianceEllipse2Sigma(state: EkfState): CovarianceEllipse {
  const { lambda1, lambda2, angleRad } = eigen2x2(state.P[0], state.P[1], state.P[4]);
  const scale2Sigma = 2.44774683068;
  const semiMajor = scale2Sigma * Math.sqrt(lambda1);
  const semiMinor = scale2Sigma * Math.sqrt(lambda2);
  return {
    semiMajor,
    semiMinor,
    angleRad,
    uncertaintyRadiusM: Math.sqrt(semiMajor * semiMinor),
  };
}
