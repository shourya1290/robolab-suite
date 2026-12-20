import { Pose2D, SeededRng, clamp, wrapAngle } from '@robosim/core-math';
import { SlamWorld, resolveRobotCollisions } from './environment';

export type DriveModel = 'differential' | 'ackermann' | 'holonomic';

export interface RobotCommand {
  /** Forward/reverse normalized [-1, 1] or m/s depending on context. */
  forward: number;
  /** Turn/steer normalized [-1, 1] (left = +1, right = -1). */
  turn: number;
  /** Lateral strafe [-1, 1] used only in holonomic mode. */
  strafe?: number;
}

export interface RobotStepOutput {
  truePose: Pose2D;
  odomPose: Pose2D;
  deltaDist: number;
  deltaTheta: number;
  linearVelMps: number;
  angularVelRadps: number;
  collided: boolean;
}

/**
 * Integrates one fixed timestep of Differential, Ackermann, or Holonomic kinematics
 * against world walls plus configurable odometry drift.
 */
export function stepSlamRobot(
  truePose: Pose2D,
  odomPose: Pose2D,
  cmd: RobotCommand,
  model: DriveModel,
  speedSetting: number, // 1..15
  driftPct: number,     // 0..100
  dt: number,
  world: SlamWorld,
  rng: SeededRng,
  opts: {
    robotRadius?: number;
    includeObstacles?: boolean;
    includeHumans?: boolean;
  } = {},
): RobotStepOutput {
  const maxSpeedMps = 0.45 + speedSetting * 0.25; // ~0.7 to 4.2 m/s
  const maxYawRate = 1.4 + speedSetting * 0.14;
  const radius = opts.robotRadius ?? 0.36;

  let vxLocal = clamp(cmd.forward, -1, 1) * maxSpeedMps;
  let vyLocal = 0;
  let omega = clamp(cmd.turn, -1, 1) * maxYawRate;

  if (model === 'ackermann') {
    const steerAngle = clamp(cmd.turn, -1, 1) * 0.62; // ~35.5 deg max steering
    const wheelbase = 0.55;
    omega = (vxLocal / wheelbase) * Math.tan(steerAngle);
  } else if (model === 'holonomic') {
    vyLocal = clamp(cmd.strafe ?? 0, -1, 1) * maxSpeedMps * 0.85;
  }

  const dThetaTrue = omega * dt;
  const midTheta = truePose.theta + 0.5 * dThetaTrue;
  const cosM = Math.cos(midTheta);
  const sinM = Math.sin(midTheta);

  const dxWorld = (vxLocal * cosM - vyLocal * sinM) * dt;
  const dyWorld = (vxLocal * sinM + vyLocal * cosM) * dt;

  const candidateTrue: Pose2D = {
    x: truePose.x + dxWorld,
    y: truePose.y + dyWorld,
    theta: wrapAngle(truePose.theta + dThetaTrue),
  };

  const resolved = resolveRobotCollisions(
    candidateTrue,
    radius,
    world,
    opts.includeObstacles ?? false,
    opts.includeHumans ?? false,
  );

  const actualDx = resolved.pose.x - truePose.x;
  const actualDy = resolved.pose.y - truePose.y;
  const actualDist = Math.hypot(actualDx, actualDy) * (vxLocal < 0 && Math.abs(vyLocal) < 1e-4 ? -1 : 1);

  // Odometry receives multiplicative scale bias + Gaussian slip noise proportional to driftPct
  const driftNorm = clamp(driftPct, 0, 100) / 100;
  const distScaleBias = 1 + driftNorm * 0.14;
  const yawBiasPerM = driftNorm * 0.28;
  const odomDist =
    actualDist * distScaleBias + rng.gaussian(Math.abs(actualDist) * driftNorm * 0.12);
  const odomDTheta =
    dThetaTrue * (1 + driftNorm * 0.08) +
    Math.abs(actualDist) * yawBiasPerM +
    rng.gaussian(Math.abs(actualDist) * driftNorm * 0.08 + Math.abs(dThetaTrue) * driftNorm * 0.08);

  const odomMid = odomPose.theta + 0.5 * odomDTheta;
  const nextOdom: Pose2D = {
    x: odomPose.x + odomDist * Math.cos(odomMid) + (model === 'holonomic' ? vyLocal * dt * Math.cos(odomMid + Math.PI / 2) : 0),
    y: odomPose.y + odomDist * Math.sin(odomMid) + (model === 'holonomic' ? vyLocal * dt * Math.sin(odomMid + Math.PI / 2) : 0),
    theta: wrapAngle(odomPose.theta + odomDTheta),
  };

  return {
    truePose: resolved.pose,
    odomPose: nextOdom,
    deltaDist: odomDist,
    deltaTheta: odomDTheta,
    linearVelMps: Math.hypot(actualDx, actualDy) / Math.max(1e-6, dt),
    angularVelRadps: omega,
    collided: resolved.collided,
  };
}
