import { Pose2D, SeededRng, clamp } from '@robosim/core-math';
import { SlamWorld } from './environment';

export interface LidarBeam {
  angleRel: number;
  angleWorld: number;
  distance: number;
  hitX: number;
  hitY: number;
  hit: boolean;
}

export interface LidarScanResult {
  beams: LidarBeam[];
  maxRangeM: number;
  fovDeg: 180 | 360;
  /** Normalized 3D point cloud points [x, y_height, z, distNorm, ...] when multiChannel3D enabled. */
  points3D: Float32Array;
}

/** Exact 2D ray-segment intersection test returning param t along unit ray or Infinity. */
function intersectRaySegment(
  rx: number,
  ry: number,
  dx: number,
  dy: number,
  x1: number,
  y1: number,
  x2: number,
  y2: number,
): number {
  const sx = x2 - x1;
  const sy = y2 - y1;
  const denom = dx * sy - dy * sx;
  if (Math.abs(denom) < 1e-9) return Infinity;
  const qpx = x1 - rx;
  const qpy = y1 - ry;
  const t = (qpx * sy - qpy * sx) / denom;
  if (t < 0) return Infinity;
  const u = (qpx * dy - qpy * dx) / denom;
  if (u < 0 || u > 1) return Infinity;
  return t;
}

/** Exact 2D ray-circle intersection test for moving obstacles & humans. */
function intersectRayCircle(
  rx: number,
  ry: number,
  dx: number,
  dy: number,
  cx: number,
  cy: number,
  radius: number,
): number {
  const fx = rx - cx;
  const fy = ry - cy;
  const b = 2 * (fx * dx + fy * dy);
  const c = fx * fx + fy * fy - radius * radius;
  const disc = b * b - 4 * c;
  if (disc < 0) return Infinity;
  const sqrtD = Math.sqrt(disc);
  const t1 = (-b - sqrtD) * 0.5;
  if (t1 >= 0) return t1;
  const t2 = (-b + sqrtD) * 0.5;
  return t2 >= 0 ? t2 : Infinity;
}

export function castLidarScan(
  pose: Pose2D,
  world: SlamWorld,
  rayCount: number,
  fovDeg: 180 | 360,
  noisePct: number,
  rng: SeededRng,
  opts: {
    maxRangeM?: number;
    includeObstacles?: boolean;
    includeHumans?: boolean;
    multiChannel3D?: boolean;
  } = {},
): LidarScanResult {
  const maxRangeM = opts.maxRangeM ?? 11.5;
  const fovRad = (fovDeg * Math.PI) / 180;
  const startAngle = fovDeg === 360 ? -Math.PI : -fovRad / 2;
  const denomRays = fovDeg === 360 ? rayCount : Math.max(1, rayCount - 1);
  const noiseStd = (noisePct / 100) * 0.35;

  const beams: LidarBeam[] = new Array(rayCount);
  const channels = opts.multiChannel3D ? 8 : 1;
  const pts = new Float32Array(rayCount * channels * 4);
  let pPtr = 0;

  for (let i = 0; i < rayCount; i++) {
    const angleRel = startAngle + (i / denomRays) * fovRad;
    const angleWorld = pose.theta + angleRel;
    const dx = Math.cos(angleWorld);
    const dy = Math.sin(angleWorld);

    let minT = maxRangeM;
    let hitWall = false;
    let hitHeight = 1.4;

    for (let w = 0; w < world.walls.length; w++) {
      const seg = world.walls[w];
      const t = intersectRaySegment(pose.x, pose.y, dx, dy, seg.x1, seg.y1, seg.x2, seg.y2);
      if (t < minT) {
        minT = t;
        hitWall = true;
        hitHeight = seg.height ?? 1.4;
      }
    }

    if (opts.includeObstacles) {
      for (const obs of world.dynamicObstacles) {
        const t = intersectRayCircle(pose.x, pose.y, dx, dy, obs.x, obs.y, obs.radius);
        if (t < minT) {
          minT = t;
          hitWall = true;
          hitHeight = 1.0;
        }
      }
    }

    if (opts.includeHumans) {
      for (const h of world.humans) {
        const t = intersectRayCircle(pose.x, pose.y, dx, dy, h.x, h.y, h.radius);
        if (t < minT) {
          minT = t;
          hitWall = true;
          hitHeight = 1.65;
        }
      }
    }

    const noisyDist = hitWall
      ? clamp(minT + rng.gaussian(noiseStd), 0.12, maxRangeM)
      : maxRangeM;
    const hitX = pose.x + dx * noisyDist;
    const hitY = pose.y + dy * noisyDist;

    beams[i] = {
      angleRel,
      angleWorld,
      distance: noisyDist,
      hitX,
      hitY,
      hit: hitWall && noisyDist < maxRangeM - 0.02,
    };

    if (hitWall) {
      const distNorm = clamp(noisyDist / maxRangeM, 0, 1);
      if (!opts.multiChannel3D) {
        pts[pPtr++] = hitX;
        pts[pPtr++] = 0.25;
        pts[pPtr++] = hitY;
        pts[pPtr++] = distNorm;
      } else {
        for (let c = 0; c < 8; c++) {
          const pitch = -0.14 + c * 0.045;
          const elev = 0.28 + Math.tan(pitch) * noisyDist;
          if (elev >= 0.02 && elev <= hitHeight + 0.05) {
            pts[pPtr++] = hitX;
            pts[pPtr++] = elev;
            pts[pPtr++] = hitY;
            pts[pPtr++] = distNorm;
          }
        }
      }
    }
  }

  return {
    beams,
    maxRangeM,
    fovDeg,
    points3D: pts.subarray(0, pPtr),
  };
}
