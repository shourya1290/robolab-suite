import { Pose2D, SeededRng, Vec2, clamp } from '@robosim/core-math';

export type SlamMapPreset = 'random' | 'maze' | 'warehouse' | 'office' | 'lshape' | 'open';

export interface WallSegment {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
  height?: number;
  custom?: boolean;
}

export interface DynamicObstacle {
  id: string;
  x: number;
  y: number;
  radius: number;
  vx: number;
  vy: number;
}

export interface DynamicHuman {
  id: string;
  x: number;
  y: number;
  radius: number;
  heading: number;
  speed: number;
  waypoints: Vec2[];
  wpIndex: number;
}

export interface Landmark2D {
  id: number;
  x: number;
  y: number;
}

export interface SlamWorld {
  sizeM: number; // e.g. 20m x 20m (-10..+10)
  halfSizeM: number;
  preset: SlamMapPreset;
  walls: WallSegment[];
  dynamicObstacles: DynamicObstacle[];
  humans: DynamicHuman[];
  landmarks: Landmark2D[];
  startPose: Pose2D;
}

function addBoxWalls(walls: WallSegment[], cx: number, cy: number, w: number, h: number, height = 1.4): void {
  const hw = w / 2;
  const hh = h / 2;
  walls.push(
    { x1: cx - hw, y1: cy - hh, x2: cx + hw, y2: cy - hh, height },
    { x1: cx + hw, y1: cy - hh, x2: cx + hw, y2: cy + hh, height },
    { x1: cx + hw, y1: cy + hh, x2: cx - hw, y2: cy + hh, height },
    { x1: cx - hw, y1: cy + hh, x2: cx - hw, y2: cy - hh, height },
  );
}

/** Closest point on segment AB to P, plus squared distance. */
export function pointToSegmentDistSq(px: number, py: number, s: WallSegment): {
  distSq: number;
  cx: number;
  cy: number;
} {
  const dx = s.x2 - s.x1;
  const dy = s.y2 - s.y1;
  const lenSq = dx * dx + dy * dy;
  let t = 0;
  if (lenSq > 1e-12) {
    t = clamp(((px - s.x1) * dx + (py - s.y1) * dy) / lenSq, 0, 1);
  }
  const cx = s.x1 + t * dx;
  const cy = s.y1 + t * dy;
  const rx = px - cx;
  const ry = py - cy;
  return { distSq: rx * rx + ry * ry, cx, cy };
}

function isClearOfWalls(x: number, y: number, walls: readonly WallSegment[], minClearance = 1.2): boolean {
  const minSq = minClearance * minClearance;
  for (const w of walls) {
    if (pointToSegmentDistSq(x, y, w).distSq < minSq) return false;
  }
  return true;
}

export function createSlamWorld(preset: SlamMapPreset, seed = 42, sizeM = 20): SlamWorld {
  const rng = new SeededRng(seed);
  const hs = sizeM / 2;
  const walls: WallSegment[] = [
    { x1: -hs, y1: -hs, x2: hs, y2: -hs, height: 1.8 },
    { x1: hs, y1: -hs, x2: hs, y2: hs, height: 1.8 },
    { x1: hs, y1: hs, x2: -hs, y2: hs, height: 1.8 },
    { x1: -hs, y1: hs, x2: -hs, y2: -hs, height: 1.8 },
  ];

  let startPose: Pose2D = { x: 0, y: 0, theta: 0 };

  if (preset === 'random') {
    for (let i = 0; i < 14; i++) {
      const cx = rng.range(-hs + 2.5, hs - 2.5);
      const cy = rng.range(-hs + 2.5, hs - 2.5);
      if (Math.hypot(cx, cy) < 2.2) continue;
      if (rng.next() < 0.5) {
        addBoxWalls(walls, cx, cy, rng.range(1.1, 2.4), rng.range(1.1, 2.4));
      } else {
        const len = rng.range(2.0, 4.2);
        const ang = rng.range(0, Math.PI);
        walls.push({
          x1: cx - 0.5 * len * Math.cos(ang),
          y1: cy - 0.5 * len * Math.sin(ang),
          x2: cx + 0.5 * len * Math.cos(ang),
          y2: cy + 0.5 * len * Math.sin(ang),
          height: 1.4,
        });
      }
    }
  } else if (preset === 'maze') {
    const corridors = [
      [-6.5, -7, -6.5, 4],
      [-6.5, 4, -2, 4],
      [-2.5, -10, -2.5, -1],
      [-2.5, -1, 3.5, -1],
      [2, -6.5, 7, -6.5],
      [2, -6.5, 2, 1.5],
      [6, -3, 6, 6.5],
      [-6.5, 7, 4.5, 7],
      [-0.5, 3, -0.5, 7],
      [4.5, 2.5, 10, 2.5],
    ];
    for (const [x1, y1, x2, y2] of corridors) {
      walls.push({ x1, y1, x2, y2, height: 1.6 });
    }
    startPose = { x: -8.2, y: -8.2, theta: 0 };
  } else if (preset === 'warehouse') {
    for (const x of [-5.5, -1.5, 2.5, 6.5]) {
      addBoxWalls(walls, x, -4.5, 1.8, 5.2, 2.0);
      addBoxWalls(walls, x, 4.5, 1.8, 5.2, 2.0);
    }
    startPose = { x: -8.2, y: 0, theta: 0 };
  } else if (preset === 'office') {
    // 4 quadrant rooms with wide doorways into central corridor
    walls.push(
      { x1: -10, y1: -2.2, x2: -4.2, y2: -2.2, height: 1.6 },
      { x1: -2.2, y1: -2.2, x2: 2.2, y2: -2.2, height: 1.6 },
      { x1: 4.2, y1: -2.2, x2: 10, y2: -2.2, height: 1.6 },
      { x1: -10, y1: 2.2, x2: -4.2, y2: 2.2, height: 1.6 },
      { x1: -2.2, y1: 2.2, x2: 2.2, y2: 2.2, height: 1.6 },
      { x1: 4.2, y1: 2.2, x2: 10, y2: 2.2, height: 1.6 },
      { x1: 0, y1: -10, x2: 0, y2: -4.5, height: 1.6 },
      { x1: 0, y1: 4.5, x2: 0, y2: 10, height: 1.6 },
    );
    addBoxWalls(walls, -6, -6, 1.6, 1.4, 1.0);
    addBoxWalls(walls, 6, 6, 1.8, 1.4, 1.0);
    startPose = { x: -7.8, y: 0, theta: 0 };
  } else if (preset === 'lshape') {
    addBoxWalls(walls, 4.5, 4.5, 11, 11, 1.8);
    addBoxWalls(walls, -5.5, -5.5, 2.2, 2.2, 1.3);
    addBoxWalls(walls, -5.0, 4.5, 1.8, 2.6, 1.3);
    addBoxWalls(walls, 4.5, -5.5, 2.4, 1.8, 1.3);
    startPose = { x: -7.5, y: -2.0, theta: Math.PI / 4 };
  } else {
    // open field + 2 subtle calibration pillars
    addBoxWalls(walls, -4.5, 4.5, 1.1, 1.1, 1.3);
    addBoxWalls(walls, 5.0, -4.5, 1.1, 1.1, 1.3);
    startPose = { x: 0, y: 0, theta: 0 };
  }

  // Deterministic landmarks derived from interior wall endpoints for EKF range-bearing fusion
  const landmarks: Landmark2D[] = [];
  const seenKey = new Set<string>();
  let lid = 0;
  for (const w of walls) {
    for (const [lx, ly] of [[w.x1, w.y1], [w.x2, w.y2]]) {
      const key = `${lx.toFixed(1)},${ly.toFixed(1)}`;
      if (!seenKey.has(key)) {
        seenKey.add(key);
        landmarks.push({ id: lid++, x: lx, y: ly });
      }
    }
  }

  const dynamicObstacles: DynamicObstacle[] = [
    { id: 'dyn-1', x: -3.5, y: 0.4, radius: 0.45, vx: 1.1, vy: 0.5 },
    { id: 'dyn-2', x: 3.5, y: -0.4, radius: 0.45, vx: -0.8, vy: 0.9 },
  ];

  const humans: DynamicHuman[] = [
    {
      id: 'hum-1',
      x: -7.2,
      y: -1.0,
      radius: 0.36,
      heading: 0,
      speed: 1.05,
      waypoints: [{ x: -7.2, y: -1.0 }, { x: 7.2, y: -1.0 }, { x: 7.2, y: 1.0 }, { x: -7.2, y: 1.0 }],
      wpIndex: 1,
    },
    {
      id: 'hum-2',
      x: 1.0,
      y: 7.2,
      radius: 0.36,
      heading: -Math.PI / 2,
      speed: 0.95,
      waypoints: [{ x: 1.0, y: 7.2 }, { x: 1.0, y: -7.2 }],
      wpIndex: 1,
    },
  ];

  // Ensure startPose isn't intersecting any wall
  if (!isClearOfWalls(startPose.x, startPose.y, walls, 0.8)) {
    startPose = { x: 0, y: 0, theta: 0 };
  }

  return {
    sizeM,
    halfSizeM: hs,
    preset,
    walls,
    dynamicObstacles,
    humans,
    landmarks,
    startPose,
  };
}

export function stepSlamEntities(
  world: SlamWorld,
  dt: number,
  enableObstacles: boolean,
  enableHumans: boolean,
): void {
  const limit = world.halfSizeM - 1.0;

  if (enableObstacles) {
    for (const obs of world.dynamicObstacles) {
      const nx = obs.x + obs.vx * dt;
      const ny = obs.y + obs.vy * dt;
      if (Math.abs(nx) > limit || !isClearOfWalls(nx, obs.y, world.walls, obs.radius + 0.1)) {
        obs.vx = -obs.vx;
      } else {
        obs.x = nx;
      }
      if (Math.abs(ny) > limit || !isClearOfWalls(obs.x, ny, world.walls, obs.radius + 0.1)) {
        obs.vy = -obs.vy;
      } else {
        obs.y = ny;
      }
    }
  }

  if (enableHumans) {
    for (const h of world.humans) {
      const tgt = h.waypoints[h.wpIndex];
      const dx = tgt.x - h.x;
      const dy = tgt.y - h.y;
      const dist = Math.hypot(dx, dy);
      if (dist < 0.25) {
        h.wpIndex = (h.wpIndex + 1) % h.waypoints.length;
      } else {
        h.heading = Math.atan2(dy, dx);
        const step = Math.min(dist, h.speed * dt);
        const nx = h.x + (dx / dist) * step;
        const ny = h.y + (dy / dist) * step;
        if (isClearOfWalls(nx, ny, world.walls, h.radius + 0.1)) {
          h.x = nx;
          h.y = ny;
        } else {
          h.wpIndex = (h.wpIndex + 1) % h.waypoints.length;
        }
      }
    }
  }
}

/** Pushes circle (robot) out of intersecting walls/obstacles, returning collision count > 0 if hit. */
export function resolveRobotCollisions(
  pose: Pose2D,
  robotRadius: number,
  world: SlamWorld,
  includeObstacles: boolean,
  includeHumans: boolean,
): { pose: Pose2D; collided: boolean } {
  let x = pose.x;
  let y = pose.y;
  let collided = false;
  const rSq = robotRadius * robotRadius;

  for (let pass = 0; pass < 2; pass++) {
    for (const w of world.walls) {
      const { distSq, cx, cy } = pointToSegmentDistSq(x, y, w);
      if (distSq < rSq) {
        collided = true;
        const dist = Math.sqrt(distSq);
        if (dist > 1e-6) {
          const push = robotRadius - dist + 0.002;
          x += ((x - cx) / dist) * push;
          y += ((y - cy) / dist) * push;
        } else {
          x += 0.05;
        }
      }
    }

    const activeCircles: Array<{ x: number; y: number; radius: number }> = [];
    if (includeObstacles) activeCircles.push(...world.dynamicObstacles);
    if (includeHumans) activeCircles.push(...world.humans);
    for (const c of activeCircles) {
      const dx = x - c.x;
      const dy = y - c.y;
      const d = Math.hypot(dx, dy);
      const minD = robotRadius + c.radius;
      if (d < minD) {
        collided = true;
        const nx = d > 1e-6 ? dx / d : 1;
        const ny = d > 1e-6 ? dy / d : 0;
        x += nx * (minD - d + 0.002);
        y += ny * (minD - d + 0.002);
      }
    }
  }

  const bound = world.halfSizeM - robotRadius;
  x = clamp(x, -bound, bound);
  y = clamp(y, -bound, bound);

  return { pose: { x, y, theta: pose.theta }, collided };
}
