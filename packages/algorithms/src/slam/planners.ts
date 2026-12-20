import { Pose2D, Vec2 } from '@robosim/core-math';
import { OccupancyGrid } from './mapper';

export type SlamPathfinderKind = 'astar' | 'dijkstra' | 'bug2';

export interface PlanResult {
  path: Vec2[];
  visitedCount: number;
  found: boolean;
}

class MinHeap<T> {
  private readonly items: Array<{ score: number; val: T }> = [];

  get length(): number {
    return this.items.length;
  }

  push(score: number, val: T): void {
    this.items.push({ score, val });
    let i = this.items.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.items[p].score <= this.items[i].score) break;
      const tmp = this.items[p];
      this.items[p] = this.items[i];
      this.items[i] = tmp;
      i = p;
    }
  }

  pop(): T | undefined {
    if (this.items.length === 0) return undefined;
    const top = this.items[0].val;
    const last = this.items.pop()!;
    if (this.items.length > 0) {
      this.items[0] = last;
      let i = 0;
      const n = this.items.length;
      while (true) {
        let best = i;
        const l = 2 * i + 1;
        const r = 2 * i + 2;
        if (l < n && this.items[l].score < this.items[best].score) best = l;
        if (r < n && this.items[r].score < this.items[best].score) best = r;
        if (best === i) break;
        const tmp = this.items[i];
        this.items[i] = this.items[best];
        this.items[best] = tmp;
        i = best;
      }
    }
    return top;
  }
}

const NEIGHBORS_8: ReadonlyArray<readonly [number, number, number]> = [
  [1, 0, 1],
  [-1, 0, 1],
  [0, 1, 1],
  [0, -1, 1],
  [1, 1, Math.SQRT2],
  [1, -1, Math.SQRT2],
  [-1, 1, Math.SQRT2],
  [-1, -1, Math.SQRT2],
];

function isNavigable(grid: OccupancyGrid, gx: number, gy: number, clearanceCells = 1): boolean {
  if (!grid.inBounds(gx, gy) || grid.isOccupied(gx, gy)) return false;
  if (clearanceCells <= 0) return true;
  for (let dy = -clearanceCells; dy <= clearanceCells; dy++) {
    for (let dx = -clearanceCells; dx <= clearanceCells; dx++) {
      if (dx === 0 && dy === 0) continue;
      if (grid.inBounds(gx + dx, gy + dy) && grid.isOccupied(gx + dx, gy + dy)) {
        return false;
      }
    }
  }
  return true;
}

/**
 * Plans collision-aware path across OccupancyGrid using A* or Dijkstra.
 */
export function planSlamGridPath(
  grid: OccupancyGrid,
  startWorld: Vec2,
  goalWorld: Vec2,
  kind: 'astar' | 'dijkstra' = 'astar',
): PlanResult {
  const s = grid.worldToGrid(startWorld.x, startWorld.y);
  const g = grid.worldToGrid(goalWorld.x, goalWorld.y);
  const w = grid.width;
  const h = grid.height;
  const total = w * h;

  const startIdx = s.gy * w + s.gx;
  const goalIdx = g.gy * w + g.gx;
  if (grid.isOccupied(g.gx, g.gy)) {
    return { path: [], visitedCount: 0, found: false };
  }

  const gScore = new Float64Array(total).fill(Infinity);
  const parent = new Int32Array(total).fill(-1);
  const closed = new Uint8Array(total);
  const heap = new MinHeap<number>();

  gScore[startIdx] = 0;
  heap.push(kind === 'astar' ? Math.hypot(g.gx - s.gx, g.gy - s.gy) : 0, startIdx);

  let visited = 0;
  let found = false;

  while (heap.length > 0) {
    const curr = heap.pop()!;
    if (closed[curr]) continue;
    closed[curr] = 1;
    visited++;

    if (curr === goalIdx) {
      found = true;
      break;
    }

    const cx = curr % w;
    const cy = Math.floor(curr / w);

    for (const [dx, dy, stepCost] of NEIGHBORS_8) {
      const nx = cx + dx;
      const ny = cy + dy;
      if (!grid.inBounds(nx, ny)) continue;
      const nIdx = ny * w + nx;
      if (closed[nIdx]) continue;
      if (grid.isOccupied(nx, ny)) continue;
      // Softly avoid adjacent walls except near start/goal
      const nearEndpoint =
        Math.abs(nx - s.gx) <= 2 && Math.abs(ny - s.gy) <= 2 ||
        Math.abs(nx - g.gx) <= 2 && Math.abs(ny - g.gy) <= 2;
      const wallPenalty = !nearEndpoint && !isNavigable(grid, nx, ny, 1) ? 2.5 : 0;
      const tentative = gScore[curr] + stepCost + wallPenalty;

      if (tentative < gScore[nIdx]) {
        gScore[nIdx] = tentative;
        parent[nIdx] = curr;
        const hVal = kind === 'astar' ? Math.hypot(g.gx - nx, g.gy - ny) : 0;
        heap.push(tentative + hVal, nIdx);
      }
    }
  }

  if (!found) {
    return { path: [], visitedCount: visited, found: false };
  }

  const rev: Vec2[] = [];
  let trace = goalIdx;
  while (trace !== -1) {
    const tx = trace % w;
    const ty = Math.floor(trace / w);
    rev.push(grid.gridToWorld(tx, ty));
    if (trace === startIdx) break;
    trace = parent[trace];
  }
  rev.reverse();
  if (rev.length > 0) rev[rev.length - 1] = { ...goalWorld };
  return { path: rev, visitedCount: visited, found: true };
}

/**
 * Computes direct reactive steering command along a waypoint list or simple Bug2 obstacle-avoidance tangent.
 */
export function computeWaypointCommand(
  pose: Pose2D,
  waypoint: Vec2,
  frontMinDist: number,
  mode: SlamPathfinderKind = 'astar',
): { forward: number; turn: number } {
  const dx = waypoint.x - pose.x;
  const dy = waypoint.y - pose.y;
  let desiredAngle = Math.atan2(dy, dx);

  if (mode === 'bug2' && frontMinDist < 1.1) {
    // Follow wall tangent counterclockwise when blocked near m-line
    desiredAngle += Math.PI * 0.45;
  }

  let angleErr = desiredAngle - pose.theta;
  while (angleErr > Math.PI) angleErr -= 2 * Math.PI;
  while (angleErr < -Math.PI) angleErr += 2 * Math.PI;

  const turn = Math.max(-1, Math.min(1, angleErr * 1.9));
  const alignment = Math.max(0, 1 - Math.abs(angleErr) / (Math.PI * 0.75));
  const forward = frontMinDist < 0.55 && Math.abs(angleErr) < 0.7 ? -0.15 : 0.25 + 0.75 * alignment;
  return { forward, turn };
}

/**
 * Selects the nearest reachable frontier centroid (known free cell adjacent to unknown).
 */
export function findNextFrontier(grid: OccupancyGrid, pose: Pose2D): Vec2 | null {
  const { gx: rgx, gy: rgy } = grid.worldToGrid(pose.x, pose.y);
  const w = grid.width;
  const h = grid.height;

  let bestScore = Infinity;
  let bestCell: Vec2 | null = null;

  for (let gy = 2; gy < h - 2; gy++) {
    for (let gx = 2; gx < w - 2; gx++) {
      if (!grid.isFree(gx, gy)) continue;
      // Check 4-neighborhood for unknown cell
      let hasUnknown = false;
      if (
        grid.isUnknown(gx + 1, gy) ||
        grid.isUnknown(gx - 1, gy) ||
        grid.isUnknown(gx, gy + 1) ||
        grid.isUnknown(gx, gy - 1)
      ) {
        hasUnknown = true;
      }
      if (!hasUnknown) continue;
      if (!isNavigable(grid, gx, gy, 1)) continue;

      const d = Math.hypot(gx - rgx, gy - rgy);
      if (d < 3) continue; // ignore trivially close frontier behind bumper
      if (d < bestScore) {
        bestScore = d;
        bestCell = grid.gridToWorld(gx, gy);
      }
    }
  }

  return bestCell;
}
