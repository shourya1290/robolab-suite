import { GridCell, HiveEnvironment, isCellBlocked } from './map';

export interface SpaceTimeNode {
  gx: number;
  gy: number;
  t: number;
}

/**
 * 4D Space-Time (x, y, t) Reservation Table enforcing vertex exclusivity and anti-swap edge exclusivity.
 */
export class SpaceTimeReservations {
  /** vertex key: `${gx},${gy},${t}` -> robotId */
  private readonly vertices = new Map<string, string>();
  /** edge key: `${x1},${y1}->${x2},${y2}@${t}` -> robotId (reserved against reverse swap at step t->t+1) */
  private readonly edges = new Map<string, string>();

  clear(): void {
    this.vertices.clear();
    this.edges.clear();
  }

  private vKey(gx: number, gy: number, t: number): string {
    return `${gx},${gy},${t}`;
  }

  private eKey(x1: number, y1: number, x2: number, y2: number, t: number): string {
    return `${x1},${y1}->${x2},${y2}@${t}`;
  }

  isVertexReserved(gx: number, gy: number, t: number, selfId: string): boolean {
    const owner = this.vertices.get(this.vKey(gx, gy, t));
    return owner !== undefined && owner !== selfId;
  }

  isEdgeReserved(x1: number, y1: number, x2: number, y2: number, t: number, selfId: string): boolean {
    // Check if another robot moves in opposite direction (x2,y2 -> x1,y1) from t to t+1
    const reverseOwner = this.edges.get(this.eKey(x2, y2, x1, y1, t));
    if (reverseOwner !== undefined && reverseOwner !== selfId) return true;
    const sameOwner = this.edges.get(this.eKey(x1, y1, x2, y2, t));
    return sameOwner !== undefined && sameOwner !== selfId;
  }

  reservePath(robotId: string, path: readonly SpaceTimeNode[], holdTailSteps = 3): void {
    this.releaseRobot(robotId);
    for (let i = 0; i < path.length; i++) {
      const n = path[i];
      this.vertices.set(this.vKey(n.gx, n.gy, n.t), robotId);
      if (i > 0) {
        const prev = path[i - 1];
        this.edges.set(this.eKey(prev.gx, prev.gy, n.gx, n.gy, prev.t), robotId);
      }
    }
    if (path.length > 0) {
      const tail = path[path.length - 1];
      for (let k = 1; k <= holdTailSteps; k++) {
        this.vertices.set(this.vKey(tail.gx, tail.gy, tail.t + k), robotId);
      }
    }
  }

  releaseRobot(robotId: string): void {
    for (const [k, owner] of this.vertices) {
      if (owner === robotId) this.vertices.delete(k);
    }
    for (const [k, owner] of this.edges) {
      if (owner === robotId) this.edges.delete(k);
    }
  }
}

class HeapST {
  private readonly arr: Array<{ f: number; idx: number }> = [];
  get size(): number {
    return this.arr.length;
  }
  push(f: number, idx: number): void {
    this.arr.push({ f, idx });
    let i = this.arr.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.arr[p].f <= this.arr[i].f) break;
      const tmp = this.arr[p];
      this.arr[p] = this.arr[i];
      this.arr[i] = tmp;
      i = p;
    }
  }
  pop(): number {
    const top = this.arr[0].idx;
    const last = this.arr.pop()!;
    if (this.arr.length > 0) {
      this.arr[0] = last;
      let i = 0;
      const n = this.arr.length;
      while (true) {
        let best = i;
        const l = 2 * i + 1;
        const r = 2 * i + 2;
        if (l < n && this.arr[l].f < this.arr[best].f) best = l;
        if (r < n && this.arr[r].f < this.arr[best].f) best = r;
        if (best === i) break;
        const tmp = this.arr[i];
        this.arr[i] = this.arr[best];
        this.arr[best] = tmp;
        i = best;
      }
    }
    return top;
  }
}

const MOVES: ReadonlyArray<readonly [number, number]> = [
  [1, 0],
  [-1, 0],
  [0, 1],
  [0, -1],
  [0, 0], // Wait-in-place
];

/**
 * Conflict-Free 4D Space-Time A* (x, y, t) planner over Warehouse Grid.
 * Returns empty path if completely unreachable; falls back gracefully when MAPF disabled.
 */
export function planSpaceTimeAStar(
  env: HiveEnvironment,
  robotId: string,
  start: GridCell,
  goal: GridCell,
  startTimeStep: number,
  reservations: SpaceTimeReservations | null,
  opts: {
    blockedDynamicCells?: ReadonlySet<string>;
    maxTimeHorizon?: number;
  } = {},
): { path: SpaceTimeNode[]; deconflicted: boolean } {
  const maxHorizon = opts.maxTimeHorizon ?? 120;
  if (isCellBlocked(env, goal.gx, goal.gy)) {
    return { path: [], deconflicted: false };
  }

  interface StateRec {
    gx: number;
    gy: number;
    t: number;
    g: number;
    parent: number;
  }

  const recs: StateRec[] = [{ gx: start.gx, gy: start.gy, t: startTimeStep, g: 0, parent: -1 }];
  const bestG = new Map<string, number>();
  bestG.set(`${start.gx},${start.gy},${startTimeStep}`, 0);

  const heap = new HeapST();
  heap.push(Math.abs(goal.gx - start.gx) + Math.abs(goal.gy - start.gy), 0);

  let goalIdx = -1;
  let deconflicted = false;
  let expansions = 0;

  while (heap.size > 0 && expansions < 6500) {
    const idx = heap.pop();
    const cur = recs[idx];
    expansions++;

    if (cur.gx === goal.gx && cur.gy === goal.gy) {
      goalIdx = idx;
      break;
    }

    const dtOffset = cur.t - startTimeStep;
    if (dtOffset >= maxHorizon) continue;

    for (const [dx, dy] of MOVES) {
      const nx = cur.gx + dx;
      const ny = cur.gy + dy;
      const nt = cur.t + 1;

      if (isCellBlocked(env, nx, ny)) continue;
      if (opts.blockedDynamicCells?.has(`${nx},${ny}`)) continue;

      if (reservations) {
        if (reservations.isVertexReserved(nx, ny, nt, robotId)) {
          deconflicted = true;
          continue;
        }
        if (dx !== 0 || dy !== 0) {
          if (reservations.isEdgeReserved(cur.gx, cur.gy, nx, ny, cur.t, robotId)) {
            deconflicted = true;
            continue;
          }
        }
      }

      // Slight tie-break penalty for waiting unless yielding
      const stepCost = dx === 0 && dy === 0 ? 1.05 : 1.0;
      const ng = cur.g + stepCost;
      const sKey = `${nx},${ny},${nt}`;
      const prevBest = bestG.get(sKey);
      if (prevBest !== undefined && prevBest <= ng) continue;

      bestG.set(sKey, ng);
      const nIdx = recs.length;
      recs.push({ gx: nx, gy: ny, t: nt, g: ng, parent: idx });
      const h = Math.abs(goal.gx - nx) + Math.abs(goal.gy - ny);
      heap.push(ng + h, nIdx);
    }
  }

  if (goalIdx === -1) {
    return { path: [], deconflicted };
  }

  const path: SpaceTimeNode[] = [];
  let trace = goalIdx;
  while (trace !== -1) {
    const r = recs[trace];
    path.push({ gx: r.gx, gy: r.gy, t: r.t });
    trace = r.parent;
  }
  path.reverse();
  if (reservations) {
    reservations.reservePath(robotId, path, 2);
  }
  return { path, deconflicted };
}
