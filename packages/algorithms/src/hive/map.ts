import { SeededRng, clamp } from '@robosim/core-math';

export type HiveScenarioId = 'warehouse' | 'assembly' | 'mapping';

export interface GridCell {
  gx: number;
  gy: number;
}

export interface ShelfStation {
  id: string;
  aisle: string;
  gx: number;
  gy: number;
  colorHex: string;
}

export interface ConveyorBay {
  id: string;
  gx: number;
  gy: number;
}

export interface ChargingPad {
  id: string;
  gx: number;
  gy: number;
}

export interface HumanWorker {
  id: string;
  x: number;
  z: number;
  heading: number;
  speed: number;
  waypoints: Array<{ x: number; z: number }>;
  wpIdx: number;
}

export interface HiveEnvironment {
  gridSize: number; // 36 x 36
  cellSizeM: number; // 1.2m per cell (~43m x 43m floor)
  scenario: HiveScenarioId;
  /** 0 = free, 1 = permanent wall/rack, 2 = dynamic user wall */
  grid: Uint8Array;
  explored: Uint8Array; // Used especially in mapping exploration mode
  shelves: ShelfStation[];
  dropBays: ConveyorBay[];
  chargers: ChargingPad[];
  workers: HumanWorker[];
}

export const HIVE_GRID_SIZE = 36;
export const HIVE_CELL_SIZE_M = 1.25;

export function gridToWorld3D(gx: number, gy: number, gridSize = HIVE_GRID_SIZE, cellSizeM = HIVE_CELL_SIZE_M): { x: number; z: number } {
  const half = (gridSize - 1) * 0.5;
  return {
    x: (gx - half) * cellSizeM,
    z: (gy - half) * cellSizeM,
  };
}

export function world3DToGrid(wx: number, wz: number, gridSize = HIVE_GRID_SIZE, cellSizeM = HIVE_CELL_SIZE_M): GridCell {
  const half = (gridSize - 1) * 0.5;
  return {
    gx: clamp(Math.round(wx / cellSizeM + half), 0, gridSize - 1),
    gy: clamp(Math.round(wz / cellSizeM + half), 0, gridSize - 1),
  };
}

export function isCellBlocked(env: HiveEnvironment, gx: number, gy: number): boolean {
  if (gx < 0 || gy < 0 || gx >= env.gridSize || gy >= env.gridSize) return true;
  return env.grid[gy * env.gridSize + gx] !== 0;
}

export function toggleUserWallCell(env: HiveEnvironment, gx: number, gy: number): boolean {
  if (gx <= 0 || gy <= 0 || gx >= env.gridSize - 1 || gy >= env.gridSize - 1) return false;
  const idx = gy * env.gridSize + gx;
  if (env.grid[idx] === 1) return false; // Protect structural racks
  env.grid[idx] = env.grid[idx] === 2 ? 0 : 2;
  return true;
}

export function createHiveEnvironment(scenario: HiveScenarioId, seed = 2026): HiveEnvironment {
  const n = HIVE_GRID_SIZE;
  const grid = new Uint8Array(n * n);
  const explored = new Uint8Array(n * n);
  if (scenario !== 'mapping') explored.fill(1);

  const shelves: ShelfStation[] = [];
  const dropBays: ConveyorBay[] = [
    { id: 'BAY-A', gx: 10, gy: 32 },
    { id: 'BAY-B', gx: 18, gy: 32 },
    { id: 'BAY-C', gx: 26, gy: 32 },
  ];
  const chargers: ChargingPad[] = [
    { id: 'CHG-1', gx: 3, gy: 31 },
    { id: 'CHG-2', gx: 5, gy: 31 },
    { id: 'CHG-3', gx: 30, gy: 31 },
    { id: 'CHG-4', gx: 32, gy: 31 },
  ];

  // Outer perimeter border
  for (let i = 0; i < n; i++) {
    grid[i] = 1;
    grid[(n - 1) * n + i] = 1;
    grid[i * n] = 1;
    grid[i * n + (n - 1)] = 1;
  }

  const palette = ['#38bdf8', '#a855f7', '#f59e0b', '#10b981'];

  if (scenario === 'warehouse') {
    // 4 double-sided rack columns separated by wide 3-4 cell aisles (clear cross corridors at gy=11, gy=22)
    const rackCols = [7, 13, 21, 27];
    const aisleNames = ['A', 'B', 'C', 'D'];
    rackCols.forEach((rx, rIdx) => {
      for (const [yStart, yEnd] of [[5, 9], [14, 19], [23, 26]] as const) {
        for (let gy = yStart; gy <= yEnd; gy++) {
          grid[gy * n + rx] = 1;
          grid[gy * n + rx + 1] = 1;
        }
        // Register pick stations cleanly on free adjacent aisle cells
        const pickY = Math.floor((yStart + yEnd) / 2);
        shelves.push({
          id: `SKU-${aisleNames[rIdx]}${yStart}`,
          aisle: `Aisle ${aisleNames[rIdx]}`,
          gx: rx - 1,
          gy: pickY,
          colorHex: palette[rIdx % palette.length],
        });
        shelves.push({
          id: `SKU-${aisleNames[rIdx]}${yEnd}`,
          aisle: `Aisle ${aisleNames[rIdx]}`,
          gx: rx + 2,
          gy: pickY,
          colorHex: palette[(rIdx + 1) % palette.length],
        });
      }
    });
  } else if (scenario === 'assembly') {
    // Twin horizontal assembly island lines with staging pockets
    for (let gx = 9; gx <= 15; gx++) {
      grid[12 * n + gx] = 1;
      grid[20 * n + gx] = 1;
    }
    for (let gx = 20; gx <= 26; gx++) {
      grid[12 * n + gx] = 1;
      grid[20 * n + gx] = 1;
    }
    shelves.push(
      { id: 'FEED-N1', aisle: 'Cell N1', gx: 12, gy: 10, colorHex: '#38bdf8' },
      { id: 'FEED-N2', aisle: 'Cell N2', gx: 23, gy: 10, colorHex: '#a855f7' },
      { id: 'FEED-S1', aisle: 'Cell S1', gx: 12, gy: 22, colorHex: '#f59e0b' },
      { id: 'FEED-S2', aisle: 'Cell S2', gx: 23, gy: 22, colorHex: '#10b981' },
      { id: 'SUB-L', aisle: 'Sub-Asm L', gx: 7, gy: 16, colorHex: '#38bdf8' },
      { id: 'SUB-R', aisle: 'Sub-Asm R', gx: 28, gy: 16, colorHex: '#f59e0b' },
    );
  } else {
    // Mapping Exploration: procedural interior pillars & alcoves discovered dynamically
    const rng = new SeededRng(seed);
    for (let i = 0; i < 18; i++) {
      const bx = rng.int(5, 29);
      const by = rng.int(5, 25);
      for (let dy = 0; dy < 2; dy++) {
        for (let dx = 0; dx < 2; dx++) {
          grid[(by + dy) * n + (bx + dx)] = 1;
        }
      }
    }
    for (let s = 0; s < 6; s++) {
      const gx = 6 + s * 4;
      const gy = 8 + (s % 3) * 6;
      if (grid[gy * n + gx] === 0) {
        shelves.push({
          id: `ZONE-${s + 1}`,
          aisle: `Sector ${s + 1}`,
          gx,
          gy,
          colorHex: palette[s % palette.length],
        });
      }
    }
    if (shelves.length === 0) {
      shelves.push({ id: 'ZONE-1', aisle: 'Sector 1', gx: 16, gy: 10, colorHex: '#38bdf8' });
    }
  }

  // Ensure key stations & bay approaches are never blocked
  for (const st of shelves) grid[st.gy * n + st.gx] = 0;
  for (const bay of dropBays) grid[bay.gy * n + bay.gx] = 0;
  for (const chg of chargers) grid[chg.gy * n + chg.gx] = 0;

  const w1a = gridToWorld3D(4, 11);
  const w1b = gridToWorld3D(31, 11);
  const w2a = gridToWorld3D(18, 4);
  const w2b = gridToWorld3D(18, 28);

  const workers: HumanWorker[] = [
    {
      id: 'OP-01',
      x: w1a.x,
      z: w1a.z,
      heading: 0,
      speed: 1.5,
      waypoints: [w1a, w1b],
      wpIdx: 1,
    },
    {
      id: 'OP-02',
      x: w2a.x,
      z: w2a.z,
      heading: Math.PI / 2,
      speed: 1.35,
      waypoints: [w2a, w2b],
      wpIdx: 1,
    },
  ];

  return {
    gridSize: n,
    cellSizeM: HIVE_CELL_SIZE_M,
    scenario,
    grid,
    explored,
    shelves,
    dropBays,
    chargers,
    workers,
  };
}

export function revealMappingCells(env: HiveEnvironment, gx: number, gy: number, radiusCells = 4): void {
  const n = env.gridSize;
  const r2 = radiusCells * radiusCells;
  for (let dy = -radiusCells; dy <= radiusCells; dy++) {
    for (let dx = -radiusCells; dx <= radiusCells; dx++) {
      if (dx * dx + dy * dy > r2) continue;
      const cx = gx + dx;
      const cy = gy + dy;
      if (cx >= 0 && cy >= 0 && cx < n && cy < n) {
        env.explored[cy * n + cx] = 1;
      }
    }
  }
}

export function stepHumanWorkers(env: HiveEnvironment, dt: number, enabled: boolean): void {
  if (!enabled) return;
  for (const w of env.workers) {
    const tgt = w.waypoints[w.wpIdx];
    const dx = tgt.x - w.x;
    const dz = tgt.z - w.z;
    const d = Math.hypot(dx, dz);
    if (d < 0.25) {
      w.wpIdx = (w.wpIdx + 1) % w.waypoints.length;
    } else {
      w.heading = Math.atan2(dz, dx);
      const step = Math.min(d, w.speed * dt);
      w.x += (dx / d) * step;
      w.z += (dz / d) * step;
    }
  }
}
