import { Pose2D, clamp } from '@robosim/core-math';
import { LidarBeam } from './lidar';

/**
 * Bayesian log-odds 2D occupancy grid covering [-halfSizeM, +halfSizeM]^2.
 */
export class OccupancyGrid {
  readonly width: number;
  readonly height: number;
  readonly resolutionM: number;
  readonly halfSizeM: number;
  readonly logOdds: Float32Array;

  private readonly lFree = -0.45;
  private readonly lOcc = 0.85;
  private readonly lMin = -4.5;
  private readonly lMax = 4.5;

  constructor(sizeM = 20, resolutionM = 0.25) {
    this.resolutionM = resolutionM;
    this.halfSizeM = sizeM / 2;
    this.width = Math.round(sizeM / resolutionM);
    this.height = Math.round(sizeM / resolutionM);
    this.logOdds = new Float32Array(this.width * this.height);
  }

  clear(): void {
    this.logOdds.fill(0);
  }

  worldToGrid(wx: number, wy: number): { gx: number; gy: number } {
    const gx = clamp(Math.floor((wx + this.halfSizeM) / this.resolutionM), 0, this.width - 1);
    const gy = clamp(Math.floor((wy + this.halfSizeM) / this.resolutionM), 0, this.height - 1);
    return { gx, gy };
  }

  gridToWorld(gx: number, gy: number): { x: number; y: number } {
    return {
      x: -this.halfSizeM + (gx + 0.5) * this.resolutionM,
      y: -this.halfSizeM + (gy + 0.5) * this.resolutionM,
    };
  }

  inBounds(gx: number, gy: number): boolean {
    return gx >= 0 && gy >= 0 && gx < this.width && gy < this.height;
  }

  probabilityAt(gx: number, gy: number): number {
    if (!this.inBounds(gx, gy)) return 1.0;
    const l = this.logOdds[gy * this.width + gx];
    return 1 - 1 / (1 + Math.exp(l));
  }

  isOccupied(gx: number, gy: number, threshold = 0.55): boolean {
    if (!this.inBounds(gx, gy)) return true;
    const l = this.logOdds[gy * this.width + gx];
    return l > Math.log(threshold / (1 - threshold));
  }

  isFree(gx: number, gy: number): boolean {
    return this.inBounds(gx, gy) && this.logOdds[gy * this.width + gx] < -0.35;
  }

  isUnknown(gx: number, gy: number): boolean {
    return this.inBounds(gx, gy) && Math.abs(this.logOdds[gy * this.width + gx]) <= 0.25;
  }

  /** Updates occupancy along each LiDAR beam via integer Bresenham traversal. */
  integrateScan(pose: Pose2D, beams: readonly LidarBeam[]): void {
    const start = this.worldToGrid(pose.x, pose.y);

    for (let i = 0; i < beams.length; i++) {
      const b = beams[i];
      const end = this.worldToGrid(b.hitX, b.hitY);
      this.carveRay(start.gx, start.gy, end.gx, end.gy, b.hit);
    }
  }

  private carveRay(x0: number, y0: number, x1: number, y1: number, hit: boolean): void {
    let cx = x0;
    let cy = y0;
    const dx = Math.abs(x1 - x0);
    const dy = Math.abs(y1 - y0);
    const sx = x0 < x1 ? 1 : -1;
    const sy = y0 < y1 ? 1 : -1;
    let err = dx - dy;

    while (true) {
      if (cx === x1 && cy === y1) {
        const idx = cy * this.width + cx;
        this.logOdds[idx] = clamp(this.logOdds[idx] + (hit ? this.lOcc : this.lFree), this.lMin, this.lMax);
        break;
      }
      const idx = cy * this.width + cx;
      this.logOdds[idx] = clamp(this.logOdds[idx] + this.lFree, this.lMin, this.lMax);

      const e2 = 2 * err;
      if (e2 > -dy) {
        err -= dy;
        cx += sx;
      }
      if (e2 < dx) {
        err += dx;
        cy += sy;
      }
    }
  }

  /** Computes explored percentage and normalized Shannon entropy in [0, 1]. */
  computeStats(): { exploredPct: number; entropyNorm: number; knownCells: number; occupiedCells: number } {
    const total = this.logOdds.length;
    let known = 0;
    let occupied = 0;
    let entropySum = 0;

    for (let i = 0; i < total; i++) {
      const l = this.logOdds[i];
      if (Math.abs(l) > 0.25) known++;
      if (l > 0.4) occupied++;
      const p = clamp(1 - 1 / (1 + Math.exp(l)), 1e-4, 1 - 1e-4);
      entropySum += -(p * Math.log2(p) + (1 - p) * Math.log2(1 - p));
    }

    return {
      exploredPct: (known / total) * 100,
      entropyNorm: entropySum / total,
      knownCells: known,
      occupiedCells: occupied,
    };
  }

  /** Returns world center points of occupied cells for 3D instanced voxel visualization. */
  getOccupiedVoxels(): Array<{ x: number; y: number }> {
    const out: Array<{ x: number; y: number }> = [];
    for (let gy = 0; gy < this.height; gy++) {
      for (let gx = 0; gx < this.width; gx++) {
        if (this.logOdds[gy * this.width + gx] > 0.5) {
          out.push(this.gridToWorld(gx, gy));
        }
      }
    }
    return out;
  }
}
