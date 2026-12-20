import { Pose2D, SeededRng, wrapAngle } from '@robosim/core-math';
import { LidarBeam } from './lidar';
import { OccupancyGrid } from './mapper';

export interface Particle {
  x: number;
  y: number;
  theta: number;
  weight: number;
}

/**
 * Monte Carlo Localization (Particle Filter) with Effective Sample Size (ESS) monitoring
 * and low-variance systematic resampling.
 */
export class ParticleFilter {
  readonly count: number;
  particles: Particle[] = [];
  essPct = 100;
  resampleEvents = 0;

  constructor(count = 220) {
    this.count = count;
  }

  initAround(pose: Pose2D, rng: SeededRng, spreadM = 0.35, spreadRad = 0.25): void {
    const w = 1 / this.count;
    this.particles = new Array<Particle>(this.count);
    for (let i = 0; i < this.count; i++) {
      this.particles[i] = {
        x: pose.x + rng.gaussian(spreadM),
        y: pose.y + rng.gaussian(spreadM),
        theta: wrapAngle(pose.theta + rng.gaussian(spreadRad)),
        weight: w,
      };
    }
    this.essPct = 100;
  }

  predict(deltaDist: number, deltaTheta: number, driftPct: number, rng: SeededRng): void {
    if (this.particles.length === 0) return;
    const driftScale = 0.03 + (driftPct / 100) * 0.22;
    const distNoise = Math.abs(deltaDist) * driftScale + 0.005;
    const angNoise = Math.abs(deltaTheta) * 0.08 + Math.abs(deltaDist) * driftScale * 0.4 + 0.005;

    for (const p of this.particles) {
      const d = deltaDist + rng.gaussian(distNoise);
      const dTh = deltaTheta + rng.gaussian(angNoise);
      const mid = p.theta + 0.5 * dTh;
      p.x += d * Math.cos(mid);
      p.y += d * Math.sin(mid);
      p.theta = wrapAngle(p.theta + dTh);
    }
  }

  update(beams: readonly LidarBeam[], grid: OccupancyGrid, rng: SeededRng): void {
    if (this.particles.length === 0 || beams.length === 0) return;
    const stride = Math.max(1, Math.floor(beams.length / 18));
    let weightSum = 0;
    let maxLogW = -Infinity;
    const logWeights = new Float64Array(this.particles.length);

    for (let i = 0; i < this.particles.length; i++) {
      const p = this.particles[i];
      let logLikelihood = 0;
      for (let b = 0; b < beams.length; b += stride) {
        const beam = beams[b];
        if (!beam.hit) continue;
        const ang = p.theta + beam.angleRel;
        const hx = p.x + Math.cos(ang) * beam.distance;
        const hy = p.y + Math.sin(ang) * beam.distance;
        const cell = grid.worldToGrid(hx, hy);
        const prob = grid.probabilityAt(cell.gx, cell.gy);
        logLikelihood += Math.log(0.15 + 0.85 * prob);
      }
      logWeights[i] = logLikelihood;
      if (logLikelihood > maxLogW) maxLogW = logLikelihood;
    }

    for (let i = 0; i < this.particles.length; i++) {
      const w = Math.exp(logWeights[i] - maxLogW);
      this.particles[i].weight = w;
      weightSum += w;
    }

    if (weightSum <= 1e-12) {
      const uni = 1 / this.particles.length;
      for (const p of this.particles) p.weight = uni;
      this.essPct = 100;
      return;
    }

    let sumSq = 0;
    for (const p of this.particles) {
      p.weight /= weightSum;
      sumSq += p.weight * p.weight;
    }

    const ess = 1 / Math.max(1e-12, sumSq);
    this.essPct = (ess / this.particles.length) * 100;

    if (this.essPct < 55) {
      this.resampleSystematic(rng);
      this.resampleEvents++;
    }
  }

  private resampleSystematic(rng: SeededRng): void {
    const n = this.particles.length;
    const resampled = new Array<Particle>(n);
    const step = 1 / n;
    const start = rng.next() * step;
    let cdf = this.particles[0].weight;
    let idx = 0;

    for (let i = 0; i < n; i++) {
      const target = start + i * step;
      while (target > cdf && idx < n - 1) {
        idx++;
        cdf += this.particles[idx].weight;
      }
      const src = this.particles[idx];
      resampled[i] = {
        x: src.x + rng.gaussian(0.015),
        y: src.y + rng.gaussian(0.015),
        theta: wrapAngle(src.theta + rng.gaussian(0.01)),
        weight: step,
      };
    }
    this.particles = resampled;
  }

  estimatePose(): Pose2D | null {
    if (this.particles.length === 0) return null;
    let x = 0;
    let y = 0;
    let cosSum = 0;
    let sinSum = 0;
    for (const p of this.particles) {
      x += p.x * p.weight;
      y += p.y * p.weight;
      cosSum += Math.cos(p.theta) * p.weight;
      sinSum += Math.sin(p.theta) * p.weight;
    }
    return { x, y, theta: Math.atan2(sinSum, cosSum) };
  }
}
