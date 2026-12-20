/**
 * Fixed-timestep physics accumulator so simulation dynamics remain invariant to render FPS.
 */
export class FixedTimestepLoop {
  readonly fixedDt: number;
  private accumulator = 0;
  private readonly maxSubsteps: number;

  constructor(hz = 60, maxSubsteps = 8) {
    this.fixedDt = 1 / hz;
    this.maxSubsteps = maxSubsteps;
  }

  advance(frameDtSec: number, stepFn: (dt: number) => void, speedMultiplier = 1): number {
    const clampedDt = Math.min(0.1, Math.max(0, frameDtSec)) * Math.max(0, speedMultiplier);
    this.accumulator += clampedDt;
    let steps = 0;
    while (this.accumulator >= this.fixedDt && steps < this.maxSubsteps) {
      stepFn(this.fixedDt);
      this.accumulator -= this.fixedDt;
      steps++;
    }
    if (steps === this.maxSubsteps) {
      this.accumulator = 0;
    }
    return steps;
  }

  reset(): void {
    this.accumulator = 0;
  }
}
