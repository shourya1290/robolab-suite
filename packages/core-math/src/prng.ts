/**
 * Deterministic Seeded PRNG (Mulberry32) and Gaussian noise generator.
 * Enables reproducible robotics experiments across SLAM, RRT*, and swarm benchmarks.
 */
export class SeededRng {
  private state: number;

  constructor(seed = 1337) {
    this.state = seed >>> 0;
  }

  /** Returns uniform float in [0, 1). */
  next(): number {
    this.state = (this.state + 0x6d2b79f5) >>> 0;
    let t = this.state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }

  /** Uniform integer in [min, max]. */
  int(min: number, max: number): number {
    return min + Math.floor(this.next() * (max - min + 1));
  }

  /** Uniform float in [min, max). */
  range(min: number, max: number): number {
    return min + this.next() * (max - min);
  }

  /** Zero-mean normal variate with standard deviation `std` (Box-Muller). */
  gaussian(std = 1): number {
    if (std <= 0) return 0;
    const u1 = Math.max(1e-12, this.next());
    const u2 = this.next();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2) * std;
  }
}
