/** Row-major dense matrix representation used for Jacobians, DLS IK, and EKF covariance. */
export interface DenseMatrix {
  rows: number;
  cols: number;
  data: Float64Array;
}

export function createMatrix(rows: number, cols: number, values?: ArrayLike<number>): DenseMatrix {
  const data = new Float64Array(rows * cols);
  if (values) {
    const limit = Math.min(data.length, values.length);
    for (let i = 0; i < limit; i++) data[i] = values[i];
  }
  return { rows, cols, data };
}

export function identityMatrix(n: number): DenseMatrix {
  const m = createMatrix(n, n);
  for (let i = 0; i < n; i++) m.data[i * n + i] = 1;
  return m;
}

export function transposeMatrix(a: DenseMatrix): DenseMatrix {
  const out = createMatrix(a.cols, a.rows);
  for (let r = 0; r < a.rows; r++) {
    for (let c = 0; c < a.cols; c++) {
      out.data[c * a.rows + r] = a.data[r * a.cols + c];
    }
  }
  return out;
}

export function matmul(a: DenseMatrix, b: DenseMatrix): DenseMatrix {
  if (a.cols !== b.rows) {
    throw new Error(`Matrix dimension mismatch: (${a.rows}x${a.cols}) * (${b.rows}x${b.cols})`);
  }
  const out = createMatrix(a.rows, b.cols);
  for (let r = 0; r < a.rows; r++) {
    const rOff = r * a.cols;
    const oOff = r * b.cols;
    for (let k = 0; k < a.cols; k++) {
      const aik = a.data[rOff + k];
      if (aik === 0) continue;
      const bOff = k * b.cols;
      for (let c = 0; c < b.cols; c++) {
        out.data[oOff + c] += aik * b.data[bOff + c];
      }
    }
  }
  return out;
}

export function matAdd(a: DenseMatrix, b: DenseMatrix): DenseMatrix {
  const out = createMatrix(a.rows, a.cols);
  for (let i = 0; i < out.data.length; i++) out.data[i] = a.data[i] + b.data[i];
  return out;
}

export function matSub(a: DenseMatrix, b: DenseMatrix): DenseMatrix {
  const out = createMatrix(a.rows, a.cols);
  for (let i = 0; i < out.data.length; i++) out.data[i] = a.data[i] - b.data[i];
  return out;
}

/**
 * Solves Ax = b for square A via partial-pivoted Gaussian elimination.
 * Returns null when numerically singular.
 */
export function solveLinearSystem(a: DenseMatrix, b: ArrayLike<number>): Float64Array | null {
  const n = a.rows;
  if (a.cols !== n || b.length !== n) {
    throw new Error(`solveLinearSystem expects square (${n}x${n}) and RHS length ${n}`);
  }
  const lu = new Float64Array(a.data);
  const rhs = new Float64Array(b);

  for (let k = 0; k < n; k++) {
    let pivotRow = k;
    let pivotVal = Math.abs(lu[k * n + k]);
    for (let r = k + 1; r < n; r++) {
      const v = Math.abs(lu[r * n + k]);
      if (v > pivotVal) {
        pivotVal = v;
        pivotRow = r;
      }
    }
    if (pivotVal < 1e-12) return null;

    if (pivotRow !== k) {
      for (let c = k; c < n; c++) {
        const tmp = lu[k * n + c];
        lu[k * n + c] = lu[pivotRow * n + c];
        lu[pivotRow * n + c] = tmp;
      }
      const tmpB = rhs[k];
      rhs[k] = rhs[pivotRow];
      rhs[pivotRow] = tmpB;
    }

    const diag = lu[k * n + k];
    for (let r = k + 1; r < n; r++) {
      const factor = lu[r * n + k] / diag;
      if (factor === 0) continue;
      for (let c = k; c < n; c++) {
        lu[r * n + c] -= factor * lu[k * n + c];
      }
      rhs[r] -= factor * rhs[k];
    }
  }

  const x = new Float64Array(n);
  for (let r = n - 1; r >= 0; r--) {
    let sum = rhs[r];
    for (let c = r + 1; c < n; c++) {
      sum -= lu[r * n + c] * x[c];
    }
    x[r] = sum / lu[r * n + r];
  }
  return x;
}

/** Exact matrix inverse via column-by-column pivoted solves (small matrices, N <= 12). */
export function invertSquareMatrix(a: DenseMatrix): DenseMatrix | null {
  const n = a.rows;
  if (a.cols !== n) return null;
  const inv = createMatrix(n, n);
  const colB = new Float64Array(n);
  for (let c = 0; c < n; c++) {
    colB.fill(0);
    colB[c] = 1;
    const x = solveLinearSystem(a, colB);
    if (!x) return null;
    for (let r = 0; r < n; r++) inv.data[r * n + c] = x[r];
  }
  return inv;
}

/**
 * Exact determinant of a small square matrix via partial-pivoted LU decomposition.
 */
export function determinant(a: DenseMatrix): number {
  const n = a.rows;
  if (a.cols !== n) throw new Error('determinant requires square matrix');
  const lu = new Float64Array(a.data);
  let sign = 1;

  for (let k = 0; k < n; k++) {
    let pivotRow = k;
    let pivotVal = Math.abs(lu[k * n + k]);
    for (let r = k + 1; r < n; r++) {
      const v = Math.abs(lu[r * n + k]);
      if (v > pivotVal) {
        pivotVal = v;
        pivotRow = r;
      }
    }
    if (pivotVal < 1e-14) return 0;
    if (pivotRow !== k) {
      for (let c = k; c < n; c++) {
        const tmp = lu[k * n + c];
        lu[k * n + c] = lu[pivotRow * n + c];
        lu[pivotRow * n + c] = tmp;
      }
      sign = -sign;
    }
    const diag = lu[k * n + k];
    for (let r = k + 1; r < n; r++) {
      const factor = lu[r * n + k] / diag;
      for (let c = k; c < n; c++) {
        lu[r * n + c] -= factor * lu[k * n + c];
      }
    }
  }

  let det = sign;
  for (let i = 0; i < n; i++) det *= lu[i * n + i];
  return det;
}

/**
 * Symmetric Jacobi eigenvalues for small PSD matrices (used for condition number kappa = sqrt(lambda_max / lambda_min)).
 */
export function symmetricEigenvalues(sym: DenseMatrix, maxIter = 40): Float64Array {
  const n = sym.rows;
  const A = new Float64Array(sym.data);

  for (let iter = 0; iter < maxIter; iter++) {
    let p = 0;
    let q = 1;
    let maxOff = 0;
    for (let r = 0; r < n; r++) {
      for (let c = r + 1; c < n; c++) {
        const v = Math.abs(A[r * n + c]);
        if (v > maxOff) {
          maxOff = v;
          p = r;
          q = c;
        }
      }
    }
    if (maxOff < 1e-12) break;

    const app = A[p * n + p];
    const aqq = A[q * n + q];
    const apq = A[p * n + q];
    const tau = (aqq - app) / (2 * apq);
    const t = tau >= 0 ? 1 / (tau + Math.sqrt(1 + tau * tau)) : -1 / (-tau + Math.sqrt(1 + tau * tau));
    const c = 1 / Math.sqrt(1 + t * t);
    const s = t * c;

    A[p * n + p] = app - t * apq;
    A[q * n + q] = aqq + t * apq;
    A[p * n + q] = 0;
    A[q * n + p] = 0;

    for (let r = 0; r < n; r++) {
      if (r === p || r === q) continue;
      const arp = A[r * n + p];
      const arq = A[r * n + q];
      A[r * n + p] = A[p * n + r] = c * arp - s * arq;
      A[r * n + q] = A[q * n + r] = s * arp + c * arq;
    }
  }

  const evals = new Float64Array(n);
  for (let i = 0; i < n; i++) evals[i] = A[i * n + i];
  evals.sort(); // ascending
  return evals;
}

/**
 * Eigenvalues & primary orientation angle of a symmetric 2x2 covariance matrix.
 */
export function eigen2x2(cxx: number, cxy: number, cyy: number): {
  lambda1: number;
  lambda2: number;
  angleRad: number;
} {
  const trace = cxx + cyy;
  const diff = cxx - cyy;
  const rad = Math.hypot(diff, 2 * cxy);
  const lambda1 = Math.max(0, 0.5 * (trace + rad));
  const lambda2 = Math.max(0, 0.5 * (trace - rad));
  const angleRad = 0.5 * Math.atan2(2 * cxy, diff);
  return { lambda1, lambda2, angleRad };
}
