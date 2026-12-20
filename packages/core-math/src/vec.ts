export interface Vec2 {
  x: number;
  y: number;
}

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Pose2D {
  x: number;
  y: number;
  theta: number;
}

/** 4x4 row-major homogeneous transformation matrix in SE(3). */
export type Mat4 = readonly [
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
];

export const DEG_TO_RAD = Math.PI / 180;
export const RAD_TO_DEG = 180 / Math.PI;

export function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

/** Wraps angle into [-pi, pi]. */
export function wrapAngle(rad: number): number {
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

export function add3(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function sub3(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

export function scale3(v: Vec3, s: number): Vec3 {
  return { x: v.x * s, y: v.y * s, z: v.z * s };
}

export function dot3(a: Vec3, b: Vec3): number {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

export function cross3(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

export function norm3(v: Vec3): number {
  return Math.hypot(v.x, v.y, v.z);
}

export function normalize3(v: Vec3): Vec3 {
  const n = norm3(v);
  return n > 1e-12 ? { x: v.x / n, y: v.y / n, z: v.z / n } : { x: 0, y: 0, z: 0 };
}

export function dist2(a: Vec2, b: Vec2): number {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

export function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

export function identity4(): Mat4 {
  return [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1,
  ];
}

export function mul4(a: Mat4, b: Mat4): Mat4 {
  const out = new Array<number>(16);
  for (let r = 0; r < 4; r++) {
    const r4 = r * 4;
    for (let c = 0; c < 4; c++) {
      out[r4 + c] =
        a[r4 + 0] * b[0 + c] +
        a[r4 + 1] * b[4 + c] +
        a[r4 + 2] * b[8 + c] +
        a[r4 + 3] * b[12 + c];
    }
  }
  return out as unknown as Mat4;
}

/** Exact SE(3) rigid-body inverse T^-1 = [R^T, -R^T p; 0, 1]. */
export function invertSE3(m: Mat4): Mat4 {
  const r00 = m[0], r01 = m[1], r02 = m[2], px = m[3];
  const r10 = m[4], r11 = m[5], r12 = m[6], py = m[7];
  const r20 = m[8], r21 = m[9], r22 = m[10], pz = m[11];

  const tx = -(r00 * px + r10 * py + r20 * pz);
  const ty = -(r01 * px + r11 * py + r21 * pz);
  const tz = -(r02 * px + r12 * py + r22 * pz);

  return [
    r00, r10, r20, tx,
    r01, r11, r21, ty,
    r02, r12, r22, tz,
    0, 0, 0, 1,
  ];
}

export function translationOf(m: Mat4): Vec3 {
  return { x: m[3], y: m[7], z: m[11] };
}

export function zAxisOf(m: Mat4): Vec3 {
  return { x: m[2], y: m[6], z: m[10] };
}

export function yAxisOf(m: Mat4): Vec3 {
  return { x: m[1], y: m[5], z: m[9] };
}

export function xAxisOf(m: Mat4): Vec3 {
  return { x: m[0], y: m[4], z: m[8] };
}

/** Extract Roll-Pitch-Yaw (XYZ intrinsic / ZYX extrinsic) Euler angles in radians. */
export function rotationEulerXYZ(m: Mat4): Vec3 {
  const sy = Math.hypot(m[0], m[4]);
  if (sy > 1e-6) {
    return {
      x: Math.atan2(m[9], m[10]),
      y: Math.atan2(-m[8], sy),
      z: Math.atan2(m[4], m[0]),
    };
  }
  return {
    x: Math.atan2(-m[6], m[5]),
    y: Math.atan2(-m[8], sy),
    z: 0,
  };
}
