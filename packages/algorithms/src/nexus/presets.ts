import { DhJointParam, Vec3 } from '@robosim/core-math';

export type ArmPresetKey = 'ur5' | 'ur10' | 'kuka_kr6' | 'abb_irb1200' | 'fanuc_m10';
export type ArmPoseKey = 'home' | 'ready' | 'pick' | 'carry' | 'stretch';
export type TaskObjectId = 'box' | 'gear' | 'canister' | 'welding';
export type ExportCodeFormat = 'gcode' | 'urscript' | 'moveit';

export interface ArmPresetDefinition {
  id: ArmPresetKey;
  name: string;
  joints: DhJointParam[];
  defaultPoseDeg: number[];
}

export const ARM_PRESETS: Record<ArmPresetKey, ArmPresetDefinition> = {
  ur5: {
    id: 'ur5',
    name: 'UR5 Industrial (6-DOF)',
    joints: [
      { thetaOffsetDeg: 0, d: 2.8, a: 0, alphaDeg: 90, minDeg: -180, maxDeg: 180, massKg: 3.7 },
      { thetaOffsetDeg: 90, d: 0, a: 8.2, alphaDeg: 0, minDeg: -145, maxDeg: 145, massKg: 8.4 },
      { thetaOffsetDeg: 0, d: 0, a: 7.4, alphaDeg: 0, minDeg: -155, maxDeg: 155, massKg: 2.3 },
      { thetaOffsetDeg: 0, d: 2.1, a: 0, alphaDeg: 90, minDeg: -180, maxDeg: 180, massKg: 1.2 },
      { thetaOffsetDeg: 0, d: 1.9, a: 0, alphaDeg: -90, minDeg: -180, maxDeg: 180, massKg: 1.2 },
      { thetaOffsetDeg: 0, d: 1.6, a: 0, alphaDeg: 0, minDeg: -360, maxDeg: 360, massKg: 0.3 },
    ],
    defaultPoseDeg: [0, 28, -62, 0, 35, 0],
  },
  ur10: {
    id: 'ur10',
    name: 'UR10 Heavy Reach (6-DOF)',
    joints: [
      { thetaOffsetDeg: 0, d: 3.4, a: 0, alphaDeg: 90, minDeg: -180, maxDeg: 180, massKg: 7.1 },
      { thetaOffsetDeg: 90, d: 0, a: 10.2, alphaDeg: 0, minDeg: -140, maxDeg: 140, massKg: 12.7 },
      { thetaOffsetDeg: 0, d: 0, a: 8.8, alphaDeg: 0, minDeg: -155, maxDeg: 155, massKg: 4.3 },
      { thetaOffsetDeg: 0, d: 2.4, a: 0, alphaDeg: 90, minDeg: -180, maxDeg: 180, massKg: 2.0 },
      { thetaOffsetDeg: 0, d: 2.0, a: 0, alphaDeg: -90, minDeg: -180, maxDeg: 180, massKg: 2.0 },
      { thetaOffsetDeg: 0, d: 1.8, a: 0, alphaDeg: 0, minDeg: -360, maxDeg: 360, massKg: 0.4 },
    ],
    defaultPoseDeg: [0, 20, -48, 0, 32, 0],
  },
  kuka_kr6: {
    id: 'kuka_kr6',
    name: 'KUKA KR6 R700',
    joints: [
      { thetaOffsetDeg: 0, d: 3.6, a: 0.8, alphaDeg: 90, minDeg: -170, maxDeg: 170, massKg: 6.2 },
      { thetaOffsetDeg: 90, d: 0, a: 7.2, alphaDeg: 0, minDeg: -115, maxDeg: 115, massKg: 5.5 },
      { thetaOffsetDeg: 0, d: 0, a: 6.4, alphaDeg: 0, minDeg: -135, maxDeg: 145, massKg: 3.6 },
      { thetaOffsetDeg: 0, d: 2.0, a: 0, alphaDeg: 90, minDeg: -185, maxDeg: 185, massKg: 1.9 },
      { thetaOffsetDeg: 0, d: 1.5, a: 0, alphaDeg: -90, minDeg: -120, maxDeg: 120, massKg: 1.1 },
      { thetaOffsetDeg: 0, d: 1.5, a: 0, alphaDeg: 0, minDeg: -350, maxDeg: 350, massKg: 0.6 },
    ],
    defaultPoseDeg: [0, 25, -55, 0, 30, 0],
  },
  abb_irb1200: {
    id: 'abb_irb1200',
    name: 'ABB IRB 1200',
    joints: [
      { thetaOffsetDeg: 0, d: 3.3, a: 0.5, alphaDeg: 90, minDeg: -170, maxDeg: 170, massKg: 5.8 },
      { thetaOffsetDeg: 90, d: 0, a: 7.0, alphaDeg: 0, minDeg: -100, maxDeg: 130, massKg: 5.0 },
      { thetaOffsetDeg: 0, d: 0, a: 6.0, alphaDeg: 0, minDeg: -135, maxDeg: 115, massKg: 3.2 },
      { thetaOffsetDeg: 0, d: 1.8, a: 0, alphaDeg: 90, minDeg: -180, maxDeg: 180, massKg: 1.7 },
      { thetaOffsetDeg: 0, d: 1.3, a: 0, alphaDeg: -90, minDeg: -130, maxDeg: 130, massKg: 1.1 },
      { thetaOffsetDeg: 0, d: 1.5, a: 0, alphaDeg: 0, minDeg: -360, maxDeg: 360, massKg: 0.5 },
    ],
    defaultPoseDeg: [0, 20, -45, 0, 25, 0],
  },
  fanuc_m10: {
    id: 'fanuc_m10',
    name: 'Fanuc M-10iA',
    joints: [
      { thetaOffsetDeg: 0, d: 3.8, a: 1.2, alphaDeg: 90, minDeg: -170, maxDeg: 170, massKg: 6.9 },
      { thetaOffsetDeg: 90, d: 0, a: 8.0, alphaDeg: 0, minDeg: -110, maxDeg: 125, massKg: 6.1 },
      { thetaOffsetDeg: 0, d: 0, a: 6.8, alphaDeg: 0, minDeg: -140, maxDeg: 140, massKg: 4.0 },
      { thetaOffsetDeg: 0, d: 2.2, a: 0, alphaDeg: 90, minDeg: -190, maxDeg: 190, massKg: 2.2 },
      { thetaOffsetDeg: 0, d: 1.5, a: 0, alphaDeg: -90, minDeg: -140, maxDeg: 140, massKg: 1.4 },
      { thetaOffsetDeg: 0, d: 1.7, a: 0, alphaDeg: 0, minDeg: -360, maxDeg: 360, massKg: 0.8 },
    ],
    defaultPoseDeg: [0, 24, -50, 0, 30, 0],
  },
};

export const POSE_PRESETS_DEG: Record<ArmPoseKey, number[]> = {
  home: [0, 0, 0, 0, 0, 0],
  ready: [0, 30, -60, 0, 45, 0],
  pick: [25, 58, -110, 0, 52, 0],
  carry: [0, 45, -90, 0, 45, 90],
  stretch: [0, -10, -18, 0, 8, 0],
};

export interface IndustrialObjectSpec {
  id: TaskObjectId;
  label: string;
  massKg: number;
  pickPos: Vec3;
  placePos: Vec3;
  frictionCoeff: number;
}

export const INDUSTRIAL_OBJECTS: Record<TaskObjectId, IndustrialObjectSpec> = {
  box: {
    id: 'box',
    label: 'Heavy Box',
    massKg: 8.0,
    pickPos: { x: 9.0, y: 1.6, z: 4.5 },
    placePos: { x: -7.5, y: 1.6, z: 5.0 },
    frictionCoeff: 0.65,
  },
  gear: {
    id: 'gear',
    label: 'Precision Gear',
    massKg: 4.5,
    pickPos: { x: 7.5, y: 1.4, z: -4.8 },
    placePos: { x: -6.5, y: 1.4, z: -4.2 },
    frictionCoeff: 0.65,
  },
  canister: {
    id: 'canister',
    label: 'Coolant Canister',
    massKg: 6.0,
    pickPos: { x: 10.2, y: 1.8, z: 0.5 },
    placePos: { x: -8.2, y: 1.8, z: 0.0 },
    frictionCoeff: 0.65,
  },
  welding: {
    id: 'welding',
    label: 'Seam Welding Pass',
    massKg: 1.5,
    pickPos: { x: 8.5, y: 2.2, z: -3.2 },
    placePos: { x: 8.5, y: 2.2, z: 3.2 },
    frictionCoeff: 0.8,
  },
};

export interface CurriculumChallenge {
  id: string;
  title: string;
  description: string;
  criteria: string;
  constraints: string;
  targetPos: Vec3;
  toleranceUnits: number;
  minManipulability?: number;
}

export const CURRICULUM_CHALLENGES: CurriculumChallenge[] = [
  {
    id: 'ch-1',
    title: '01 · Forward & IK Precision Reach',
    description: 'Drive the end-effector to Cartesian coordinate (10.0, 7.0, 3.0) with high dexterity.',
    criteria: 'Distance error <= 0.65 units & no collision',
    constraints: 'Hard Safety Stop ON · DLS IK recommended',
    targetPos: { x: 10.0, y: 7.0, z: 3.0 },
    toleranceUnits: 0.65,
  },
  {
    id: 'ch-2',
    title: '02 · High-Dexterity Sweet Spot',
    description: 'Position the TCP at (8.5, 9.5, -2.5) while keeping Yoshikawa manipulability above 1.2.',
    criteria: 'Error <= 0.70 units & w >= 1.20',
    constraints: 'Avoid extended elbow singularity',
    targetPos: { x: 8.5, y: 9.5, z: -2.5 },
    toleranceUnits: 0.7,
    minManipulability: 1.2,
  },
  {
    id: 'ch-3',
    title: '03 · Cross-Workspace Pallet Pick',
    description: 'Reach near the Heavy Box pickup station at (9.0, 2.2, 4.5) clear of the floor.',
    criteria: 'Error <= 0.85 units & floor clearance valid',
    constraints: 'Enable Downward Tool Pitch for vertical grasp',
    targetPos: { x: 9.0, y: 2.2, z: 4.5 },
    toleranceUnits: 0.85,
  },
  {
    id: 'ch-4',
    title: '04 · Rear-Hemisphere Articulation',
    description: 'Navigate cleanly into the negative-X quadrant at (-7.5, 8.0, 2.5).',
    criteria: 'Error <= 0.75 units',
    constraints: 'Use RRT* or smooth LSPB trajectory if obstructed',
    targetPos: { x: -7.5, y: 8.0, z: 2.5 },
    toleranceUnits: 0.75,
  },
  {
    id: 'ch-5',
    title: '05 · Overhead Assembly Alignment',
    description: 'Align vertically above the centerline fixture at (0.5, 14.2, 0.5).',
    criteria: 'Error <= 0.75 units',
    constraints: 'Null-Space Limit Avoidance active',
    targetPos: { x: 0.5, y: 14.2, z: 0.5 },
    toleranceUnits: 0.75,
  },
];

export type ScriptOp =
  | { type: 'speed'; value: number }
  | { type: 'moveToTarget'; target: 'box' | 'gear' | 'canister' | 'home' | 'pallet' }
  | { type: 'moveToCoords'; pos: Vec3 }
  | { type: 'grip'; close: boolean }
  | { type: 'wait'; sec: number };

/** Safe declarative parser for Python-like automation DSL (no eval/Function execution). */
export function parseRobotScript(source: string): { ops: ScriptOp[]; errors: string[] } {
  const ops: ScriptOp[] = [];
  const errors: string[] = [];
  const lines = source.split(/\r?\n/);

  for (let i = 0; i < lines.length; i++) {
    const raw = lines[i].trim();
    if (!raw || raw.startsWith('#')) continue;

    const speedM = /^robot\.speed\(\s*([0-9]*\.?[0-9]+)\s*\)$/.exec(raw);
    if (speedM) {
      ops.push({ type: 'speed', value: Math.max(0.2, Math.min(4.0, parseFloat(speedM[1]))) });
      continue;
    }

    const moveTgtM = /^robot\.moveTo\(\s*target\s*=\s*["']([a-zA-Z0-9_]+)["']\s*\)$/.exec(raw);
    if (moveTgtM) {
      const t = moveTgtM[1].toLowerCase();
      if (t === 'box' || t === 'gear' || t === 'canister' || t === 'home' || t === 'pallet') {
        ops.push({ type: 'moveToTarget', target: t });
      } else {
        errors.push(`Line ${i + 1}: Unknown target "${moveTgtM[1]}"`);
      }
      continue;
    }

    const moveCoordM =
      /^robot\.moveTo\(\s*x\s*=\s*(-?[0-9]*\.?[0-9]+)\s*,\s*y\s*=\s*(-?[0-9]*\.?[0-9]+)\s*,\s*z\s*=\s*(-?[0-9]*\.?[0-9]+)\s*\)$/.exec(raw);
    if (moveCoordM) {
      ops.push({
        type: 'moveToCoords',
        pos: {
          x: parseFloat(moveCoordM[1]),
          y: parseFloat(moveCoordM[2]),
          z: parseFloat(moveCoordM[3]),
        },
      });
      continue;
    }

    const gripM = /^robot\.grip\(\s*close\s*=\s*(True|False|true|false)\s*\)$/.exec(raw);
    if (gripM) {
      ops.push({ type: 'grip', close: gripM[1].toLowerCase() === 'true' });
      continue;
    }

    const waitM = /^robot\.wait\(\s*([0-9]*\.?[0-9]+)\s*\)$/.exec(raw);
    if (waitM) {
      ops.push({ type: 'wait', sec: Math.min(5, Math.max(0.1, parseFloat(waitM[1]))) });
      continue;
    }

    errors.push(`Line ${i + 1}: Unsupported syntax "${raw}"`);
  }

  return { ops, errors };
}

export function generateRobotCode(
  format: ExportCodeFormat,
  waypointsDeg: readonly number[][],
  eePositions: readonly Vec3[],
): { filename: string; content: string } {
  if (format === 'gcode') {
    const lines = [
      '; Nexus Manipulator — Exported Cartesian G-Code Trajectory',
      'G21 ; millimeters / scaled units',
      'G90 ; absolute positioning',
    ];
    eePositions.forEach((p, idx) => {
      lines.push(`G1 X${(p.x * 10).toFixed(2)} Y${(p.z * 10).toFixed(2)} Z${(p.y * 10).toFixed(2)} F1200 ; WP_${idx + 1}`);
    });
    lines.push('M30 ; end program');
    return { filename: 'nexus_trajectory.gcode', content: lines.join('\n') };
  }

  if (format === 'urscript') {
    const lines = ['def nexus_program():', '  set_tcp(p[0,0,0.08,0,0,0])'];
    waypointsDeg.forEach((q, idx) => {
      const rad = q.slice(0, 6).map((d) => ((d * Math.PI) / 180).toFixed(4));
      while (rad.length < 6) rad.push('0.0000');
      lines.push(`  movej([${rad.join(', ')}], a=1.2, v=0.8) # WP_${idx + 1}`);
    });
    lines.push('end');
    return { filename: 'nexus_program.script', content: lines.join('\n') };
  }

  const lines = [
    '# ROS 2 MoveIt / FollowJointTrajectory Joint Goal Snippet',
    'import rclpy',
    'from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint',
    'from builtin_interfaces.msg import Duration',
    '',
    'traj = JointTrajectory()',
    `traj.joint_names = [${Array.from({ length: waypointsDeg[0]?.length ?? 6 }, (_, i) => `'joint_${i + 1}'`).join(', ')}]`,
  ];
  waypointsDeg.forEach((q, idx) => {
    const rad = q.map((d) => ((d * Math.PI) / 180).toFixed(4));
    lines.push(`pt_${idx} = JointTrajectoryPoint(positions=[${rad.join(', ')}], time_from_start=Duration(sec=${idx + 1}))`);
    lines.push(`traj.points.append(pt_${idx})`);
  });
  return { filename: 'ros2_joint_trajectory.py', content: lines.join('\n') };
}
