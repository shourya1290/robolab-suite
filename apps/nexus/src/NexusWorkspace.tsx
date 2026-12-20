import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  DhJointParam,
  Vec3,
  computeLinearJacobian,
  computeManipulability,
  dist3,
  forwardKinematics,
  yAxisOf,
} from '@robosim/core-math';
import {
  ARM_PRESETS,
  ArmPoseKey,
  ArmPresetKey,
  CURRICULUM_CHALLENGES,
  ExportCodeFormat,
  INDUSTRIAL_OBJECTS,
  IkSolverKind,
  POSE_PRESETS_DEG,
  TaskObjectId,
  TrajectorySample,
  TrajectorySpaceKind,
  WorkspaceSamplePoint,
  buildTrajectorySamples,
  checkArmCollisions,
  computeGraspStability,
  computeJointTorquesNm,
  generateRobotCode,
  parseRobotScript,
  planRrtStarPath,
  sampleReachabilityCloud,
  solveInverseKinematics,
} from '@robosim/algorithms';
import { CompactBarChart, RoboSimBridgeClient, SparklineChart, SuiteTopBar } from '@robosim/ui-kit';
import { Play, Sparkles, GraduationCap, Code2, Camera, Trash2, BookOpen } from 'lucide-react';
import { NexusViewport3D } from './NexusViewport3D';

export interface NexusWorkspaceProps {
  onBackToHub?: () => void;
}

type LeftTab = 'kine' | 'path' | 'dyn' | 'ide';
type KineSubTab = 'jog' | 'dhedit';

const SAVED_DH_STORAGE_KEY = 'hermes_robosim_custom_dh_v1';

const DEFAULT_SCRIPT = `# Nexus Manipulator Automation Script
robot.speed(1.5)
robot.moveTo(target="box")
robot.grip(close=True)
robot.moveTo(target="pallet")
robot.grip(close=False)
robot.moveTo(target="home")`;

export const NexusWorkspace: React.FC<NexusWorkspaceProps> = ({ onBackToHub }) => {
  const [theme, setTheme] = useState<'dark' | 'light'>('dark');
  const [leftTab, setLeftTab] = useState<LeftTab>('kine');
  const [kineSub, setKineSub] = useState<KineSubTab>('jog');
  const [presetKey, setPresetKey] = useState<ArmPresetKey>('ur5');
  const [joints, setJoints] = useState<DhJointParam[]>(() => ARM_PRESETS.ur5.joints.map((j) => ({ ...j })));
  const [qDeg, setQDeg] = useState<number[]>(() => [...ARM_PRESETS.ur5.defaultPoseDeg]);
  const [qdDeg, setQdDeg] = useState<number[]>(() => [0, 0, 0, 0, 0, 0]);
  const [qddDeg, setQddDeg] = useState<number[]>(() => [0, 0, 0, 0, 0, 0]);

  const [ikTarget, setIkTarget] = useState<Vec3>({ x: 10.5, y: 7.5, z: 2.5 });
  const [ikSolver, setIkSolver] = useState<IkSolverKind>('dls');
  const [nullSpaceBias, setNullSpaceBias] = useState(true);
  const [downwardPitch, setDownwardPitch] = useState(false);
  const [ikStatus, setIkStatus] = useState('IK Solver Ready (DLS)');

  const [trajSpace, setTrajSpace] = useState<TrajectorySpaceKind>('joint');
  const [useQuintic, setUseQuintic] = useState(false);
  const [lspbBlend, setLspbBlend] = useState(0.25);
  const [trajDuration, setTrajDuration] = useState(2.0);
  const [safetyStop, setSafetyStop] = useState(true);
  const [waypoints, setWaypoints] = useState<number[][]>([]);
  const [plannedPoints, setPlannedPoints] = useState<Vec3[]>([]);
  const [ghostPoints, setGhostPoints] = useState<Vec3[]>([]);
  const [teachMode, setTeachMode] = useState(false);

  const [activeObject, setActiveObject] = useState<TaskObjectId>('box');
  const [objectPos, setObjectPos] = useState<Vec3>(() => ({ ...INDUSTRIAL_OBJECTS.box.pickPos }));
  const [carriedMassKg, setCarriedMassKg] = useState(0);
  const [gripperClosed, setGripperClosed] = useState(false);
  const [taskStatus, setTaskStatus] = useState('Task Engine Idle');

  const [gravityY, setGravityY] = useState(-9.81);
  const [showWorkspace, setShowWorkspace] = useState(false);
  const [workspaceSamples, setWorkspaceSamples] = useState<WorkspaceSamplePoint[]>([]);
  const [trail, setTrail] = useState<Vec3[]>([]);

  const [scriptText, setScriptText] = useState(DEFAULT_SCRIPT);
  const [scriptStatus, setScriptStatus] = useState('IDE Ready');

  const [showAnalytics, setShowAnalytics] = useState(false);
  const [showCurriculum, setShowCurriculum] = useState(false);
  const [completedChallenges, setCompletedChallenges] = useState<Set<string>>(() => new Set());
  const [exportModal, setExportModal] = useState<{ filename: string; content: string } | null>(null);
  const [exportFmt, setExportFmt] = useState<ExportCodeFormat>('gcode');
  const [copiedFlag, setCopiedFlag] = useState(false);
  const [fps, setFps] = useState(60);
  const [snapCounter, setSnapCounter] = useState(0);
  const [rosConnected, setRosConnected] = useState(false);
  const [rosLogs, setRosLogs] = useState<string[]>([]);

  // Local saved DH configs (replacing cloud auth dependency cleanly)
  const [customConfigName, setCustomConfigName] = useState('');
  const [savedConfigs, setSavedConfigs] = useState<Record<string, DhJointParam[]>>(() => {
    try {
      const raw = localStorage.getItem(SAVED_DH_STORAGE_KEY);
      return raw ? JSON.parse(raw) : {};
    } catch {
      return {};
    }
  });
  const [selectedSavedName, setSelectedSavedName] = useState('');

  const [velHistory, setVelHistory] = useState<Array<[number, number, number]>>([[0, 0, 0], [0, 0, 0]]);
  const [accHistory, setAccHistory] = useState<Array<[number, number, number]>>([[0, 0, 0], [0, 0, 0]]);

  const bridgeRef = useRef(new RoboSimBridgeClient());
  const animCancelRef = useRef<(() => void) | null>(null);

  // Derived real-time kinematics, Jacobian, manipulability, collision & dynamics
  const { jacobian, fk } = useMemo(() => computeLinearJacobian(joints, qDeg), [joints, qDeg]);
  const eePos = fk.positions[joints.length];
  const manip = useMemo(() => computeManipulability(jacobian), [jacobian]);
  const colCheck = useMemo(() => checkArmCollisions(joints, qDeg), [joints, qDeg]);
  const torques = useMemo(
    () => computeJointTorquesNm(joints, qDeg, qdDeg, qddDeg, carriedMassKg, gravityY),
    [joints, qDeg, qdDeg, qddDeg, carriedMassKg, gravityY],
  );
  const graspReport = useMemo(() => {
    const toolAxis = yAxisOf(fk.endEffector);
    return computeGraspStability(carriedMassKg || INDUSTRIAL_OBJECTS[activeObject].massKg, toolAxis.y);
  }, [activeObject, carriedMassKg, fk.endEffector]);

  useEffect(() => {
    const client = bridgeRef.current;
    const unsub = client.onStatusChange(setRosConnected);
    client.connect();
    return () => {
      unsub();
      client.disconnect();
    };
  }, []);

  // Curriculum auto-verification whenever EE moves
  useEffect(() => {
    setCompletedChallenges((prev) => {
      let changed = false;
      const next = new Set(prev);
      for (const ch of CURRICULUM_CHALLENGES) {
        if (next.has(ch.id)) continue;
        const d = dist3(eePos, ch.targetPos);
        const manipOk = !ch.minManipulability || manip.w >= ch.minManipulability;
        if (d <= ch.toleranceUnits && manipOk && !colCheck.collided) {
          next.add(ch.id);
          changed = true;
        }
      }
      return changed ? next : prev;
    });
  }, [colCheck.collided, eePos, manip.w]);

  // Publish ROS 2 /joint_states on joint change
  useEffect(() => {
    const line = `pub /nexus/joint_states q=[${qDeg.map((v) => v.toFixed(1)).join(', ')}] ee=(${eePos.x.toFixed(1)}, ${eePos.y.toFixed(1)}, ${eePos.z.toFixed(1)})`;
    setRosLogs((prev) => [line, ...prev].slice(0, 14));
    bridgeRef.current.publish('nexus', '/nexus/joint_states', { q_deg: qDeg, ee_pos: eePos, manip_w: manip.w });
  }, [eePos, manip.w, qDeg]);

  // Shortcut keys: T toggles Teach Mode
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
      if (e.key.toLowerCase() === 't') {
        setTeachMode((v) => !v);
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);

  const updateTrailWithPose = useCallback((p: Vec3) => {
    setTrail((prev) => {
      const last = prev[prev.length - 1];
      if (last && dist3(last, p) < 0.25) return prev;
      return [...prev.slice(-260), p];
    });
  }, []);

  const setJointValue = (idx: number, val: number) => {
    setQDeg((prev) => {
      const next = [...prev];
      next[idx] = val;
      const newEe = forwardKinematics(joints, next).positions[joints.length];
      updateTrailWithPose(newEe);
      return next;
    });
  };

  const applyPosePreset = (poseKey: ArmPoseKey) => {
    const targetQ = POSE_PRESETS_DEG[poseKey].slice(0, joints.length);
    if (safetyStop && checkArmCollisions(joints, targetQ).collided) {
      setIkStatus('Preset blocked by Hard Safety Stop');
      return;
    }
    setQDeg(targetQ);
    updateTrailWithPose(forwardKinematics(joints, targetQ).positions[joints.length]);
    setIkStatus(`Loaded pose: ${poseKey.toUpperCase()}`);
  };

  const handleSolveIk = useCallback(
    (tgt: Vec3) => {
      const sol = solveInverseKinematics(joints, qDeg, tgt, {
        solver: ikSolver,
        nullSpaceBias,
        downwardToolPitch: downwardPitch,
        safetyStop,
      });
      if (sol.collided && safetyStop) {
        setIkStatus('Blocked: Safety collision guard');
        return;
      }
      setQDeg(sol.qDeg);
      updateTrailWithPose(forwardKinematics(joints, sol.qDeg).positions[joints.length]);
      setIkStatus(
        `${sol.converged ? 'Solution Found' : 'Best Approx'} (${ikSolver.toUpperCase()}) err=${sol.errorDist.toFixed(2)} in ${sol.solveTimeMs.toFixed(1)}ms`,
      );
    },
    [downwardPitch, ikSolver, joints, nullSpaceBias, qDeg, safetyStop, updateTrailWithPose],
  );

  const playSamples = useCallback(
    (samples: TrajectorySample[], onDone?: () => void) => {
      animCancelRef.current?.();
      if (samples.length === 0) {
        onDone?.();
        return;
      }
      let cancelled = false;
      let idx = 0;
      const startMs = performance.now();

      const step = () => {
        if (cancelled) return;
        const elapsedSec = (performance.now() - startMs) / 1000;
        while (idx < samples.length - 1 && samples[idx + 1].timeSec <= elapsedSec) {
          idx++;
        }
        const s = samples[idx];
        if (safetyStop && checkArmCollisions(joints, s.qDeg).collided) {
          setIkStatus('HARD SAFETY STOP triggered during trajectory');
          cancelled = true;
          return;
        }
        setQDeg(s.qDeg);
        setQdDeg(s.velDegPerSec);
        setQddDeg(s.accDegPerSecSq);
        updateTrailWithPose(s.eePos);
        setVelHistory((prev) => [...prev.slice(-79), [s.velDegPerSec[0] ?? 0, s.velDegPerSec[1] ?? 0, s.velDegPerSec[2] ?? 0]]);
        setAccHistory((prev) => [...prev.slice(-79), [s.accDegPerSecSq[0] ?? 0, s.accDegPerSecSq[1] ?? 0, s.accDegPerSecSq[2] ?? 0]]);

        if (idx >= samples.length - 1) {
          setQdDeg(new Array(joints.length).fill(0));
          setQddDeg(new Array(joints.length).fill(0));
          onDone?.();
          return;
        }
        requestAnimationFrame(step);
      };
      requestAnimationFrame(step);
      animCancelRef.current = () => {
        cancelled = true;
      };
    },
    [joints, safetyStop, updateTrailWithPose],
  );

  const handleRunTrajectory = () => {
    const wpList = waypoints.length >= 2 ? waypoints : [qDeg, ...waypoints];
    if (wpList.length < 2) {
      const targetQ = solveInverseKinematics(joints, qDeg, ikTarget, { solver: ikSolver, nullSpaceBias }).qDeg;
      const samples = buildTrajectorySamples(
        joints,
        [qDeg, targetQ],
        trajDuration,
        useQuintic ? 'quintic' : 'lspb',
        trajSpace,
        lspbBlend,
      );
      setPlannedPoints(samples.map((s) => s.eePos));
      playSamples(samples);
      return;
    }
    const samples = buildTrajectorySamples(
      joints,
      wpList,
      trajDuration,
      useQuintic ? 'quintic' : 'lspb',
      trajSpace,
      lspbBlend,
    );
    setPlannedPoints(samples.map((s) => s.eePos));
    playSamples(samples);
  };

  const handleRrtPlan = () => {
    const rrt = planRrtStarPath(eePos, ikTarget, undefined, Date.now() % 10000);
    setPlannedPoints(rrt.points);
    const qWaypoints: number[][] = [qDeg];
    let curr = [...qDeg];
    for (let i = 1; i < rrt.points.length; i++) {
      const sol = solveInverseKinematics(joints, curr, rrt.points[i], { solver: 'dls', nullSpaceBias: true });
      curr = sol.qDeg;
      qWaypoints.push(curr);
    }
    setWaypoints(qWaypoints);
    const samples = buildTrajectorySamples(
      joints,
      qWaypoints,
      trajDuration,
      useQuintic ? 'quintic' : 'lspb',
      'cartesian',
      lspbBlend,
    );
    playSamples(samples);
    setIkStatus(`RRT* ${rrt.found ? 'Path Found' : 'Best Approx'} (${rrt.points.length} nodes)`);
  };

  const handleExecuteIndustrialTask = () => {
    const spec = INDUSTRIAL_OBJECTS[activeObject];
    setTaskStatus(`Approaching ${spec.label}...`);
    const hoverPick: Vec3 = { x: spec.pickPos.x, y: spec.pickPos.y + 3.0, z: spec.pickPos.z };
    const hoverPlace: Vec3 = { x: spec.placePos.x, y: spec.placePos.y + 3.0, z: spec.placePos.z };
    const qHome = POSE_PRESETS_DEG.ready.slice(0, joints.length);
    const qHoverPick = solveInverseKinematics(joints, qDeg, hoverPick, { solver: 'dls', downwardToolPitch: true }).qDeg;
    const qPick = solveInverseKinematics(joints, qHoverPick, spec.pickPos, { solver: 'dls', downwardToolPitch: true }).qDeg;
    const qHoverPlace = solveInverseKinematics(joints, qPick, hoverPlace, { solver: 'dls', downwardToolPitch: true }).qDeg;
    const qPlace = solveInverseKinematics(joints, qHoverPlace, spec.placePos, { solver: 'dls', downwardToolPitch: true }).qDeg;

    const toPick = buildTrajectorySamples(joints, [qDeg, qHoverPick, qPick], 1.8, 'quintic', 'joint');
    playSamples(toPick, () => {
      setGripperClosed(true);
      setCarriedMassKg(spec.massKg);
      setTaskStatus(`Grasped ${spec.label} (${spec.massKg.toFixed(1)} kg) — transporting...`);
      const toPlace = buildTrajectorySamples(joints, [qPick, qHoverPick, qHoverPlace, qPlace], 2.4, 'quintic', 'joint');
      playSamples(toPlace, () => {
        setObjectPos({ ...spec.placePos });
        setGripperClosed(false);
        setCarriedMassKg(0);
        setTaskStatus('Task Completed!');
        const backHome = buildTrajectorySamples(joints, [qPlace, qHome], 1.2, 'lspb', 'joint');
        playSamples(backHome);
      });
    });
  };

  const handleDofChange = (dof: number) => {
    const base = ARM_PRESETS[presetKey].joints;
    const nextJoints: DhJointParam[] = [];
    for (let i = 0; i < dof; i++) {
      nextJoints.push({ ...(base[i] ?? ARM_PRESETS.ur5.joints[i]) });
    }
    setJoints(nextJoints);
    setQDeg(ARM_PRESETS[presetKey].defaultPoseDeg.slice(0, dof));
    if (showWorkspace) {
      setWorkspaceSamples(sampleReachabilityCloud(nextJoints, 1400, 777));
    }
  };

  const handleToggleWorkspace = () => {
    setShowWorkspace((prev) => {
      const next = !prev;
      if (next) {
        setWorkspaceSamples(sampleReachabilityCloud(joints, 1400, 777));
      }
      return next;
    });
  };

  const handlePreviewScript = (execute: boolean) => {
    const parsed = parseRobotScript(scriptText);
    if (parsed.errors.length > 0) {
      setScriptStatus(`Syntax Error: ${parsed.errors[0]}`);
      return;
    }
    const spec = INDUSTRIAL_OBJECTS[activeObject];
    const pts: Vec3[] = [eePos];
    const qs: number[][] = [qDeg];
    let currQ = [...qDeg];

    for (const op of parsed.ops) {
      if (op.type === 'moveToTarget') {
        const dest: Vec3 =
          op.target === 'home'
            ? forwardKinematics(joints, POSE_PRESETS_DEG.ready.slice(0, joints.length)).positions[joints.length]
            : op.target === 'pallet'
            ? spec.placePos
            : INDUSTRIAL_OBJECTS[op.target].pickPos;
        const sol = solveInverseKinematics(joints, currQ, dest, { solver: 'dls', nullSpaceBias: true });
        currQ = sol.qDeg;
        qs.push(currQ);
        pts.push(dest);
      } else if (op.type === 'moveToCoords') {
        const sol = solveInverseKinematics(joints, currQ, op.pos, { solver: 'dls', nullSpaceBias: true });
        currQ = sol.qDeg;
        qs.push(currQ);
        pts.push(op.pos);
      }
    }

    setGhostPoints(pts);
    if (!execute) {
      setScriptStatus(`Ghost preview ready (${pts.length - 1} moves)`);
      return;
    }
    setScriptStatus(`Executing ${parsed.ops.length} DSL ops...`);
    const samples = buildTrajectorySamples(joints, qs, Math.max(1.2, qs.length * 0.8), 'quintic', 'joint');
    playSamples(samples, () => setScriptStatus('DSL Program Complete'));
  };

  return (
    <div className="rs-root" data-robosim-theme={theme}>
      <SuiteTopBar
        title="NEXUS 6-DOF"
        subtitle="Manipulator Kinematics, Planning & Dynamics"
        accentColor="var(--rs-violet)"
        fps={fps}
        rosConnected={rosConnected}
        onBackToHub={onBackToHub}
        theme={theme}
        onToggleTheme={() => setTheme((t) => (t === 'dark' ? 'light' : 'dark'))}
        rightExtra={
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: 5 }}>
            <button type="button" className={`rs-btn sm ${showAnalytics ? 'active' : 'violet'}`} onClick={() => setShowAnalytics((v) => !v)}>
              <Sparkles size={12} /> ANALYTICS
            </button>
            <button type="button" className="rs-btn sm amber" onClick={() => setShowCurriculum(true)}>
              <GraduationCap size={12} /> CURRICULUM ({completedChallenges.size}/5)
            </button>
            <button type="button" className="rs-btn sm" onClick={() => setSnapCounter((c) => c + 1)}>
              <Camera size={12} /> SNAP
            </button>
          </div>
        }
      />

      <div className="rs-workspace">
        {/* LEFT CONTROL SIDEBAR */}
        <aside className="rs-sidebar">
          <div className="rs-panel" style={{ padding: 6 }}>
            <div style={{ display: 'grid', gridTemplateColumns: 'repeat(4, minmax(0, 1fr))', gap: 4 }}>
              {([
                ['kine', 'KINE'],
                ['path', 'PATH'],
                ['dyn', 'DYN'],
                ['ide', 'IDE'],
              ] as const).map(([id, label]) => (
                <button key={id} type="button" className={`rs-btn sm ${leftTab === id ? 'active' : ''}`} onClick={() => setLeftTab(id)}>
                  {label}
                </button>
              ))}
            </div>
          </div>

          {leftTab === 'kine' && (
            <>
              <div className="rs-panel" style={{ padding: 6 }}>
                <div className="rs-grid-2">
                  <button type="button" className={`rs-btn sm ${kineSub === 'jog' ? 'active' : ''}`} onClick={() => setKineSub('jog')}>
                    JOG
                  </button>
                  <button type="button" className={`rs-btn sm ${kineSub === 'dhedit' ? 'active' : ''}`} onClick={() => setKineSub('dhedit')}>
                    DH EDIT
                  </button>
                </div>
              </div>

              {kineSub === 'jog' ? (
                <>
                  <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                    <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                      <span className="rs-section-title" style={{ margin: 0 }}>Forward Kinematics</span>
                      <button type="button" className="rs-btn sm" onClick={() => applyPosePreset('home')}>HOME</button>
                    </div>
                    {joints.map((j, idx) => (
                      <label key={idx} style={{ fontSize: 11 }}>
                        <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                          <span>J{idx + 1} θ</span>
                          <span className="rs-mono">{(qDeg[idx] ?? 0).toFixed(1)}°</span>
                        </div>
                        <input
                          className="rs-range"
                          type="range"
                          min={j.minDeg}
                          max={j.maxDeg}
                          step={1}
                          value={qDeg[idx] ?? 0}
                          onChange={(e) => setJointValue(idx, Number(e.target.value))}
                        />
                      </label>
                    ))}
                  </div>

                  <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                    <div className="rs-section-title">Pose Presets</div>
                    <div className="rs-grid-3">
                      {(['home', 'ready', 'pick', 'carry', 'stretch'] as ArmPoseKey[]).map((pk) => (
                        <button key={pk} type="button" className="rs-btn sm" onClick={() => applyPosePreset(pk)}>
                          {pk.toUpperCase()}
                        </button>
                      ))}
                      <button type="button" className="rs-btn danger sm" onClick={() => setTrail([])}>
                        CLEAR
                      </button>
                    </div>
                  </div>

                  <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                    <div className="rs-section-title">Inverse Kinematics</div>
                    <div className="rs-grid-3">
                      {(['x', 'y', 'z'] as const).map((ax) => (
                        <label key={ax} style={{ fontSize: 10 }}>
                          {ax.toUpperCase()}
                          <input
                            className="rs-input"
                            style={{ width: '100%' }}
                            type="number"
                            step={0.5}
                            value={ikTarget[ax]}
                            onChange={(e) => setIkTarget((t) => ({ ...t, [ax]: Number(e.target.value) }))}
                          />
                        </label>
                      ))}
                    </div>
                    <div className="rs-grid-2">
                      <button type="button" className={`rs-btn sm ${ikSolver === 'dls' ? 'active' : ''}`} onClick={() => setIkSolver('dls')}>
                        DLS (JACOBIAN)
                      </button>
                      <button type="button" className={`rs-btn sm ${ikSolver === 'ccd' ? 'active' : ''}`} onClick={() => setIkSolver('ccd')}>
                        DAMPED CCD
                      </button>
                    </div>
                    <label className="rs-toggle-row">
                      <span style={{ fontSize: 11 }}>Null-Space Limit Avoidance</span>
                      <input type="checkbox" checked={nullSpaceBias} onChange={(e) => setNullSpaceBias(e.target.checked)} />
                    </label>
                    <label className="rs-toggle-row">
                      <span style={{ fontSize: 11 }}>Downward Tool Pitch (-Y)</span>
                      <input type="checkbox" checked={downwardPitch} onChange={(e) => setDownwardPitch(e.target.checked)} />
                    </label>
                    <button type="button" className="rs-btn violet" onClick={() => handleSolveIk(ikTarget)} data-testid="nexus-solve-ik">
                      SOLVE IK
                    </button>
                    <div className="rs-mono" style={{ fontSize: 10, color: 'var(--rs-cyan)' }}>{ikStatus}</div>
                  </div>
                </>
              ) : (
                <>
                  <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                    <div className="rs-section-title">Robot Presets</div>
                    <div style={{ display: 'flex', gap: 6 }}>
                      <select
                        className="rs-select"
                        style={{ flex: 1 }}
                        value={presetKey}
                        onChange={(e) => setPresetKey(e.target.value as ArmPresetKey)}
                      >
                        {Object.values(ARM_PRESETS).map((pr) => (
                          <option key={pr.id} value={pr.id}>{pr.name}</option>
                        ))}
                      </select>
                      <button
                        type="button"
                        className="rs-btn violet sm"
                        onClick={() => {
                          const p = ARM_PRESETS[presetKey];
                          setJoints(p.joints.map((j) => ({ ...j })));
                          setQDeg([...p.defaultPoseDeg]);
                        }}
                      >
                        APPLY
                      </button>
                    </div>
                  </div>

                  <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                    <div className="rs-section-title">DH Parameters (Live Rebuild)</div>
                    {joints.map((j, idx) => (
                      <div key={idx} style={{ display: 'grid', gridTemplateColumns: '24px repeat(4, 1fr)', gap: 4, alignItems: 'center', fontSize: 10 }}>
                        <span className="rs-mono">J{idx + 1}</span>
                        {(['thetaOffsetDeg', 'd', 'a', 'alphaDeg'] as const).map((field) => (
                          <input
                            key={field}
                            className="rs-input"
                            style={{ width: '100%', padding: '2px 4px', fontSize: 10 }}
                            type="number"
                            value={j[field]}
                            title={field}
                            onChange={(e) => {
                              const val = Number(e.target.value);
                              setJoints((prev) => prev.map((row, rIdx) => (rIdx === idx ? { ...row, [field]: val } : row)));
                            }}
                          />
                        ))}
                      </div>
                    ))}
                  </div>

                  <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                    <div className="rs-section-title">Local Saved Configs</div>
                    <div style={{ display: 'flex', gap: 4 }}>
                      <input
                        className="rs-input"
                        style={{ flex: 1 }}
                        placeholder="Config name..."
                        value={customConfigName}
                        onChange={(e) => setCustomConfigName(e.target.value)}
                      />
                      <button
                        type="button"
                        className="rs-btn amber sm"
                        onClick={() => {
                          if (!customConfigName.trim()) return;
                          const next = { ...savedConfigs, [customConfigName.trim()]: joints };
                          setSavedConfigs(next);
                          localStorage.setItem(SAVED_DH_STORAGE_KEY, JSON.stringify(next));
                          setSelectedSavedName(customConfigName.trim());
                          setCustomConfigName('');
                        }}
                      >
                        SAVE
                      </button>
                    </div>
                    <div style={{ display: 'flex', gap: 4 }}>
                      <select
                        className="rs-select"
                        style={{ flex: 1 }}
                        value={selectedSavedName}
                        onChange={(e) => setSelectedSavedName(e.target.value)}
                      >
                        <option value="">— SAVED CONFIGS —</option>
                        {Object.keys(savedConfigs).map((k) => (
                          <option key={k} value={k}>{k}</option>
                        ))}
                      </select>
                      <button
                        type="button"
                        className="rs-btn sm"
                        onClick={() => {
                          const loaded = savedConfigs[selectedSavedName];
                          if (loaded) setJoints(loaded.map((j) => ({ ...j })));
                        }}
                      >
                        LOAD
                      </button>
                      <button
                        type="button"
                        className="rs-btn danger sm"
                        onClick={() => {
                          if (!selectedSavedName) return;
                          const next = { ...savedConfigs };
                          delete next[selectedSavedName];
                          setSavedConfigs(next);
                          localStorage.setItem(SAVED_DH_STORAGE_KEY, JSON.stringify(next));
                          setSelectedSavedName('');
                        }}
                      >
                        DEL
                      </button>
                    </div>
                  </div>
                </>
              )}
            </>
          )}

          {leftTab === 'path' && (
            <>
              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div className="rs-section-title">Trajectory Engine</div>
                <div className="rs-grid-2">
                  <button type="button" className={`rs-btn sm ${trajSpace === 'joint' ? 'active' : ''}`} onClick={() => setTrajSpace('joint')}>
                    LSPB JOINT
                  </button>
                  <button type="button" className={`rs-btn sm ${trajSpace === 'cartesian' ? 'active' : ''}`} onClick={() => setTrajSpace('cartesian')}>
                    CARTESIAN
                  </button>
                </div>
                <label className="rs-toggle-row">
                  <span>Quintic (C²) Profile</span>
                  <input type="checkbox" checked={useQuintic} onChange={(e) => setUseQuintic(e.target.checked)} />
                </label>
                <label style={{ fontSize: 11 }}>
                  <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                    <span>Blend tb</span>
                    <span className="rs-mono">{lspbBlend.toFixed(2)}</span>
                  </div>
                  <input className="rs-range" type="range" min={0.05} max={0.45} step={0.05} value={lspbBlend} onChange={(e) => setLspbBlend(Number(e.target.value))} />
                </label>
                <label style={{ fontSize: 11 }}>
                  <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                    <span>Duration</span>
                    <span className="rs-mono">{trajDuration.toFixed(1)}s</span>
                  </div>
                  <input className="rs-range" type="range" min={0.5} max={5.0} step={0.5} value={trajDuration} onChange={(e) => setTrajDuration(Number(e.target.value))} />
                </label>
                <div style={{ display: 'flex', gap: 4 }}>
                  <button type="button" className="rs-btn violet sm" style={{ flex: 1 }} onClick={handleRunTrajectory}>▶ RUN PATH</button>
                  <button type="button" className="rs-btn primary sm" style={{ flex: 1 }} onClick={handleRrtPlan}>RRT* PLAN</button>
                  <button type="button" className="rs-btn danger sm" onClick={() => { setWaypoints([]); setPlannedPoints([]); }}>CLR</button>
                </div>
                <label className="rs-toggle-row">
                  <span style={{ color: 'var(--rs-rose)', fontWeight: 700, fontSize: 11 }}>HARD SAFETY STOP</span>
                  <input type="checkbox" checked={safetyStop} onChange={(e) => setSafetyStop(e.target.checked)} />
                </label>
              </div>

              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div className="rs-section-title">Teach Mode ({waypoints.length} WPs)</div>
                <button type="button" className={`rs-btn sm ${teachMode ? 'amber' : ''}`} onClick={() => setTeachMode((v) => !v)}>
                  {teachMode ? 'TEACH MODE: ON (Drag Gizmo)' : 'TEACH MODE: OFF [T]'}
                </button>
                <div className="rs-grid-2">
                  <button type="button" className="rs-btn sm" onClick={() => setWaypoints((w) => [...w, [...qDeg]])}>
                    + RECORD WP
                  </button>
                  <button type="button" className="rs-btn danger sm" onClick={() => setWaypoints([])}>
                    <Trash2 size={11} /> CLEAR
                  </button>
                </div>
              </div>

              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div className="rs-section-title">Industrial Pick & Place + Grasp Metric</div>
                <div style={{ display: 'flex', gap: 4 }}>
                  <select
                    className="rs-select"
                    style={{ flex: 1 }}
                    value={activeObject}
                    onChange={(e) => {
                      const id = e.target.value as TaskObjectId;
                      setActiveObject(id);
                      setObjectPos({ ...INDUSTRIAL_OBJECTS[id].pickPos });
                    }}
                  >
                    {Object.values(INDUSTRIAL_OBJECTS).map((o) => (
                      <option key={o.id} value={o.id}>{o.label} ({o.massKg}kg)</option>
                    ))}
                  </select>
                  <button type="button" className="rs-btn primary sm" onClick={handleExecuteIndustrialTask} data-testid="nexus-run-task">
                    RUN
                  </button>
                </div>
                <div className="rs-mono" style={{ fontSize: 10.5, color: 'var(--rs-cyan)' }}>{taskStatus}</div>
                <div className="rs-badge" style={{ justifyContent: 'space-between' }}>
                  <span>GRASP ε = {graspReport.epsilonScore}</span>
                  <span style={{ color: graspReport.forceClosureValid ? 'var(--rs-emerald)' : 'var(--rs-rose)' }}>
                    μ=0.65 {graspReport.forceClosureValid ? 'VALID' : 'SLIP'}
                  </span>
                </div>
              </div>

              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div className="rs-section-title">Code Generator</div>
                <div style={{ display: 'flex', gap: 4 }}>
                  <select className="rs-select" style={{ flex: 1 }} value={exportFmt} onChange={(e) => setExportFmt(e.target.value as ExportCodeFormat)}>
                    <option value="gcode">G-Code</option>
                    <option value="urscript">URScript</option>
                    <option value="moveit">ROS 2 MoveIt</option>
                  </select>
                  <button
                    type="button"
                    className="rs-btn violet sm"
                    onClick={() => {
                      const wp = waypoints.length > 0 ? waypoints : [qDeg];
                      const eePts = wp.map((q) => forwardKinematics(joints, q).positions[joints.length]);
                      setExportModal(generateRobotCode(exportFmt, wp, eePts));
                      setCopiedFlag(false);
                    }}
                  >
                    <Code2 size={12} /> GENERATE
                  </button>
                </div>
              </div>
            </>
          )}

          {leftTab === 'dyn' && (
            <>
              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div className="rs-section-title">Degrees of Freedom ({joints.length}-DOF)</div>
                <div style={{ display: 'grid', gridTemplateColumns: 'repeat(5, minmax(0, 1fr))', gap: 4 }}>
                  {[2, 3, 4, 5, 6].map((d) => (
                    <button key={d} type="button" className={`rs-btn sm ${joints.length === d ? 'active' : ''}`} onClick={() => handleDofChange(d)} data-testid={`dof-btn-${d}`}>
                      {d}
                    </button>
                  ))}
                </div>
              </div>

              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 8 }}>
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                  <span className="rs-section-title" style={{ margin: 0 }}>Newton-Euler Torques</span>
                  <button
                    type="button"
                    className="rs-btn sm"
                    onClick={() => setGravityY((g) => (g === -9.81 ? -1.62 : g === -1.62 ? 0 : -9.81))}
                  >
                    Y: {gravityY.toFixed(2)}
                  </button>
                </div>
                <div className="rs-mono" style={{ fontSize: 10.5, color: 'var(--rs-amber)' }}>
                  Payload: {carriedMassKg.toFixed(1)} kg ({carriedMassKg > 0 ? 'LOADED' : 'UNLOADED'})
                </div>
                <CompactBarChart
                  unit="Nm"
                  items={torques.torquesNm.map((t, i) => ({
                    label: `J${i + 1}`,
                    value: Math.abs(t),
                    color: Math.abs(t) > 35 ? '#f43f5e' : '#a855f7',
                  }))}
                />
              </div>

              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div className="rs-section-title">Reachable Workspace (1,400 MC Samples)</div>
                <button type="button" className={`rs-btn sm ${showWorkspace ? 'active' : 'primary'}`} onClick={handleToggleWorkspace} data-testid="nexus-toggle-ws">
                  {showWorkspace ? 'HIDE REACHABILITY' : 'TOGGLE REACHABILITY'}
                </button>
              </div>
            </>
          )}

          {leftTab === 'ide' && (
            <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 8, flex: 1 }}>
              <div className="rs-section-title">Automation Script Sandbox (DSL)</div>
              <textarea
                className="rs-input"
                rows={11}
                value={scriptText}
                onChange={(e) => setScriptText(e.target.value)}
                style={{ width: '100%', resize: 'vertical', lineHeight: 1.45 }}
              />
              <div style={{ display: 'flex', gap: 4 }}>
                <button type="button" className="rs-btn violet sm" style={{ flex: 1 }} onClick={() => handlePreviewScript(true)}>
                  <Play size={11} /> RUN
                </button>
                <button type="button" className="rs-btn primary sm" style={{ flex: 1 }} onClick={() => handlePreviewScript(false)}>
                  GHOST
                </button>
                <button type="button" className="rs-btn danger sm" onClick={() => { setGhostPoints([]); setScriptStatus('Cleared'); }}>
                  CLR
                </button>
              </div>
              <div className="rs-mono" style={{ fontSize: 10.5, color: 'var(--rs-cyan)' }}>{scriptStatus}</div>
            </div>
          )}
        </aside>

        {/* CENTER 3D SCENE */}
        <section className="rs-viewport">
          <NexusViewport3D
            renderState={{
              joints,
              qDeg,
              targetPos: ikTarget,
              trail,
              plannedPoints,
              ghostPoints,
              teachMode,
              showWorkspace,
              workspaceSamples,
              activeObject,
              objectPos,
              gripperClosed,
              theme,
            }}
            onTeachDragPos={(pos) => {
              setIkTarget(pos);
              handleSolveIk(pos);
            }}
            onDoubleClickPoint={(pos) => {
              setIkTarget(pos);
              const sol = solveInverseKinematics(joints, qDeg, pos, { solver: ikSolver, nullSpaceBias });
              setWaypoints((w) => [...w, sol.qDeg]);
              setIkStatus(`Recorded double-click WP (${pos.x}, ${pos.y}, ${pos.z})`);
            }}
            onFpsSample={setFps}
            snapRequestCounter={snapCounter}
          />
          <div
            style={{
              position: 'absolute',
              top: 10,
              left: 10,
              background: 'rgba(7, 11, 20, 0.85)',
              border: '1px solid var(--rs-border)',
              borderRadius: 6,
              padding: '5px 9px',
              fontSize: 11,
              color: colCheck.collided ? 'var(--rs-rose)' : 'var(--rs-emerald)',
            }}
          >
            {colCheck.collided ? `COLLISION: ${colCheck.reasons[0]}` : 'SAFETY MONITOR: CLEAR'}
          </div>
          {showAnalytics && (
            <div
              style={{
                position: 'absolute',
                left: 10,
                right: 10,
                bottom: 10,
                background: 'rgba(7, 11, 20, 0.92)',
                border: '1px solid var(--rs-border-strong)',
                borderRadius: 8,
                padding: 10,
                display: 'grid',
                gridTemplateColumns: 'repeat(auto-fit, minmax(220px, 1fr))',
                gap: 10,
              }}
            >
              <SparklineChart
                title="VELOCITY PROFILE (J1–J3 deg/s)"
                height={62}
                series={[
                  { label: 'J1', color: '#22d3ee', values: velHistory.map((v) => Math.abs(v[0])) },
                  { label: 'J2', color: '#a855f7', values: velHistory.map((v) => Math.abs(v[1])) },
                  { label: 'J3', color: '#f59e0b', values: velHistory.map((v) => Math.abs(v[2])) },
                ]}
              />
              <SparklineChart
                title="ACCELERATION PROFILE (J1–J3)"
                height={62}
                series={[
                  { label: 'J1', color: '#22d3ee', values: accHistory.map((v) => Math.abs(v[0])) },
                  { label: 'J2', color: '#a855f7', values: accHistory.map((v) => Math.abs(v[1])) },
                  { label: 'J3', color: '#10b981', values: accHistory.map((v) => Math.abs(v[2])) },
                ]}
              />
            </div>
          )}
        </section>

        {/* RIGHT TELEMETRY PANEL */}
        <aside className="rs-sidebar">
          <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
            <div className="rs-section-title">Manipulability (Yoshikawa)</div>
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'baseline' }}>
              <span className="rs-mono" style={{ fontSize: 18, fontWeight: 800, color: manip.singular ? 'var(--rs-rose)' : 'var(--rs-emerald)' }}>
                w = {manip.w.toFixed(2)}
              </span>
              <span className="rs-badge" style={{ color: manip.singular ? 'var(--rs-rose)' : 'var(--rs-emerald)' }}>
                {manip.singular ? 'SINGULARITY RISK' : 'NORMAL'}
              </span>
            </div>
            <div className="rs-grid-2 rs-mono" style={{ fontSize: 10.5, color: 'var(--rs-text-muted)' }}>
              <span>det(JJᵀ): {manip.detJJt.toFixed(2)}</span>
              <span>Cond κ: {manip.conditionNumber.toFixed(1)}</span>
            </div>
          </div>

          <div className="rs-panel">
            <div className="rs-section-title">T₀^N Homogeneous Transform</div>
            <div className="rs-mono" style={{ display: 'grid', gridTemplateColumns: 'repeat(4, 1fr)', gap: 3, fontSize: 10 }}>
              {fk.endEffector.map((v, idx) => (
                <div
                  key={idx}
                  style={{
                    background: 'var(--rs-surface)',
                    padding: '2px 4px',
                    borderRadius: 3,
                    textAlign: 'right',
                    color: idx % 4 === 3 && idx < 12 ? 'var(--rs-cyan)' : 'var(--rs-text)',
                  }}
                >
                  {v.toFixed(2)}
                </div>
              ))}
            </div>
          </div>

          <div className="rs-panel" style={{ flex: 1 }}>
            <div className="rs-section-title">ROS 2 /joint_states Stream</div>
            <div className="rs-mono" style={{ fontSize: 9.5, color: 'var(--rs-text-muted)', display: 'flex', flexDirection: 'column', gap: 4, maxHeight: 170, overflowY: 'auto' }}>
              {rosLogs.map((l, i) => (
                <div key={i}>{l}</div>
              ))}
            </div>
          </div>
        </aside>
      </div>

      {/* CURRICULUM MODAL */}
      {showCurriculum && (
        <div
          style={{
            position: 'fixed',
            inset: 0,
            background: 'rgba(2, 6, 23, 0.78)',
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            padding: 16,
            zIndex: 60,
          }}
        >
          <div className="rs-panel" style={{ maxWidth: 560, width: '100%', padding: 18, display: 'flex', flexDirection: 'column', gap: 10 }}>
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
              <span style={{ fontWeight: 800, fontSize: 15, color: 'var(--rs-amber)' }}>
                <BookOpen size={15} style={{ verticalAlign: 'middle', marginRight: 6 }} />
                Robotics Kinematics Curriculum ({completedChallenges.size}/5)
              </span>
              <button type="button" className="rs-btn sm" onClick={() => setShowCurriculum(false)}>CLOSE</button>
            </div>
            {CURRICULUM_CHALLENGES.map((ch) => {
              const done = completedChallenges.has(ch.id);
              return (
                <div key={ch.id} style={{ background: 'var(--rs-surface)', border: '1px solid var(--rs-border)', borderRadius: 6, padding: 10 }}>
                  <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', fontWeight: 700, fontSize: 12.5 }}>
                    <span>{ch.title}</span>
                    <span className="rs-badge" style={{ color: done ? 'var(--rs-emerald)' : 'var(--rs-text-muted)' }}>
                      {done ? 'PASSED' : 'PENDING'}
                    </span>
                  </div>
                  <div style={{ fontSize: 11.5, color: 'var(--rs-text-muted)', marginTop: 4 }}>{ch.description}</div>
                  <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginTop: 6 }}>
                    <span className="rs-mono" style={{ fontSize: 10, color: 'var(--rs-cyan)' }}>{ch.criteria}</span>
                    <button
                      type="button"
                      className="rs-btn sm violet"
                      onClick={() => {
                        setIkTarget({ ...ch.targetPos });
                        handleSolveIk(ch.targetPos);
                        setShowCurriculum(false);
                      }}
                    >
                      LOAD TARGET
                    </button>
                  </div>
                </div>
              );
            })}
          </div>
        </div>
      )}

      {/* CODE EXPORT MODAL */}
      {exportModal && (
        <div
          style={{
            position: 'fixed',
            inset: 0,
            background: 'rgba(2, 6, 23, 0.78)',
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            padding: 16,
            zIndex: 60,
          }}
        >
          <div className="rs-panel" style={{ maxWidth: 560, width: '100%', padding: 18, display: 'flex', flexDirection: 'column', gap: 10 }}>
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
              <span className="rs-mono" style={{ fontWeight: 700, color: 'var(--rs-violet)' }}>{exportModal.filename}</span>
              <button type="button" className="rs-btn sm" onClick={() => setExportModal(null)}>CLOSE</button>
            </div>
            <pre className="rs-mono" style={{ background: '#050811', padding: 10, borderRadius: 6, fontSize: 11, maxHeight: 280, overflow: 'auto', margin: 0 }}>
              {exportModal.content}
            </pre>
            <div style={{ display: 'flex', gap: 8 }}>
              <button
                type="button"
                className="rs-btn violet"
                onClick={() => {
                  navigator.clipboard?.writeText(exportModal.content).catch(() => {});
                  setCopiedFlag(true);
                }}
              >
                {copiedFlag ? '✓ COPIED' : 'COPY CODE'}
              </button>
              <button
                type="button"
                className="rs-btn primary"
                onClick={() => {
                  const blob = new Blob([exportModal.content], { type: 'text/plain' });
                  const url = URL.createObjectURL(blob);
                  const a = document.createElement('a');
                  a.href = url;
                  a.download = exportModal.filename;
                  a.click();
                  URL.revokeObjectURL(url);
                }}
              >
                DOWNLOAD
              </button>
            </div>
          </div>
        </div>
      )}
    </div>
  );
};
