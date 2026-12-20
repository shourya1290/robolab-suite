import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  FixedTimestepLoop,
  Pose2D,
  SeededRng,
  Vec2,
  covarianceEllipse2Sigma,
  createInitialEkfState,
  ekfPredict,
  ekfUpdateLandmarks,
  wrapAngle,
} from '@robosim/core-math';
import {
  DriveModel,
  OccupancyGrid,
  ParticleFilter,
  SlamMapPreset,
  SlamPathfinderKind,
  castLidarScan,
  computeWaypointCommand,
  createSlamWorld,
  findNextFrontier,
  planSlamGridPath,
  stepSlamEntities,
  stepSlamRobot,
} from '@robosim/algorithms';
import { KpiChip, RoboSimBridgeClient, SparklineChart, SuiteTopBar } from '@robosim/ui-kit';
import { Play, Pause, RotateCcw, Map as MapIcon, Eraser, Pencil } from 'lucide-react';
import { SlamCameraMode, SlamRenderSnapshot, SlamViewport3D } from './SlamViewport3D';

export interface SlamWorkspaceProps {
  onBackToHub?: () => void;
  initialPreset?: SlamMapPreset;
  initialExplore?: boolean;
  initialDrift?: number;
}

function readInitParams(
  fallbackPreset: SlamMapPreset,
  fallbackExplore: boolean,
  fallbackDrift: number,
): { preset: SlamMapPreset; explore: boolean; drift: number } {
  if (typeof window === 'undefined') {
    return { preset: fallbackPreset, explore: fallbackExplore, drift: fallbackDrift };
  }
  const sp = new URLSearchParams(window.location.search);
  const mapArg = sp.get('map') as SlamMapPreset | null;
  const preset: SlamMapPreset =
    mapArg && ['random', 'maze', 'warehouse', 'office', 'lshape', 'open'].includes(mapArg)
      ? mapArg
      : fallbackPreset;
  const explore = sp.get('explore') === '1' ? true : fallbackExplore;
  const driftParam = sp.get('drift') ? Number(sp.get('drift')) : fallbackDrift;
  return { preset, explore, drift: Number.isFinite(driftParam) ? driftParam : fallbackDrift };
}

export const SlamWorkspace: React.FC<SlamWorkspaceProps> = ({
  onBackToHub,
  initialPreset = 'random',
  initialExplore = false,
  initialDrift = 0,
}) => {
  const initCfg = useMemo(
    () => readInitParams(initialPreset, initialExplore, initialDrift),
    [initialPreset, initialExplore, initialDrift],
  );

  const [theme, setTheme] = useState<'dark' | 'light'>('dark');
  const [running, setRunning] = useState(false);
  const [statusLabel, setStatusLabel] = useState('Stopped');
  const [mapPreset, setMapPreset] = useState<SlamMapPreset>(initCfg.preset);
  const [driveModel, setDriveModel] = useState<DriveModel>('differential');
  const [rays, setRays] = useState(90);
  const [noisePct, setNoisePct] = useState(2);
  const [fovDeg, setFovDeg] = useState<180 | 360>(360);
  const [driftPct, setDriftPct] = useState(initCfg.drift);
  const [speedVal, setSpeedVal] = useState(5);
  const [showMap, setShowMap] = useState(true);
  const [showLidar, setShowLidar] = useState(true);
  const [showTrail, setShowTrail] = useState(true);
  const [showParticles, setShowParticles] = useState(false);
  const [showEkf, setShowEkf] = useState(true);
  const [showEllipse, setShowEllipse] = useState(true);
  const [showObstacles, setShowObstacles] = useState(false);
  const [showHumans, setShowHumans] = useState(false);
  const [autoExplore, setAutoExplore] = useState(initCfg.explore);
  const [cameraMode, setCameraMode] = useState<SlamCameraMode>('topdown');
  const [showVoxels, setShowVoxels] = useState(false);
  const [lidar3D, setLidar3D] = useState(false);
  const [pathfinder, setPathfinder] = useState<SlamPathfinderKind>('astar');
  const [wallDrawMode, setWallDrawMode] = useState(false);
  const [viewModeSplit, setViewModeSplit] = useState(true);
  const [worldRevision, setWorldRevision] = useState(1);
  const [fps, setFps] = useState(60);
  const [rosConnected, setRosConnected] = useState(false);
  const [logs, setLogs] = useState<string[]>(['Atlas SLAM engine initialized. Press Launch Sim to begin.']);

  const [hud, setHud] = useState({
    exploredPct: 0,
    distanceM: 0,
    collisions: 0,
    elapsedSec: 0,
    ekfRadiusM: 0.12,
    truePose: { x: 0, y: 0, theta: 0 } as Pose2D,
    odomPose: { x: 0, y: 0, theta: 0 } as Pose2D,
    ekfPose: { x: 0, y: 0, theta: 0 } as Pose2D,
    rmseOdom: 0,
    rmseEkf: 0,
    entropyNorm: 1,
    essPct: 100,
    resamples: 0,
    linearVel: 0,
    odomHistory: [0, 0] as number[],
    ekfHistory: [0, 0] as number[],
  });

  const minimapRef = useRef<HTMLCanvasElement | null>(null);
  const bridgeRef = useRef(new RoboSimBridgeClient());

  // Mutable simulation core state accessed by 60 Hz accumulator
  const simRef = useRef(() => {
    const world = createSlamWorld(initCfg.preset, 42);
    const grid = new OccupancyGrid(world.sizeM, 0.25);
    const rng = new SeededRng(42);
    const ekf = createInitialEkfState(world.startPose, 0.015);
    const pf = new ParticleFilter(220);
    pf.initAround(world.startPose, rng);
    return {
      world,
      grid,
      rng,
      loop: new FixedTimestepLoop(60),
      truePose: { ...world.startPose },
      odomPose: { ...world.startPose },
      ekf,
      pf,
      trail: [{ x: world.startPose.x, y: world.startPose.y }] as Vec2[],
      path: [] as Vec2[],
      pathCursor: 0,
      goal: null as Vec2 | null,
      frontierTarget: null as Vec2 | null,
      replanTimer: 0,
      distanceM: 0,
      collisions: 0,
      collisionCooldown: 0,
      elapsedSec: 0,
      linearVel: 0,
      odomSqErrSum: 0,
      ekfSqErrSum: 0,
      rmseSamples: 0,
      odomHistory: [] as number[],
      ekfHistory: [] as number[],
      hudEmitAccum: 0,
    };
  });
  const engineState = useRef(simRef.current()).current;

  const snapshotRef = useRef<SlamRenderSnapshot>({
    world: engineState.world,
    grid: engineState.grid,
    truePose: engineState.truePose,
    odomPose: engineState.odomPose,
    ekfPose: engineState.ekf.pose,
    ellipse: covarianceEllipse2Sigma(engineState.ekf),
    scan: null,
    particles: engineState.pf.particles,
    path: [],
    goal: null,
    frontierTarget: null,
    trail: engineState.trail,
    showMap,
    showLidar,
    showTrail,
    showParticles,
    showEkf,
    showEllipse,
    showObstacles,
    showHumans,
    showVoxels,
  });

  // Live settings ref for RAF loop
  const settingsRef = useRef({
    running,
    driveModel,
    rays,
    noisePct,
    fovDeg,
    driftPct,
    speedVal,
    showMap,
    showLidar,
    showTrail,
    showParticles,
    showEkf,
    showEllipse,
    showObstacles,
    showHumans,
    autoExplore,
    showVoxels,
    lidar3D,
    pathfinder,
  });
  settingsRef.current = {
    running,
    driveModel,
    rays,
    noisePct,
    fovDeg,
    driftPct,
    speedVal,
    showMap,
    showLidar,
    showTrail,
    showParticles,
    showEkf,
    showEllipse,
    showObstacles,
    showHumans,
    autoExplore,
    showVoxels,
    lidar3D,
    pathfinder,
  };

  const appendLog = useCallback((msg: string) => {
    setLogs((prev) => [msg, ...prev].slice(0, 30));
  }, []);

  const resetAll = useCallback(
    (preset: SlamMapPreset, seed = 42, preserveWalls = false) => {
      const world = preserveWalls ? engineState.world : createSlamWorld(preset, seed);
      engineState.world = world;
      engineState.grid.clear();
      engineState.rng = new SeededRng(seed);
      engineState.truePose = { ...world.startPose };
      engineState.odomPose = { ...world.startPose };
      engineState.ekf = createInitialEkfState(world.startPose, 0.015);
      engineState.pf.initAround(world.startPose, engineState.rng);
      engineState.pf.resampleEvents = 0;
      engineState.trail = [{ x: world.startPose.x, y: world.startPose.y }];
      engineState.path = [];
      engineState.goal = null;
      engineState.frontierTarget = null;
      engineState.distanceM = 0;
      engineState.collisions = 0;
      engineState.elapsedSec = 0;
      engineState.odomSqErrSum = 0;
      engineState.ekfSqErrSum = 0;
      engineState.rmseSamples = 0;
      engineState.odomHistory = [];
      engineState.ekfHistory = [];

      // Perform one initial static scan so map starts informative
      const initScan = castLidarScan(world.startPose, world, rays, fovDeg, noisePct, engineState.rng, {
        multiChannel3D: lidar3D,
      });
      engineState.grid.integrateScan(world.startPose, initScan.beams);
      snapshotRef.current.scan = initScan;
      snapshotRef.current.world = world;
      snapshotRef.current.truePose = { ...world.startPose };
      snapshotRef.current.odomPose = { ...world.startPose };
      snapshotRef.current.ekfPose = { ...engineState.ekf.pose };
      snapshotRef.current.ellipse = covarianceEllipse2Sigma(engineState.ekf);
      snapshotRef.current.path = [];
      snapshotRef.current.goal = null;
      snapshotRef.current.frontierTarget = null;
      snapshotRef.current.trail = engineState.trail;

      setWorldRevision((v) => v + 1);
      setHud((h) => ({
        ...h,
        exploredPct: Number(engineState.grid.computeStats().exploredPct.toFixed(1)),
        distanceM: 0,
        collisions: 0,
        elapsedSec: 0,
        truePose: { ...world.startPose },
        odomPose: { ...world.startPose },
        ekfPose: { ...engineState.ekf.pose },
        rmseOdom: 0,
        rmseEkf: 0,
        resamples: 0,
        odomHistory: [0, 0],
        ekfHistory: [0, 0],
      }));
    },
    [engineState, fovDeg, lidar3D, noisePct, rays],
  );

  // Sync ROS bridge lifecycle
  useEffect(() => {
    const client = bridgeRef.current;
    const unsubStatus = client.onStatusChange(setRosConnected);
    const unsubMsg = client.onMessage((env) => {
      if (env.engine === 'slam' && env.topic === '/slam/goal_pose') {
        const p = env.payload as { x?: number; y?: number };
        if (typeof p.x === 'number' && typeof p.y === 'number') {
          engineState.goal = { x: p.x, y: p.y };
          setRunning(true);
          setStatusLabel('Running');
        }
      }
    });
    client.connect();
    return () => {
      unsubStatus();
      unsubMsg();
      client.disconnect();
    };
  }, [engineState]);

  // Initial scan on mount
  useEffect(() => {
    resetAll(initCfg.preset, 42, false);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  // Keyboard listener for WASD + Arrows + Hotkeys (C, V, Tab, Space)
  const keysRef = useRef(new Set<string>());
  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
      const k = e.key.toLowerCase();
      keysRef.current.add(k);
      if (k === 'c') {
        setCameraMode((prev) => (prev === 'topdown' ? 'follow' : prev === 'follow' ? 'free' : 'topdown'));
      } else if (k === 'v') {
        setShowVoxels((v) => !v);
      } else if (e.key === 'Tab') {
        e.preventDefault();
        setViewModeSplit((v) => !v);
      } else if (e.key === ' ') {
        e.preventDefault();
        setRunning((prev) => {
          setStatusLabel(!prev ? 'Running' : 'Stopped');
          return !prev;
        });
      }
    };
    const up = (e: KeyboardEvent) => keysRef.current.delete(e.key.toLowerCase());
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    return () => {
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
    };
  }, []);

  // Main 60 Hz physics + HUD tick
  useEffect(() => {
    let rafId = 0;
    let lastTime = performance.now();

    const loopTick = (now: number) => {
      rafId = requestAnimationFrame(loopTick);
      const frameDt = (now - lastTime) / 1000;
      lastTime = now;
      const cfg = settingsRef.current;

      // Always keep render visibility toggles in sync
      snapshotRef.current.showMap = cfg.showMap;
      snapshotRef.current.showLidar = cfg.showLidar;
      snapshotRef.current.showTrail = cfg.showTrail;
      snapshotRef.current.showParticles = cfg.showParticles;
      snapshotRef.current.showEkf = cfg.showEkf;
      snapshotRef.current.showEllipse = cfg.showEllipse;
      snapshotRef.current.showObstacles = cfg.showObstacles;
      snapshotRef.current.showHumans = cfg.showHumans;
      snapshotRef.current.showVoxels = cfg.showVoxels;

      if (!cfg.running) return;

      engineState.loop.advance(frameDt, (dt) => {
        engineState.elapsedSec += dt;
        stepSlamEntities(engineState.world, dt, cfg.showObstacles, cfg.showHumans);

        const keys = keysRef.current;
        let cmdForward = 0;
        let cmdTurn = 0;
        let cmdStrafe = 0;
        const manualActive =
          keys.has('w') || keys.has('arrowup') || keys.has('s') || keys.has('arrowdown') ||
          keys.has('a') || keys.has('arrowleft') || keys.has('d') || keys.has('arrowright');

        if (keys.has('w') || keys.has('arrowup')) cmdForward += 1;
        if (keys.has('s') || keys.has('arrowdown')) cmdForward -= 1;
        if (keys.has('a') || keys.has('arrowleft')) {
          if (cfg.driveModel === 'holonomic' && !keys.has('shift')) cmdStrafe += 1;
          else cmdTurn += 1;
        }
        if (keys.has('d') || keys.has('arrowright')) {
          if (cfg.driveModel === 'holonomic' && !keys.has('shift')) cmdStrafe -= 1;
          else cmdTurn -= 1;
        }

        // Autonomous navigation when not manually overriding
        if (!manualActive) {
          engineState.replanTimer += dt;
          if (cfg.autoExplore && !engineState.goal && engineState.replanTimer >= 0.45) {
            engineState.replanTimer = 0;
            const nextF = findNextFrontier(engineState.grid, engineState.truePose);
            engineState.frontierTarget = nextF;
            if (nextF) {
              const res = planSlamGridPath(
                engineState.grid,
                engineState.truePose,
                nextF,
                cfg.pathfinder === 'dijkstra' ? 'dijkstra' : 'astar',
              );
              engineState.path = res.found ? res.path : [engineState.truePose, nextF];
              engineState.pathCursor = 1;
            }
          }

          if (engineState.goal && engineState.replanTimer >= 0.6) {
            engineState.replanTimer = 0;
            if (cfg.pathfinder !== 'bug2') {
              const res = planSlamGridPath(engineState.grid, engineState.truePose, engineState.goal, cfg.pathfinder);
              if (res.found) {
                engineState.path = res.path;
                engineState.pathCursor = 1;
              }
            }
          }

          const activeTarget = engineState.goal ?? engineState.frontierTarget;
          if (activeTarget) {
            const distGoal = Math.hypot(activeTarget.x - engineState.truePose.x, activeTarget.y - engineState.truePose.y);
            if (distGoal < 0.55) {
              engineState.goal = null;
              engineState.frontierTarget = null;
              engineState.path = [];
              if (!cfg.autoExplore) setStatusLabel('Waypoint Reached');
            } else {
              const wp =
                engineState.path.length > 0 && engineState.pathCursor < engineState.path.length
                  ? engineState.path[engineState.pathCursor]
                  : activeTarget;
              if (Math.hypot(wp.x - engineState.truePose.x, wp.y - engineState.truePose.y) < 0.45 && engineState.pathCursor < engineState.path.length - 1) {
                engineState.pathCursor++;
              }
              let frontMin = 10;
              if (snapshotRef.current.scan) {
                for (const b of snapshotRef.current.scan.beams) {
                  if (Math.abs(b.angleRel) < 0.45 && b.distance < frontMin) frontMin = b.distance;
                }
              }
              const autoCmd = computeWaypointCommand(engineState.truePose, wp, frontMin, cfg.pathfinder);
              cmdForward = autoCmd.forward;
              cmdTurn = autoCmd.turn;
            }
          }
        }

        const stepOut = stepSlamRobot(
          engineState.truePose,
          engineState.odomPose,
          { forward: cmdForward, turn: cmdTurn, strafe: cmdStrafe },
          cfg.driveModel,
          cfg.speedVal,
          cfg.driftPct,
          dt,
          engineState.world,
          engineState.rng,
          { includeObstacles: cfg.showObstacles, includeHumans: cfg.showHumans },
        );

        const movedM = Math.hypot(stepOut.truePose.x - engineState.truePose.x, stepOut.truePose.y - engineState.truePose.y);
        engineState.distanceM += movedM;
        engineState.linearVel = stepOut.linearVelMps;
        engineState.truePose = stepOut.truePose;
        engineState.odomPose = stepOut.odomPose;

        if (engineState.collisionCooldown > 0) engineState.collisionCooldown -= dt;
        if (stepOut.collided && engineState.collisionCooldown <= 0) {
          engineState.collisions++;
          engineState.collisionCooldown = 0.6;
        }

        if (movedM > 0.005) {
          const lastT = engineState.trail[engineState.trail.length - 1];
          if (!lastT || Math.hypot(lastT.x - stepOut.truePose.x, lastT.y - stepOut.truePose.y) > 0.14) {
            engineState.trail.push({ x: stepOut.truePose.x, y: stepOut.truePose.y });
            if (engineState.trail.length > 600) engineState.trail.shift();
          }
        }

        // LiDAR scan + Occupancy grid update
        const scan = castLidarScan(
          engineState.truePose,
          engineState.world,
          cfg.rays,
          cfg.fovDeg,
          cfg.noisePct,
          engineState.rng,
          {
            includeObstacles: cfg.showObstacles,
            includeHumans: cfg.showHumans,
            multiChannel3D: cfg.lidar3D,
          },
        );
        engineState.grid.integrateScan(engineState.truePose, scan.beams);

        // EKF predict + landmark measurement update
        if (cfg.showEkf) {
          engineState.ekf = ekfPredict(engineState.ekf, stepOut.deltaDist, stepOut.deltaTheta, cfg.driftPct / 100);
          // Observe up to 3 closest visible landmarks within lidar range + noise
          const obsList = [];
          for (const lm of engineState.world.landmarks) {
            const dx = lm.x - engineState.truePose.x;
            const dy = lm.y - engineState.truePose.y;
            const r = Math.hypot(dx, dy);
            if (r < 7.5 && r > 0.35) {
              const b = wrapAngle(Math.atan2(dy, dx) - engineState.truePose.theta);
              if (cfg.fovDeg === 360 || Math.abs(b) <= Math.PI / 2) {
                obsList.push({
                  landmarkX: lm.x,
                  landmarkY: lm.y,
                  measuredRange: r + engineState.rng.gaussian((cfg.noisePct / 100) * 0.15),
                  measuredBearing: b + engineState.rng.gaussian(0.015),
                });
              }
            }
            if (obsList.length >= 3) break;
          }
          engineState.ekf = ekfUpdateLandmarks(engineState.ekf, obsList);
        }

        // MCL Particle Filter update
        if (cfg.showParticles && (Math.abs(stepOut.deltaDist) > 1e-4 || Math.abs(stepOut.deltaTheta) > 1e-4)) {
          engineState.pf.predict(stepOut.deltaDist, stepOut.deltaTheta, cfg.driftPct, engineState.rng);
          engineState.pf.update(scan.beams, engineState.grid, engineState.rng);
        }

        // Error metrics accumulation
        const odomErr = Math.hypot(engineState.odomPose.x - engineState.truePose.x, engineState.odomPose.y - engineState.truePose.y);
        const ekfErr = Math.hypot(engineState.ekf.pose.x - engineState.truePose.x, engineState.ekf.pose.y - engineState.truePose.y);
        engineState.odomSqErrSum += odomErr * odomErr;
        engineState.ekfSqErrSum += ekfErr * ekfErr;
        engineState.rmseSamples++;

        snapshotRef.current.scan = scan;
        snapshotRef.current.truePose = engineState.truePose;
        snapshotRef.current.odomPose = engineState.odomPose;
        snapshotRef.current.ekfPose = engineState.ekf.pose;
        snapshotRef.current.ellipse = covarianceEllipse2Sigma(engineState.ekf);
        snapshotRef.current.particles = engineState.pf.particles;
        snapshotRef.current.path = engineState.path;
        snapshotRef.current.goal = engineState.goal;
        snapshotRef.current.frontierTarget = engineState.frontierTarget;

        engineState.hudEmitAccum += dt;
        if (engineState.hudEmitAccum >= 0.15) {
          engineState.hudEmitAccum = 0;
          const stats = engineState.grid.computeStats();
          const rmseOdom = Math.sqrt(engineState.odomSqErrSum / Math.max(1, engineState.rmseSamples));
          const rmseEkf = Math.sqrt(engineState.ekfSqErrSum / Math.max(1, engineState.rmseSamples));
          engineState.odomHistory.push(rmseOdom);
          engineState.ekfHistory.push(rmseEkf);
          if (engineState.odomHistory.length > 120) engineState.odomHistory.shift();
          if (engineState.ekfHistory.length > 120) engineState.ekfHistory.shift();

          const ell = covarianceEllipse2Sigma(engineState.ekf);
          setHud({
            exploredPct: Number(stats.exploredPct.toFixed(1)),
            distanceM: Number(engineState.distanceM.toFixed(1)),
            collisions: engineState.collisions,
            elapsedSec: engineState.elapsedSec,
            ekfRadiusM: Number(ell.uncertaintyRadiusM.toFixed(2)),
            truePose: { ...engineState.truePose },
            odomPose: { ...engineState.odomPose },
            ekfPose: { ...engineState.ekf.pose },
            rmseOdom: Number(rmseOdom.toFixed(2)),
            rmseEkf: Number(rmseEkf.toFixed(2)),
            entropyNorm: Number(stats.entropyNorm.toFixed(3)),
            essPct: Math.round(engineState.pf.essPct),
            resamples: engineState.pf.resampleEvents,
            linearVel: Number(engineState.linearVel.toFixed(2)),
            odomHistory: [...engineState.odomHistory],
            ekfHistory: [...engineState.ekfHistory],
          });

          bridgeRef.current.publish('slam', '/slam/odom', {
            pose: engineState.ekf.pose,
            truth: engineState.truePose,
            explored_pct: stats.exploredPct,
          });
        }
      }, 1);

      // Update 2D MiniMap Canvas
      const mm = minimapRef.current;
      if (mm) {
        const ctx = mm.getContext('2d');
        if (ctx) {
          const gw = engineState.grid.width;
          const gh = engineState.grid.height;
          ctx.fillStyle = '#070b14';
          ctx.fillRect(0, 0, mm.width, mm.height);
          const cw = mm.width / gw;
          const ch = mm.height / gh;
          for (let gy = 0; gy < gh; gy++) {
            for (let gx = 0; gx < gw; gx++) {
              const l = engineState.grid.logOdds[gy * gw + gx];
              if (l > 0.35) {
                ctx.fillStyle = '#22d3ee';
                ctx.fillRect(gx * cw, gy * ch, cw + 0.5, ch + 0.5);
              } else if (l < -0.35) {
                ctx.fillStyle = '#17253f';
                ctx.fillRect(gx * cw, gy * ch, cw + 0.5, ch + 0.5);
              }
            }
          }
          const rg = engineState.grid.worldToGrid(engineState.truePose.x, engineState.truePose.y);
          ctx.fillStyle = '#facc15';
          ctx.beginPath();
          ctx.arc(rg.gx * cw, rg.gy * ch, 3.2, 0, Math.PI * 2);
          ctx.fill();
        }
      }
    };

    rafId = requestAnimationFrame(loopTick);
    return () => cancelAnimationFrame(rafId);
  }, [engineState]);

  const handleMapSelect = (preset: SlamMapPreset) => {
    setMapPreset(preset);
    resetAll(preset, 42 + preset.length * 17, false);
    appendLog(`Loaded map preset: ${preset.toUpperCase()}`);
  };

  const handleFloorClick = useCallback(
    (pt: Vec2) => {
      engineState.goal = pt;
      const res = planSlamGridPath(
        engineState.grid,
        engineState.truePose,
        pt,
        pathfinder === 'dijkstra' ? 'dijkstra' : 'astar',
      );
      engineState.path = res.found ? res.path : [engineState.truePose, pt];
      engineState.pathCursor = 1;
      snapshotRef.current.goal = pt;
      snapshotRef.current.path = engineState.path;
      appendLog(`Waypoint set at (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)}) via ${pathfinder.toUpperCase()}`);
      if (!running) {
        setRunning(true);
        setStatusLabel('Running');
      }
    },
    [appendLog, engineState, pathfinder, running],
  );

  const handleWallDrawn = useCallback(
    (a: Vec2, b: Vec2) => {
      engineState.world.walls.push({ x1: a.x, y1: a.y, x2: b.x, y2: b.y, height: 1.4, custom: true });
      setWorldRevision((v) => v + 1);
      appendLog(`Sketched custom wall (${a.x.toFixed(1)},${a.y.toFixed(1)}) -> (${b.x.toFixed(1)},${b.y.toFixed(1)})`);
    },
    [appendLog, engineState],
  );

  const fmtTime = (sec: number) => {
    const m = Math.floor(sec / 60);
    const s = Math.floor(sec % 60);
    return `${m}:${String(s).padStart(2, '0')}`;
  };

  return (
    <div className="rs-root" data-robosim-theme={theme}>
      <SuiteTopBar
        title="ATLAS SLAM"
        subtitle="Real-Time LiDAR & EKF Perception"
        accentColor="var(--rs-cyan)"
        fps={fps}
        rosConnected={rosConnected}
        onBackToHub={onBackToHub}
        theme={theme}
        onToggleTheme={() => setTheme((t) => (t === 'dark' ? 'light' : 'dark'))}
        leftExtra={
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: 5, marginLeft: 8 }}>
            <button
              type="button"
              id="btnStartStop"
              data-testid="slam-launch-btn"
              className="rs-btn primary"
              onClick={() => {
                setRunning((prev) => {
                  const next = !prev;
                  setStatusLabel(next ? 'Running' : 'Stopped');
                  return next;
                });
              }}
            >
              {running ? <Pause size={12} /> : <Play size={12} />} {running ? 'Pause Sim' : 'Launch Sim'}
            </button>
            <button type="button" className="rs-btn sm" onClick={() => resetAll(mapPreset, 42, true)}>
              <RotateCcw size={12} /> Reset
            </button>
            <button type="button" className="rs-btn sm" onClick={() => resetAll(mapPreset, Date.now() % 10000, false)}>
              <MapIcon size={12} /> New Map
            </button>
            <button
              type="button"
              className="rs-btn danger sm"
              onClick={() => {
                engineState.grid.clear();
                appendLog('Cleared learned occupancy map.');
              }}
            >
              <Eraser size={12} /> Clear Map
            </button>
            <span
              data-testid="slam-status-text"
              className="rs-badge"
              style={{ color: running ? 'var(--rs-emerald)' : 'var(--rs-amber)' }}
            >
              {statusLabel}
            </span>
          </div>
        }
      />

      <div className={`rs-workspace ${viewModeSplit ? '' : 'no-right'}`}>
        {/* LEFT CONTROL PANEL */}
        <aside className="rs-sidebar">
          <div className="rs-panel">
            <div className="rs-section-title">Map Preset</div>
            <div className="rs-grid-3">
              {(['random', 'maze', 'warehouse', 'office', 'lshape', 'open'] as SlamMapPreset[]).map((p) => (
                <button
                  key={p}
                  type="button"
                  className={`rs-btn sm ${mapPreset === p ? 'active' : ''}`}
                  onClick={() => handleMapSelect(p)}
                >
                  {p.toUpperCase()}
                </button>
              ))}
            </div>
          </div>

          <div className="rs-panel">
            <div className="rs-section-title">Drive Kinematics</div>
            <div className="rs-grid-3">
              {(['differential', 'ackermann', 'holonomic'] as DriveModel[]).map((dm) => (
                <button
                  key={dm}
                  type="button"
                  className={`rs-btn sm ${driveModel === dm ? 'active' : ''}`}
                  onClick={() => setDriveModel(dm)}
                >
                  {dm.slice(0, 5).toUpperCase()}
                </button>
              ))}
            </div>
          </div>

          <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
            <div className="rs-section-title">LiDAR & Motion Parameters</div>
            <label style={{ fontSize: 11 }}>
              <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                <span>Rays</span>
                <span className="rs-mono">{rays}</span>
              </div>
              <input className="rs-range" type="range" min={20} max={360} value={rays} onChange={(e) => setRays(Number(e.target.value))} />
            </label>
            <label style={{ fontSize: 11 }}>
              <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                <span>Noise %</span>
                <span className="rs-mono">{noisePct}%</span>
              </div>
              <input className="rs-range" type="range" min={0} max={20} value={noisePct} onChange={(e) => setNoisePct(Number(e.target.value))} />
            </label>
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', fontSize: 11 }}>
              <span>Scan FOV</span>
              <div style={{ display: 'flex', gap: 4 }}>
                <button type="button" className={`rs-btn sm ${fovDeg === 360 ? 'active' : ''}`} onClick={() => setFovDeg(360)}>360°</button>
                <button type="button" className={`rs-btn sm ${fovDeg === 180 ? 'active' : ''}`} onClick={() => setFovDeg(180)}>180°</button>
              </div>
            </div>
            <label style={{ fontSize: 11 }}>
              <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                <span>Odometry Drift</span>
                <span className="rs-mono">{driftPct}%</span>
              </div>
              <input className="rs-range" type="range" min={0} max={100} value={driftPct} onChange={(e) => setDriftPct(Number(e.target.value))} />
            </label>
            <label style={{ fontSize: 11 }}>
              <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                <span>Robot Speed</span>
                <span className="rs-mono">{speedVal}</span>
              </div>
              <input className="rs-range" type="range" min={1} max={15} value={speedVal} onChange={(e) => setSpeedVal(Number(e.target.value))} />
            </label>
          </div>

          <div className="rs-panel">
            <div className="rs-section-title">Localization & Render Layers</div>
            {[
              { id: 'chkMap', label: 'Occupancy Map', val: showMap, set: setShowMap },
              { id: 'chkLidar', label: 'LiDAR Rays', val: showLidar, set: setShowLidar },
              { id: 'chkTrail', label: 'Trajectory Trail', val: showTrail, set: setShowTrail },
              { id: 'chkParticles', label: 'Particle Filter (MCL)', val: showParticles, set: setShowParticles },
              { id: 'chkEKF', label: 'EKF Sensor Fusion', val: showEkf, set: setShowEkf },
              { id: 'chkCovarianceEllipse', label: '2σ Covariance Ellipse', val: showEllipse, set: setShowEllipse },
              { id: 'chkObstacles', label: 'Dynamic Obstacles', val: showObstacles, set: setShowObstacles },
              { id: 'chkHumans', label: 'Dynamic Humans', val: showHumans, set: setShowHumans },
              { id: 'chkFrontier', label: 'Auto-Explore (Frontier)', val: autoExplore, set: setAutoExplore },
            ].map((t) => (
              <label key={t.id} className="rs-toggle-row">
                <span>{t.label}</span>
                <input id={t.id} type="checkbox" checked={t.val} onChange={(e) => t.set(e.target.checked)} />
              </label>
            ))}
          </div>

          <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
            <div className="rs-section-title">3D Camera & Pathfinding</div>
            <div className="rs-grid-3">
              {(['topdown', 'follow', 'free'] as SlamCameraMode[]).map((cm) => (
                <button key={cm} type="button" className={`rs-btn sm ${cameraMode === cm ? 'active' : ''}`} onClick={() => setCameraMode(cm)}>
                  {cm.toUpperCase()}
                </button>
              ))}
            </div>
            <label className="rs-toggle-row">
              <span>3D Voxel Map (Instanced)</span>
              <input id="chkVoxels" type="checkbox" checked={showVoxels} onChange={(e) => setShowVoxels(e.target.checked)} />
            </label>
            <label className="rs-toggle-row">
              <span>3D LiDAR (8 Channels)</span>
              <input id="chkLidar3D" type="checkbox" checked={lidar3D} onChange={(e) => setLidar3D(e.target.checked)} />
            </label>
            <div className="rs-grid-3">
              {(['astar', 'dijkstra', 'bug2'] as SlamPathfinderKind[]).map((pf) => (
                <button key={pf} type="button" className={`rs-btn sm ${pathfinder === pf ? 'active' : ''}`} onClick={() => setPathfinder(pf)}>
                  {pf === 'astar' ? 'A*' : pf.toUpperCase()}
                </button>
              ))}
            </div>
            <button
              type="button"
              className={`rs-btn sm ${wallDrawMode ? 'amber' : ''}`}
              onClick={() => setWallDrawMode((v) => !v)}
            >
              <Pencil size={12} /> {wallDrawMode ? 'Wall Sketch: ON (Drag on floor)' : 'Sketch Custom Wall'}
            </button>
          </div>
        </aside>

        {/* CENTER 3D VIEWPORT */}
        <section className="rs-viewport">
          <SlamViewport3D
            snapshotRef={snapshotRef}
            cameraMode={cameraMode}
            worldRevision={worldRevision}
            wallDrawMode={wallDrawMode}
            onFloorClick={handleFloorClick}
            onWallSegmentDrawn={handleWallDrawn}
            onFpsSample={setFps}
          />
          <div
            style={{
              position: 'absolute',
              bottom: 10,
              left: 10,
              background: 'rgba(7, 11, 20, 0.82)',
              border: '1px solid var(--rs-border)',
              borderRadius: 6,
              padding: '5px 10px',
              fontSize: 11,
              color: '#cbd5e1',
              pointerEvents: 'none',
            }}
          >
            Click scene to set waypoint · WASD / Arrows to drive · C camera · V voxels · Space run/pause
          </div>
        </section>

        {/* RIGHT TELEMETRY & COMPARISON PANEL */}
        {viewModeSplit && (
          <aside className="rs-sidebar">
            <div className="rs-panel">
              <div className="rs-section-title">Statistics</div>
              <div className="rs-grid-2">
                <KpiChip label="Explored" value={`${hud.exploredPct}%`} color="var(--rs-cyan)" testId="stat-explored" />
                <KpiChip label="Distance" value={`${hud.distanceM} m`} testId="stat-distance" />
                <KpiChip label="Collisions" value={hud.collisions} color={hud.collisions > 0 ? 'var(--rs-rose)' : 'var(--rs-emerald)'} />
                <KpiChip label="Time" value={fmtTime(hud.elapsedSec)} />
              </div>
              <div style={{ marginTop: 6 }}>
                <KpiChip label="EKF 2σ Uncertainty (P)" value={`±${hud.ekfRadiusM.toFixed(2)} m`} color="var(--rs-emerald)" testId="stat-ekf" />
              </div>
            </div>

            <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
              <div className="rs-section-title">Pose Comparison (Truth vs Odom vs EKF)</div>
              <table className="rs-mono" style={{ width: '100%', borderCollapse: 'collapse', fontSize: 10.5 }}>
                <thead>
                  <tr style={{ color: 'var(--rs-text-muted)', textAlign: 'left', borderBottom: '1px solid var(--rs-border)' }}>
                    <th>Source</th>
                    <th>X</th>
                    <th>Y</th>
                    <th>θ°</th>
                  </tr>
                </thead>
                <tbody>
                  {[
                    { name: 'TRUTH', p: hud.truePose, color: '#22d3ee' },
                    { name: 'ODOM', p: hud.odomPose, color: '#f59e0b' },
                    { name: 'EKF', p: hud.ekfPose, color: '#10b981' },
                  ].map((r) => (
                    <tr key={r.name}>
                      <td style={{ color: r.color, fontWeight: 700, padding: '2px 0' }}>{r.name}</td>
                      <td>{r.p.x.toFixed(2)}</td>
                      <td>{r.p.y.toFixed(2)}</td>
                      <td>{((r.p.theta * 180) / Math.PI).toFixed(0)}°</td>
                    </tr>
                  ))}
                </tbody>
              </table>

              <div className="rs-grid-2" style={{ fontSize: 11 }}>
                <div>RMSE Odom: <span className="rs-mono" style={{ color: '#f59e0b' }}>{hud.rmseOdom}m</span></div>
                <div>RMSE EKF: <span className="rs-mono" style={{ color: '#10b981' }}>{hud.rmseEkf}m</span></div>
                <div>Entropy: <span className="rs-mono">{hud.entropyNorm}</span></div>
                <div>MCL ESS: <span className="rs-mono">{hud.essPct}% ({hud.resamples})</span></div>
              </div>

              <SparklineChart
                title="RMSE HISTORY (120 SAMPLES)"
                series={[
                  { label: 'Odom', color: '#f59e0b', values: hud.odomHistory },
                  { label: 'EKF', color: '#10b981', values: hud.ekfHistory },
                ]}
              />
            </div>

            <div className="rs-panel">
              <div className="rs-section-title">Occupancy Mini-Map</div>
              <canvas
                ref={minimapRef}
                width={240}
                height={130}
                style={{ width: '100%', height: 130, borderRadius: 6, border: '1px solid var(--rs-border)' }}
              />
            </div>

            <div className="rs-panel" style={{ flex: 1, minHeight: 80 }}>
              <div className="rs-section-title">Event Log</div>
              <div className="rs-mono" style={{ fontSize: 10, color: 'var(--rs-text-muted)', display: 'flex', flexDirection: 'column', gap: 3, maxHeight: 110, overflowY: 'auto' }}>
                {logs.map((l, i) => (
                  <div key={i}>{l}</div>
                ))}
              </div>
            </div>
          </aside>
        )}
      </div>
    </div>
  );
};
