import React, { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import {
  HIVE_CELL_SIZE_M,
  HIVE_GRID_SIZE,
  HiveFleetSimulation,
  gridToWorld3D,
  world3DToGrid,
} from '@robosim/algorithms';

export type HiveCameraMode = 'chase' | 'sensor' | 'free' | 'top';

interface HiveViewportProps {
  simRef: React.MutableRefObject<HiveFleetSimulation>;
  selectedRobotIdx: number;
  cameraMode: HiveCameraMode;
  showPaths3D: boolean;
  wallDrawMode: boolean;
  envRevision: number;
  pipCanvasRef: React.RefObject<HTMLCanvasElement | null>;
  quadCanvasRefs: React.MutableRefObject<Array<HTMLCanvasElement | null>>;
  quadOpen: boolean;
  pipOpen: boolean;
  onWallCellToggle: (gx: number, gy: number) => void;
  onFpsSample: (fps: number) => void;
}

/**
 * Renders 1st-person forward camera perspective or tactical sensor radar view onto an auxiliary Canvas2D.
 * Zero extra WebGL context creation overhead while maintaining 60 FPS live onboard previews.
 */
function renderOnboardHudCanvas(
  canvas: HTMLCanvasElement,
  sim: HiveFleetSimulation,
  agentIdx: number,
  showYoloOverlay: boolean,
): void {
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const agent = sim.agents[agentIdx];
  if (!agent) return;

  const w = canvas.width;
  const h = canvas.height;
  ctx.fillStyle = '#050914';
  ctx.fillRect(0, 0, w, h);

  // Subtle top horizon & floor perspective projection
  const horizon = h * 0.42;
  const gradFloor = ctx.createLinearGradient(0, horizon, 0, h);
  gradFloor.addColorStop(0, '#0f172a');
  gradFloor.addColorStop(1, '#1e293b');
  ctx.fillStyle = gradFloor;
  ctx.fillRect(0, horizon, w, h - horizon);

  // Perspective corridor lines
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.25)';
  ctx.lineWidth = 1;
  for (let lane = -3; lane <= 3; lane++) {
    ctx.beginPath();
    ctx.moveTo(w * 0.5 + lane * 14, horizon);
    ctx.lineTo(w * 0.5 + lane * 68, h);
    ctx.stroke();
  }

  // Project nearby workers & sibling AMRs into forward camera FOV (focal ~ w*0.9)
  const cosH = Math.cos(agent.headingRad);
  const sinH = Math.sin(agent.headingRad);

  const projectEntity = (ex: number, ez: number, radiusM: number, heightM: number, label: string, color: string) => {
    const dx = ex - agent.x;
    const dz = ez - agent.z;
    const fwd = dx * cosH + dz * sinH;
    const right = -dx * sinH + dz * cosH;
    if (fwd <= 0.6 || fwd > 16) return;
    const sx = w * 0.5 + (right / fwd) * (w * 0.65);
    const boxW = (radiusM * 2 * w * 0.65) / fwd;
    const boxH = (heightM * h * 0.65) / fwd;
    const sy = horizon + (0.65 / fwd) * (h * 0.45) - boxH;
    if (sx + boxW < 0 || sx - boxW > w) return;

    ctx.fillStyle = color;
    ctx.globalAlpha = 0.35;
    ctx.fillRect(sx - boxW * 0.5, sy, boxW, boxH);
    ctx.globalAlpha = 1;

    if (showYoloOverlay) {
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.5;
      ctx.strokeRect(sx - boxW * 0.5, sy, boxW, boxH);
      ctx.fillStyle = color;
      ctx.font = 'bold 9px monospace';
      ctx.fillText(`${label} ${fwd.toFixed(1)}m`, sx - boxW * 0.5, Math.max(10, sy - 3));
    }
  };

  for (const wk of sim.env.workers) {
    if (sim.workersEnabled) projectEntity(wk.x, wk.z, 0.35, 1.65, `WORKER ${wk.id}`, '#f97316');
  }
  for (let i = 0; i < sim.agents.length; i++) {
    if (i === agentIdx) continue;
    const other = sim.agents[i];
    projectEntity(other.x, other.z, 0.45, 0.65, other.id, other.accentHex);
  }

  // Forward reticle & LiDAR telemetry overlay
  ctx.strokeStyle = 'rgba(34, 211, 238, 0.55)';
  ctx.beginPath();
  ctx.moveTo(w * 0.5 - 12, horizon);
  ctx.lineTo(w * 0.5 + 12, horizon);
  ctx.moveTo(w * 0.5, horizon - 12);
  ctx.lineTo(w * 0.5, horizon + 12);
  ctx.stroke();

  ctx.fillStyle = '#cbd5e1';
  ctx.font = '10px monospace';
  ctx.fillText(`${agent.name} · ${agent.state} · ${agent.speedMps.toFixed(1)} m/s`, 6, h - 8);
}

export const HiveViewport3D: React.FC<HiveViewportProps> = ({
  simRef,
  selectedRobotIdx,
  cameraMode,
  showPaths3D,
  wallDrawMode,
  envRevision,
  pipCanvasRef,
  quadCanvasRefs,
  quadOpen,
  pipOpen,
  onWallCellToggle,
  onFpsSample,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const cfgRef = useRef({ selectedRobotIdx, cameraMode, showPaths3D, wallDrawMode, quadOpen, pipOpen });
  cfgRef.current = { selectedRobotIdx, cameraMode, showPaths3D, wallDrawMode, quadOpen, pipOpen };

  const rebuildEnvFnRef = useRef<(() => void) | null>(null);

  useEffect(() => {
    rebuildEnvFnRef.current?.();
  }, [envRevision]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color('#060913');
    scene.fog = new THREE.Fog('#060913', 38, 95);

    const w = Math.max(320, container.clientWidth);
    const h = Math.max(300, container.clientHeight);
    const camera = new THREE.PerspectiveCamera(48, w / h, 0.1, 200);
    camera.position.set(0, 32, 34);

    let renderer: THREE.WebGLRenderer | null = null;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(w, h);
      renderer.domElement.style.display = 'block';
      renderer.domElement.style.width = '100%';
      renderer.domElement.style.height = '100%';
      container.innerHTML = '';
      container.appendChild(renderer.domElement);
    } catch {
      return;
    }

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.maxPolarAngle = Math.PI * 0.48;
    controls.minDistance = 5;
    controls.maxDistance = 75;

    const hemi = new THREE.HemisphereLight('#bae6fd', '#0f172a', 1.2);
    scene.add(hemi);
    const dir = new THREE.DirectionalLight('#ffffff', 1.0);
    dir.position.set(20, 38, 18);
    scene.add(dir);

    const floorSize = HIVE_GRID_SIZE * HIVE_CELL_SIZE_M;
    const grid = new THREE.GridHelper(floorSize, HIVE_GRID_SIZE, '#1e3a5f', '#0f1d33');
    scene.add(grid);

    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(floorSize, floorSize),
      new THREE.MeshStandardMaterial({ color: '#09101d', roughness: 0.9 }),
    );
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -0.02;
    scene.add(floor);

    // Environment static racks, walls, bays & chargers group
    const envGroup = new THREE.Group();
    scene.add(envGroup);
    const rackGeo = new THREE.BoxGeometry(HIVE_CELL_SIZE_M * 0.88, 2.2, HIVE_CELL_SIZE_M * 0.88);
    const rackMat = new THREE.MeshStandardMaterial({ color: '#1e293b', roughness: 0.5, metalness: 0.4 });
    const userWallMat = new THREE.MeshStandardMaterial({ color: '#f59e0b', roughness: 0.4 });
    const bayMat = new THREE.MeshBasicMaterial({ color: '#22d3ee', transparent: true, opacity: 0.35 });
    const chgMat = new THREE.MeshBasicMaterial({ color: '#10b981', transparent: true, opacity: 0.45 });

    const rebuildEnvironment = () => {
      while (envGroup.children.length > 0) {
        const c = envGroup.children.pop() as THREE.Mesh;
        if (c.geometry !== rackGeo) c.geometry?.dispose();
      }
      const env = simRef.current.env;
      for (let gy = 0; gy < env.gridSize; gy++) {
        for (let gx = 0; gx < env.gridSize; gx++) {
          const val = env.grid[gy * env.gridSize + gx];
          if (val === 0) continue;
          const pos = gridToWorld3D(gx, gy);
          const m = new THREE.Mesh(rackGeo, val === 2 ? userWallMat : rackMat);
          m.position.set(pos.x, 1.1, pos.z);
          envGroup.add(m);
        }
      }
      for (const st of env.shelves) {
        const pos = gridToWorld3D(st.gx, st.gy);
        const tote = new THREE.Mesh(
          new THREE.BoxGeometry(0.65, 0.2, 0.65),
          new THREE.MeshBasicMaterial({ color: st.colorHex, transparent: true, opacity: 0.45 }),
        );
        tote.position.set(pos.x, 0.08, pos.z);
        envGroup.add(tote);
      }
      for (const bay of env.dropBays) {
        const pos = gridToWorld3D(bay.gx, bay.gy);
        const pad = new THREE.Mesh(new THREE.BoxGeometry(1.1, 0.12, 1.1), bayMat);
        pad.position.set(pos.x, 0.06, pos.z);
        envGroup.add(pad);
      }
      for (const chg of env.chargers) {
        const pos = gridToWorld3D(chg.gx, chg.gy);
        const pad = new THREE.Mesh(new THREE.CylinderGeometry(0.52, 0.52, 0.08, 20), chgMat);
        pad.position.set(pos.x, 0.04, pos.z);
        envGroup.add(pad);
      }
    };
    rebuildEnvFnRef.current = rebuildEnvironment;
    rebuildEnvironment();

    // Build 4 articulated AMR visuals + laser paths
    const amrVisuals = simRef.current.agents.map((a) => {
      const root = new THREE.Group();
      const body = new THREE.Mesh(
        new THREE.BoxGeometry(0.88, 0.28, 0.72),
        new THREE.MeshStandardMaterial({ color: a.accentHex, roughness: 0.3, metalness: 0.55 }),
      );
      body.position.y = 0.18;
      const turret = new THREE.Mesh(
        new THREE.CylinderGeometry(0.14, 0.14, 0.14, 14),
        new THREE.MeshBasicMaterial({ color: '#e2e8f0' }),
      );
      turret.position.set(0.24, 0.36, 0);
      const liftTray = new THREE.Mesh(
        new THREE.BoxGeometry(0.7, 0.08, 0.58),
        new THREE.MeshStandardMaterial({ color: '#94a3b8' }),
      );
      liftTray.position.y = 0.34;
      const crate = new THREE.Mesh(
        new THREE.BoxGeometry(0.5, 0.42, 0.46),
        new THREE.MeshStandardMaterial({ color: '#f59e0b' }),
      );
      crate.position.y = 0.62;
      crate.visible = false;
      liftTray.add(crate);

      // Floor safety glow ring
      const glow = new THREE.Mesh(
        new THREE.RingGeometry(0.5, 0.64, 24),
        new THREE.MeshBasicMaterial({ color: a.accentHex, side: THREE.DoubleSide, transparent: true, opacity: 0.55 }),
      );
      glow.rotation.x = -Math.PI / 2;
      glow.position.y = 0.03;

      root.add(body, turret, liftTray, glow);
      scene.add(root);

      const pBuf = new Float32Array(120 * 3);
      const pGeo = new THREE.BufferGeometry();
      pGeo.setAttribute('position', new THREE.BufferAttribute(pBuf, 3));
      const pLine = new THREE.Line(pGeo, new THREE.LineBasicMaterial({ color: a.accentHex, transparent: true, opacity: 0.75 }));
      scene.add(pLine);

      return { root, turret, liftTray, crate, pBuf, pGeo, pLine };
    });

    // Human patrol workers + 1.8m safety halos
    const workerVisuals = [0, 1].map(() => {
      const wg = new THREE.Group();
      const torso = new THREE.Mesh(
        new THREE.CylinderGeometry(0.24, 0.28, 1.4, 12),
        new THREE.MeshStandardMaterial({ color: '#f97316' }),
      );
      torso.position.y = 0.75;
      const hat = new THREE.Mesh(
        new THREE.SphereGeometry(0.22, 12, 12),
        new THREE.MeshBasicMaterial({ color: '#fde047' }),
      );
      hat.position.y = 1.52;
      const safetyHalo = new THREE.Mesh(
        new THREE.RingGeometry(1.72, 1.8, 32),
        new THREE.MeshBasicMaterial({ color: '#f43f5e', side: THREE.DoubleSide, transparent: true, opacity: 0.35 }),
      );
      safetyHalo.rotation.x = -Math.PI / 2;
      safetyHalo.position.y = 0.04;
      wg.add(torso, hat, safetyHalo);
      scene.add(wg);
      return wg;
    });

    // Wall draw raycasting click
    const raycaster = new THREE.Raycaster();
    const gPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
    const onPointerDown = (ev: PointerEvent) => {
      if (!cfgRef.current.wallDrawMode) return;
      const rect = renderer!.domElement.getBoundingClientRect();
      const ndc = new THREE.Vector2(
        ((ev.clientX - rect.left) / rect.width) * 2 - 1,
        -((ev.clientY - rect.top) / rect.height) * 2 + 1,
      );
      raycaster.setFromCamera(ndc, camera);
      const pt = new THREE.Vector3();
      if (raycaster.ray.intersectPlane(gPlane, pt)) {
        const cell = world3DToGrid(pt.x, pt.z);
        onWallCellToggle(cell.gx, cell.gy);
      }
    };
    renderer.domElement.addEventListener('pointerdown', onPointerDown);

    const onResize = () => {
      if (!container || !renderer) return;
      const cw = Math.max(240, container.clientWidth);
      const ch = Math.max(240, container.clientHeight);
      camera.aspect = cw / ch;
      camera.updateProjectionMatrix();
      renderer.setSize(cw, ch);
    };
    const ro = new ResizeObserver(onResize);
    ro.observe(container);

    let rafId = 0;
    let frames = 0;
    let lastStamp = performance.now();

    const tick = () => {
      rafId = requestAnimationFrame(tick);
      const sim = simRef.current;
      const cfg = cfgRef.current;

      sim.agents.forEach((a, idx) => {
        const vis = amrVisuals[idx];
        if (!vis) return;
        vis.root.position.set(a.x, 0, a.z);
        vis.root.rotation.y = -a.headingRad;
        vis.turret.rotation.y += 0.25;
        vis.liftTray.position.y = 0.34 + a.liftHeight * 0.85;
        vis.crate.visible = Boolean(a.carryingTask);

        vis.pLine.visible = cfg.showPaths3D && a.path.length > 1;
        if (vis.pLine.visible) {
          const nPts = Math.min(120, Math.max(0, a.path.length - a.pathIdx + 1));
          let k = 0;
          vis.pBuf[k * 3 + 0] = a.x;
          vis.pBuf[k * 3 + 1] = 0.12;
          vis.pBuf[k * 3 + 2] = a.z;
          k++;
          for (let p = a.pathIdx; p < a.path.length && k < 120; p++) {
            const wPos = gridToWorld3D(a.path[p].gx, a.path[p].gy);
            vis.pBuf[k * 3 + 0] = wPos.x;
            vis.pBuf[k * 3 + 1] = 0.12;
            vis.pBuf[k * 3 + 2] = wPos.z;
            k++;
          }
          vis.pGeo.setDrawRange(0, nPts);
          vis.pGeo.attributes.position.needsUpdate = true;
        }
      });

      sim.env.workers.forEach((wk, idx) => {
        const wg = workerVisuals[idx];
        if (!wg) return;
        wg.visible = sim.workersEnabled;
        wg.position.set(wk.x, 0, wk.z);
      });

      const targetAmr = sim.agents[cfg.selectedRobotIdx] ?? sim.agents[0];
      if (targetAmr) {
        if (cfg.cameraMode === 'chase') {
          const bx = targetAmr.x - Math.cos(targetAmr.headingRad) * 6.5;
          const bz = targetAmr.z - Math.sin(targetAmr.headingRad) * 6.5;
          camera.position.lerp(new THREE.Vector3(bx, 5.2, bz), 0.1);
          controls.target.lerp(new THREE.Vector3(targetAmr.x, 0.6, targetAmr.z), 0.14);
        } else if (cfg.cameraMode === 'sensor') {
          const fx = targetAmr.x + Math.cos(targetAmr.headingRad) * 8;
          const fz = targetAmr.z + Math.sin(targetAmr.headingRad) * 8;
          camera.position.lerp(new THREE.Vector3(targetAmr.x, 1.15, targetAmr.z), 0.25);
          controls.target.lerp(new THREE.Vector3(fx, 0.9, fz), 0.25);
        } else if (cfg.cameraMode === 'top') {
          camera.position.lerp(new THREE.Vector3(0, 48, 0.01), 0.12);
          controls.target.lerp(new THREE.Vector3(0, 0, 0), 0.12);
        }
      }

      controls.enabled = cfg.cameraMode === 'free' && !cfg.wallDrawMode;
      controls.update();
      renderer!.render(scene, camera);

      if (cfg.pipOpen && pipCanvasRef.current) {
        renderOnboardHudCanvas(pipCanvasRef.current, sim, cfg.selectedRobotIdx, true);
      }
      if (cfg.quadOpen) {
        for (let i = 0; i < 4; i++) {
          const c = quadCanvasRefs.current[i];
          if (c) renderOnboardHudCanvas(c, sim, i, true);
        }
      }

      frames++;
      const now = performance.now();
      if (now - lastStamp >= 500) {
        onFpsSample(Math.round((frames * 1000) / (now - lastStamp)));
        frames = 0;
        lastStamp = now;
      }
    };
    tick();

    return () => {
      cancelAnimationFrame(rafId);
      ro.disconnect();
      renderer?.domElement.removeEventListener('pointerdown', onPointerDown);
      controls.dispose();
      renderer?.dispose();
    };
  }, [onFpsSample, onWallCellToggle, pipCanvasRef, quadCanvasRefs, simRef]);

  return (
    <div
      ref={containerRef}
      data-testid="hive-viewport-3d"
      style={{
        width: '100%',
        height: '100%',
        cursor: wallDrawMode ? 'crosshair' : 'grab',
      }}
    />
  );
};
