import React, { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { CovarianceEllipse, Pose2D, Vec2 } from '@robosim/core-math';
import { LidarScanResult, OccupancyGrid, Particle, SlamWorld } from '@robosim/algorithms';

export type SlamCameraMode = 'topdown' | 'follow' | 'free';

export interface SlamRenderSnapshot {
  world: SlamWorld;
  grid: OccupancyGrid;
  truePose: Pose2D;
  odomPose: Pose2D;
  ekfPose: Pose2D;
  ellipse: CovarianceEllipse;
  scan: LidarScanResult | null;
  particles: readonly Particle[];
  path: readonly Vec2[];
  goal: Vec2 | null;
  frontierTarget: Vec2 | null;
  trail: readonly Vec2[];
  showMap: boolean;
  showLidar: boolean;
  showTrail: boolean;
  showParticles: boolean;
  showEkf: boolean;
  showEllipse: boolean;
  showObstacles: boolean;
  showHumans: boolean;
  showVoxels: boolean;
}

interface SlamViewportProps {
  snapshotRef: React.MutableRefObject<SlamRenderSnapshot>;
  cameraMode: SlamCameraMode;
  worldRevision: number;
  wallDrawMode: boolean;
  onFloorClick: (worldPt: Vec2) => void;
  onWallSegmentDrawn: (a: Vec2, b: Vec2) => void;
  onFpsSample: (fps: number) => void;
}

export const SlamViewport3D: React.FC<SlamViewportProps> = ({
  snapshotRef,
  cameraMode,
  worldRevision,
  wallDrawMode,
  onFloorClick,
  onWallSegmentDrawn,
  onFpsSample,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const cameraModeRef = useRef(cameraMode);
  const wallDrawRef = useRef(wallDrawMode);
  cameraModeRef.current = cameraMode;
  wallDrawRef.current = wallDrawMode;

  const rebuildWallsFnRef = useRef<(() => void) | null>(null);

  useEffect(() => {
    rebuildWallsFnRef.current?.();
  }, [worldRevision]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color('#050812');
    scene.fog = new THREE.Fog('#050812', 26, 62);

    const width = Math.max(320, container.clientWidth);
    const height = Math.max(300, container.clientHeight);

    const camera = new THREE.PerspectiveCamera(48, width / height, 0.1, 140);
    camera.position.set(0, 22, 0.01);

    let renderer: THREE.WebGLRenderer | null = null;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(width, height);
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
    controls.dampingFactor = 0.08;
    controls.maxPolarAngle = Math.PI * 0.48;
    controls.minDistance = 4;
    controls.maxDistance = 45;

    // Lighting
    const hemi = new THREE.HemisphereLight('#a5f3fc', '#0f172a', 1.15);
    scene.add(hemi);
    const dir = new THREE.DirectionalLight('#ffffff', 0.9);
    dir.position.set(12, 22, 10);
    scene.add(dir);

    const floorGrid = new THREE.GridHelper(20, 20, '#1e3a5f', '#0f1d33');
    scene.add(floorGrid);

    const floorGeo = new THREE.PlaneGeometry(20, 20);
    const floorMat = new THREE.MeshStandardMaterial({
      color: '#09111f',
      roughness: 0.9,
      metalness: 0.1,
    });
    const floorMesh = new THREE.Mesh(floorGeo, floorMat);
    floorMesh.rotation.x = -Math.PI / 2;
    floorMesh.position.y = -0.02;
    scene.add(floorMesh);

    // Dynamic occupancy map texture overlay on ground plane
    const mapTexCanvas = document.createElement('canvas');
    mapTexCanvas.width = 80;
    mapTexCanvas.height = 80;
    const mapTexCtx = mapTexCanvas.getContext('2d')!;
    const occTex = new THREE.CanvasTexture(mapTexCanvas);
    occTex.magFilter = THREE.NearestFilter;
    const occOverlay = new THREE.Mesh(
      new THREE.PlaneGeometry(20, 20),
      new THREE.MeshBasicMaterial({ map: occTex, transparent: true, opacity: 0.86, depthWrite: false }),
    );
    occOverlay.rotation.x = -Math.PI / 2;
    occOverlay.position.y = 0.01;
    scene.add(occOverlay);

    // Walls group
    const wallGroup = new THREE.Group();
    scene.add(wallGroup);
    const wallMat = new THREE.MeshStandardMaterial({ color: '#1e293b', roughness: 0.55, metalness: 0.35 });
    const wallTopMat = new THREE.MeshBasicMaterial({ color: '#38bdf8' });

    const rebuildWalls = () => {
      while (wallGroup.children.length > 0) {
        const c = wallGroup.children.pop() as THREE.Mesh;
        c.geometry?.dispose();
      }
      const snap = snapshotRef.current;
      for (const w of snap.world.walls) {
        const dx = w.x2 - w.x1;
        const dy = w.y2 - w.y1;
        const len = Math.max(0.05, Math.hypot(dx, dy));
        const h = w.height ?? 1.4;
        const geo = new THREE.BoxGeometry(len, h, 0.16);
        const mesh = new THREE.Mesh(geo, w.custom ? wallTopMat : wallMat);
        mesh.position.set(0.5 * (w.x1 + w.x2), h / 2, 0.5 * (w.y1 + w.y2));
        mesh.rotation.y = -Math.atan2(dy, dx);
        wallGroup.add(mesh);
      }
    };
    rebuildWallsFnRef.current = rebuildWalls;
    rebuildWalls();

    // True Robot Mesh (cyan rover + LiDAR dome)
    const robotGroup = new THREE.Group();
    const chassis = new THREE.Mesh(
      new THREE.BoxGeometry(0.68, 0.24, 0.52),
      new THREE.MeshStandardMaterial({ color: '#06b6d4', roughness: 0.3, metalness: 0.5 }),
    );
    chassis.position.y = 0.16;
    const turret = new THREE.Mesh(
      new THREE.CylinderGeometry(0.16, 0.16, 0.14, 16),
      new THREE.MeshStandardMaterial({ color: '#e2e8f0', emissive: '#0891b2', emissiveIntensity: 0.4 }),
    );
    turret.position.set(0.08, 0.34, 0);
    const arrowNose = new THREE.Mesh(
      new THREE.ConeGeometry(0.11, 0.24, 12),
      new THREE.MeshBasicMaterial({ color: '#22d3ee' }),
    );
    arrowNose.rotation.z = -Math.PI / 2;
    arrowNose.position.set(0.38, 0.2, 0);
    robotGroup.add(chassis, turret, arrowNose);
    scene.add(robotGroup);

    // Odometry Ghost Mesh (amber)
    const odomGhost = new THREE.Mesh(
      new THREE.RingGeometry(0.24, 0.34, 24),
      new THREE.MeshBasicMaterial({ color: '#f59e0b', side: THREE.DoubleSide }),
    );
    odomGhost.rotation.x = -Math.PI / 2;
    odomGhost.position.y = 0.04;
    scene.add(odomGhost);

    // EKF Pose Marker (emerald) + 2-sigma Covariance Ellipse Ring
    const ekfMarker = new THREE.Mesh(
      new THREE.RingGeometry(0.18, 0.28, 24),
      new THREE.MeshBasicMaterial({ color: '#10b981', side: THREE.DoubleSide }),
    );
    ekfMarker.rotation.x = -Math.PI / 2;
    ekfMarker.position.y = 0.05;
    scene.add(ekfMarker);

    const ellipsePts = new Float32Array(65 * 3);
    const ellipseGeo = new THREE.BufferGeometry();
    ellipseGeo.setAttribute('position', new THREE.BufferAttribute(ellipsePts, 3));
    const ellipseLine = new THREE.Line(
      ellipseGeo,
      new THREE.LineBasicMaterial({ color: '#10b981', transparent: true, opacity: 0.9 }),
    );
    scene.add(ellipseLine);

    // LiDAR rays LineSegments (max 360 * 2 vertices)
    const maxRayVerts = 360 * 2;
    const lidarLinePos = new Float32Array(maxRayVerts * 3);
    const lidarGeo = new THREE.BufferGeometry();
    lidarGeo.setAttribute('position', new THREE.BufferAttribute(lidarLinePos, 3));
    const lidarLines = new THREE.LineSegments(
      lidarGeo,
      new THREE.LineBasicMaterial({ color: '#38bdf8', transparent: true, opacity: 0.35 }),
    );
    scene.add(lidarLines);

    // 3D LiDAR point hits (max 360 * 8 = 2880)
    const maxPts = 2880;
    const pcPos = new Float32Array(maxPts * 3);
    const pcCol = new Float32Array(maxPts * 3);
    const pcGeo = new THREE.BufferGeometry();
    pcGeo.setAttribute('position', new THREE.BufferAttribute(pcPos, 3));
    pcGeo.setAttribute('color', new THREE.BufferAttribute(pcCol, 3));
    const pcMesh = new THREE.Points(
      pcGeo,
      new THREE.PointsMaterial({ size: 0.14, vertexColors: true }),
    );
    scene.add(pcMesh);

    // Particle filter points
    const maxMcl = 300;
    const mclPos = new Float32Array(maxMcl * 3);
    const mclGeo = new THREE.BufferGeometry();
    mclGeo.setAttribute('position', new THREE.BufferAttribute(mclPos, 3));
    const mclMesh = new THREE.Points(mclGeo, new THREE.PointsMaterial({ size: 0.16, color: '#f43f5e' }));
    scene.add(mclMesh);

    // Instanced 3D Occupancy Voxels (max 3200 occupied cells)
    const voxelCapacity = 3200;
    const voxelGeo = new THREE.BoxGeometry(0.24, 0.72, 0.24);
    const voxelMat = new THREE.MeshStandardMaterial({ color: '#0ea5e9', transparent: true, opacity: 0.55 });
    const voxelMesh = new THREE.InstancedMesh(voxelGeo, voxelMat, voxelCapacity);
    voxelMesh.count = 0;
    scene.add(voxelMesh);

    // Dynamic obstacle & human visualizers
    const obsMeshes: THREE.Mesh[] = [0, 1].map(() => {
      const m = new THREE.Mesh(
        new THREE.CylinderGeometry(0.42, 0.42, 0.9, 16),
        new THREE.MeshStandardMaterial({ color: '#fb7185' }),
      );
      scene.add(m);
      return m;
    });
    const humMeshes: THREE.Mesh[] = [0, 1].map(() => {
      const m = new THREE.Mesh(
        new THREE.CylinderGeometry(0.24, 0.3, 1.5, 14),
        new THREE.MeshStandardMaterial({ color: '#f97316' }),
      );
      scene.add(m);
      return m;
    });

    // Trail, Planned Path, Goal Beacon, Frontier Marker
    const maxTrail = 600;
    const trailPos = new Float32Array(maxTrail * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPos, 3));
    const trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: '#38bdf8' }));
    scene.add(trailLine);

    const pathPos = new Float32Array(400 * 3);
    const pathGeo = new THREE.BufferGeometry();
    pathGeo.setAttribute('position', new THREE.BufferAttribute(pathPos, 3));
    const pathLine = new THREE.Line(pathGeo, new THREE.LineBasicMaterial({ color: '#facc15' }));
    scene.add(pathLine);

    const goalBeacon = new THREE.Mesh(
      new THREE.CylinderGeometry(0.08, 0.32, 1.1, 16),
      new THREE.MeshBasicMaterial({ color: '#facc15', transparent: true, opacity: 0.8 }),
    );
    goalBeacon.visible = false;
    scene.add(goalBeacon);

    const frontierMarker = new THREE.Mesh(
      new THREE.OctahedronGeometry(0.26),
      new THREE.MeshBasicMaterial({ color: '#a855f7' }),
    );
    frontierMarker.visible = false;
    scene.add(frontierMarker);

    // Raycaster for scene click waypoint / wall sketching
    const raycaster = new THREE.Raycaster();
    const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
    let drawStartPt: Vec2 | null = null;
    let pointerDownXY = { x: 0, y: 0 };

    const getWorldPointFromPointer = (ev: PointerEvent): Vec2 | null => {
      const rect = renderer!.domElement.getBoundingClientRect();
      const ndc = new THREE.Vector2(
        ((ev.clientX - rect.left) / rect.width) * 2 - 1,
        -((ev.clientY - rect.top) / rect.height) * 2 + 1,
      );
      raycaster.setFromCamera(ndc, camera);
      const hit = new THREE.Vector3();
      if (raycaster.ray.intersectPlane(groundPlane, hit)) {
        return { x: hit.x, y: hit.z };
      }
      return null;
    };

    const onPointerDown = (ev: PointerEvent) => {
      pointerDownXY = { x: ev.clientX, y: ev.clientY };
      if (wallDrawRef.current) {
        drawStartPt = getWorldPointFromPointer(ev);
      }
    };

    const onPointerUp = (ev: PointerEvent) => {
      if (wallDrawRef.current && drawStartPt) {
        const endPt = getWorldPointFromPointer(ev);
        if (endPt && Math.hypot(endPt.x - drawStartPt.x, endPt.y - drawStartPt.y) > 0.3) {
          onWallSegmentDrawn(drawStartPt, endPt);
        }
        drawStartPt = null;
        return;
      }
      const moved = Math.hypot(ev.clientX - pointerDownXY.x, ev.clientY - pointerDownXY.y);
      if (moved < 6) {
        const pt = getWorldPointFromPointer(ev);
        if (pt && Math.abs(pt.x) < 9.7 && Math.abs(pt.y) < 9.7) {
          onFloorClick(pt);
        }
      }
    };

    renderer.domElement.addEventListener('pointerdown', onPointerDown);
    renderer.domElement.addEventListener('pointerup', onPointerUp);

    // Keyboard Q/E camera elevation in free mode
    const keysHeld = new Set<string>();
    const onKeyDown = (e: KeyboardEvent) => keysHeld.add(e.key.toLowerCase());
    const onKeyUp = (e: KeyboardEvent) => keysHeld.delete(e.key.toLowerCase());
    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);

    const onResize = () => {
      if (!container || !renderer) return;
      const w = Math.max(240, container.clientWidth);
      const h = Math.max(240, container.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };
    const ro = new ResizeObserver(onResize);
    ro.observe(container);

    const dummy = new THREE.Object3D();
    let rafId = 0;
    let frameCounter = 0;
    let lastFpsStamp = performance.now();
    let prevCamMode: SlamCameraMode = cameraModeRef.current;

    const animate = () => {
      rafId = requestAnimationFrame(animate);
      const snap = snapshotRef.current;

      // Sync robot poses
      robotGroup.position.set(snap.truePose.x, 0, snap.truePose.y);
      robotGroup.rotation.y = -snap.truePose.theta;

      odomGhost.position.set(snap.odomPose.x, 0.04, snap.odomPose.y);
      odomGhost.rotation.z = snap.odomPose.theta;

      ekfMarker.visible = snap.showEkf;
      ekfMarker.position.set(snap.ekfPose.x, 0.05, snap.ekfPose.y);

      ellipseLine.visible = snap.showEkf && snap.showEllipse;
      if (ellipseLine.visible) {
        const rx = Math.max(0.18, snap.ellipse.semiMajor);
        const ry = Math.max(0.18, snap.ellipse.semiMinor);
        const ca = Math.cos(snap.ellipse.angleRad);
        const sa = Math.sin(snap.ellipse.angleRad);
        for (let i = 0; i <= 64; i++) {
          const t = (i / 64) * Math.PI * 2;
          const lx = rx * Math.cos(t);
          const ly = ry * Math.sin(t);
          ellipsePts[i * 3 + 0] = snap.ekfPose.x + (lx * ca - ly * sa);
          ellipsePts[i * 3 + 1] = 0.08;
          ellipsePts[i * 3 + 2] = snap.ekfPose.y + (lx * sa + ly * ca);
        }
        ellipseGeo.attributes.position.needsUpdate = true;
      }

      // Sync occupancy map overlay texture
      occOverlay.visible = snap.showMap;
      if (snap.showMap) {
        const gw = snap.grid.width;
        const gh = snap.grid.height;
        const img = mapTexCtx.createImageData(gw, gh);
        for (let i = 0; i < gw * gh; i++) {
          const l = snap.grid.logOdds[i];
          const p4 = i * 4;
          if (l > 0.35) {
            img.data[p4] = 34;
            img.data[p4 + 1] = 211;
            img.data[p4 + 2] = 238;
            img.data[p4 + 3] = 215;
          } else if (l < -0.35) {
            img.data[p4] = 15;
            img.data[p4 + 1] = 23;
            img.data[p4 + 2] = 42;
            img.data[p4 + 3] = 150;
          } else {
            img.data[p4 + 3] = 0;
          }
        }
        mapTexCtx.putImageData(img, 0, 0);
        occTex.needsUpdate = true;
      }

      // 3D Voxels
      voxelMesh.visible = snap.showVoxels;
      if (snap.showVoxels) {
        const vox = snap.grid.getOccupiedVoxels();
        const count = Math.min(voxelCapacity, vox.length);
        voxelMesh.count = count;
        for (let i = 0; i < count; i++) {
          dummy.position.set(vox[i].x, 0.36, vox[i].y);
          dummy.updateMatrix();
          voxelMesh.setMatrixAt(i, dummy.matrix);
        }
        voxelMesh.instanceMatrix.needsUpdate = true;
      }

      // LiDAR Rays & 3D PointCloud
      lidarLines.visible = snap.showLidar && Boolean(snap.scan);
      pcMesh.visible = snap.showLidar && Boolean(snap.scan);
      if (snap.showLidar && snap.scan) {
        const beams = snap.scan.beams;
        const nRays = Math.min(360, beams.length);
        for (let i = 0; i < nRays; i++) {
          const b = beams[i];
          const o = i * 6;
          lidarLinePos[o + 0] = snap.truePose.x;
          lidarLinePos[o + 1] = 0.28;
          lidarLinePos[o + 2] = snap.truePose.y;
          lidarLinePos[o + 3] = b.hitX;
          lidarLinePos[o + 4] = 0.28;
          lidarLinePos[o + 5] = b.hitY;
        }
        lidarGeo.setDrawRange(0, nRays * 2);
        lidarGeo.attributes.position.needsUpdate = true;

        const pts = snap.scan.points3D;
        const pCount = Math.min(maxPts, Math.floor(pts.length / 4));
        for (let i = 0; i < pCount; i++) {
          const s = i * 4;
          const d = i * 3;
          pcPos[d + 0] = pts[s + 0];
          pcPos[d + 1] = pts[s + 1];
          pcPos[d + 2] = pts[s + 2];
          const t = pts[s + 3];
          pcCol[d + 0] = 0.15 + 0.85 * (1 - t);
          pcCol[d + 1] = 0.85 - 0.35 * t;
          pcCol[d + 2] = 0.4 + 0.6 * t;
        }
        pcGeo.setDrawRange(0, pCount);
        pcGeo.attributes.position.needsUpdate = true;
        pcGeo.attributes.color.needsUpdate = true;
      }

      // MCL particles
      mclMesh.visible = snap.showParticles && snap.particles.length > 0;
      if (mclMesh.visible) {
        const cnt = Math.min(maxMcl, snap.particles.length);
        for (let i = 0; i < cnt; i++) {
          mclPos[i * 3 + 0] = snap.particles[i].x;
          mclPos[i * 3 + 1] = 0.14;
          mclPos[i * 3 + 2] = snap.particles[i].y;
        }
        mclGeo.setDrawRange(0, cnt);
        mclGeo.attributes.position.needsUpdate = true;
      }

      // Dynamic Obstacles & Humans
      snap.world.dynamicObstacles.forEach((obs, idx) => {
        const m = obsMeshes[idx];
        if (!m) return;
        m.visible = snap.showObstacles;
        m.position.set(obs.x, 0.45, obs.y);
      });
      snap.world.humans.forEach((h, idx) => {
        const m = humMeshes[idx];
        if (!m) return;
        m.visible = snap.showHumans;
        m.position.set(h.x, 0.75, h.y);
      });

      // Trail & Path
      trailLine.visible = snap.showTrail && snap.trail.length > 1;
      if (trailLine.visible) {
        const cnt = Math.min(maxTrail, snap.trail.length);
        const start = snap.trail.length - cnt;
        for (let i = 0; i < cnt; i++) {
          trailPos[i * 3 + 0] = snap.trail[start + i].x;
          trailPos[i * 3 + 1] = 0.06;
          trailPos[i * 3 + 2] = snap.trail[start + i].y;
        }
        trailGeo.setDrawRange(0, cnt);
        trailGeo.attributes.position.needsUpdate = true;
      }

      pathLine.visible = snap.path.length > 1;
      if (pathLine.visible) {
        const cnt = Math.min(400, snap.path.length);
        for (let i = 0; i < cnt; i++) {
          pathPos[i * 3 + 0] = snap.path[i].x;
          pathPos[i * 3 + 1] = 0.1;
          pathPos[i * 3 + 2] = snap.path[i].y;
        }
        pathGeo.setDrawRange(0, cnt);
        pathGeo.attributes.position.needsUpdate = true;
      }

      if (snap.goal) {
        goalBeacon.visible = true;
        goalBeacon.position.set(snap.goal.x, 0.55, snap.goal.y);
      } else {
        goalBeacon.visible = false;
      }

      if (snap.frontierTarget) {
        frontierMarker.visible = true;
        frontierMarker.position.set(snap.frontierTarget.x, 0.45, snap.frontierTarget.y);
        frontierMarker.rotation.y += 0.04;
      } else {
        frontierMarker.visible = false;
      }

      // Camera mode handling
      const mode = cameraModeRef.current;
      if (mode !== prevCamMode) {
        prevCamMode = mode;
        if (mode === 'free') {
          camera.position.set(snap.truePose.x - 6, 9, snap.truePose.y + 8);
        }
      }

      if (mode === 'topdown') {
        camera.position.lerp(new THREE.Vector3(0, 23, 0.01), 0.14);
        controls.target.lerp(new THREE.Vector3(0, 0, 0), 0.14);
      } else if (mode === 'follow') {
        const backX = snap.truePose.x - Math.cos(snap.truePose.theta) * 4.8;
        const backZ = snap.truePose.y - Math.sin(snap.truePose.theta) * 4.8;
        camera.position.lerp(new THREE.Vector3(backX, 4.4, backZ), 0.1);
        controls.target.lerp(new THREE.Vector3(snap.truePose.x, 0.4, snap.truePose.y), 0.16);
      } else {
        if (keysHeld.has('q')) camera.position.y = Math.min(28, camera.position.y + 0.25);
        if (keysHeld.has('e')) camera.position.y = Math.max(2, camera.position.y - 0.25);
      }

      controls.enabled = !wallDrawRef.current;
      controls.update();
      renderer!.render(scene, camera);

      frameCounter++;
      const now = performance.now();
      if (now - lastFpsStamp >= 500) {
        onFpsSample(Math.round((frameCounter * 1000) / (now - lastFpsStamp)));
        frameCounter = 0;
        lastFpsStamp = now;
      }
    };

    animate();

    return () => {
      cancelAnimationFrame(rafId);
      ro.disconnect();
      renderer?.domElement.removeEventListener('pointerdown', onPointerDown);
      renderer?.domElement.removeEventListener('pointerup', onPointerUp);
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      controls.dispose();
      occTex.dispose();
      renderer?.dispose();
    };
  }, []);

  return (
    <div
      ref={containerRef}
      data-testid="slam-viewport-3d"
      style={{
        width: '100%',
        height: '100%',
        cursor: wallDrawMode ? 'crosshair' : 'grab',
      }}
    />
  );
};
