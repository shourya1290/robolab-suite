import React, { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import { DhJointParam, Vec3, forwardKinematics } from '@robosim/core-math';
import { DEFAULT_ARM_OBSTACLES, INDUSTRIAL_OBJECTS, TaskObjectId, WorkspaceSamplePoint } from '@robosim/algorithms';

export interface NexusRenderState {
  joints: readonly DhJointParam[];
  qDeg: readonly number[];
  targetPos: Vec3;
  trail: readonly Vec3[];
  plannedPoints: readonly Vec3[];
  ghostPoints: readonly Vec3[];
  teachMode: boolean;
  showWorkspace: boolean;
  workspaceSamples: readonly WorkspaceSamplePoint[];
  activeObject: TaskObjectId;
  objectPos: Vec3;
  gripperClosed: boolean;
  theme: 'dark' | 'light';
}

interface NexusViewportProps {
  renderState: NexusRenderState;
  onTeachDragPos: (pos: Vec3) => void;
  onDoubleClickPoint: (pos: Vec3) => void;
  onFpsSample: (fps: number) => void;
  snapRequestCounter: number;
}

export const NexusViewport3D: React.FC<NexusViewportProps> = ({
  renderState,
  onTeachDragPos,
  onDoubleClickPoint,
  onFpsSample,
  snapRequestCounter,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const stateRef = useRef(renderState);
  stateRef.current = renderState;
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);

  useEffect(() => {
    if (snapRequestCounter <= 0 || !rendererRef.current) return;
    try {
      const url = rendererRef.current.domElement.toDataURL('image/png');
      const a = document.createElement('a');
      a.href = url;
      a.download = `nexus_snapshot_${Date.now()}.png`;
      a.click();
    } catch {
      // ignore in headless restricted context
    }
  }, [snapRequestCounter]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color('#060a14');

    const w = Math.max(300, container.clientWidth);
    const h = Math.max(300, container.clientHeight);
    const camera = new THREE.PerspectiveCamera(46, w / h, 0.1, 180);
    camera.position.set(17, 15, 19);

    let renderer: THREE.WebGLRenderer | null = null;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(w, h);
      renderer.domElement.style.display = 'block';
      renderer.domElement.style.width = '100%';
      renderer.domElement.style.height = '100%';
      container.innerHTML = '';
      container.appendChild(renderer.domElement);
      rendererRef.current = renderer;
    } catch {
      return;
    }

    const orbit = new OrbitControls(camera, renderer.domElement);
    orbit.enableDamping = true;
    orbit.target.set(0, 5.5, 0);

    const hemi = new THREE.HemisphereLight('#c4b5fd', '#0f172a', 1.25);
    scene.add(hemi);
    const keyLight = new THREE.DirectionalLight('#ffffff', 1.0);
    keyLight.position.set(16, 24, 14);
    scene.add(keyLight);

    const gridHelper = new THREE.GridHelper(32, 32, '#312e81', '#172554');
    scene.add(gridHelper);

    const bench = new THREE.Mesh(
      new THREE.CylinderGeometry(2.0, 2.3, 0.5, 28),
      new THREE.MeshStandardMaterial({ color: '#1e293b', metalness: 0.6, roughness: 0.3 }),
    );
    bench.position.y = 0.25;
    scene.add(bench);

    // RRT* Obstacle Pillar(s)
    for (const obs of DEFAULT_ARM_OBSTACLES) {
      const boxMesh = new THREE.Mesh(
        new THREE.BoxGeometry(obs.halfExtents.x * 2, obs.halfExtents.y * 2, obs.halfExtents.z * 2),
        new THREE.MeshStandardMaterial({ color: '#f43f5e', transparent: true, opacity: 0.38, roughness: 0.4 }),
      );
      boxMesh.position.set(obs.center.x, obs.center.y, obs.center.z);
      scene.add(boxMesh);
    }

    // Pick & Place Pads
    const pickPad = new THREE.Mesh(
      new THREE.CylinderGeometry(1.4, 1.4, 0.14, 24),
      new THREE.MeshBasicMaterial({ color: '#06b6d4', transparent: true, opacity: 0.35 }),
    );
    const placePad = new THREE.Mesh(
      new THREE.CylinderGeometry(1.4, 1.4, 0.14, 24),
      new THREE.MeshBasicMaterial({ color: '#10b981', transparent: true, opacity: 0.35 }),
    );
    scene.add(pickPad, placePad);

    // Workpiece Object Mesh
    const cargoMesh = new THREE.Mesh(
      new THREE.BoxGeometry(1.2, 1.2, 1.2),
      new THREE.MeshStandardMaterial({ color: '#f59e0b', roughness: 0.35, metalness: 0.3 }),
    );
    scene.add(cargoMesh);

    // Arm joints + links + gripper (pooled for up to 6 DOF)
    const jointMeshes: THREE.Mesh[] = [];
    const linkMeshes: THREE.Mesh[] = [];
    const jointGeo = new THREE.SphereGeometry(0.62, 18, 18);
    const jointMat = new THREE.MeshStandardMaterial({ color: '#a855f7', roughness: 0.25, metalness: 0.55 });
    const linkGeo = new THREE.CylinderGeometry(0.42, 0.48, 1, 16);
    const linkMat = new THREE.MeshStandardMaterial({ color: '#e2e8f0', roughness: 0.35, metalness: 0.65 });

    for (let i = 0; i <= 6; i++) {
      const jm = new THREE.Mesh(jointGeo, jointMat);
      scene.add(jm);
      jointMeshes.push(jm);
    }
    for (let i = 0; i < 6; i++) {
      const lm = new THREE.Mesh(linkGeo, linkMat);
      scene.add(lm);
      linkMeshes.push(lm);
    }

    // Parallel Gripper Fingers at TCP
    const gripperGroup = new THREE.Group();
    const palm = new THREE.Mesh(
      new THREE.BoxGeometry(1.1, 0.24, 0.45),
      new THREE.MeshStandardMaterial({ color: '#22d3ee', metalness: 0.6, roughness: 0.3 }),
    );
    const fingerL = new THREE.Mesh(
      new THREE.BoxGeometry(0.18, 0.72, 0.32),
      new THREE.MeshStandardMaterial({ color: '#38bdf8' }),
    );
    const fingerR = new THREE.Mesh(
      new THREE.BoxGeometry(0.18, 0.72, 0.32),
      new THREE.MeshStandardMaterial({ color: '#38bdf8' }),
    );
    fingerL.position.set(-0.42, -0.38, 0);
    fingerR.position.set(0.42, -0.38, 0);
    gripperGroup.add(palm, fingerL, fingerR);
    scene.add(gripperGroup);

    // Target Anchor & TransformControls for Teach Mode
    const targetMarker = new THREE.Mesh(
      new THREE.OctahedronGeometry(0.48),
      new THREE.MeshBasicMaterial({ color: '#22d3ee', wireframe: true }),
    );
    scene.add(targetMarker);

    const tControls = new TransformControls(camera, renderer.domElement);
    tControls.setSize(0.75);
    tControls.attach(targetMarker);
    tControls.addEventListener('dragging-changed', (ev) => {
      orbit.enabled = !ev.value;
    });
    tControls.addEventListener('objectChange', () => {
      if (stateRef.current.teachMode && tControls.dragging) {
        onTeachDragPos({
          x: Number(targetMarker.position.x.toFixed(2)),
          y: Math.max(0.5, Number(targetMarker.position.y.toFixed(2))),
          z: Number(targetMarker.position.z.toFixed(2)),
        });
      }
    });
    scene.add(tControls.getHelper());

    // Trail, Planned RRT* Path, Ghost IDE preview
    const makeLine = (hex: string, cap = 500) => {
      const buf = new Float32Array(cap * 3);
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(buf, 3));
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: hex }));
      scene.add(line);
      return { buf, geo, line, cap };
    };
    const trailObj = makeLine('#22d3ee', 500);
    const planObj = makeLine('#facc15', 250);
    const ghostObj = makeLine('#a855f7', 250);

    // Reachability Monte Carlo Cloud
    const wsMax = 1500;
    const wsPos = new Float32Array(wsMax * 3);
    const wsCol = new Float32Array(wsMax * 3);
    const wsGeo = new THREE.BufferGeometry();
    wsGeo.setAttribute('position', new THREE.BufferAttribute(wsPos, 3));
    wsGeo.setAttribute('color', new THREE.BufferAttribute(wsCol, 3));
    const wsPoints = new THREE.Points(wsGeo, new THREE.PointsMaterial({ size: 0.24, vertexColors: true, transparent: true, opacity: 0.72 }));
    scene.add(wsPoints);

    // Double-click floor to add waypoint / IK target
    const raycaster = new THREE.Raycaster();
    const clickPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -4);
    const onDblClick = (ev: MouseEvent) => {
      const rect = renderer!.domElement.getBoundingClientRect();
      const ndc = new THREE.Vector2(
        ((ev.clientX - rect.left) / rect.width) * 2 - 1,
        -((ev.clientY - rect.top) / rect.height) * 2 + 1,
      );
      raycaster.setFromCamera(ndc, camera);
      const pt = new THREE.Vector3();
      if (raycaster.ray.intersectPlane(clickPlane, pt)) {
        onDoubleClickPoint({
          x: Number(pt.x.toFixed(2)),
          y: Math.max(1.2, Number(pt.y.toFixed(2))),
          z: Number(pt.z.toFixed(2)),
        });
      }
    };
    renderer.domElement.addEventListener('dblclick', onDblClick);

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

    const upVec = new THREE.Vector3(0, 1, 0);
    let rafId = 0;
    let frames = 0;
    let lastStamp = performance.now();
    let prevSampleCount = -1;

    const tick = () => {
      rafId = requestAnimationFrame(tick);
      const s = stateRef.current;

      scene.background = new THREE.Color(s.theme === 'dark' ? '#060a14' : '#e2e8f0');

      const fk = forwardKinematics(s.joints, s.qDeg);
      const dof = s.joints.length;

      for (let i = 0; i <= 6; i++) {
        const jm = jointMeshes[i];
        if (i <= dof) {
          jm.visible = true;
          const p = fk.positions[i];
          jm.position.set(p.x, p.y, p.z);
        } else {
          jm.visible = false;
        }
      }

      for (let i = 0; i < 6; i++) {
        const lm = linkMeshes[i];
        if (i < dof) {
          const pA = fk.positions[i];
          const pB = fk.positions[i + 1];
          const vA = new THREE.Vector3(pA.x, pA.y, pA.z);
          const vB = new THREE.Vector3(pB.x, pB.y, pB.z);
          const diff = vB.clone().sub(vA);
          const len = diff.length();
          if (len > 0.05) {
            lm.visible = true;
            lm.position.copy(vA).lerp(vB, 0.5);
            lm.scale.set(1, len, 1);
            lm.quaternion.setFromUnitVectors(upVec, diff.normalize());
          } else {
            lm.visible = false;
          }
        } else {
          lm.visible = false;
        }
      }

      const ee = fk.positions[dof];
      gripperGroup.position.set(ee.x, ee.y, ee.z);
      const gripSpread = s.gripperClosed ? 0.24 : 0.44;
      fingerL.position.x = -gripSpread;
      fingerR.position.x = gripSpread;

      const objSpec = INDUSTRIAL_OBJECTS[s.activeObject];
      pickPad.position.set(objSpec.pickPos.x, 0.07, objSpec.pickPos.z);
      placePad.position.set(objSpec.placePos.x, 0.07, objSpec.placePos.z);
      cargoMesh.position.set(s.objectPos.x, s.objectPos.y, s.objectPos.z);

      tControls.enabled = s.teachMode;
      tControls.getHelper().visible = s.teachMode;
      if (!tControls.dragging) {
        targetMarker.position.set(s.targetPos.x, s.targetPos.y, s.targetPos.z);
      }

      const syncLine = (obj: typeof trailObj, pts: readonly Vec3[]) => {
        const n = Math.min(obj.cap, pts.length);
        const start = pts.length - n;
        for (let i = 0; i < n; i++) {
          obj.buf[i * 3 + 0] = pts[start + i].x;
          obj.buf[i * 3 + 1] = pts[start + i].y;
          obj.buf[i * 3 + 2] = pts[start + i].z;
        }
        obj.geo.setDrawRange(0, n);
        obj.geo.attributes.position.needsUpdate = true;
      };
      syncLine(trailObj, s.trail);
      syncLine(planObj, s.plannedPoints);
      syncLine(ghostObj, s.ghostPoints);

      wsPoints.visible = s.showWorkspace && s.workspaceSamples.length > 0;
      if (wsPoints.visible && s.workspaceSamples.length !== prevSampleCount) {
        prevSampleCount = s.workspaceSamples.length;
        const cnt = Math.min(wsMax, s.workspaceSamples.length);
        for (let i = 0; i < cnt; i++) {
          const pt = s.workspaceSamples[i];
          wsPos[i * 3 + 0] = pt.pos.x;
          wsPos[i * 3 + 1] = pt.pos.y;
          wsPos[i * 3 + 2] = pt.pos.z;
          const m = Math.min(1, pt.manipulability / 3.5);
          wsCol[i * 3 + 0] = 0.2 + 0.65 * (1 - m);
          wsCol[i * 3 + 1] = 0.25 + 0.7 * m;
          wsCol[i * 3 + 2] = 0.95;
        }
        wsGeo.setDrawRange(0, cnt);
        wsGeo.attributes.position.needsUpdate = true;
        wsGeo.attributes.color.needsUpdate = true;
      }

      orbit.update();
      renderer!.render(scene, camera);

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
      renderer?.domElement.removeEventListener('dblclick', onDblClick);
      tControls.dispose();
      orbit.dispose();
      renderer?.dispose();
    };
  }, [onDoubleClickPoint, onFpsSample, onTeachDragPos]);

  return <div ref={containerRef} data-testid="nexus-viewport-3d" style={{ width: '100%', height: '100%' }} />;
};
