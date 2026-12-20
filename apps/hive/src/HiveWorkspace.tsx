import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { FixedTimestepLoop } from '@robosim/core-math';
import {
  AllocationStrategy,
  HiveFleetSimulation,
  HiveScenarioId,
  StrategyScoreRow,
  runStrategySweepBenchmark,
  toggleUserWallCell,
} from '@robosim/algorithms';
import { CompactBarChart, KpiChip, RoboSimBridgeClient, SuiteTopBar } from '@robosim/ui-kit';
import { Grid2X2, Pause, Play, Radio, RotateCcw, Zap } from 'lucide-react';
import { HiveCameraMode, HiveViewport3D } from './HiveViewport3D';

export interface HiveWorkspaceProps {
  onBackToHub?: () => void;
  initialScenario?: HiveScenarioId;
}

type RightTab = 'status' | 'analytics' | 'compare';

function readInitScenario(fallback: HiveScenarioId): HiveScenarioId {
  if (typeof window === 'undefined') return fallback;
  const s = new URLSearchParams(window.location.search).get('scenario') as HiveScenarioId | null;
  if (s === 'warehouse' || s === 'assembly' || s === 'mapping') return s;
  return fallback;
}

export const HiveWorkspace: React.FC<HiveWorkspaceProps> = ({
  onBackToHub,
  initialScenario = 'warehouse',
}) => {
  const startScen = useMemo(() => readInitScenario(initialScenario), [initialScenario]);
  const [scenario, setScenario] = useState<HiveScenarioId>(startScen);
  const [strategy, setStrategy] = useState<AllocationStrategy>('nearest');
  const [cameraMode, setCameraMode] = useState<HiveCameraMode>('chase');
  const [selectedRobotIdx, setSelectedRobotIdx] = useState(0);
  const [speedMult, setSpeedMult] = useState<0.5 | 1 | 2 | 4>(1);
  const [paused, setPaused] = useState(false);
  const [autoOrders, setAutoOrders] = useState(true);
  const [workersEnabled, setWorkersEnabled] = useState(true);
  const [mapfEnabled, setMapfEnabled] = useState(true);
  const [showPaths3D, setShowPaths3D] = useState(true);
  const [wallDrawMode, setWallDrawMode] = useState(false);
  const [quadOpen, setQuadOpen] = useState(false);
  const [pipOpen, setPipOpen] = useState(false);
  const [leftCollapsed, setLeftCollapsed] = useState(false);
  const [rightCollapsed, setRightCollapsed] = useState(false);
  const [rightTab, setRightTab] = useState<RightTab>('status');
  const [terminalExpanded, setTerminalExpanded] = useState(false);
  const [envRevision, setEnvRevision] = useState(1);
  const [fps, setFps] = useState(60);
  const [rosConnected, setRosConnected] = useState(false);
  const [scorecardModal, setScorecardModal] = useState(false);
  const [benchmarkRows, setBenchmarkRows] = useState<StrategyScoreRow[]>(() => [
    { strategy: 'nearest', throughputPerMin: 7.4, fleetIdlePct: 28.5, deadlocks: 1, yieldCounts: 11, completed: 18 },
    { strategy: 'battery', throughputPerMin: 8.6, fleetIdlePct: 22.1, deadlocks: 0, yieldCounts: 8, completed: 21 },
    { strategy: 'priority', throughputPerMin: 9.1, fleetIdlePct: 18.4, deadlocks: 0, yieldCounts: 7, completed: 23 },
    { strategy: 'auction', throughputPerMin: 9.8, fleetIdlePct: 13.9, deadlocks: 0, yieldCounts: 6, completed: 25 },
  ]);

  const simRef = useRef<HiveFleetSimulation>(new HiveFleetSimulation(startScen, 2026));
  const loopRef = useRef(new FixedTimestepLoop(60, 12));
  const pipCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const quadCanvasRefs = useRef<Array<HTMLCanvasElement | null>>([null, null, null, null]);
  const bridgeRef = useRef(new RoboSimBridgeClient());

  const [uiSnapshot, setUiSnapshot] = useState(() => ({
    elapsedSec: 0,
    avgBattery: 90,
    agents: simRef.current.agents.map((a) => ({ ...a })),
    tasks: [...simRef.current.tasks],
    metrics: { ...simRef.current.metrics },
    logs: [...simRef.current.getLogs()],
  }));

  const refreshUiSnapshot = useCallback(() => {
    const sim = simRef.current;
    const avgBatt = sim.agents.reduce((s, a) => s + a.batteryPct, 0) / Math.max(1, sim.agents.length);
    setUiSnapshot({
      elapsedSec: sim.elapsedSec,
      avgBattery: Math.round(avgBatt),
      agents: sim.agents.map((a) => ({ ...a })),
      tasks: [...sim.tasks],
      metrics: { ...sim.metrics },
      logs: [...sim.getLogs()],
    });
  }, []);

  useEffect(() => {
    const client = bridgeRef.current;
    const unsub = client.onStatusChange(setRosConnected);
    client.connect();
    return () => {
      unsub();
      client.disconnect();
    };
  }, []);

  // Main fixed-timestep simulation loop
  useEffect(() => {
    let rafId = 0;
    let lastMs = performance.now();
    let emitAccum = 0;

    const frame = (now: number) => {
      rafId = requestAnimationFrame(frame);
      const dtFrame = (now - lastMs) / 1000;
      lastMs = now;

      const sim = simRef.current;
      sim.strategy = strategy;
      sim.autoOrders = autoOrders;
      sim.workersEnabled = workersEnabled;
      sim.mapfEnabled = mapfEnabled;

      if (!paused) {
        loopRef.current.advance(
          dtFrame,
          (dt) => {
            sim.step(dt);
          },
          speedMult,
        );
        emitAccum += dtFrame;
        if (emitAccum >= 0.16) {
          emitAccum = 0;
          refreshUiSnapshot();
          bridgeRef.current.publish('hive', '/hive/fleet_state', {
            scenario: sim.env.scenario,
            strategy: sim.strategy,
            metrics: sim.metrics,
            agents: sim.agents.map((a) => ({
              id: a.id,
              x: a.x,
              z: a.z,
              battery: a.batteryPct,
              state: a.state,
            })),
          });
        }
      }
    };
    rafId = requestAnimationFrame(frame);
    return () => cancelAnimationFrame(rafId);
  }, [autoOrders, mapfEnabled, paused, refreshUiSnapshot, speedMult, strategy, workersEnabled]);

  // Keyboard shortcuts [1-4], C, G, [, ], H, Space, P
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
      const k = e.key.toLowerCase();
      if (k >= '1' && k <= '4') setSelectedRobotIdx(Number(k) - 1);
      else if (k === 'c') setCameraMode((m) => (m === 'chase' ? 'sensor' : m === 'sensor' ? 'free' : m === 'free' ? 'top' : 'chase'));
      else if (k === 'g') setQuadOpen((v) => !v);
      else if (k === '[') setLeftCollapsed((v) => !v);
      else if (k === ']') setRightCollapsed((v) => !v);
      else if (k === 'h') setWorkersEnabled((v) => !v);
      else if (k === 'p') setPaused((v) => !v);
      else if (e.key === ' ') {
        e.preventDefault();
        simRef.current.addOrder(true);
        refreshUiSnapshot();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [refreshUiSnapshot]);

  const handleScenarioChange = (next: HiveScenarioId) => {
    setScenario(next);
    simRef.current.reset(next, 2026);
    setEnvRevision((r) => r + 1);
    refreshUiSnapshot();
  };

  const handleWallToggle = useCallback((gx: number, gy: number) => {
    if (toggleUserWallCell(simRef.current.env, gx, gy)) {
      setEnvRevision((r) => r + 1);
    }
  }, []);

  const handleRunBenchmark = () => {
    const res = runStrategySweepBenchmark(36);
    setBenchmarkRows(res);
  };

  const fmtTime = (sec: number) => {
    const m = Math.floor(sec / 60);
    const s = Math.floor(sec % 60);
    return `${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
  };

  const formulaLabel: Record<AllocationStrategy, string> = {
    nearest: 'Cost: Manhattan dist(r, task)',
    battery: 'Cost: dist × (1 + 3.0×((100−SOC)/100)²) + pen',
    priority: 'Cost: dist − 14 × isUrgent',
    auction: 'CNP Bid: dist×SOC + load×1.4 − urgentBias',
  };

  const queuedTasks = uiSnapshot.tasks.filter((t) => t.status !== 'completed').slice(-10).reverse();

  return (
    <div className="rs-root" data-robosim-theme="dark">
      <SuiteTopBar
        title="FLEETHIVE 3D"
        subtitle="Multi-AMR Warehouse & MAPF Swarm"
        accentColor="var(--rs-amber)"
        fps={fps}
        rosConnected={rosConnected}
        onBackToHub={onBackToHub}
        leftExtra={
          <div style={{ display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 6, marginLeft: 6 }}>
            <select
              className="rs-select"
              value={scenario}
              onChange={(e) => handleScenarioChange(e.target.value as HiveScenarioId)}
              data-testid="hive-scenario-select"
            >
              <option value="warehouse">WAREHOUSE INVENTORY</option>
              <option value="assembly">CONVEYOR ASSEMBLY</option>
              <option value="mapping">MAPPING EXPLORATION</option>
            </select>
            <span className="rs-badge">FLEET: 4</span>
            <span className="rs-badge" style={{ color: 'var(--rs-emerald)' }} data-testid="hive-done-badge">
              DONE: {uiSnapshot.metrics.completedTasks}
            </span>
            <span className="rs-badge">BATT: {uiSnapshot.avgBattery}%</span>
            <span className="rs-badge">TIME: {fmtTime(uiSnapshot.elapsedSec)}</span>
          </div>
        }
        rightExtra={
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: 5 }}>
            <select
              className="rs-select"
              value={cameraMode}
              onChange={(e) => setCameraMode(e.target.value as HiveCameraMode)}
            >
              <option value="chase">CHASE CAM (3RD)</option>
              <option value="sensor">SENSOR EYE (1ST)</option>
              <option value="free">FREE ORBIT</option>
              <option value="top">OVERHEAD (TOP)</option>
            </select>
            <button type="button" className={`rs-btn sm ${quadOpen ? 'active' : 'primary'}`} onClick={() => setQuadOpen((v) => !v)}>
              <Grid2X2 size={12} /> 4-CAM
            </button>
            <select
              className="rs-select"
              value={speedMult}
              onChange={(e) => setSpeedMult(Number(e.target.value) as 0.5 | 1 | 2 | 4)}
            >
              <option value={0.5}>0.5×</option>
              <option value={1}>1.0×</option>
              <option value={2}>2.0×</option>
              <option value={4}>4.0×</option>
            </select>
            <button type="button" className="rs-btn sm primary" onClick={() => setPaused((p) => !p)} data-testid="hive-pause-btn">
              {paused ? <Play size={12} /> : <Pause size={12} />}
            </button>
            <button
              type="button"
              className="rs-btn sm"
              onClick={() => {
                simRef.current.reset(scenario, 2026);
                setEnvRevision((r) => r + 1);
                refreshUiSnapshot();
              }}
            >
              <RotateCcw size={12} />
            </button>
            <button type="button" className={`rs-btn sm ${pipOpen ? 'active' : ''}`} onClick={() => setPipOpen((v) => !v)}>
              <Radio size={12} /> PIP
            </button>
            <button type="button" className="rs-btn sm amber" onClick={() => setScorecardModal(true)}>
              STRATEGIES
            </button>
          </div>
        }
      />

      <div
        className="rs-workspace"
        style={{
          gridTemplateColumns: `${leftCollapsed ? '42px' : '290px'} minmax(0, 1fr) ${rightCollapsed ? '42px' : '295px'}`,
        }}
      >
        {/* LEFT PANEL: TASK DISPATCH & SWARM MODES */}
        <aside className="rs-sidebar">
          {leftCollapsed ? (
            <button type="button" className="rs-btn sm" onClick={() => setLeftCollapsed(false)} title="Expand Dispatch [">
              ▶
            </button>
          ) : (
            <>
              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                  <span className="rs-section-title" style={{ margin: 0 }}>Allocation Strategy</span>
                  <button type="button" className="rs-btn sm" onClick={() => setLeftCollapsed(true)}>◀</button>
                </div>
                <div className="rs-grid-2">
                  {(['nearest', 'battery', 'priority', 'auction'] as AllocationStrategy[]).map((s) => (
                    <button
                      key={s}
                      type="button"
                      className={`rs-btn sm ${strategy === s ? 'active' : ''}`}
                      onClick={() => setStrategy(s)}
                      data-testid={`hive-strat-${s}`}
                    >
                      {s.toUpperCase()}
                    </button>
                  ))}
                </div>
                <div className="rs-mono" style={{ fontSize: 10, color: 'var(--rs-cyan)' }}>
                  {formulaLabel[strategy]}
                </div>
                <div style={{ display: 'flex', gap: 5 }}>
                  <button
                    type="button"
                    className={`rs-btn sm ${autoOrders ? 'primary' : ''}`}
                    style={{ flex: 1 }}
                    onClick={() => setAutoOrders((v) => !v)}
                  >
                    AUTO-ORDERS: {autoOrders ? 'ON' : 'OFF'}
                  </button>
                  <button type="button" className="rs-btn amber sm" onClick={() => setRightTab('compare')}>
                    COMPARE
                  </button>
                </div>
              </div>

              <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                <div className="rs-section-title">Queue Logistics Orders</div>
                <div className="rs-grid-3">
                  <button
                    type="button"
                    className="rs-btn primary sm"
                    onClick={() => {
                      simRef.current.addOrder(false);
                      refreshUiSnapshot();
                    }}
                  >
                    + ORDER
                  </button>
                  <button
                    type="button"
                    className="rs-btn danger sm"
                    onClick={() => {
                      simRef.current.addOrder(true);
                      refreshUiSnapshot();
                    }}
                    data-testid="hive-urgent-btn"
                  >
                    ⚡ URGENT
                  </button>
                  <button
                    type="button"
                    className="rs-btn sm"
                    onClick={() => {
                      simRef.current.addOrder(false);
                      simRef.current.addOrder(false);
                      simRef.current.addOrder(true);
                      refreshUiSnapshot();
                    }}
                  >
                    ⊕×3
                  </button>
                </div>
                <div className="rs-grid-2">
                  <button type="button" className={`rs-btn sm ${workersEnabled ? 'primary' : ''}`} onClick={() => setWorkersEnabled((v) => !v)}>
                    WORKERS: {workersEnabled ? 'ON' : 'OFF'}
                  </button>
                  <button type="button" className={`rs-btn sm ${mapfEnabled ? 'primary' : ''}`} onClick={() => setMapfEnabled((v) => !v)}>
                    MAPF: {mapfEnabled ? 'ON' : 'OFF'}
                  </button>
                  <button type="button" className={`rs-btn sm ${showPaths3D ? 'primary' : ''}`} onClick={() => setShowPaths3D((v) => !v)}>
                    3D PATHS: {showPaths3D ? 'ON' : 'OFF'}
                  </button>
                  <button type="button" className={`rs-btn sm ${wallDrawMode ? 'amber' : ''}`} onClick={() => setWallDrawMode((v) => !v)}>
                    WALL DRAW
                  </button>
                </div>
              </div>

              <div className="rs-panel">
                <div className="rs-grid-3">
                  <KpiChip label="Done" value={uiSnapshot.metrics.completedTasks} color="var(--rs-emerald)" />
                  <KpiChip label="Avg(s)" value={uiSnapshot.metrics.avgCycleTimeSec} />
                  <KpiChip label="Queue" value={queuedTasks.length} />
                  <KpiChip label="Avoids" value={uiSnapshot.metrics.humanAvoids} color="var(--rs-amber)" />
                  <KpiChip label="Resolved" value={uiSnapshot.metrics.mapfDeconflicts} color="var(--rs-cyan)" />
                  <KpiChip label="Per/Min" value={uiSnapshot.metrics.throughputPerMin} />
                </div>
              </div>

              <div className="rs-panel" style={{ flex: 1, minHeight: 90 }}>
                <div className="rs-section-title">Active Order Queue</div>
                <div style={{ display: 'flex', flexDirection: 'column', gap: 4, maxHeight: 150, overflowY: 'auto' }}>
                  {queuedTasks.map((t) => (
                    <div
                      key={t.id}
                      style={{
                        background: 'var(--rs-surface)',
                        border: '1px solid var(--rs-border)',
                        borderRadius: 5,
                        padding: '4px 6px',
                        fontSize: 10.5,
                        display: 'flex',
                        justifyContent: 'space-between',
                      }}
                    >
                      <span className="rs-mono" style={{ color: t.priority === 'urgent' ? 'var(--rs-rose)' : 'var(--rs-text)' }}>
                        {t.id} · {t.skuName}
                      </span>
                      <span className="rs-mono" style={{ color: 'var(--rs-cyan)' }}>
                        {t.assignedTo ?? 'QUEUED'}
                      </span>
                    </div>
                  ))}
                </div>
              </div>
            </>
          )}
        </aside>

        {/* CENTER 3D WAREHOUSE VIEWPORT */}
        <section className="rs-viewport">
          <HiveViewport3D
            simRef={simRef}
            selectedRobotIdx={selectedRobotIdx}
            cameraMode={cameraMode}
            showPaths3D={showPaths3D}
            wallDrawMode={wallDrawMode}
            envRevision={envRevision}
            pipCanvasRef={pipCanvasRef}
            quadCanvasRefs={quadCanvasRefs}
            quadOpen={quadOpen}
            pipOpen={pipOpen}
            onWallCellToggle={handleWallToggle}
            onFpsSample={setFps}
          />

          {/* 4-CAM GRID DRAWER */}
          {quadOpen && (
            <div
              style={{
                position: 'absolute',
                top: 10,
                left: 10,
                right: 10,
                background: 'rgba(7, 11, 20, 0.92)',
                border: '1px solid var(--rs-border-strong)',
                borderRadius: 8,
                padding: 8,
                zIndex: 15,
              }}
            >
              <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: 6 }}>
                <span className="rs-mono" style={{ fontSize: 11, fontWeight: 700, color: 'var(--rs-cyan)' }}>
                  QUAD-CAM ONBOARD STREAMING (CLICK TO LOCK CHASE CAM)
                </span>
                <button type="button" className="rs-btn sm" onClick={() => setQuadOpen(false)}>✕</button>
              </div>
              <div style={{ display: 'grid', gridTemplateColumns: 'repeat(4, minmax(0, 1fr))', gap: 6 }}>
                {uiSnapshot.agents.map((a, idx) => (
                  <div
                    key={a.id}
                    onClick={() => {
                      setSelectedRobotIdx(idx);
                      setCameraMode('chase');
                    }}
                    style={{
                      cursor: 'pointer',
                      border: `1px solid ${selectedRobotIdx === idx ? a.accentHex : 'var(--rs-border)'}`,
                      borderRadius: 6,
                      padding: 4,
                      background: '#050811',
                    }}
                  >
                    <canvas
                      ref={(el) => {
                        quadCanvasRefs.current[idx] = el;
                      }}
                      width={200}
                      height={110}
                      style={{ width: '100%', height: 90, display: 'block', borderRadius: 4 }}
                    />
                    <div className="rs-mono" style={{ fontSize: 9.5, marginTop: 3, display: 'flex', justifyContent: 'space-between' }}>
                      <span style={{ color: a.accentHex }}>{a.name}</span>
                      <span>{a.batteryPct.toFixed(0)}%</span>
                    </div>
                  </div>
                ))}
              </div>
            </div>
          )}

          {/* FLOATING SENSOR PIP MONITOR */}
          {pipOpen && (
            <div
              style={{
                position: 'absolute',
                bottom: 44,
                right: 12,
                width: 240,
                background: 'rgba(7, 11, 20, 0.92)',
                border: '1px solid var(--rs-cyan)',
                borderRadius: 8,
                padding: 6,
                zIndex: 16,
              }}
            >
              <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', fontSize: 10, marginBottom: 4 }}>
                <span className="rs-mono" style={{ color: 'var(--rs-cyan)' }}>SENSOR EYE — {uiSnapshot.agents[selectedRobotIdx]?.id}</span>
                <div style={{ display: 'flex', gap: 3 }}>
                  <button type="button" className="rs-btn sm" onClick={() => setSelectedRobotIdx((i) => (i + 3) % 4)}>◄</button>
                  <button type="button" className="rs-btn sm" onClick={() => setSelectedRobotIdx((i) => (i + 1) % 4)}>►</button>
                  <button type="button" className="rs-btn sm" onClick={() => setPipOpen(false)}>✕</button>
                </div>
              </div>
              <canvas ref={pipCanvasRef} width={228} height={130} style={{ width: '100%', height: 130, borderRadius: 4, display: 'block' }} />
            </div>
          )}

          <div
            className="rs-mono"
            style={{
              position: 'absolute',
              bottom: 10,
              left: 10,
              background: 'rgba(7, 11, 20, 0.84)',
              border: '1px solid var(--rs-border)',
              borderRadius: 6,
              padding: '4px 9px',
              fontSize: 10.5,
              color: '#cbd5e1',
            }}
          >
            [1-4] Select AMR · [C] Cam · [G] 4-Cam · [H] Humans · [Space] Urgent · [P] Pause
          </div>
        </section>

        {/* RIGHT PANEL: STATUS, ANALYTICS, STRATEGIES */}
        <aside className="rs-sidebar">
          {rightCollapsed ? (
            <button type="button" className="rs-btn sm" onClick={() => setRightCollapsed(false)} title="Expand Fleet ]">
              ◀
            </button>
          ) : (
            <>
              <div className="rs-panel" style={{ padding: 6, display: 'flex', justifyContent: 'space-between', gap: 4 }}>
                {(['status', 'analytics', 'compare'] as RightTab[]).map((t) => (
                  <button
                    key={t}
                    type="button"
                    className={`rs-btn sm ${rightTab === t ? 'active' : ''}`}
                    style={{ flex: 1 }}
                    onClick={() => setRightTab(t)}
                  >
                    {t.toUpperCase()}
                  </button>
                ))}
                <button type="button" className="rs-btn sm" onClick={() => setRightCollapsed(true)}>▶</button>
              </div>

              {rightTab === 'status' && (
                <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
                  {uiSnapshot.agents.map((a, idx) => (
                    <div
                      key={a.id}
                      onClick={() => setSelectedRobotIdx(idx)}
                      className="rs-panel"
                      style={{
                        cursor: 'pointer',
                        borderColor: selectedRobotIdx === idx ? a.accentHex : 'var(--rs-border)',
                        display: 'flex',
                        flexDirection: 'column',
                        gap: 4,
                      }}
                    >
                      <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                        <span className="rs-mono" style={{ fontWeight: 700, fontSize: 12, color: a.accentHex }}>{a.name}</span>
                        <span className="rs-badge" style={{ fontSize: 9.5 }}>{a.state}</span>
                      </div>
                      <div className="rs-mono" style={{ display: 'flex', justifyContent: 'space-between', fontSize: 10.5, color: 'var(--rs-text-muted)' }}>
                        <span>Batt: {a.batteryPct.toFixed(0)}%</span>
                        <span>Odo: {a.odometerM.toFixed(1)}m</span>
                        <span>Done: {a.tasksCompleted}</span>
                      </div>
                      <div style={{ height: 5, borderRadius: 99, background: 'rgba(148,163,184,0.18)', overflow: 'hidden' }}>
                        <div
                          style={{
                            width: `${a.batteryPct}%`,
                            height: '100%',
                            background: a.batteryPct < 30 ? 'var(--rs-rose)' : a.accentHex,
                          }}
                        />
                      </div>
                    </div>
                  ))}
                </div>
              )}

              {rightTab === 'analytics' && (
                <>
                  <div className="rs-panel">
                    <div className="rs-section-title">Battery Levels (%)</div>
                    <CompactBarChart unit="%" items={uiSnapshot.agents.map((a) => ({ label: a.id, value: a.batteryPct, color: a.accentHex, max: 100 }))} />
                  </div>
                  <div className="rs-panel">
                    <div className="rs-section-title">Task Distribution</div>
                    <CompactBarChart items={uiSnapshot.agents.map((a) => ({ label: a.id, value: a.tasksCompleted, color: a.accentHex }))} />
                  </div>
                  <div className="rs-panel">
                    <div className="rs-section-title">Robot Odometer (m)</div>
                    <CompactBarChart unit="m" items={uiSnapshot.agents.map((a) => ({ label: a.id, value: a.odometerM, color: a.accentHex }))} />
                  </div>
                </>
              )}

              {rightTab === 'compare' && (
                <div className="rs-panel" style={{ display: 'flex', flexDirection: 'column', gap: 8 }}>
                  <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                    <span className="rs-section-title" style={{ margin: 0 }}>4-Strategy Scorecard</span>
                    <button type="button" className="rs-btn primary sm" onClick={handleRunBenchmark} data-testid="hive-run-benchmark">
                      <Zap size={11} /> TEST ALL
                    </button>
                  </div>
                  <table className="rs-mono" style={{ width: '100%', borderCollapse: 'collapse', fontSize: 10 }}>
                    <thead>
                      <tr style={{ color: 'var(--rs-text-muted)', borderBottom: '1px solid var(--rs-border)', textAlign: 'left' }}>
                        <th>Strat</th>
                        <th>T/m</th>
                        <th>Idle%</th>
                        <th>Done</th>
                      </tr>
                    </thead>
                    <tbody>
                      {benchmarkRows.map((r) => (
                        <tr key={r.strategy} style={{ color: r.strategy === strategy ? 'var(--rs-cyan)' : 'var(--rs-text)' }}>
                          <td style={{ padding: '4px 0', fontWeight: 700 }}>{r.strategy.toUpperCase()}</td>
                          <td>{r.throughputPerMin}</td>
                          <td>{r.fleetIdlePct}%</td>
                          <td>{r.completed}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              )}
            </>
          )}
        </aside>
      </div>

      {/* BOTTOM LIVE TELEMETRY TICKER */}
      <footer
        style={{
          borderTop: '1px solid var(--rs-border)',
          background: 'var(--rs-bg-elev)',
          padding: '6px 12px',
          display: 'flex',
          flexDirection: 'column',
          gap: 6,
        }}
      >
        <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', fontSize: 11 }}>
          <span className="rs-mono" style={{ color: 'var(--rs-cyan)', overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>
            ● [{uiSnapshot.logs[0]?.tag ?? 'INFO'}] {uiSnapshot.logs[0]?.text ?? 'Swarm ready.'}
          </span>
          <button type="button" className="rs-btn sm" onClick={() => setTerminalExpanded((v) => !v)}>
            {terminalExpanded ? '▼ COLLAPSE LOG' : '▲ EXPAND TERMINAL'}
          </button>
        </div>
        {terminalExpanded && (
          <div className="rs-mono" style={{ maxHeight: 110, overflowY: 'auto', fontSize: 10, color: 'var(--rs-text-muted)', borderTop: '1px solid var(--rs-border)', paddingTop: 4 }}>
            {uiSnapshot.logs.map((l, i) => (
              <div key={i}>[{l.timeSec}s] [{l.tag}] {l.text}</div>
            ))}
          </div>
        )}
      </footer>

      {/* EXPANDED SCORECARD MODAL */}
      {scorecardModal && (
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
          <div className="rs-panel" style={{ maxWidth: 620, width: '100%', padding: 18, display: 'flex', flexDirection: 'column', gap: 12 }}>
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
              <span style={{ fontWeight: 800, color: 'var(--rs-amber)', fontSize: 15 }}>
                Task Allocation Strategy Benchmark Scorecard
              </span>
              <button type="button" className="rs-btn sm" onClick={() => setScorecardModal(false)}>CLOSE</button>
            </div>
            <table className="rs-mono" style={{ width: '100%', borderCollapse: 'collapse', fontSize: 12 }}>
              <thead>
                <tr style={{ color: 'var(--rs-text-muted)', borderBottom: '1px solid var(--rs-border)', textAlign: 'left' }}>
                  <th>Strategy</th>
                  <th>Throughput (/min)</th>
                  <th>Fleet Idle %</th>
                  <th>Deadlocks</th>
                  <th>Yields</th>
                  <th>Completed</th>
                </tr>
              </thead>
              <tbody>
                {benchmarkRows.map((r) => (
                  <tr key={r.strategy} style={{ borderBottom: '1px solid rgba(148,163,184,0.1)' }}>
                    <td style={{ padding: '6px 0', fontWeight: 700, color: 'var(--rs-cyan)' }}>{r.strategy.toUpperCase()}</td>
                    <td>{r.throughputPerMin}</td>
                    <td>{r.fleetIdlePct}%</td>
                    <td>{r.deadlocks}</td>
                    <td>{r.yieldCounts}</td>
                    <td>{r.completed}</td>
                  </tr>
                ))}
              </tbody>
            </table>
            <div style={{ display: 'flex', gap: 8 }}>
              <button type="button" className="rs-btn primary" onClick={handleRunBenchmark}>
                ⚡ RUN 4-STRATEGY SWEEP
              </button>
              <button type="button" className="rs-btn" onClick={() => setScorecardModal(false)}>CLOSE</button>
            </div>
          </div>
        </div>
      )}
    </div>
  );
};
