import { SeededRng, clamp } from '@robosim/core-math';
import {
  GridCell,
  HiveEnvironment,
  HiveScenarioId,
  createHiveEnvironment,
  gridToWorld3D,
  revealMappingCells,
  stepHumanWorkers,
  world3DToGrid,
} from './map';
import { SpaceTimeNode, SpaceTimeReservations, planSpaceTimeAStar } from './spacetimeAStar';

export type AllocationStrategy = 'nearest' | 'battery' | 'priority' | 'auction';
export type AmrStateKind = 'IDLE' | 'NAVIGATING' | 'PICKING' | 'CARRYING' | 'DEPOSITING' | 'CHARGING' | 'YIELDING';

export interface HiveTask {
  id: string;
  skuName: string;
  priority: 'normal' | 'urgent';
  pickCell: GridCell;
  dropCell: GridCell;
  aisleLabel: string;
  colorHex: string;
  createdAtSec: number;
  assignedTo: string | null;
  status: 'queued' | 'active' | 'completed';
}

export interface AmrAgent {
  id: string;
  name: string;
  accentHex: string;
  gx: number;
  gy: number;
  x: number;
  z: number;
  headingRad: number;
  speedMps: number;
  batteryPct: number;
  state: AmrStateKind;
  liftHeight: number; // 0..1 scissor elevation
  carryingTask: HiveTask | null;
  activeTask: HiveTask | null;
  path: SpaceTimeNode[];
  pathIdx: number;
  phaseTimerSec: number;
  odometerM: number;
  tasksCompleted: number;
  idleTimeSec: number;
  yieldCount: number;
  lidarScanAngles: number[];
}

export interface HiveLogEntry {
  timeSec: number;
  tag: 'INFO' | 'MAPF' | 'SAFETY' | 'DISPATCH' | 'BATTERY';
  text: string;
}

export interface HiveMetrics {
  completedTasks: number;
  avgCycleTimeSec: number;
  humanAvoids: number;
  mapfDeconflicts: number;
  deadlocks: number;
  throughputPerMin: number;
}

export interface StrategyScoreRow {
  strategy: AllocationStrategy;
  throughputPerMin: number;
  fleetIdlePct: number;
  deadlocks: number;
  yieldCounts: number;
  completed: number;
}

export class HiveFleetSimulation {
  env: HiveEnvironment;
  agents: AmrAgent[] = [];
  tasks: HiveTask[] = [];
  reservations = new SpaceTimeReservations();
  strategy: AllocationStrategy = 'nearest';
  autoOrders = true;
  workersEnabled = true;
  mapfEnabled = true;
  elapsedSec = 0;
  tickStep = 0;

  private rng = new SeededRng(404);
  private nextOrderNum = 1;
  private orderTimerSec = 0;
  private completedDurationSumSec = 0;
  private logs: HiveLogEntry[] = [];
  metrics: HiveMetrics = {
    completedTasks: 0,
    avgCycleTimeSec: 0,
    humanAvoids: 0,
    mapfDeconflicts: 0,
    deadlocks: 0,
    throughputPerMin: 0,
  };

  constructor(scenario: HiveScenarioId = 'warehouse', seed = 2026) {
    this.env = createHiveEnvironment(scenario, seed);
    this.reset(scenario, seed);
  }

  reset(scenario: HiveScenarioId = this.env.scenario, seed = 2026): void {
    this.rng = new SeededRng(seed);
    this.env = createHiveEnvironment(scenario, seed);
    this.reservations.clear();
    this.elapsedSec = 0;
    this.tickStep = 0;
    this.orderTimerSec = 0;
    this.nextOrderNum = 1;
    this.completedDurationSumSec = 0;
    this.tasks = [];
    this.logs = [];
    this.metrics = {
      completedTasks: 0,
      avgCycleTimeSec: 0,
      humanAvoids: 0,
      mapfDeconflicts: 0,
      deadlocks: 0,
      throughputPerMin: 0,
    };

    const starts: Array<{ id: string; name: string; color: string; gx: number; gy: number; batt: number }> = [
      { id: 'HR-01', name: 'HR-01 ATLAS', color: '#00e5ff', gx: 10, gy: 28, batt: 96 },
      { id: 'HR-02', name: 'HR-02 TITAN', color: '#a855f7', gx: 15, gy: 28, batt: 91 },
      { id: 'HR-03', name: 'HR-03 FORGE', color: '#f59e0b', gx: 21, gy: 28, batt: 88 },
      { id: 'HR-04', name: 'HR-04 ECHO', color: '#10b981', gx: 26, gy: 28, batt: 84 },
    ];

    this.agents = starts.map((s) => {
      const w = gridToWorld3D(s.gx, s.gy);
      if (this.env.scenario === 'mapping') revealMappingCells(this.env, s.gx, s.gy, 4);
      return {
        id: s.id,
        name: s.name,
        accentHex: s.color,
        gx: s.gx,
        gy: s.gy,
        x: w.x,
        z: w.z,
        headingRad: -Math.PI / 2,
        speedMps: 0,
        batteryPct: s.batt,
        state: 'IDLE',
        liftHeight: 0,
        carryingTask: null,
        activeTask: null,
        path: [],
        pathIdx: 0,
        phaseTimerSec: 0,
        odometerM: 0,
        tasksCompleted: 0,
        idleTimeSec: 0,
        yieldCount: 0,
        lidarScanAngles: [0, 1, 2, 3, 4, 5],
      };
    });

    this.addOrder(false);
    this.addOrder(false);
    this.addLog('INFO', `Fleet online (${this.env.scenario.toUpperCase()}) — 4 AMRs ready.`);
  }

  getLogs(): readonly HiveLogEntry[] {
    return this.logs;
  }

  private addLog(tag: HiveLogEntry['tag'], text: string): void {
    this.logs.unshift({ timeSec: Number(this.elapsedSec.toFixed(1)), tag, text });
    if (this.logs.length > 60) this.logs.pop();
  }

  addOrder(urgent = false): HiveTask {
    const shelf = this.env.shelves[this.rng.int(0, this.env.shelves.length - 1)];
    const bay = this.env.dropBays[this.rng.int(0, this.env.dropBays.length - 1)];
    const task: HiveTask = {
      id: `ORD-${String(this.nextOrderNum++).padStart(3, '0')}`,
      skuName: `${shelf.id} -> ${bay.id}`,
      priority: urgent ? 'urgent' : 'normal',
      pickCell: { gx: shelf.gx, gy: shelf.gy },
      dropCell: { gx: bay.gx, gy: bay.gy },
      aisleLabel: shelf.aisle,
      colorHex: urgent ? '#ff3366' : shelf.colorHex,
      createdAtSec: this.elapsedSec,
      assignedTo: null,
      status: 'queued',
    };
    this.tasks.push(task);
    if (urgent) {
      this.addLog('DISPATCH', `Urgent order ${task.id} (${task.skuName}) prioritized.`);
    }
    return task;
  }

  /** Computes allocation bid cost lower-is-better per specification formula. */
  scoreCandidate(agent: AmrAgent, task: HiveTask, strategy: AllocationStrategy): number {
    const dist = Math.abs(agent.gx - task.pickCell.gx) + Math.abs(agent.gy - task.pickCell.gy);
    const lowSocTerm = Math.pow((100 - agent.batteryPct) / 100, 2);
    const urgencyBonus = task.priority === 'urgent' ? -14 : 0;

    if (strategy === 'nearest') {
      return dist;
    }
    if (strategy === 'battery') {
      const penalty = agent.batteryPct < 30 ? 25 : 0;
      return dist * (1 + 3.0 * lowSocTerm) + penalty;
    }
    if (strategy === 'priority') {
      return dist + urgencyBonus;
    }
    // AUCTION (Contract Net Protocol weighted bid)
    return dist * (1 + 1.6 * lowSocTerm) + agent.tasksCompleted * 1.4 + urgencyBonus * 1.25;
  }

  private dispatchTasks(): void {
    const queued = this.tasks
      .filter((t) => t.status === 'queued')
      .sort((a, b) => (a.priority === b.priority ? a.createdAtSec - b.createdAtSec : a.priority === 'urgent' ? -1 : 1));

    for (const task of queued) {
      const idleRobots = this.agents.filter((a) => a.state === 'IDLE' && a.batteryPct > 18);
      if (idleRobots.length === 0) break;

      let bestRobot = idleRobots[0];
      let bestCost = Infinity;
      for (const r of idleRobots) {
        const c = this.scoreCandidate(r, task, this.strategy);
        if (c < bestCost) {
          bestCost = c;
          bestRobot = r;
        }
      }

      if (this.planPathForAgent(bestRobot, task.pickCell)) {
        task.assignedTo = bestRobot.id;
        task.status = 'active';
        bestRobot.activeTask = task;
        bestRobot.state = 'NAVIGATING';
        this.addLog('DISPATCH', `${bestRobot.id} claimed ${task.id} [${this.strategy.toUpperCase()}]`);
      }
    }
  }

  private planPathForAgent(agent: AmrAgent, goal: GridCell, blockedDynamicCells?: Set<string>): boolean {
    const resTable = this.mapfEnabled ? this.reservations : null;
    const planned = planSpaceTimeAStar(
      this.env,
      agent.id,
      { gx: agent.gx, gy: agent.gy },
      goal,
      this.tickStep,
      resTable,
      { blockedDynamicCells },
    );
    if (planned.deconflicted) {
      this.metrics.mapfDeconflicts++;
      this.addLog('MAPF', `${agent.id} space-time corridor deconflicted.`);
    }
    if (planned.path.length === 0) return false;
    agent.path = planned.path;
    agent.pathIdx = 1;
    return true;
  }

  /** Advances the entire multi-AMR fleet by dt seconds. */
  step(dt: number): void {
    this.elapsedSec += dt;
    this.tickStep = Math.floor(this.elapsedSec * 4); // 4 space-time steps per second

    stepHumanWorkers(this.env, dt, this.workersEnabled);

    if (this.autoOrders) {
      this.orderTimerSec += dt;
      const queuedCount = this.tasks.filter((t) => t.status === 'queued').length;
      if (this.orderTimerSec >= 3.2 && queuedCount < 5) {
        this.orderTimerSec = 0;
        this.addOrder(this.rng.next() < 0.2);
      }
    }

    // Route low-battery idle agents to charger
    for (const a of this.agents) {
      if (a.state === 'IDLE' && a.batteryPct < 28) {
        const pad = this.env.chargers[this.rng.int(0, this.env.chargers.length - 1)];
        if (this.planPathForAgent(a, { gx: pad.gx, gy: pad.gy })) {
          a.state = 'CHARGING';
          this.addLog('BATTERY', `${a.id} low battery (${a.batteryPct.toFixed(0)}%) -> Charger ${pad.id}`);
        }
      }
    }

    this.dispatchTasks();

    // Update agents sorted by priority (Carrying > Urgent > ID)
    const ordered = [...this.agents].sort((a, b) => {
      const ca = a.carryingTask ? 2 : a.activeTask?.priority === 'urgent' ? 1 : 0;
      const cb = b.carryingTask ? 2 : b.activeTask?.priority === 'urgent' ? 1 : 0;
      if (ca !== cb) return cb - ca;
      return a.id.localeCompare(b.id);
    });

    for (const agent of ordered) {
      this.stepAgent(agent, dt);
    }

    const minutes = Math.max(1 / 60, this.elapsedSec / 60);
    this.metrics.throughputPerMin = Number((this.metrics.completedTasks / minutes).toFixed(1));
  }

  private stepAgent(agent: AmrAgent, dt: number): void {
    if (agent.state === 'IDLE') {
      agent.speedMps = 0;
      agent.idleTimeSec += dt;
      agent.batteryPct = Math.max(5, agent.batteryPct - dt * 0.05);
      return;
    }

    // ISO 3691-4 safety check against walking humans
    let safetyScale = 1.0;
    if (this.workersEnabled) {
      for (const w of this.env.workers) {
        const dist = Math.hypot(w.x - agent.x, w.z - agent.z);
        if (dist < 1.8) {
          safetyScale = 0;
          if (agent.state !== 'YIELDING') {
            agent.yieldCount++;
            this.metrics.humanAvoids++;
            this.addLog('SAFETY', `${agent.id} E-STOP for worker ${w.id} (${dist.toFixed(1)}m).`);
          }
          agent.state = 'YIELDING';
          agent.speedMps = 0;
          return;
        }
        if (dist < 3.5) {
          safetyScale = Math.min(safetyScale, 0.45);
        }
      }
    }

    if (agent.state === 'YIELDING') {
      agent.state = agent.carryingTask ? 'CARRYING' : 'NAVIGATING';
      // Dynamic Space-Time detour around nearby worker cells
      if (agent.activeTask) {
        const dynBlocked = new Set<string>();
        for (const w of this.env.workers) {
          const wc = world3DToGrid(w.x, w.z);
          dynBlocked.add(`${wc.gx},${wc.gy}`);
        }
        const targetCell = agent.carryingTask ? agent.activeTask.dropCell : agent.activeTask.pickCell;
        this.planPathForAgent(agent, targetCell, dynBlocked);
      }
    }

    if (agent.state === 'PICKING') {
      agent.speedMps = 0;
      agent.phaseTimerSec += dt;
      agent.liftHeight = clamp(agent.phaseTimerSec / 0.85, 0, 1);
      if (agent.phaseTimerSec >= 0.85 && agent.activeTask) {
        agent.carryingTask = agent.activeTask;
        agent.state = 'CARRYING';
        agent.phaseTimerSec = 0;
        if (!this.planPathForAgent(agent, agent.activeTask.dropCell)) {
          this.metrics.deadlocks++;
          agent.state = 'IDLE';
        }
      }
      return;
    }

    if (agent.state === 'DEPOSITING') {
      agent.speedMps = 0;
      agent.phaseTimerSec += dt;
      agent.liftHeight = clamp(1 - agent.phaseTimerSec / 0.7, 0, 1);
      if (agent.phaseTimerSec >= 0.7 && agent.activeTask) {
        const doneTask = agent.activeTask;
        doneTask.status = 'completed';
        agent.tasksCompleted++;
        this.metrics.completedTasks++;
        this.completedDurationSumSec += Math.max(0.5, this.elapsedSec - doneTask.createdAtSec);
        this.metrics.avgCycleTimeSec = Number(
          (this.completedDurationSumSec / this.metrics.completedTasks).toFixed(1),
        );
        agent.carryingTask = null;
        agent.activeTask = null;
        agent.state = 'IDLE';
        agent.phaseTimerSec = 0;
        agent.liftHeight = 0;
        this.reservations.releaseRobot(agent.id);
      }
      return;
    }

    if (agent.state === 'CHARGING' && agent.pathIdx >= agent.path.length) {
      agent.speedMps = 0;
      agent.batteryPct = clamp(agent.batteryPct + dt * 14, 0, 100);
      if (agent.batteryPct >= 96) {
        agent.state = 'IDLE';
        this.addLog('BATTERY', `${agent.id} charged to 96% — returning to duty.`);
      }
      return;
    }

    // Path following toward next Space-Time node
    if (agent.pathIdx < agent.path.length) {
      const nextNode = agent.path[agent.pathIdx];
      const targetWorld = gridToWorld3D(nextNode.gx, nextNode.gy);
      const dx = targetWorld.x - agent.x;
      const dz = targetWorld.z - agent.z;
      const dist = Math.hypot(dx, dz);

      const nominalSpeed = 3.6 * safetyScale;
      if (dist < 0.08) {
        agent.x = targetWorld.x;
        agent.z = targetWorld.z;
        agent.gx = nextNode.gx;
        agent.gy = nextNode.gy;
        agent.pathIdx++;
        if (this.env.scenario === 'mapping') {
          revealMappingCells(this.env, agent.gx, agent.gy, 4);
        }
      } else {
        agent.headingRad = Math.atan2(dz, dx);
        const stepM = Math.min(dist, nominalSpeed * dt);
        agent.x += (dx / dist) * stepM;
        agent.z += (dz / dist) * stepM;
        agent.odometerM += stepM;
        agent.speedMps = nominalSpeed;
        agent.batteryPct = Math.max(2, agent.batteryPct - stepM * 0.18);
        const g = world3DToGrid(agent.x, agent.z);
        agent.gx = g.gx;
        agent.gy = g.gy;
      }
      return;
    }

    // Reached destination node
    if (agent.state === 'NAVIGATING' && agent.activeTask) {
      agent.state = 'PICKING';
      agent.phaseTimerSec = 0;
    } else if (agent.state === 'CARRYING' && agent.activeTask) {
      agent.state = 'DEPOSITING';
      agent.phaseTimerSec = 0;
    }
  }
}

/** Runs an accelerated headless multi-strategy benchmark sweep across all 4 strategies. */
export function runStrategySweepBenchmark(simSeconds = 45): StrategyScoreRow[] {
  const strategies: AllocationStrategy[] = ['nearest', 'battery', 'priority', 'auction'];
  return strategies.map((strat, idx) => {
    const sim = new HiveFleetSimulation('warehouse', 3000 + idx);
    sim.strategy = strat;
    sim.autoOrders = true;
    const dt = 0.05;
    const steps = Math.round(simSeconds / dt);
    for (let s = 0; s < steps; s++) {
      sim.step(dt);
    }
    const totalIdle = sim.agents.reduce((acc, a) => acc + a.idleTimeSec, 0);
    const totalAgentTime = sim.agents.length * simSeconds;
    const totalYields = sim.agents.reduce((acc, a) => acc + a.yieldCount, 0);
    return {
      strategy: strat,
      throughputPerMin: sim.metrics.throughputPerMin,
      fleetIdlePct: Number(((totalIdle / totalAgentTime) * 100).toFixed(1)),
      deadlocks: sim.metrics.deadlocks,
      yieldCounts: totalYields,
      completed: sim.metrics.completedTasks,
    };
  });
}
