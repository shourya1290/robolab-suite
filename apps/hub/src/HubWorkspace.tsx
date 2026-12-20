import React, { useState } from 'react';
import { Bot, ChevronDown, ChevronRight, Compass, Cpu, Layers, Play, Radio, ShieldCheck, Zap } from 'lucide-react';

export type EngineId = 'slam' | 'nexus' | 'hive';

export interface HubWorkspaceProps {
  onLaunchEngine?: (engine: EngineId, query?: string) => void;
  rosConnected?: boolean;
}

const ENGINES: Array<{
  id: EngineId;
  badge: string;
  title: string;
  subtitle: string;
  accent: string;
  description: string;
  highlights: string[];
  presets: Array<{ label: string; query: string }>;
  href: string;
  icon: React.ReactNode;
}> = [
  {
    id: 'slam',
    badge: 'ENGINE 01 · PERCEPTION & NAV',
    title: 'Atlas SLAM',
    subtitle: '2D/3D LiDAR Mapping, EKF & MCL',
    accent: 'var(--rs-cyan)',
    description:
      'Bayesian log-odds occupancy mapping, 3-state EKF with live 2-sigma covariance ellipse, Particle Filter (MCL), A* / Dijkstra / Bug2 navigation, and autonomous frontier exploration.',
    highlights: ['360° / 8-Ch 3D LiDAR', 'EKF + MCL Sensor Fusion', 'Diff / Ackermann / Holonomic'],
    presets: [
      { label: 'Office Auto-Explore', query: 'map=office&explore=1' },
      { label: 'Maze Navigation', query: 'map=maze' },
      { label: 'Warehouse Drift Lab', query: 'map=warehouse&drift=25' },
    ],
    href: '../slam/index.html',
    icon: <Compass size={22} />,
  },
  {
    id: 'nexus',
    badge: 'ENGINE 02 · MANIPULATION',
    title: 'Nexus 6-DOF',
    subtitle: 'DH Kinematics, DLS IK & Dynamics',
    accent: 'var(--rs-violet)',
    description:
      'Configurable 2–6 DOF manipulator workbench with DLS Null-Space & Damped CCD IK, Yoshikawa manipulability telemetry, Quintic/LSPB & RRT* planning, Newton-Euler torques, and DSL IDE.',
    highlights: ['6 Industrial Presets + DH Edit', 'RRT* Obstacle Avoidance', 'G-Code / URScript / ROS 2'],
    presets: [
      { label: '6-DOF Workspace', query: 'dof=6' },
      { label: 'Heavy Box Pick', query: 'task=box' },
      { label: 'UR5 RRT* Demo', query: 'preset=ur5' },
    ],
    href: '../nexus/index.html',
    icon: <Cpu size={22} />,
  },
  {
    id: 'hive',
    badge: 'ENGINE 03 · SWARM LOGISTICS',
    title: 'FleetHive 3D',
    subtitle: 'Multi-AMR 4D Space-Time A* Fleet',
    accent: 'var(--rs-amber)',
    description:
      '4-AMR warehouse automation floor with conflict-free 4D (x, y, t) reservation tables, ISO human worker safety zones, Chase / Sensor Eye / Quad-Cam views, and live 4-strategy sweep benchmarks.',
    highlights: ['4D Space-Time A* MAPF', 'Nearest / Battery / Priority / Auction', 'Live 4-Cam + Sensor PiP'],
    presets: [
      { label: 'Warehouse Logistics', query: 'scenario=warehouse' },
      { label: 'Conveyor Assembly', query: 'scenario=assembly' },
      { label: 'Collaborative Mapping', query: 'scenario=mapping' },
    ],
    href: '../hive/index.html',
    icon: <Layers size={22} />,
  },
];

const FAQ_ITEMS = [
  {
    q: 'Does Hermes RoboSim require any account or cloud login?',
    a: 'No. Every simulator engine and preset launches directly in one click. Custom DH arm configurations are persisted locally in browser storage with zero cloud dependencies.',
  },
  {
    q: 'How are physics and timing kept deterministic across displays?',
    a: 'All three simulation engines step on a decoupled 60 Hz fixed-timestep accumulator backed by a Mulberry32 seeded PRNG so trajectories, sensor scans, and benchmarks are reproducible.',
  },
  {
    q: 'How does Hermes WebSocket / ROS 2 integration work?',
    a: 'When hosted inside Hermes OS, each engine publishes namespaced telemetry (/slam/odom, /slam/scan, /nexus/joint_states, /hive/fleet_state) over /ws/robosim and accepts cmd_vel / IK / fleet dispatch commands.',
  },
];

export const HubWorkspace: React.FC<HubWorkspaceProps> = ({ onLaunchEngine, rosConnected = false }) => {
  const [openFaq, setOpenFaq] = useState<number | null>(0);

  const launch = (e: React.MouseEvent, id: EngineId, href: string, query?: string) => {
    if (onLaunchEngine) {
      e.preventDefault();
      onLaunchEngine(id, query);
      return;
    }
    if (query) {
      e.preventDefault();
      window.location.href = `${href}?${query}`;
    }
  };

  return (
    <div className="rs-root" data-robosim-theme="dark" style={{ overflowY: 'auto' }}>
      <header className="rs-topbar">
        <div className="rs-topbar-group">
          <span
            style={{
              width: 30,
              height: 30,
              borderRadius: 8,
              background: 'linear-gradient(135deg, rgba(34,211,238,0.22), rgba(168,85,247,0.28))',
              border: '1px solid var(--rs-border-strong)',
              display: 'inline-flex',
              alignItems: 'center',
              justifyContent: 'center',
              color: 'var(--rs-cyan)',
            }}
          >
            <Bot size={17} />
          </span>
          <div>
            <div style={{ fontWeight: 800, fontSize: 15, letterSpacing: '0.07em' }}>
              HERMES <span style={{ color: 'var(--rs-cyan)' }}>ROBOSIM</span>
            </div>
            <div style={{ fontSize: 10, color: 'var(--rs-text-muted)' }}>
              UNIFIED AUTONOMOUS ROBOTICS WORKBENCH · INSTANT ACCESS
            </div>
          </div>
        </div>

        <div className="rs-topbar-group">
          <span className="rs-badge" style={{ color: 'var(--rs-emerald)', borderColor: 'rgba(16,185,129,0.4)' }}>
            <ShieldCheck size={12} /> NO LOGIN REQUIRED
          </span>
          <span className="rs-badge" style={{ color: rosConnected ? 'var(--rs-cyan)' : 'var(--rs-text-muted)' }}>
            <Radio size={12} /> {rosConnected ? 'ROS 2 BRIDGE ACTIVE' : 'CLIENT-SIDE READY'}
          </span>
        </div>
      </header>

      <main style={{ maxWidth: 1220, width: '100%', margin: '0 auto', padding: '24px 16px 40px', display: 'flex', flexDirection: 'column', gap: 24 }}>
        <section
          className="rs-panel"
          style={{
            padding: '22px 20px',
            background:
              'radial-gradient(circle at 88% 18%, rgba(34, 211, 238, 0.14), transparent 45%), radial-gradient(circle at 14% 85%, rgba(168, 85, 247, 0.12), transparent 45%), var(--rs-surface)',
          }}
        >
          <div style={{ fontSize: 11, fontWeight: 700, letterSpacing: '0.12em', color: 'var(--rs-cyan)', marginBottom: 6 }}>
            THREE REAL-TIME SIMULATION ENGINES
          </div>
          <h1 style={{ margin: '0 0 8px', fontSize: 'clamp(22px, 3vw, 32px)', fontWeight: 800, letterSpacing: '-0.02em' }}>
            Select a Robotics Engine to Launch
          </h1>
          <p style={{ margin: 0, maxWidth: 760, fontSize: 13.5, lineHeight: 1.55, color: 'var(--rs-text-muted)' }}>
            Built cleanly in modular TypeScript, WebGL, and Canvas 2D with zero runtime CDN requirements. Explore autonomous LiDAR SLAM, 6-DOF inverse kinematics & dynamics, and conflict-free 4D warehouse swarm logistics.
          </p>
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: 10, marginTop: 14 }}>
            <span className="rs-badge">Fixed 60 Hz Physics</span>
            <span className="rs-badge">EKF 2-Sigma + MCL</span>
            <span className="rs-badge">DLS Null-Space + RRT*</span>
            <span className="rs-badge">4D Space-Time A* MAPF</span>
          </div>
        </section>

        <section
          style={{
            display: 'grid',
            gridTemplateColumns: 'repeat(auto-fit, minmax(290px, 1fr))',
            gap: 16,
          }}
        >
          {ENGINES.map((eng) => (
            <article
              key={eng.id}
              data-testid={`hub-card-${eng.id}`}
              className="rs-panel"
              style={{
                display: 'flex',
                flexDirection: 'column',
                justifyContent: 'space-between',
                gap: 14,
                padding: 18,
                borderColor: 'var(--rs-border)',
              }}
            >
              <div style={{ display: 'flex', flexDirection: 'column', gap: 10 }}>
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                  <span style={{ fontSize: 10, fontWeight: 700, letterSpacing: '0.09em', color: eng.accent }}>
                    {eng.badge}
                  </span>
                  <span style={{ color: eng.accent }}>{eng.icon}</span>
                </div>

                <div>
                  <h2 style={{ margin: 0, fontSize: 20, fontWeight: 800 }}>{eng.title}</h2>
                  <div style={{ fontSize: 12, color: eng.accent, fontWeight: 600, marginTop: 2 }}>{eng.subtitle}</div>
                </div>

                <p style={{ margin: 0, fontSize: 12.5, lineHeight: 1.55, color: 'var(--rs-text-muted)' }}>
                  {eng.description}
                </p>

                <div style={{ display: 'flex', flexWrap: 'wrap', gap: 6 }}>
                  {eng.highlights.map((h) => (
                    <span key={h} className="rs-badge" style={{ fontSize: 10 }}>
                      {h}
                    </span>
                  ))}
                </div>
              </div>

              <div style={{ display: 'flex', flexDirection: 'column', gap: 8, borderTop: '1px solid var(--rs-border)', paddingTop: 12 }}>
                <a
                  href={eng.href}
                  onClick={(e) => launch(e, eng.id, eng.href)}
                  data-testid={`launch-${eng.id}`}
                  className="rs-btn"
                  style={{
                    textDecoration: 'none',
                    borderColor: eng.accent,
                    color: eng.accent,
                    background: 'rgba(15, 23, 42, 0.7)',
                    padding: '9px 12px',
                    fontSize: 13,
                  }}
                >
                  <Play size={14} /> Launch {eng.title}
                </a>
                <div style={{ display: 'flex', flexWrap: 'wrap', gap: 5 }}>
                  {eng.presets.map((p) => (
                    <a
                      key={p.label}
                      href={`${eng.href}?${p.query}`}
                      onClick={(e) => launch(e, eng.id, eng.href, p.query)}
                      className="rs-btn sm"
                      style={{ textDecoration: 'none', fontSize: 10.5 }}
                    >
                      <Zap size={10} /> {p.label}
                    </a>
                  ))}
                </div>
              </div>
            </article>
          ))}
        </section>

        <section className="rs-panel" style={{ padding: 16 }}>
          <div className="rs-section-title">Architecture & FAQ</div>
          <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
            {FAQ_ITEMS.map((item, idx) => {
              const isOpen = openFaq === idx;
              return (
                <div
                  key={item.q}
                  style={{
                    border: '1px solid var(--rs-border)',
                    borderRadius: 6,
                    background: 'var(--rs-surface)',
                    overflow: 'hidden',
                  }}
                >
                  <button
                    type="button"
                    onClick={() => setOpenFaq(isOpen ? null : idx)}
                    style={{
                      width: '100%',
                      background: 'transparent',
                      border: 'none',
                      color: 'var(--rs-text)',
                      padding: '10px 12px',
                      display: 'flex',
                      alignItems: 'center',
                      justifyContent: 'space-between',
                      cursor: 'pointer',
                      fontSize: 12.5,
                      fontWeight: 600,
                      textAlign: 'left',
                    }}
                  >
                    <span>{item.q}</span>
                    {isOpen ? <ChevronDown size={14} /> : <ChevronRight size={14} />}
                  </button>
                  {isOpen && (
                    <div style={{ padding: '0 12px 10px', fontSize: 12, lineHeight: 1.5, color: 'var(--rs-text-muted)' }}>
                      {item.a}
                    </div>
                  )}
                </div>
              );
            })}
          </div>
        </section>
      </main>
    </div>
  );
};
