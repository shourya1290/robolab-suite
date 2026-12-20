/**
 * Optional versioned WebSocket ROS 2 topic bridge client (compatible with Hermes WS `/ws/robosim`).
 * Runs silently in standalone mode when no backend socket is attached.
 */
export interface RosEnvelope {
  protocol: string;
  op: 'publish' | 'subscribe' | 'telemetry' | 'command';
  topic: string;
  engine: 'slam' | 'nexus' | 'hive';
  payload: unknown;
  ts: number;
}

export class RoboSimBridgeClient {
  private ws: WebSocket | null = null;
  private readonly listeners = new Set<(env: RosEnvelope) => void>();
  private readonly statusListeners = new Set<(connected: boolean) => void>();
  connected = false;
  readonly protocolVersion = '1.0';

  connect(wsUrl?: string): void {
    if (typeof window === 'undefined') return;
    const url =
      wsUrl ??
      (window.location.protocol === 'https:' ? 'wss://' : 'ws://') +
        window.location.host +
        '/ws/robosim';

    // Avoid connecting blindly on static Vite dev server unless explicitly requested or hosted on Hermes backend
    const isHermes =
      Boolean(wsUrl) ||
      window.location.port === '8765' ||
      window.location.port === '8766' ||
      window.location.port === '8797' ||
      window.location.pathname.startsWith('/robosim');
    if (!isHermes) return;

    try {
      this.ws = new WebSocket(url);
      this.ws.onopen = () => {
        this.connected = true;
        this.statusListeners.forEach((cb) => cb(true));
      };
      this.ws.onclose = () => {
        this.connected = false;
        this.statusListeners.forEach((cb) => cb(false));
      };
      this.ws.onerror = () => {
        this.connected = false;
      };
      this.ws.onmessage = (ev) => {
        try {
          const msg = JSON.parse(String(ev.data)) as RosEnvelope;
          this.listeners.forEach((cb) => cb(msg));
        } catch {
          // ignore malformed telemetry
        }
      };
    } catch {
      this.connected = false;
    }
  }

  publish(engine: RosEnvelope['engine'], topic: string, payload: unknown): void {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    const envelope: RosEnvelope = {
      protocol: `pg.${this.protocolVersion}`,
      op: 'publish',
      engine,
      topic,
      payload,
      ts: Date.now(),
    };
    this.ws.send(JSON.stringify(envelope));
  }

  onMessage(cb: (env: RosEnvelope) => void): () => void {
    this.listeners.add(cb);
    return () => this.listeners.delete(cb);
  }

  onStatusChange(cb: (connected: boolean) => void): () => void {
    this.statusListeners.add(cb);
    return () => this.statusListeners.delete(cb);
  }

  disconnect(): void {
    this.ws?.close();
    this.ws = null;
    this.connected = false;
  }
}
