import type {
  ConnectionState,
  GaitParamsMsg,
  JointStateMsg,
  PoseStampedMsg,
  RobotLink,
  TransportKind,
  TwistMsg,
} from './types.js';

export const HERMES_WS_PROTOCOL = 'hermes-ws-v1';

export interface SocketOptions {
  readonly url: string;
  readonly token?: string;
  readonly heartbeatIntervalMs?: number;
  readonly initialBackoffMs?: number;
  readonly maxBackoffMs?: number;
  readonly createSocket?: (url: string) => WebSocketLike;
}

export interface WebSocketLike {
  readonly readyState: number;
  send(data: string): void;
  close(): void;
  onopen: (() => void) | null;
  onclose: (() => void) | null;
  onerror: (() => void) | null;
  onmessage: ((event: { data: string }) => void) | null;
}

const WS_OPEN = 1;

export function computeBackoffMs(attempt: number, initialMs = 500, maxMs = 15000): number {
  const exp = Math.min(attempt, 10);
  return Math.min(maxMs, initialMs * Math.pow(2, exp));
}

/** In-browser simulation link: no network socket, zero latency. */
export class LocalSimLink implements RobotLink {
  readonly kind: TransportKind = 'local';
  readonly state: ConnectionState = 'local';
  private readonly jointListeners = new Set<(msg: JointStateMsg) => void>();

  connect(): void {}
  disconnect(): void {}

  onStateChange(listener: (state: ConnectionState) => void): () => void {
    listener(this.state);
    return () => {};
  }

  onJointStates(listener: (msg: JointStateMsg) => void): () => void {
    this.jointListeners.add(listener);
    return () => this.jointListeners.delete(listener);
  }

  emitJointStates(msg: JointStateMsg): void {
    for (const listener of this.jointListeners) listener(msg);
  }

  publishCmdVel(_msg: TwistMsg): void {}
  publishGaitParams(_params: GaitParamsMsg): void {}
  publishArmTarget(_pose: PoseStampedMsg): void {}
}

abstract class BaseSocketLink implements RobotLink {
  abstract readonly kind: TransportKind;
  private _state: ConnectionState = 'connecting';
  private socket: WebSocketLike | null = null;
  private attempt = 0;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private closedByUser = false;

  private readonly stateListeners = new Set<(state: ConnectionState) => void>();
  protected readonly jointListeners = new Set<(msg: JointStateMsg) => void>();

  constructor(protected readonly options: SocketOptions) {}

  get state(): ConnectionState {
    return this._state;
  }

  protected setState(next: ConnectionState): void {
    this._state = next;
    for (const listener of this.stateListeners) listener(next);
  }

  connect(): void {
    this.closedByUser = false;
    this.openSocket();
  }

  disconnect(): void {
    this.closedByUser = true;
    if (this.reconnectTimer !== null) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    this.socket?.close();
    this.socket = null;
    this.setState('local');
  }

  onStateChange(listener: (state: ConnectionState) => void): () => void {
    this.stateListeners.add(listener);
    listener(this._state);
    return () => this.stateListeners.delete(listener);
  }

  onJointStates(listener: (msg: JointStateMsg) => void): () => void {
    this.jointListeners.add(listener);
    return () => this.jointListeners.delete(listener);
  }

  protected sendJson(payload: unknown): void {
    if (this.socket && this.socket.readyState === WS_OPEN) {
      this.socket.send(JSON.stringify(payload));
    }
  }

  protected abstract onOpen(): void;
  protected abstract onMessage(raw: string): void;
  abstract publishCmdVel(msg: TwistMsg): void;
  abstract publishGaitParams(params: GaitParamsMsg): void;
  abstract publishArmTarget(pose: PoseStampedMsg): void;

  private openSocket(): void {
    this.setState(this.attempt === 0 ? 'connecting' : 'reconnecting');
    const factory = this.options.createSocket ?? ((url: string) => new WebSocket(url) as unknown as WebSocketLike);
    const ws = factory(this.options.url);
    this.socket = ws;

    ws.onopen = () => {
      this.attempt = 0;
      this.setState('live');
      this.onOpen();
    };

    ws.onmessage = (event) => {
      this.onMessage(event.data);
    };

    ws.onerror = () => {
      ws.close();
    };

    ws.onclose = () => {
      this.socket = null;
      if (this.closedByUser) return;
      const delay = computeBackoffMs(
        this.attempt,
        this.options.initialBackoffMs,
        this.options.maxBackoffMs,
      );
      this.attempt += 1;
      this.setState('reconnecting');
      this.reconnectTimer = setTimeout(() => {
        this.reconnectTimer = null;
        if (!this.closedByUser) this.openSocket();
      }, delay);
    };
  }
}

/** Connects to rosbridge_suite WebSocket (default port 9090). */
export class RosbridgeLink extends BaseSocketLink {
  readonly kind: TransportKind = 'rosbridge';

  protected onOpen(): void {
    this.sendJson({
      op: 'subscribe',
      topic: '/joint_states',
      type: 'sensor_msgs/JointState',
    });
  }

  protected onMessage(raw: string): void {
    const parsed = JSON.parse(raw) as {
      op?: string;
      topic?: string;
      msg?: { name?: string[]; position?: number[]; velocity?: number[]; effort?: number[] };
    };
    if (parsed.op === 'publish' && parsed.topic === '/joint_states' && parsed.msg) {
      const msg: JointStateMsg = {
        name: parsed.msg.name ?? [],
        position: parsed.msg.position ?? [],
        velocity: parsed.msg.velocity ?? [],
        effort: parsed.msg.effort ?? [],
      };
      for (const listener of this.jointListeners) listener(msg);
    }
  }

  publishCmdVel(msg: TwistMsg): void {
    this.sendJson({
      op: 'publish',
      topic: '/cmd_vel',
      msg: {
        linear: { x: msg.linearX, y: msg.linearY, z: 0 },
        angular: { x: 0, y: 0, z: msg.angularZ },
      },
    });
  }

  publishGaitParams(params: GaitParamsMsg): void {
    this.sendJson({
      op: 'call_service',
      service: '/playground_gait/set_parameters',
      args: { parameters: params },
    });
  }

  publishArmTarget(pose: PoseStampedMsg): void {
    this.sendJson({
      op: 'publish',
      topic: '/arm/target_pose',
      msg: {
        header: { frame_id: pose.frameId },
        pose: {
          position: { x: pose.x, y: pose.y, z: pose.z },
          orientation: { x: pose.qx, y: pose.qy, z: pose.qz, w: pose.qw },
        },
      },
    });
  }
}

/** Connects to a Hermes WebSocket endpoint using `hermes-ws-v1` JSON envelopes. */
export class HermesLink extends BaseSocketLink {
  readonly kind: TransportKind = 'hermes';
  private heartbeatTimer: ReturnType<typeof setInterval> | null = null;

  private stopHeartbeat(): void {
    if (this.heartbeatTimer !== null) {
      clearInterval(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
  }

  override disconnect(): void {
    this.stopHeartbeat();
    super.disconnect();
  }

  private sendAuthAndSubscribe(): void {
    if (this.options.token) {
      this.sendJson({
        protocol: HERMES_WS_PROTOCOL,
        type: 'auth',
        token: this.options.token,
      });
    }
    this.sendJson({
      protocol: HERMES_WS_PROTOCOL,
      type: 'subscribe',
      channel: 'joint_states',
    });
  }

  protected onOpen(): void {
    this.sendAuthAndSubscribe();
    this.stopHeartbeat();
    const hbMs = this.options.heartbeatIntervalMs ?? 15000;
    if (hbMs > 0) {
      this.heartbeatTimer = setInterval(() => {
        this.sendJson({ protocol: HERMES_WS_PROTOCOL, type: 'ping' });
      }, hbMs);
    }
  }

  protected onMessage(raw: string): void {
    let parsed: {
      protocol?: string;
      type?: string;
      channel?: string;
      payload?: Partial<JointStateMsg>;
    };
    try {
      parsed = JSON.parse(raw) as typeof parsed;
    } catch {
      return;
    }
    if (parsed.type === 'auth_required') {
      if (this.options.token) {
        this.sendJson({
          protocol: HERMES_WS_PROTOCOL,
          type: 'auth',
          token: this.options.token,
        });
      }
      return;
    }
    if (
      parsed.type === 'pong' ||
      parsed.type === 'connected' ||
      parsed.type === 'subscribed' ||
      parsed.type === 'auth_ok'
    ) {
      return;
    }
    if (
      (parsed.type === 'event' && parsed.channel === 'joint_states') ||
      parsed.type === 'joint_states' ||
      parsed.channel === 'joint_states'
    ) {
      const p = parsed.payload ?? {};
      const msg: JointStateMsg = {
        name: p.name ?? [],
        position: p.position ?? [],
        velocity: p.velocity ?? [],
        effort: p.effort ?? [],
      };
      for (const listener of this.jointListeners) listener(msg);
    }
  }

  publishCmdVel(msg: TwistMsg): void {
    this.sendJson({ protocol: HERMES_WS_PROTOCOL, type: 'cmd_vel', channel: 'cmd_vel', payload: msg });
  }

  publishGaitParams(params: GaitParamsMsg): void {
    this.sendJson({ protocol: HERMES_WS_PROTOCOL, type: 'gait_params', channel: 'gait_params', payload: params });
  }

  publishArmTarget(pose: PoseStampedMsg): void {
    this.sendJson({ protocol: HERMES_WS_PROTOCOL, type: 'arm_target', channel: 'arm_target', payload: pose });
  }
}
