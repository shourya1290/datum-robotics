export type TransportKind = 'local' | 'rosbridge' | 'hermes';

export type ConnectionState = 'local' | 'connecting' | 'live' | 'reconnecting';

export interface JointStateMsg {
  readonly name: readonly string[];
  readonly position: readonly number[];
  readonly velocity: readonly number[];
  readonly effort: readonly number[];
}

export interface TwistMsg {
  readonly linearX: number;
  readonly linearY: number;
  readonly angularZ: number;
}

export interface PoseStampedMsg {
  readonly frameId: string;
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly qx: number;
  readonly qy: number;
  readonly qz: number;
  readonly qw: number;
}

export interface GaitParamsMsg {
  readonly stepLength: number;
  readonly stepHeight: number;
  readonly dutyFactor: number;
  readonly bodyHeight: number;
  readonly gait: string;
}

export interface RobotLink {
  readonly kind: TransportKind;
  readonly state: ConnectionState;
  connect(): void;
  disconnect(): void;
  onStateChange(listener: (state: ConnectionState) => void): () => void;
  onJointStates(listener: (msg: JointStateMsg) => void): () => void;
  publishCmdVel(msg: TwistMsg): void;
  publishGaitParams(params: GaitParamsMsg): void;
  publishArmTarget(pose: PoseStampedMsg): void;
}
