import { describe, expect, it } from 'vitest';
import {
  HermesLink,
  LocalSimLink,
  RosbridgeLink,
  computeBackoffMs,
  type WebSocketLike,
} from './link.js';

class MockSocket implements WebSocketLike {
  readyState = 1;
  sent: string[] = [];
  onopen: (() => void) | null = null;
  onclose: (() => void) | null = null;
  onerror: (() => void) | null = null;
  onmessage: ((event: { data: string }) => void) | null = null;

  send(data: string): void {
    this.sent.push(data);
  }

  close(): void {
    this.readyState = 3;
    this.onclose?.();
  }
}

describe('ros-link', () => {
  it('computes exponential backoff capped at max', () => {
    expect(computeBackoffMs(0, 500, 15000)).toBe(500);
    expect(computeBackoffMs(2, 500, 15000)).toBe(2000);
    expect(computeBackoffMs(10, 500, 15000)).toBe(15000);
  });

  it('dispatches local joint states synchronously', () => {
    const link = new LocalSimLink();
    const received: number[] = [];
    link.onJointStates((msg) => {
      received.push(...msg.position);
    });
    link.emitJointStates({ name: ['j1'], position: [0.5], velocity: [0], effort: [0] });
    expect(received).toEqual([0.5]);
  });

  it('frames rosbridge subscribe and cmd_vel messages', () => {
    const sock = new MockSocket();
    const link = new RosbridgeLink({ url: 'ws://localhost:9090', createSocket: () => sock });
    link.connect();
    sock.onopen?.();
    link.publishCmdVel({ linearX: 0.2, linearY: 0, angularZ: 0.1 });

    expect(JSON.parse(sock.sent[0] ?? '{}')).toMatchObject({
      op: 'subscribe',
      topic: '/joint_states',
    });
    expect(JSON.parse(sock.sent[1] ?? '{}')).toMatchObject({
      op: 'publish',
      topic: '/cmd_vel',
    });
  });

  it('frames hermes subscribe and joint_states messages', () => {
    const sock = new MockSocket();
    const link = new HermesLink({ url: 'ws://localhost:8765', createSocket: () => sock });
    const positions: number[] = [];
    link.onJointStates((m) => positions.push(...m.position));
    link.connect();
    sock.onopen?.();

    sock.onmessage?.({
      data: JSON.stringify({
        type: 'joint_states',
        payload: { name: ['coxa'], position: [0.25], velocity: [0], effort: [0] },
      }),
    });

    expect(JSON.parse(sock.sent[0] ?? '{}')).toEqual({
      type: 'subscribe',
      channel: 'joint_states',
    });
    expect(positions).toEqual([0.25]);
  });
});
