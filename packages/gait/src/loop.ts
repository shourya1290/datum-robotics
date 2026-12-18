/** Fixed simulation timestep (1/120 s) decoupled from render frame rate. */
export const FIXED_TIMESTEP = 1 / 120;

/**
 * Cap accumulated frame delta to avoid spiral-of-death when the browser tab
 * resumes after being backgrounded.
 */
const MAX_FRAME_DELTA = 0.1;

export class FixedTimestepLoop {
  private accumulator = 0;
  private stepCount = 0;
  readonly dt: number;

  constructor(dt: number = FIXED_TIMESTEP) {
    this.dt = dt;
  }

  /** Advance simulation by `frameDeltaSeconds`, invoking `onStep` for each fixed step. */
  advance(frameDeltaSeconds: number, onStep: (dt: number, stepIndex: number) => void): number {
    const clamped = Math.min(Math.max(frameDeltaSeconds, 0), MAX_FRAME_DELTA);
    this.accumulator += clamped;

    while (this.accumulator >= this.dt) {
      onStep(this.dt, this.stepCount);
      this.accumulator -= this.dt;
      this.stepCount += 1;
    }

    return this.accumulator / this.dt;
  }

  get totalSteps(): number {
    return this.stepCount;
  }

  reset(): void {
    this.accumulator = 0;
    this.stepCount = 0;
  }
}
