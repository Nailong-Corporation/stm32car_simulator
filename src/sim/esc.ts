import {
  CONTROL_PERIOD_S,
  ESC_IDLE_US,
  ESC_MAX_US,
  ESC_PRECHARGE_THROTTLE,
  ESC_PRECHARGE_TIME_S,
  ESC_SLEW_PER_S,
} from './config';

function clamp01(v: number): number {
  if (!Number.isFinite(v) || v <= 0.0) return 0.0;
  return v >= 1.0 ? 1.0 : v;
}

export function escThrottleToUs(
  throttle: number,
  idleUs: number = ESC_IDLE_US,
  maxUs: number = ESC_MAX_US
): number {
  if (maxUs <= idleUs) return idleUs;
  const t = clamp01(throttle);
  return Math.trunc(idleUs + t * (maxUs - idleUs) + 0.5);
}

/**
 * Exact 1:1 port of src/esc.c (EscRamp + AM32 PWM microsecond mapping)
 * Idle = ESC_IDLE_US (1500 us bidirectional / 1000 us unidirectional),
 * precharge to 0.35 for 0.25 s, dynamic slew ramp, instant idle on stop.
 */
export class EscModel {
  public throttle = 0.0;       /* 当前输出油门 [0.0, 1.0] */
  public precharge_s = 0.0;    /* START 后已累计预增压时间（秒） */
  public active = false;       /* 是否处于激活运行态 */
  public precharge_done = false; /* 负压是否已完成启动预建立 */
  public pulse_us = ESC_IDLE_US;

  public init(): void {
    this.stop();
  }

  public stop(): void {
    this.throttle = 0.0;
    this.precharge_s = 0.0;
    this.active = false;
    this.precharge_done = false;
    this.pulse_us = ESC_IDLE_US;
  }

  public update(
    active: boolean,
    target_throttle: number,
    precharge_throttle: number = ESC_PRECHARGE_THROTTLE,
    precharge_time_s: number = ESC_PRECHARGE_TIME_S,
    slew_per_s: number = ESC_SLEW_PER_S,
    dt: number = CONTROL_PERIOD_S
  ): number {
    if (!active || !Number.isFinite(dt) || dt <= 0.0) {
      this.stop();
      return 0.0;
    }

    if (!this.active) {
      this.active = true;
      this.precharge_s = 0.0;
      this.precharge_done = precharge_time_s <= 0.0;
    }

    let desired = clamp01(target_throttle);
    if (!this.precharge_done) {
      this.precharge_s += dt;
      desired = clamp01(precharge_throttle);
      if (this.precharge_s >= precharge_time_s) {
        this.precharge_done = true;
      }
    }

    const max_step =
      Number.isFinite(slew_per_s) && slew_per_s > 0.0 ? slew_per_s * dt : 1.0;
    if (desired > this.throttle) {
      this.throttle = Math.min(desired, this.throttle + max_step);
    } else {
      this.throttle = Math.max(desired, this.throttle - max_step);
    }
    this.throttle = clamp01(this.throttle);
    this.pulse_us =
      this.throttle <= 0.0 ? ESC_IDLE_US : escThrottleToUs(this.throttle);
    return this.throttle;
  }
}
