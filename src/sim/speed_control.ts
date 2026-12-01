import { Pid } from './pid';
import type { MotorCommand } from './types';
import {
  SPEED_KP,
  SPEED_KI,
  SPEED_KD,
  SPEED_INTEGRAL_LIMIT,
  PID_DERIVATIVE_TAU_S,
  SPEED_FEEDFORWARD,
  SPEED_STEER_PRIORITY_ENABLED,
  MOTOR_PWM_LIMIT,
  WHEEL_TARGET_MAX_CM_S,
  SPEED_STALL_TARGET_CM_S,
  SPEED_STALL_MEASURED_CM_S,
  SPEED_STALL_TIMEOUT_S,
  SPEED_REVERSE_THRESHOLD_CM_S,
  SPEED_REVERSE_CONFIRM_S,
  SPEED_REVERSE_CONFIRM_CM,
  SPEED_REVERSE_IMMEDIATE_CM_S,
  CONTROL_MAX_INTERVAL_MS,
  MOTOR_REVERSE_BRAKE_ENABLED,
  BRAKING_REVERSE_MIN_SPEED_CM_S,
  REVERSE_BRAKE_MARGIN_CM_S,
  REVERSE_BRAKE_MAX_PWM,
  BRAKING_DECEL_INTEGRAL_CLEAR_CM_S,
  BRAKING_DECEL_FADE_BAND_MIN_CM_S,
  BRAKING_DECEL_FADE_BAND_RATIO,
  BRAKING_DECEL_STEER_MIN_CM_S,
  ESC_ENABLED,
  SPEED_PROFILE,
  speedProfileParams,
} from './config';

/** Compile-time default (firmware PROFILE_TRACTION_ACCEL_CM_S2). */
export const DEFAULT_TRACTION_ACCEL_CM_S2 = speedProfileParams(
  SPEED_PROFILE,
  Boolean(ESC_ENABLED)
).traction_accel_cm_s2;

/** Rising reference limited to `step` per cycle above the previous reference. */
export function tractionReference(previous: number, target: number, step: number): number {
  if (!(step > 0.0) || !Number.isFinite(previous) || !Number.isFinite(target)) return target;
  return target > previous + step ? previous + step : target;
}

export enum SpeedFault {
  SPEED_FAULT_NONE = 0,
  SPEED_FAULT_INTERVAL = 1,
  SPEED_FAULT_INPUT = 2,
  SPEED_FAULT_REVERSE = 3,
  SPEED_FAULT_STALL = 4,
  SPEED_FAULT_PID = 5,
}

/**
 * Exact 1:1 port of src/speed_control.c
 */
export class SpeedControlModel {
  public left: Pid;
  public right: Pid;
  public left_stall_s = 0;
  public right_stall_s = 0;
  public left_reverse_s = 0;
  public right_reverse_s = 0;
  public left_reverse_cm = 0;
  public right_reverse_cm = 0;
  public reverse_pending = false;
  public fault = SpeedFault.SPEED_FAULT_NONE;
  public fault_wheel = 0;
  /**
   * Traction reference model: the wheel reference used by FF/PID may rise at
   * most traction_accel_cm_s2 (tyre friction budget) so the motor never asks
   * for more longitudinal / yaw acceleration than the contact can transmit.
   * Falling targets pass through immediately. <= 0 disables the slew.
   */
  public traction_accel_cm_s2 = DEFAULT_TRACTION_ACCEL_CM_S2;
  public left_ref_cm_s = 0;
  public right_ref_cm_s = 0;
  public ref_primed = false;

  constructor() {
    const config = {
      kp: SPEED_KP,
      ki: SPEED_KI,
      kd: SPEED_KD,
      integral_limit: SPEED_INTEGRAL_LIMIT,
      derivative_tau: PID_DERIVATIVE_TAU_S,
    };
    this.left = new Pid(config);
    this.right = new Pid(config);
    this.reset();
  }

  public reset(): void {
    this.left.reset();
    this.right.reset();
    this.left_stall_s = 0;
    this.right_stall_s = 0;
    this.left_reverse_s = 0;
    this.right_reverse_s = 0;
    this.left_reverse_cm = 0;
    this.right_reverse_cm = 0;
    this.reverse_pending = false;
    this.fault = SpeedFault.SPEED_FAULT_NONE;
    this.fault_wheel = 0;
    this.left_ref_cm_s = 0;
    this.right_ref_cm_s = 0;
    this.ref_primed = false;
  }

  private wheel(
    pid: Pid,
    target: number,
    measured: number,
    other_target: number,
    dt: number,
    which: 'left' | 'right',
    reverse_brake: boolean,
    decel_engaged: boolean
  ): { fault: SpeedFault; pwm: number; overshoot: number } {
    let overshoot = 0.0;
    if (
      !Number.isFinite(target) ||
      target < 0.0 ||
      target > WHEEL_TARGET_MAX_CM_S ||
      !Number.isFinite(measured)
    ) {
      return { fault: SpeedFault.SPEED_FAULT_INPUT, pwm: 0.0, overshoot: 0.0 };
    }

    if (target === 0.0) {
      pid.reset();
      if (which === 'left') this.left_stall_s = 0;
      else this.right_stall_s = 0;
      return { fault: SpeedFault.SPEED_FAULT_NONE, pwm: 0.0, overshoot: 0.0 };
    }

    let stall = which === 'left' ? this.left_stall_s : this.right_stall_s;
    stall =
      target >= SPEED_STALL_TARGET_CM_S && measured < SPEED_STALL_MEASURED_CM_S
        ? stall + dt
        : 0.0;
    if (which === 'left') this.left_stall_s = stall;
    else this.right_stall_s = stall;

    if (stall >= SPEED_STALL_TIMEOUT_S) {
      return { fault: SpeedFault.SPEED_FAULT_STALL, pwm: 0.0, overshoot: 0.0 };
    }

    if (
      MOTOR_REVERSE_BRAKE_ENABLED &&
      reverse_brake &&
      measured > BRAKING_REVERSE_MIN_SPEED_CM_S &&
      measured > target + REVERSE_BRAKE_MARGIN_CM_S
    ) {
      const brake = pid.updateBounded(
        target - measured,
        dt,
        -REVERSE_BRAKE_MAX_PWM,
        0.0,
        0.0
      );
      return {
        fault: brake.success ? SpeedFault.SPEED_FAULT_NONE : SpeedFault.SPEED_FAULT_PID,
        pwm: brake.output,
        overshoot: 0.0,
      };
    }

    let ff = target * SPEED_FEEDFORWARD;
    if (decel_engaged) {
      const common_t = Math.min(target, other_target);
      const diff_t = target - common_t;
      const overspeed = measured - target;
      if (overspeed > BRAKING_DECEL_INTEGRAL_CLEAR_CM_S && pid.integral > 0.0) {
        pid.integral = 0.0;
      }
      const fade_band = Math.max(
        BRAKING_DECEL_FADE_BAND_MIN_CM_S,
        BRAKING_DECEL_FADE_BAND_RATIO * common_t
      );
      let scale: number;
      if (overspeed <= 0.0) scale = 1.0;
      else if (overspeed < fade_band) scale = 1.0 - overspeed / fade_band;
      else scale = 0.0;

      const common_ff = scale * common_t * SPEED_FEEDFORWARD;
      const steer_ff =
        (diff_t > BRAKING_DECEL_STEER_MIN_CM_S ? 1.0 : scale) *
        diff_t *
        SPEED_FEEDFORWARD;
      ff = common_ff + steer_ff;

      const res = pid.updateBounded(
        target - measured,
        dt,
        0.0,
        MOTOR_PWM_LIMIT,
        ff
      );
      if (!res.success) {
        return { fault: SpeedFault.SPEED_FAULT_PID, pwm: 0.0, overshoot: 0.0 };
      }
      if (overspeed > 0.0 && pid.integral < 0.0) pid.integral = 0.0;
      let pwm = res.output;
      if (common_ff === 0.0 && steer_ff === 0.0 && overspeed > 0.0) pwm = 0.0;
      return { fault: SpeedFault.SPEED_FAULT_NONE, pwm, overshoot: 0.0 };
    }

    const res = pid.updateBounded(
      target - measured,
      dt,
      0.0,
      MOTOR_PWM_LIMIT,
      ff
    );
    if (!res.success) {
      return { fault: SpeedFault.SPEED_FAULT_PID, pwm: 0.0, overshoot: 0.0 };
    }

    let pwm = res.output;
    if (SPEED_STEER_PRIORITY_ENABLED) {
      if (pwm >= MOTOR_PWM_LIMIT - 0.01 && target > other_target) {
        const raw =
          ff + pid.config.kp * (target - measured) + pid.config.ki * pid.integral;
        if (raw > MOTOR_PWM_LIMIT) {
          overshoot = Math.min(MOTOR_PWM_LIMIT, raw - MOTOR_PWM_LIMIT);
        }
      }
    }

    return { fault: SpeedFault.SPEED_FAULT_NONE, pwm, overshoot };
  }

  private reverseConfirmed(
    measured: number,
    dt: number,
    which: 'left' | 'right'
  ): boolean {
    if (measured >= -SPEED_REVERSE_THRESHOLD_CM_S) {
      if (which === 'left') {
        this.left_reverse_s = 0;
        this.left_reverse_cm = 0;
      } else {
        this.right_reverse_s = 0;
        this.right_reverse_cm = 0;
      }
      return false;
    }

    if (which === 'left') {
      this.left_reverse_s += dt;
      this.left_reverse_cm += -measured * dt;
      return (
        measured <= -SPEED_REVERSE_IMMEDIATE_CM_S ||
        this.left_reverse_s + 0.0000001 >= SPEED_REVERSE_CONFIRM_S ||
        this.left_reverse_cm + 0.0000001 >= SPEED_REVERSE_CONFIRM_CM
      );
    } else {
      this.right_reverse_s += dt;
      this.right_reverse_cm += -measured * dt;
      return (
        measured <= -SPEED_REVERSE_IMMEDIATE_CM_S ||
        this.right_reverse_s + 0.0000001 >= SPEED_REVERSE_CONFIRM_S ||
        this.right_reverse_cm + 0.0000001 >= SPEED_REVERSE_CONFIRM_CM
      );
    }
  }

  public updateDecel(
    lt: number,
    rt: number,
    lm: number,
    rm: number,
    dt: number,
    reverse_brake: boolean,
    decel_engaged: boolean
  ): { success: boolean; command: MotorCommand } {
    const emptyCommand: MotorCommand = {
      left_pwm: 0,
      right_pwm: 0,
      left_forward: true,
      right_forward: true,
      standby: false,
    };

    this.fault = SpeedFault.SPEED_FAULT_NONE;
    this.fault_wheel = 0;
    this.reverse_pending = false;

    if (!Number.isFinite(dt) || dt <= 0.0 || dt > CONTROL_MAX_INTERVAL_MS / 1000.0) {
      this.fault = SpeedFault.SPEED_FAULT_INTERVAL;
      return { success: false, command: emptyCommand };
    }

    let fault = SpeedFault.SPEED_FAULT_NONE;
    let failed_wheel = 0;

    if (!Number.isFinite(lt) || lt < 0 || lt > WHEEL_TARGET_MAX_CM_S || !Number.isFinite(lm)) {
      fault = SpeedFault.SPEED_FAULT_INPUT;
      failed_wheel = 1;
    } else if (!Number.isFinite(rt) || rt < 0 || rt > WHEEL_TARGET_MAX_CM_S || !Number.isFinite(rm)) {
      fault = SpeedFault.SPEED_FAULT_INPUT;
      failed_wheel = 2;
    } else {
      const left_rev = this.reverseConfirmed(lm, dt, 'left');
      const right_rev = this.reverseConfirmed(rm, dt, 'right');
      if (left_rev || right_rev) {
        fault = SpeedFault.SPEED_FAULT_REVERSE;
        failed_wheel = left_rev ? 1 : 2;
      } else if (this.left_reverse_s > 0 || this.right_reverse_s > 0) {
        this.left.reset();
        this.right.reset();
        this.left_stall_s = 0;
        this.right_stall_s = 0;
        this.reverse_pending = true;
        return { success: true, command: emptyCommand };
      }
    }

    let l = 0;
    let r = 0;
    let l_over = 0;
    let r_over = 0;
    if (fault === SpeedFault.SPEED_FAULT_NONE && this.traction_accel_cm_s2 > 0.0) {
      if (!this.ref_primed) {
        this.left_ref_cm_s = Math.max(0.0, lm);
        this.right_ref_cm_s = Math.max(0.0, rm);
        this.ref_primed = true;
      }
      const step = this.traction_accel_cm_s2 * dt;
      lt = tractionReference(this.left_ref_cm_s, lt, step);
      rt = tractionReference(this.right_ref_cm_s, rt, step);
      this.left_ref_cm_s = lt;
      this.right_ref_cm_s = rt;
    }
    if (fault === SpeedFault.SPEED_FAULT_NONE) {
      const res = this.wheel(
        this.left,
        lt,
        lm,
        rt,
        dt,
        'left',
        reverse_brake,
        decel_engaged
      );
      fault = res.fault;
      l = res.pwm;
      l_over = res.overshoot;
      failed_wheel = 1;
    }
    if (fault === SpeedFault.SPEED_FAULT_NONE) {
      const res = this.wheel(
        this.right,
        rt,
        rm,
        lt,
        dt,
        'right',
        reverse_brake,
        decel_engaged
      );
      fault = res.fault;
      r = res.pwm;
      r_over = res.overshoot;
      failed_wheel = 2;
    }

    if (fault !== SpeedFault.SPEED_FAULT_NONE) {
      this.reset();
      this.fault = fault;
      this.fault_wheel = failed_wheel;
      return { success: false, command: emptyCommand };
    }

    if (SPEED_STEER_PRIORITY_ENABLED) {
      if (l_over > 0.0 && r > 0.0) r = Math.max(0.0, r - l_over);
      if (r_over > 0.0 && l > 0.0) l = Math.max(0.0, l - r_over);
    }

    const command: MotorCommand = {
      left_pwm: l,
      right_pwm: r,
      left_forward: true,
      right_forward: true,
      standby: lt > 0.0 || rt > 0.0,
    };

    return { success: true, command };
  }

  public updateBraking(
    lt: number,
    rt: number,
    lm: number,
    rm: number,
    dt: number,
    reverse_brake: boolean
  ): { success: boolean; command: MotorCommand } {
    return this.updateDecel(lt, rt, lm, rm, dt, reverse_brake, false);
  }

  public update(
    lt: number,
    rt: number,
    lm: number,
    rm: number,
    dt: number,
    reverse_brake = false
  ): { success: boolean; command: MotorCommand } {
    return this.updateBraking(lt, rt, lm, rm, dt, reverse_brake);
  }
}
