import { Pid } from './pid';
import { SteerInnerMode } from './types';
import {
  OUTER_KP2_RAD_S,
  OUTER_EDGE_KP2_RAD_S,
  STEER_YAW_FF_CM_S_PER_RAD_S,
  STEERING_FEEDBACK_MIN_CM_S,
  LADRC_B0,
  LADRC_WC_RAD_S,
  LADRC_WO_RAD_S,
  LADRC_Z2_LIMIT,
  LADRC_Z2_LEAK_PER_S,
  YAW_RATE_PID_KP,
  YAW_RATE_PID_KI,
  YAW_RATE_PID_KD,
  YAW_RATE_PID_INTEGRAL_LIMIT,
  YAW_RATE_PID_DERIVATIVE_TAU_S,
  ENCODER_YAW_DAMPING_CM_S_PER_RAD_S,
} from './config';

export interface OuterPdState {
  integral: number;
  previous_error: number;
  derivative: number;
  primed: boolean;
  reset(): void;
}

export interface LadrcState {
  z1: number;
  z2: number;
  u_prev: number;
  primed: boolean;
}

export type YawRatePidState = Pid;

export interface SteerInnerLoop extends LadrcState {
  rate_pid: YawRatePidState;
}

export class SteerInnerLoopModel implements SteerInnerLoop {
  public z1 = 0;
  public z2 = 0;
  public u_prev = 0;
  public primed = false;
  public rate_pid: YawRatePidState;

  constructor() {
    this.rate_pid = new Pid({
      kp: YAW_RATE_PID_KP,
      ki: YAW_RATE_PID_KI,
      kd: YAW_RATE_PID_KD,
      integral_limit: YAW_RATE_PID_INTEGRAL_LIMIT,
      derivative_tau: YAW_RATE_PID_DERIVATIVE_TAU_S,
    });
    this.reset();
  }

  public init(): void {
    this.rate_pid = new Pid({
      kp: YAW_RATE_PID_KP,
      ki: YAW_RATE_PID_KI,
      kd: YAW_RATE_PID_KD,
      integral_limit: YAW_RATE_PID_INTEGRAL_LIMIT,
      derivative_tau: YAW_RATE_PID_DERIVATIVE_TAU_S,
    });
    this.reset();
  }

  public reset(): void {
    steerInnerReset(this);
  }

  public update(
    omega_ref: number,
    measured_yaw_rate: number,
    forward_speed_cm_s: number,
    imu_active: boolean,
    dt: number,
    limit: number,
    mode: SteerInnerMode = SteerInnerMode.STEER_INNER_LADRC
  ): { success: boolean; output: number } {
    return steerInnerUpdate(
      this,
      omega_ref,
      measured_yaw_rate,
      forward_speed_cm_s,
      imu_active,
      dt,
      limit,
      mode
    );
  }
}

function clampSym(value: number, limit: number): number {
  if (value > limit) return limit;
  if (value < -limit) return -limit;
  return value;
}

export function steerInnerReset(loop: SteerInnerLoop): void {
  loop.z1 = 0.0;
  loop.z2 = 0.0;
  loop.u_prev = 0.0;
  loop.primed = false;
  loop.rate_pid.reset();
}

export function steerInnerInit(loop: SteerInnerLoop): void {
  loop.rate_pid = new Pid({
    kp: YAW_RATE_PID_KP,
    ki: YAW_RATE_PID_KI,
    kd: YAW_RATE_PID_KD,
    integral_limit: YAW_RATE_PID_INTEGRAL_LIMIT,
    derivative_tau: YAW_RATE_PID_DERIVATIVE_TAU_S,
  });
  steerInnerReset(loop);
}

/**
 * Exact 1:1 port of src/steer_control.c: steer_outer_pd_update
 * Quadratic outer PD (I = 0) with smooth C1 OUTER_EDGE_KP2_RAD_S boost for |e| > 3
 * when kp2 === OUTER_KP2_RAD_S.
 */
export function steerOuterPdUpdate(
  pd: OuterPdState,
  kp1: number,
  kp2: number,
  kd: number,
  derivative_tau: number,
  error: number,
  quad_scale: number,
  dt: number,
  limit: number
): { success: boolean; output: number } {
  if (
    !pd ||
    !Number.isFinite(error) ||
    !Number.isFinite(quad_scale) ||
    quad_scale < 0.0 ||
    !Number.isFinite(dt) ||
    dt <= 0.0 ||
    dt > 0.1 ||
    !Number.isFinite(limit) ||
    limit < 0.0 ||
    !Number.isFinite(kp1) ||
    kp1 < 0.0 ||
    !Number.isFinite(kp2) ||
    kp2 < 0.0 ||
    !Number.isFinite(kd) ||
    kd < 0.0 ||
    !Number.isFinite(derivative_tau) ||
    derivative_tau < 0.0
  ) {
    if (pd) pd.reset();
    return { success: false, output: 0.0 };
  }

  pd.integral = 0.0; /* 外环严格禁用积分 I，防止过弯饱和导致出弯甩尾 */
  const slope = pd.primed ? (error - pd.previous_error) / dt : 0.0;
  const alpha = dt / (derivative_tau + dt);
  pd.derivative += alpha * (slope - pd.derivative);

  const abs_e = Math.abs(error);
  const edge_excess = abs_e > 3.0 ? abs_e - 3.0 : 0.0;
  const edge_kp2 = kp2 === OUTER_KP2_RAD_S ? OUTER_EDGE_KP2_RAD_S : 0.0;
  const edge_sign = error >= 0.0 ? 1.0 : -1.0;

  const val =
    kp1 * error +
    kp2 * quad_scale * abs_e * error +
    edge_kp2 * quad_scale * edge_excess * edge_excess * edge_sign +
    kd * pd.derivative;

  if (!Number.isFinite(val)) {
    pd.reset();
    return { success: false, output: 0.0 };
  }

  const output = clampSym(val, limit);
  pd.previous_error = error;
  pd.primed = true;
  return { success: true, output };
}

/**
 * Exact 1:1 port of LADRC branch in src/steer_control.c: steer_inner_update
 */
export function steerInnerLadrcUpdate(
  loop: SteerInnerLoop,
  omega_ref: number,
  measured_yaw_rate: number,
  forward_speed_cm_s: number,
  dt: number,
  limit: number
): { success: boolean; output: number } {
  const u_ff = STEER_YAW_FF_CM_S_PER_RAD_S * omega_ref;
  if (!loop.primed) {
    loop.z1 = measured_yaw_rate;
    loop.z2 = 0.0;
    loop.u_prev = 0.0;
    loop.primed = true;
  } else if (forward_speed_cm_s < STEERING_FEEDBACK_MIN_CM_S) {
    loop.z1 = measured_yaw_rate;
    loop.z2 /= 1.0 + LADRC_Z2_LEAK_PER_S * dt;
  } else {
    const a0 = LADRC_B0 * STEER_YAW_FF_CM_S_PER_RAD_S;
    const z1_pred =
      loop.z1 + dt * (-a0 * loop.z1 + loop.z2 + LADRC_B0 * loop.u_prev);
    const err_obs = z1_pred - measured_yaw_rate;
    const p = 1.0 / (1.0 + LADRC_WO_RAD_S * dt);
    const omp = 1.0 - p;
    const l1 = 1.0 - p * p;
    const l2 = (omp * omp) / dt;
    loop.z1 = z1_pred - l1 * err_obs;
    const z2_next =
      (loop.z2 - l2 * err_obs) / (1.0 + LADRC_Z2_LEAK_PER_S * dt);
    loop.z2 = clampSym(z2_next, LADRC_Z2_LIMIT);
  }

  const u0 = LADRC_WC_RAD_S * (omega_ref - loop.z1);
  const u_raw = u_ff + (u0 - loop.z2) / LADRC_B0;
  if (!Number.isFinite(u_raw)) {
    steerInnerReset(loop);
    return { success: false, output: 0.0 };
  }

  const u = clampSym(u_raw, limit);
  loop.u_prev = u;
  return { success: true, output: u };
}

/**
 * Exact 1:1 port of PID branch in src/steer_control.c: steer_inner_update
 */
export function steerInnerPidUpdate(
  loop: SteerInnerLoop,
  omega_ref: number,
  measured_yaw_rate: number,
  dt: number,
  limit: number
): { success: boolean; output: number } {
  const u_ff = STEER_YAW_FF_CM_S_PER_RAD_S * omega_ref;
  const err = omega_ref - measured_yaw_rate;
  const res = loop.rate_pid.updateBounded(err, dt, -limit, limit, u_ff);
  if (res.success) {
    loop.u_prev = res.output;
  }
  return res;
}

/**
 * Exact 1:1 port of src/steer_control.c: steer_inner_update
 */
export function steerInnerUpdate(
  loop: SteerInnerLoop,
  omega_ref: number,
  measured_yaw_rate: number,
  forward_speed_cm_s: number,
  imu_active: boolean,
  dt: number,
  limit: number,
  mode: SteerInnerMode = SteerInnerMode.STEER_INNER_LADRC
): { success: boolean; output: number } {
  if (
    !loop ||
    !Number.isFinite(omega_ref) ||
    !Number.isFinite(measured_yaw_rate) ||
    !Number.isFinite(forward_speed_cm_s) ||
    !Number.isFinite(dt) ||
    dt <= 0.0 ||
    dt > 0.1 ||
    !Number.isFinite(limit) ||
    limit < 0.0
  ) {
    if (loop) steerInnerReset(loop);
    return { success: false, output: 0.0 };
  }

  const u_ff = STEER_YAW_FF_CM_S_PER_RAD_S * omega_ref;
  if (!imu_active) {
    steerInnerReset(loop);
    return {
      success: true,
      output: clampSym(
        u_ff - ENCODER_YAW_DAMPING_CM_S_PER_RAD_S * measured_yaw_rate,
        limit
      ),
    };
  }

  if (mode === SteerInnerMode.STEER_INNER_PID) {
    return steerInnerPidUpdate(loop, omega_ref, measured_yaw_rate, dt, limit);
  }
  return steerInnerLadrcUpdate(
    loop,
    omega_ref,
    measured_yaw_rate,
    forward_speed_cm_s,
    dt,
    limit
  );
}
