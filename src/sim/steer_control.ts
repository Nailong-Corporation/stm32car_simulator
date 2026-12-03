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
  GRAY_CHANNEL_COUNT,
  GRAY_MASK_ALL,
  GRAY_CENTER_MASK,
  GRAY_CORNER_CUE_MIN_BITS,
  GRAY_CORNER_CUE_ASYM_CH,
  GRAY_SENSOR_HALF_SPAN_CM,
  GRAY_FORWARD_OFFSET_CM,
  CURVE_GOVERNOR_MIN_SPEED_CM_S,
  CURVE_GOVERNOR_SPEED_FLOOR_CM_S,
  PURE_CORNER_SEARCH_RADIUS_CM,
  PURE_CORNER_PIVOT_RADIUS_CM,
  PURE_CORNER_TIGHTEN_START_RAD,
  PURE_CORNER_TIGHTEN_END_RAD,
  WHEEL_TARGET_MAX_CM_S,
  WHEEL_TRACK_CM,
} from './config';

/* ==================== Friction-aware cornering helpers (steer_control.c 1:1) ==================== */

/** Pure-pursuit curvature (1/cm) needed to reach the line point seen by the bar. */
export function linePreviewCurvature(position: number): number {
  if (!Number.isFinite(position)) return 0.0;
  const y = (Math.abs(position) / 7.0) * GRAY_SENSOR_HALF_SPAN_CM;
  const L = GRAY_FORWARD_OFFSET_CM;
  return (2.0 * y) / (L * L + y * y);
}

/**
 * Friction-limited curve speed: v <= sqrt(a_lat / kappa), where kappa is the
 * larger of the bar preview curvature and the measured path curvature |w|/v.
 */
export function curveSpeedLimit(
  position: number,
  yaw_rate_rad_s: number,
  forward_speed_cm_s: number,
  lat_accel_cm_s2: number,
  base_speed: number
): number {
  if (
    !Number.isFinite(base_speed) ||
    !Number.isFinite(lat_accel_cm_s2) ||
    lat_accel_cm_s2 <= 0.0
  ) {
    return base_speed;
  }
  const k_preview = linePreviewCurvature(position);
  const v = Number.isFinite(forward_speed_cm_s) ? forward_speed_cm_s : 0.0;
  const w = Number.isFinite(yaw_rate_rad_s) ? Math.abs(yaw_rate_rad_s) : 0.0;
  const k_meas = w / Math.max(v, CURVE_GOVERNOR_SPEED_FLOOR_CM_S);
  const kappa = Math.max(k_preview, k_meas);
  if (kappa <= 1.0e-6) return base_speed;
  const cap = Math.max(CURVE_GOVERNOR_MIN_SPEED_CM_S, Math.sqrt(lat_accel_cm_s2 / kappa));
  return Math.min(base_speed, cap);
}

/** Corner-search radius schedule: R0 first, then tighten towards a pivot for acute corners. */
export function cornerSearchRadius(turned_rad: number): number {
  const t = Number.isFinite(turned_rad) ? Math.abs(turned_rad) : 0.0;
  if (t <= PURE_CORNER_TIGHTEN_START_RAD) return PURE_CORNER_SEARCH_RADIUS_CM;
  if (t >= PURE_CORNER_TIGHTEN_END_RAD) return PURE_CORNER_PIVOT_RADIUS_CM;
  const k =
    (t - PURE_CORNER_TIGHTEN_START_RAD) /
    (PURE_CORNER_TIGHTEN_END_RAD - PURE_CORNER_TIGHTEN_START_RAD);
  return (
    PURE_CORNER_SEARCH_RADIUS_CM +
    (PURE_CORNER_PIVOT_RADIUS_CM - PURE_CORNER_SEARCH_RADIUS_CM) * k
  );
}

/** Friction-limited speed on a circle of radius r (cm). */
export function frictionCircleSpeed(radius_cm: number, lat_accel_cm_s2: number): number {
  if (!Number.isFinite(radius_cm) || radius_cm <= 0.0 || !(lat_accel_cm_s2 > 0.0)) {
    return 0.0;
  }
  return Math.sqrt(lat_accel_cm_s2 * radius_cm);
}

/**
 * Outer-wheel speed cap from the measured yaw rate: centre speed may not
 * exceed a_lat/|w|, the outer wheel runs |w|*W/2 faster than the centre.
 */
export function frictionOuterWheelCap(yaw_rate_rad_s: number, lat_accel_cm_s2: number): number {
  const w = Number.isFinite(yaw_rate_rad_s) ? Math.abs(yaw_rate_rad_s) : 0.0;
  if (!(lat_accel_cm_s2 > 0.0)) return 0.0;
  if (w < 0.05) return WHEEL_TARGET_MAX_CM_S;
  return Math.min(WHEEL_TARGET_MAX_CM_S, lat_accel_cm_s2 / w + 0.5 * WHEEL_TRACK_CM * w);
}

/** Traction slew: wheel target may rise by at most max_step per cycle (falls are free). */
export function tractionSlew(previous: number, target: number, max_step: number): number {
  if (!Number.isFinite(previous) || !Number.isFinite(target) || !(max_step > 0.0)) {
    return target;
  }
  return target > previous + max_step ? previous + max_step : target;
}

/**
 * Sharp-corner cue from a single wide region that contains the centre pair and
 * extends clearly further to one side (L / acute-corner signature).
 * @returns +1 right, -1 left, 0 none.
 */
export function cornerCueDirection(line_mask: number, white_count: number): number {
  const mask = line_mask & GRAY_MASK_ALL;
  if ((mask & GRAY_CENTER_MASK) === 0 || white_count < GRAY_CORNER_CUE_MIN_BITS) return 0;
  let lo = -1;
  let hi = -1;
  for (let i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
    if ((mask >> i) & 1) {
      if (lo < 0) lo = i;
      hi = i;
    }
  }
  const center = 0.5 * (GRAY_CHANNEL_COUNT - 1);
  const right_ext = hi - center;
  const left_ext = center - lo;
  if (right_ext - left_ext >= GRAY_CORNER_CUE_ASYM_CH) return 1;
  if (left_ext - right_ext >= GRAY_CORNER_CUE_ASYM_CH) return -1;
  return 0;
}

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
