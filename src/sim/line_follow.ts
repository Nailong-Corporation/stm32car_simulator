import {
  Action,
  GrayKind,
  HeadingFallbackReason,
  HeadingSample,
  HeadingSource,
  LineStartResult,
  LineState,
  LineStopReason,
  RouteBarHoldState,
  RouteFailure,
  RouteState,
  SteerInnerMode,
  type EncoderCounts,
  type GrayObservation,
  type HeadingHistorySample,
  type MotorCommand,
  type RouteStep,
} from './types';
import {
  AMBIGUOUS_SPEED_ESC_CM_S,
  AMBIGUOUS_SPEED_NO_ESC_CM_S,
  BRAKING_ACCEL_FILTER_TAU_S,
  BRAKING_CALIBRATION_CONFIRMED,
  BRAKING_DECEL_ENGAGE_LEAD_CM_S,
  BRAKING_DISTANCE_MARGIN_CM,
  BRAKING_REVERSE_GUARD_CM,
  BRAKING_REVERSE_HARDWARE_CONFIRMED,
  BRAKING_REVERSE_MAX_MS,
  BRAKING_REVERSE_MIN_SPEED_CM_S,
  BRAKING_SAFE_DECEL_CM_S2,
  BRAKING_TARGET_JERK_CM_S3,
  CONTROL_MAX_INTERVAL_MS,
  CORNER_ARC_EXIT_DAMPING,
  CORNER_ARC_HEADING_KP,
  CORNER_ARC_MAX_DIFF_RATIO,
  CORNER_ARC_MAX_EXTRA_DIFF_CM_S,
  CORNER_ARC_RADIUS_CM,
  CORNER_ARC_SETTLE_DAMPING,
  CORNER_ARC_SETTLE_MIN_DIFF_CM_S,
  ESC_BRAKE_THROTTLE,
  ESC_CORNER_THROTTLE,
  ESC_CRUISE_THROTTLE,
  ESC_ENABLED,
  ESC_PRECHARGE_THROTTLE,
  ESC_PRECHARGE_TIME_S,
  ESC_SLEW_PER_S,
  GRAY_BUS_FAULT_CONFIRM_FRAMES,
  GRAY_BUS_FAULT_TIMEOUT_MS,
  GRAY_CENTER_CLEAR_MAX_WIDTH,
  GRAY_FORWARD_OFFSET_CM,
  GRAY_MASK_ALL,
  HEADING_HISTORY_CAPACITY,
  HEADING_HOLD_KP_RAD_S_PER_RAD,
  HEADING_HOLD_LOOKBACK_MS,
  HEADING_HOLD_MAX_YAW_RATE_RAD_S,
  HEADING_KP_CM_S_PER_RAD,
  HEXAGON_ARC_HEADING_KP,
  HEXAGON_ARC_RADIUS_CM,
  HEXAGON_ARC_YAW_DAMPING,
  HOLD_SPEED_ESC_CM_S,
  HOLD_SPEED_NO_ESC_CM_S,
  INTERFERENCE_MAX_DISTANCE_CM,
  INTERFERENCE_TIMEOUT_MS,
  JUNCTION_CROSS_KP,
  JUNCTION_EXIT_SPEED_CM_S,
  JUNCTION_PASS_ALIGNED_RAD,
  JUNCTION_PASS_SETTLED_YAW_RAD_S,
  JUNCTION_PASS_SPEED_CM_S,
  JUNCTION_SETTLE_BAND_RAD,
  JUNCTION_SETTLE_MIN_DIFF_CM_S,
  JUNCTION_STRAIGHT_EXIT_MAX_WIDTH,
  JUNCTION_TURN_TARGET_RAD,
  JUNCTION_YAW_DAMPING,
  JUNCTION_YAW_FILTER_TAU_S,
  LINE_CONFIRM_SAMPLES,
  LINE_FOLLOW_SPEED_ESC_CM_S,
  LINE_FOLLOW_SPEED_NO_ESC_CM_S,
  LOST_LINE_STOP_ENABLED,
  MOTOR_REVERSE_BRAKE_ENABLED,
  NAVIGATION_RECOVERY_SPEED_CM_S,
  ODOMETRY_HEADING_SCALE,
  OUTER_CURVE_SPEED_MAX_SCALE,
  OUTER_CURVE_SPEED_REF_CM_S,
  OUTER_DERIVATIVE_TAU_S,
  OUTER_KD_RAD_S,
  OUTER_KP1_RAD_S,
  OUTER_KP2_RAD_S,
  OUTER_MAX_YAW_RATE_RAD_S,
  POSE_BOUNDED_LOSS_CM,
  POSE_BOUNDED_LOSS_MS,
  POSITION_CURVE_SLOWDOWN,
  POST_TURN_ALIGNED_HEADING_RAD,
  POST_TURN_ALIGNED_YAW_RATE_RAD_S,
  POST_TURN_CENTER_LIMIT,
  POST_TURN_SLOW_ACCEL_CM_S2,
  POST_TURN_UNALIGNED_SPEED_CM_S,
  PURE_CORNER_CLEAR_CM,
  PURE_CORNER_MEMORY_CM,
  PURE_CORNER_MEMORY_MS,
  PURE_CORNER_SEARCH_MAX_CM,
  PURE_CORNER_SEARCH_MAX_TURN_RAD,
  PURE_CORNER_SEARCH_RADIUS_CM,
  PURE_CORNER_SEARCH_TIMEOUT_MS,
  PURE_CURVE_SLOWDOWN_MAX,
  REVERSE_BRAKE_MARGIN_CM_S,
  REVERSE_BRAKE_MIN_CRUISE_CM_S,
  ROUTE_WAYPOINT_MARGIN_CM,
  START_LINE_SEEK_MAX_CM,
  START_LINE_SEEK_TIMEOUT_MS,
  STARTUP_RAMP_TIME_S,
  STEER_YAW_FF_CM_S_PER_RAD_S,
  STEERING_FEEDBACK_MIN_CM_S,
  STEERING_FEEDBACK_MIN_HALF_CM_S,
  TARGET_RISE_CM_S2,
  TRACKING_SPEED_LEAD_CM_S,
  TURN_APPROACH_SLOWDOWN_ENABLED,
  TURN_EXIT_ACCEL_CM_S2,
  TURN_EXIT_ACCEL_ENABLED,
  WHEEL_TARGET_MAX_CM_S,
  WHEEL_TRACK_CM,
  SPEED_PROFILE,
  speedProfileParams,
  type SpeedProfile,
  PURE_CORNER_MIN_SPEED_CM_S,
} from './config';
import { OdometryModel, defaultOdometryCalibration } from './odometry';
import {
  RoutePlannerModel,
  routeActionIsFork,
  routeCornerArcSettleRadR,
  routeGrayShowsBranch,
  routeIsClearLine,
  routeIsNarrowLine,
  routeStepHexagonRadiusCm,
} from './route';
import { SpeedControlModel } from './speed_control';
import { Pid } from './pid';
import {
  BrakingSlewModel,
  brakingDecide,
  brakingPlan,
  brakingSlew,
} from './braking_planner';
import {
  SteerInnerLoopModel,
  steerOuterPdUpdate,
  steerInnerUpdate,
  curveSpeedLimit,
  linePreviewCurvature,
  cornerSearchRadius,
  frictionCircleSpeed,
  frictionOuterWheelCap,
  tractionSlew,
  cornerCueDirection,
} from './steer_control';
import { EscModel } from './esc';
import { graySelectForkPosition } from './gray_sensor';

const MPU6050_HEADING_FAULT_FRAMES = 3;
const UINT32_MAX = 0xffffffff;

function fastWrapRad(a: number): number {
  if (!Number.isFinite(a)) return 0.0;
  const pi = 3.1415926536;
  const twoPi = 6.2831853072;
  let res = a;
  if (res > pi || res < -pi) {
    const k = Math.trunc(res * 0.1591549431 + (res >= 0.0 ? 0.5 : -0.5));
    res -= k * twoPi;
    if (res > pi) res -= twoPi;
    else if (res < -pi) res += twoPi;
  }
  return res;
}

function clampSym(v: number, limit: number): number {
  return Math.max(-limit, Math.min(limit, v));
}

function lockedStopReason(reason: LineStopReason): boolean {
  return (
    reason === LineStopReason.LINE_STOP_FAULT ||
    reason === LineStopReason.LINE_STOP_ENCODER ||
    reason === LineStopReason.LINE_STOP_IMU ||
    reason === LineStopReason.LINE_STOP_TILT
  );
}

/**
 * Exact 1:1 port of src/line_follow.c (stm32-car-lite)
 */
export class LineFollowModel {
  public state: LineState = LineState.LINE_IDLE;
  public stop_reason: LineStopReason = LineStopReason.LINE_STOP_NONE;
  public start_result: LineStartResult = LineStartResult.LINE_START_NONE;
  public heading_source: HeadingSource = HeadingSource.HEADING_IMU;
  public heading_fallback_reason: HeadingFallbackReason =
    HeadingFallbackReason.HEADING_FALLBACK_NONE;
  public heading_fallback_ms = 0;

  public imu_sample_state: HeadingSample = HeadingSample.HEADING_SAMPLE_OK;
  public imu_fault_streak = 0;
  public imu_heading_last_valid = false;
  public imu_heading_last_rad = 0;
  public imu_heading_offset_rad = 0;

  public preset_route_enabled = false;
  public inner_mode: SteerInnerMode = SteerInnerMode.STEER_INNER_LADRC;
  public esc_enabled = Boolean(ESC_ENABLED);
  /** Compile-time SPEED_PROFILE in firmware; runtime-switchable here. */
  public speed_profile_id: number = SPEED_PROFILE;
  private configured_steps: RouteStep[] = [];
  private configured_callback?: (step_index: number) => void;
  private configured_repeat_count?: number;

  public odometry: OdometryModel;
  public route: RoutePlannerModel;
  public speed: SpeedControlModel;
  public braking_slew: BrakingSlewModel;
  public pid: Pid;
  public inner_yaw: SteerInnerLoopModel;
  public esc: EscModel;

  public command: MotorCommand = {
    left_pwm: 0,
    right_pwm: 0,
    left_forward: true,
    right_forward: true,
    standby: false,
  };

  public braking_active = false;
  public braking_origin_cm = 0;
  public braking_accel_cm_s2 = 0;
  public braking_previous_speed_cm_s = 0;
  public braking_accel_min_cm_s2 = 0;
  public braking_required_cm_s2 = 0;
  public braking_reverse_ms = 0;
  public braking_speed_primed = false;
  public braking_imu_used = false;
  public braking_reverse_active = false;
  public braking_imu_sample_valid = false;
  public braking_imu_sample_cm_s2 = 0;

  public have_reliable = false;
  public abnormal = false;
  public start_line_seeking = false;
  public start_seek_ms = 0;
  public start_seek_distance_cm = 0;
  public valid_count = 0;
  public single_line_count = 0;
  public reliable_position = 0;
  public base = 0;
  public correction = 0;
  public left_target_cm_s = 0;
  public right_target_cm_s = 0;
  public hold_heading_rad = 0;
  public abnormal_origin_cm = 0;
  public held_pwm_correction = 0;

  public yaw_rate_rad_s = 0;
  public outer_omega_ref_rad_s = 0;
  public imu_yaw_rate_sample_valid = false;
  public imu_yaw_rate_sample_rad_s = 0;

  public heading_history: HeadingHistorySample[] = [];
  public heading_history_next = 0;
  public heading_history_count = 0;
  public heading_history_last_ms = 0;

  public turn_yaw_rate_rad_s = 0;
  public exit_heading_pending = false;
  public exit_heading_rad = 0;
  public exit_heading_origin_cm = 0;
  public exit_accelerating = false;
  public post_turn_aligning = false;
  public post_turn_align_samples = 0;
  public post_turn_heading_rad = 0;
  public startup_elapsed_s = 0;
  public last_reliable_ms = 0;
  public sample_ms = 0;
  public sample_dt_s = 0;
  public route_state_before_update: RouteState = RouteState.ROUTE_DISABLED;

  public gray_bus_healthy = true;
  public gray_fault_streak = 0;
  public gray_fault_count = 0;
  public gray_fault_since_ms = 0;
  public gray_fault_origin_cm = 0;

  public pure_corner_dir = 0;
  public pure_corner_armed_ms = 0;
  public pure_corner_armed_cm = 0;
  public pure_corner_searching = false;
  public pure_corner_start_ms = 0;
  public pure_corner_start_cm = 0;
  public pure_corner_start_heading_rad = 0;
  public pure_corner_start_speed_cm_s = 0;

  public sample_counts: EncoderCounts = { left: 0, right: 0 };
  public observation: GrayObservation = {
    kind: GrayKind.GRAY_NONE,
    raw_mask: 0,
    line_mask: 0,
    selected_mask: 0,
    white_count: 0,
    region_count: 0,
    position: 0,
    prefilter_mask: 0,
    seam_mask: 0,
  };

  constructor(steps: RouteStep[] = [], presetRouteEnabled?: boolean) {
    this.odometry = new OdometryModel(defaultOdometryCalibration());
    this.route = new RoutePlannerModel();
    this.speed = new SpeedControlModel();
    this.braking_slew = new BrakingSlewModel();
    this.inner_yaw = new SteerInnerLoopModel();
    this.esc = new EscModel();
    this.pid = new Pid({
      kp: OUTER_KP1_RAD_S,
      ki: 0.0,
      kd: OUTER_KD_RAD_S,
      integral_limit: 0.0,
      derivative_tau: OUTER_DERIVATIVE_TAU_S,
    });
    this.init(steps, undefined, presetRouteEnabled);
  }

  public get steer_ladrc(): SteerInnerLoopModel {
    return this.inner_yaw;
  }

  public get heading_hold_active(): boolean {
    return this.state === LineState.LINE_GAP_HOLD;
  }

  public setInnerMode(mode: SteerInnerMode): void {
    this.inner_mode = mode;
  }

  public setEscEnabled(enabled: boolean): void {
    this.esc_enabled = enabled;
    if (!enabled) this.esc.stop();
  }

  /** Select 1 = STABLE, 2 = FAST, 3 = EXTREME (firmware: -DSPEED_PROFILE=n). */
  public setSpeedProfile(id: number): void {
    this.speed_profile_id = speedProfileParams(id, this.esc_enabled).id;
  }

  public get profile(): SpeedProfile {
    return speedProfileParams(this.speed_profile_id, this.esc_enabled);
  }

  public setRepeatCount(count: number): void {
    const normalized = Number.isFinite(count) ? Math.max(0, Math.trunc(count)) : 1;
    this.configured_repeat_count = normalized;
    this.route.repeat_count = normalized;
    if (
      this.preset_route_enabled &&
      this.state === LineState.LINE_IDLE &&
      this.configured_steps.length > 0
    ) {
      this.route.init(
        this.configured_steps,
        this.configured_callback,
        normalized
      );
    }
  }

  public setPresetRouteEnabled(enabled: boolean): void {
    const next = Boolean(enabled);
    this.preset_route_enabled = next;
    if (!next) {
      this.route.state = RouteState.ROUTE_DISABLED;
      this.route.failure = RouteFailure.ROUTE_FAILURE_NONE;
      return;
    }
    this.route.init(
      this.configured_steps,
      this.configured_callback,
      this.configured_repeat_count
    );
    if (
      this.route.valid &&
      this.state !== LineState.LINE_IDLE &&
      this.state !== LineState.LINE_STOPPED
    ) {
      this.route.start(this.odometry.distance_cm, this.sample_ms);
    }
  }

  public setBrakingAccel(valid: boolean, accel_cm_s2: number): void {
    this.braking_imu_sample_valid = valid && Number.isFinite(accel_cm_s2);
    this.braking_imu_sample_cm_s2 = this.braking_imu_sample_valid
      ? accel_cm_s2
      : 0.0;
  }

  public setImuYawRate(valid: boolean, yaw_rate_rad_s: number): void {
    this.imu_yaw_rate_sample_valid = valid && Number.isFinite(yaw_rate_rad_s);
    this.imu_yaw_rate_sample_rad_s = this.imu_yaw_rate_sample_valid
      ? yaw_rate_rad_s
      : 0.0;
  }

  public setGrayHealth(healthy: boolean): void {
    this.gray_bus_healthy = healthy;
  }

  public acknowledgeTilt(): void {
    if (
      this.state === LineState.LINE_STOPPED &&
      this.stop_reason === LineStopReason.LINE_STOP_TILT
    ) {
      this.stop_reason = LineStopReason.LINE_STOP_NONE;
    }
  }

  private headingHistoryReset(): void {
    this.heading_history = new Array(HEADING_HISTORY_CAPACITY)
      .fill(null)
      .map(() => ({ ms: 0, heading_rad: 0 }));
    this.heading_history_next = 0;
    this.heading_history_count = 0;
    this.heading_history_last_ms = 0;
  }

  private headingHistoryPush(now_ms: number, heading_rad: number): void {
    if (!Number.isFinite(heading_rad)) return;
    if (
      this.heading_history_count > 0 &&
      ((now_ms - this.heading_history_last_ms) >>> 0) < 2
    ) {
      return;
    }
    this.heading_history[this.heading_history_next] = {
      ms: now_ms,
      heading_rad,
    };
    this.heading_history_next =
      (this.heading_history_next + 1) % HEADING_HISTORY_CAPACITY;
    if (this.heading_history_count < HEADING_HISTORY_CAPACITY) {
      ++this.heading_history_count;
    }
    this.heading_history_last_ms = now_ms;
  }

  private headingHistoryLookup(now_ms: number, fallback: number): number {
    if (this.heading_history_count === 0) return fallback;
    const oldest_idx =
      this.heading_history_count < HEADING_HISTORY_CAPACITY
        ? 0
        : this.heading_history_next;
    for (let age = 0; age < this.heading_history_count; ++age) {
      const idx =
        (this.heading_history_next + HEADING_HISTORY_CAPACITY - 1 - age) %
        HEADING_HISTORY_CAPACITY;
      const s = this.heading_history[idx];
      if (((now_ms - s.ms) >>> 0) >= HEADING_HOLD_LOOKBACK_MS) {
        return s.heading_rad;
      }
    }
    return this.heading_history[oldest_idx].heading_rad;
  }

  public init(
    steps: RouteStep[] = [],
    callback?: (step_index: number) => void,
    presetRouteEnabled?: boolean,
    repeatCount?: number
  ): void {
    this.state = LineState.LINE_IDLE;
    this.stop_reason = LineStopReason.LINE_STOP_NONE;
    this.start_result = LineStartResult.LINE_START_NONE;
    this.gray_bus_healthy = true;
    this.gray_fault_streak = 0;
    this.gray_fault_count = 0;
    this.gray_fault_since_ms = 0;
    this.gray_fault_origin_cm = 0;
    this.heading_source = HeadingSource.HEADING_IMU;
    this.heading_fallback_reason = HeadingFallbackReason.HEADING_FALLBACK_NONE;
    this.heading_fallback_ms = 0;
    this.imu_sample_state = HeadingSample.HEADING_SAMPLE_OK;
    this.imu_fault_streak = 0;
    this.imu_heading_last_valid = false;
    this.imu_heading_last_rad = 0;
    this.imu_heading_offset_rad = 0;

    this.configured_steps = Array.isArray(steps)
      ? steps.map((s) => ({ ...s }))
      : [];
    this.configured_callback = callback;
    this.configured_repeat_count = repeatCount;

    this.preset_route_enabled =
      presetRouteEnabled !== undefined
        ? presetRouteEnabled
        : this.configured_steps.length > 0;
    if (this.preset_route_enabled) {
      this.route.init(
        this.configured_steps,
        this.configured_callback,
        this.configured_repeat_count
      );
    } else {
      this.route.init([], undefined, this.configured_repeat_count);
      this.route.state = RouteState.ROUTE_DISABLED;
      this.route.valid = false;
      this.route.failure = RouteFailure.ROUTE_FAILURE_NONE;
    }

    this.odometry.init(defaultOdometryCalibration());
    this.speed.reset();
    this.inner_yaw.init();
    this.esc.init();
    this.braking_slew.reset();
    this.pid = new Pid({
      kp: OUTER_KP1_RAD_S,
      ki: 0.0,
      kd: OUTER_KD_RAD_S,
      integral_limit: 0.0,
      derivative_tau: OUTER_DERIVATIVE_TAU_S,
    });

    this.braking_active = false;
    this.braking_origin_cm = 0;
    this.braking_accel_cm_s2 = 0;
    this.braking_previous_speed_cm_s = 0;
    this.braking_accel_min_cm_s2 = 0;
    this.braking_required_cm_s2 = 0;
    this.braking_reverse_ms = 0;
    this.braking_speed_primed = false;
    this.braking_imu_used = false;
    this.braking_reverse_active = false;
    this.braking_imu_sample_valid = false;
    this.braking_imu_sample_cm_s2 = 0;

    this.have_reliable = false;
    this.abnormal = false;
    this.start_line_seeking = false;
    this.start_seek_ms = 0;
    this.start_seek_distance_cm = 0;
    this.valid_count = 0;
    this.single_line_count = 0;
    this.reliable_position = 0;
    this.base = 0;
    this.correction = 0;
    this.left_target_cm_s = 0;
    this.right_target_cm_s = 0;
    this.hold_heading_rad = 0;
    this.abnormal_origin_cm = 0;
    this.held_pwm_correction = 0;
    this.yaw_rate_rad_s = 0;
    this.outer_omega_ref_rad_s = 0;
    this.imu_yaw_rate_sample_valid = false;
    this.imu_yaw_rate_sample_rad_s = 0;
    this.headingHistoryReset();
    this.turn_yaw_rate_rad_s = 0;
    this.exit_heading_pending = false;
    this.exit_heading_rad = 0;
    this.exit_heading_origin_cm = 0;
    this.exit_accelerating = false;
    this.post_turn_aligning = false;
    this.post_turn_align_samples = 0;
    this.post_turn_heading_rad = 0;
    this.startup_elapsed_s = 0;
    this.last_reliable_ms = 0;
    this.sample_ms = 0;
    this.sample_dt_s = 0;
    this.route_state_before_update = this.route.state;

    this.pure_corner_dir = 0;
    this.pure_corner_armed_ms = 0;
    this.pure_corner_armed_cm = 0;
    this.pure_corner_searching = false;
    this.pure_corner_start_ms = 0;
    this.pure_corner_start_cm = 0;
    this.pure_corner_start_heading_rad = 0;
    this.pure_corner_start_speed_cm_s = 0;

    this.sample_counts = { left: 0, right: 0 };
    this.observation = {
      kind: GrayKind.GRAY_NONE,
      raw_mask: 0,
      line_mask: 0,
      selected_mask: 0,
      white_count: 0,
      region_count: 0,
      position: 0,
      prefilter_mask: 0,
      seam_mask: 0,
    };
    this.command = {
      left_pwm: 0,
      right_pwm: 0,
      left_forward: true,
      right_forward: true,
      standby: false,
    };
  }

  public stop(reason: LineStopReason): void {
    this.state = LineState.LINE_STOPPED;
    if (!lockedStopReason(this.stop_reason)) this.stop_reason = reason;
    this.command = {
      left_pwm: 0,
      right_pwm: 0,
      left_forward: true,
      right_forward: true,
      standby: false,
    };
    this.left_target_cm_s = 0;
    this.right_target_cm_s = 0;
    this.base = 0;
    this.correction = 0;
    this.yaw_rate_rad_s = 0;
    this.outer_omega_ref_rad_s = 0;
    this.imu_yaw_rate_sample_valid = false;
    this.exit_accelerating = false;
    this.post_turn_aligning = false;
    this.post_turn_align_samples = 0;
    this.post_turn_heading_rad = 0;
    this.held_pwm_correction = 0;
    this.have_reliable = false;
    this.abnormal = false;
    this.start_line_seeking = false;
    this.start_seek_distance_cm = 0;
    this.valid_count = 0;
    this.single_line_count = 0;
    this.gray_fault_streak = 0;
    this.pure_corner_dir = 0;
    this.pure_corner_searching = false;
    this.pure_corner_start_speed_cm_s = 0;
    this.headingHistoryReset();
    this.pid.reset();
    this.inner_yaw.reset();
    this.speed.reset();
    this.braking_slew.reset();
    this.esc.stop();
    if (reason !== LineStopReason.LINE_STOP_ROUTE_COMPLETE) {
      this.route.stop_pending = false;
    }
  }

  private startAllowed(): boolean {
    if (lockedStopReason(this.stop_reason)) {
      this.start_result = LineStartResult.LINE_START_REJECTED_FAULT;
      return false;
    }
    if (!this.gray_bus_healthy) {
      this.start_result = LineStartResult.LINE_START_REJECTED_LINE;
      return false;
    }
    return true;
  }

  private routeOwnsGrayLoss(): boolean {
    if (!this.preset_route_enabled) return false;
    const s = this.route.state;
    return (
      s === RouteState.ROUTE_BRAKING ||
      s === RouteState.ROUTE_RECOVERING ||
      s === RouteState.ROUTE_EXECUTING ||
      s === RouteState.ROUTE_CLEARING ||
      ((s === RouteState.ROUTE_FOLLOW || s === RouteState.ROUTE_CANDIDATE) &&
        (this.route.isInsStraightPush() || this.route.isInsHexagonArc()))
    );
  }

  private passageHeading(fallback: number): number {
    return this.exit_heading_pending &&
      Math.abs(fastWrapRad(this.exit_heading_rad - this.odometry.heading_rad)) <=
        JUNCTION_SETTLE_BAND_RAD
      ? this.exit_heading_rad
      : fallback;
  }

  private nextBase(base: number, rise: number, dt: number): number {
    const fraction = Math.min(
      1.0,
      (this.startup_elapsed_s + dt) / STARTUP_RAMP_TIME_S
    );
    return Math.min(base * fraction, this.base + rise * dt);
  }

  private targetRise(): number {
    if (this.preset_route_enabled && TURN_EXIT_ACCEL_ENABLED) {
      if (
        this.post_turn_aligning &&
        (this.route.state !== RouteState.ROUTE_CLEARING ||
          this.route.passing_junction)
      ) {
        return POST_TURN_SLOW_ACCEL_CM_S2;
      }
      if (
        this.exit_accelerating &&
        this.route.state !== RouteState.ROUTE_CLEARING
      ) {
        return TURN_EXIT_ACCEL_CM_S2;
      }
    }
    return TARGET_RISE_CM_S2;
  }

  private postTurnExpectedHeading(): number {
    return this.post_turn_heading_rad;
  }

  private postTurnLineCentered(obs: GrayObservation): boolean {
    return (
      routeIsNarrowLine(obs) &&
      obs.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
      !routeGrayShowsBranch(obs) &&
      Math.abs(obs.position) <= POST_TURN_CENTER_LIMIT
    );
  }

  private postTurnFrameAligned(
    obs: GrayObservation,
    ref_heading: number
  ): boolean {
    const heading_ok =
      Math.abs(fastWrapRad(ref_heading - this.odometry.heading_rad)) <=
        POST_TURN_ALIGNED_HEADING_RAD &&
      Math.abs(this.turn_yaw_rate_rad_s) <= POST_TURN_ALIGNED_YAW_RATE_RAD_S;
    return heading_ok && this.postTurnLineCentered(obs);
  }

  private targets(base: number, correction: number, dt: number): void {
    this.base = this.nextBase(base, this.targetRise(), dt);
    if (this.base >= base) this.exit_accelerating = false;
    this.startup_elapsed_s = Math.min(
      STARTUP_RAMP_TIME_S,
      this.startup_elapsed_s + dt
    );
    if (!Number.isFinite(correction)) correction = 0.0;
    this.left_target_cm_s = Math.max(
      0.0,
      Math.min(WHEEL_TARGET_MAX_CM_S, this.base + correction)
    );
    this.right_target_cm_s = Math.max(
      0.0,
      Math.min(WHEEL_TARGET_MAX_CM_S, this.base - correction)
    );
    this.correction = 0.5 * (this.left_target_cm_s - this.right_target_cm_s);
  }

  private nextOuter(outer: number, dt: number): number {
    const previous = Math.max(this.left_target_cm_s, this.right_target_cm_s);
    const fraction = Math.min(
      1.0,
      (this.startup_elapsed_s + dt) / STARTUP_RAMP_TIME_S
    );
    return Math.min(
      WHEEL_TARGET_MAX_CM_S,
      outer * fraction,
      previous + this.targetRise() * dt
    );
  }

  private outerTargets(outer: number, correction: number, dt: number): void {
    const requested_outer = outer;
    outer = this.nextOuter(outer, dt);
    if (this.state === LineState.LINE_TRACKING) {
      const measured = Math.max(
        0.0,
        this.odometry.left_speed_cm_s,
        this.odometry.right_speed_cm_s
      );
      outer = Math.min(outer, measured + TRACKING_SPEED_LEAD_CM_S);
    }
    if (outer >= requested_outer) this.exit_accelerating = false;
    correction = clampSym(correction, outer * 0.5);
    const mean = outer - Math.abs(correction);
    this.left_target_cm_s = mean + correction;
    this.right_target_cm_s = mean - correction;
    if (
      this.state !== LineState.LINE_TRACKING &&
      Math.abs(correction) >= STEERING_FEEDBACK_MIN_HALF_CM_S &&
      outer > 0.0
    ) {
      const measured =
        correction > 0.0
          ? this.odometry.left_speed_cm_s
          : this.odometry.right_speed_cm_s;
      let inner =
        correction > 0.0 ? this.right_target_cm_s : this.left_target_cm_s;
      if (measured >= STEERING_FEEDBACK_MIN_CM_S && measured < outer) {
        inner = Math.min(inner, (measured * inner) / outer);
        if (correction > 0.0) this.right_target_cm_s = inner;
        else this.left_target_cm_s = inner;
      }
    }
    this.base = 0.5 * (this.left_target_cm_s + this.right_target_cm_s);
    this.correction = 0.5 * (this.left_target_cm_s - this.right_target_cm_s);
    this.startup_elapsed_s = Math.min(
      STARTUP_RAMP_TIME_S,
      this.startup_elapsed_s + dt
    );
  }

  private turnTargets(outer: number, correction: number, dt: number): void {
    const requested = outer;
    outer = this.nextOuter(outer, dt);
    if (outer >= requested) this.exit_accelerating = false;
    correction = clampSym(correction, 0.5 * outer);
    const mean = outer - Math.abs(correction);
    this.left_target_cm_s = mean + correction;
    this.right_target_cm_s = mean - correction;
    this.base = 0.5 * (this.left_target_cm_s + this.right_target_cm_s);
    this.correction = 0.5 * (this.left_target_cm_s - this.right_target_cm_s);
    this.startup_elapsed_s = Math.min(
      STARTUP_RAMP_TIME_S,
      this.startup_elapsed_s + dt
    );
  }

  private straightTargets(base: number, correction: number, dt: number): void {
    this.targets(base, 0.0, dt);
    this.left_target_cm_s = Math.max(
      0.0,
      Math.min(WHEEL_TARGET_MAX_CM_S, this.base + correction)
    );
    this.right_target_cm_s = Math.max(
      0.0,
      Math.min(WHEEL_TARGET_MAX_CM_S, this.base - correction)
    );
    this.correction = 0.5 * (this.left_target_cm_s - this.right_target_cm_s);
    this.base = 0.5 * (this.left_target_cm_s + this.right_target_cm_s);
  }

  private computeTrackingSteering(
    position: number,
    base_speed: number,
    half_limit: number,
    dt: number
  ): { success: boolean; output: number } {
    const v_ref = Math.max(
      base_speed,
      this.odometry.left_speed_cm_s,
      this.odometry.right_speed_cm_s
    );
    let quad_scale =
      OUTER_CURVE_SPEED_REF_CM_S > 1.0
        ? v_ref / OUTER_CURVE_SPEED_REF_CM_S
        : 1.0;
    if (quad_scale < 1.0) quad_scale = 1.0;
    if (quad_scale > OUTER_CURVE_SPEED_MAX_SCALE) {
      quad_scale = OUTER_CURVE_SPEED_MAX_SCALE;
    }
    const outerRes = steerOuterPdUpdate(
      this.pid,
      OUTER_KP1_RAD_S,
      OUTER_KP2_RAD_S,
      OUTER_KD_RAD_S,
      OUTER_DERIVATIVE_TAU_S,
      position,
      quad_scale,
      dt,
      OUTER_MAX_YAW_RATE_RAD_S
    );
    if (!outerRes.success) return { success: false, output: 0.0 };
    const fwd =
      0.5 * (this.odometry.left_speed_cm_s + this.odometry.right_speed_cm_s);
    let omega_ref = outerRes.output;
    /* Pure-pursuit curvature feedforward for |position| > 1 in pure line-follow:
     * gives speed-proportional turning authority as soon as the bar sees a curve,
     * while leaving straight-line tracking (|pos| <= 1) completely undisturbed. */
    const preview_thresh = this.preset_route_enabled ? 2.5 : 1.0;
    const preview_ok =
      !this.preset_route_enabled ||
      (this.route.state === RouteState.ROUTE_FOLLOW &&
        !this.route.search_pending &&
        !this.route.arc_just_exited);
    if (preview_ok && Math.abs(position) > preview_thresh && fwd > 20.0) {
      const blend = Math.min(1.0, Math.abs(position) - preview_thresh);
      const kappa = linePreviewCurvature(position);
      const sign = position >= 0.0 ? 1.0 : -1.0;
      omega_ref = clampSym(
        omega_ref + 0.85 * blend * sign * fwd * kappa,
        OUTER_MAX_YAW_RATE_RAD_S
      );
    }
    this.outer_omega_ref_rad_s = omega_ref;
    return steerInnerUpdate(
      this.inner_yaw,
      omega_ref,
      this.yaw_rate_rad_s,
      fwd,
      this.heading_source === HeadingSource.HEADING_IMU,
      dt,
      half_limit,
      this.inner_mode
    );
  }

  private computeHeadingHoldSteering(
    target_heading: number,
    cross_err_cm: number,
    base_speed: number,
    dt: number
  ): { success: boolean; output: number } {
    const heading_err = fastWrapRad(target_heading - this.odometry.heading_rad);
    let omega_ref = HEADING_HOLD_KP_RAD_S_PER_RAD * heading_err;
    if (cross_err_cm !== 0.0) {
      omega_ref -=
        (JUNCTION_CROSS_KP / Math.max(STEER_YAW_FF_CM_S_PER_RAD_S, 1.0)) *
        cross_err_cm;
    }
    omega_ref = clampSym(omega_ref, HEADING_HOLD_MAX_YAW_RATE_RAD_S);
    this.outer_omega_ref_rad_s = omega_ref;
    const fwd =
      0.5 * (this.odometry.left_speed_cm_s + this.odometry.right_speed_cm_s);
    return steerInnerUpdate(
      this.inner_yaw,
      omega_ref,
      this.yaw_rate_rad_s,
      fwd,
      this.heading_source === HeadingSource.HEADING_IMU,
      dt,
      0.5 * Math.max(base_speed, 1.0),
      this.inner_mode
    );
  }

  public update(
    observation: GrayObservation,
    counts: EncoderCounts,
    now_ms: number,
    dt: number,
    start_request: boolean,
    imu_valid = true,
    imu_heading_rad = 0.0
  ): void {
    this.updateHeadingSample(
      observation,
      counts,
      now_ms,
      dt,
      start_request,
      imu_valid
        ? HeadingSample.HEADING_SAMPLE_OK
        : HeadingSample.HEADING_SAMPLE_FAULT_DATA,
      imu_heading_rad
    );
  }

  public updateHeadingSample(
    observation: GrayObservation,
    counts: EncoderCounts,
    now_ms: number,
    dt: number,
    start_request: boolean,
    imu_sample: HeadingSample,
    imu_heading_rad: number
  ): void {
    let obs = observation;
    this.sample_ms = now_ms;
    this.sample_dt_s = dt;
    this.observation = obs;
    this.sample_counts = { ...counts };
    this.route_state_before_update = this.route.state;
    if (start_request) {
      this.start_result = LineStartResult.LINE_START_ALREADY_RUNNING;
    }

    if (
      !Number.isFinite(dt) ||
      dt <= 0.0 ||
      dt > CONTROL_MAX_INTERVAL_MS / 1000.0 ||
      (obs.kind !== GrayKind.GRAY_VALID &&
        obs.kind !== GrayKind.GRAY_NONE &&
        obs.kind !== GrayKind.GRAY_AMBIGUOUS) ||
      (obs.kind === GrayKind.GRAY_VALID &&
        (!Number.isFinite(obs.position) || Math.abs(obs.position) > 7.0))
    ) {
      this.stop(LineStopReason.LINE_STOP_FAULT);
      if (start_request) {
        this.start_result = LineStartResult.LINE_START_REJECTED_FAULT;
      }
      return;
    }

    let gray_bus_fault_expired = false;
    if (!this.gray_bus_healthy) {
      if (this.gray_fault_count < UINT32_MAX) ++this.gray_fault_count;
      if (this.gray_fault_streak < 0xff) ++this.gray_fault_streak;
      if (this.gray_fault_streak === GRAY_BUS_FAULT_CONFIRM_FRAMES) {
        this.gray_fault_since_ms = now_ms;
        this.gray_fault_origin_cm = this.odometry.distance_cm;
      }
      obs = {
        kind: GrayKind.GRAY_NONE,
        raw_mask: obs.raw_mask,
        line_mask: 0,
        selected_mask: 0,
        white_count: 0,
        region_count: 0,
        position: 0,
        prefilter_mask: 0,
        seam_mask: 0,
      };
      this.observation = obs;
      if (
        this.gray_fault_streak >= GRAY_BUS_FAULT_CONFIRM_FRAMES &&
        (((now_ms - this.gray_fault_since_ms) >>> 0) >=
          GRAY_BUS_FAULT_TIMEOUT_MS ||
          Math.abs(this.odometry.distance_cm - this.gray_fault_origin_cm) >=
            INTERFERENCE_MAX_DISTANCE_CM)
      ) {
        gray_bus_fault_expired = true;
      }
    } else {
      this.gray_fault_streak = 0;
    }

    if (
      gray_bus_fault_expired &&
      this.state !== LineState.LINE_IDLE &&
      this.state !== LineState.LINE_STOPPED
    ) {
      this.stop(LineStopReason.LINE_STOP_FAULT);
      return;
    }

    if (!this.odometry.ready) {
      if (start_request) {
        this.stop(LineStopReason.LINE_STOP_CALIBRATION);
        this.start_result = LineStartResult.LINE_START_REJECTED_CALIBRATION;
      }
      return;
    }

    let sample = imu_sample;
    if (
      sample === HeadingSample.HEADING_SAMPLE_OK &&
      !Number.isFinite(imu_heading_rad)
    ) {
      sample = HeadingSample.HEADING_SAMPLE_FAULT_DATA;
    }
    let imu_heading_used = imu_heading_rad;
    if (this.heading_source === HeadingSource.HEADING_IMU) {
      this.imu_sample_state = sample;
      if (sample === HeadingSample.HEADING_SAMPLE_OK) {
        this.imu_heading_last_rad = imu_heading_rad;
        this.imu_heading_last_valid = true;
        this.imu_fault_streak = 0;
      } else if (sample === HeadingSample.HEADING_SAMPLE_STALE) {
        if (this.imu_heading_last_valid) {
          imu_heading_used = this.imu_heading_last_rad;
        }
      } else {
        if (this.imu_fault_streak < 0xff) ++this.imu_fault_streak;
        if (this.imu_heading_last_valid) {
          imu_heading_used = this.imu_heading_last_rad;
        }
        const needed =
          sample === HeadingSample.HEADING_SAMPLE_FAULT_I2C &&
          this.imu_heading_last_valid
            ? MPU6050_HEADING_FAULT_FRAMES
            : 1;
        if (this.imu_fault_streak >= needed) {
          this.heading_source = HeadingSource.HEADING_ENCODER;
          this.heading_fallback_reason = !this.odometry.primed
            ? HeadingFallbackReason.HEADING_FALLBACK_STARTUP
            : sample === HeadingSample.HEADING_SAMPLE_FAULT_I2C
            ? HeadingFallbackReason.HEADING_FALLBACK_I2C
            : HeadingFallbackReason.HEADING_FALLBACK_DATA;
          this.heading_fallback_ms = now_ms;
        }
      }
    }

    const previous_heading = this.odometry.heading_rad;
    const heading_primed = this.odometry.primed;
    if (
      !this.odometry.updateWithHeading(
        counts,
        dt,
        this.heading_source === HeadingSource.HEADING_IMU,
        imu_heading_used - this.imu_heading_offset_rad
      )
    ) {
      this.stop(LineStopReason.LINE_STOP_ENCODER);
      if (start_request) {
        this.start_result = LineStartResult.LINE_START_REJECTED_FAULT;
      }
      return;
    }

    if (this.start_line_seeking) {
      this.start_seek_distance_cm += Math.abs(this.odometry.distance_cm);
      this.odometry.distance_cm = 0.0;
      this.odometry.left_distance_cm = 0.0;
      this.odometry.right_distance_cm = 0.0;
      this.odometry.sensor_distance_cm = 0.0;
      this.odometry.x_cm = 0.0;
      this.odometry.y_cm = 0.0;
      const c_h = Math.cos(this.odometry.heading_rad);
      const s_h = Math.sin(this.odometry.heading_rad);
      this.odometry.sensor_x_cm = GRAY_FORWARD_OFFSET_CM * c_h;
      this.odometry.sensor_y_cm = GRAY_FORWARD_OFFSET_CM * s_h;
    }

    if (heading_primed) {
      const rate = (this.odometry.heading_rad - previous_heading) / dt;
      const alpha = dt / (JUNCTION_YAW_FILTER_TAU_S + dt);
      this.turn_yaw_rate_rad_s += alpha * (rate - this.turn_yaw_rate_rad_s);
      if (this.heading_source === HeadingSource.HEADING_IMU) {
        if (this.imu_yaw_rate_sample_valid) {
          this.yaw_rate_rad_s = this.imu_yaw_rate_sample_rad_s;
        } else if (sample !== HeadingSample.HEADING_SAMPLE_STALE) {
          this.yaw_rate_rad_s = rate;
        }
      } else {
        const enc_alpha = dt / (0.006 + dt);
        this.yaw_rate_rad_s += enc_alpha * (rate - this.yaw_rate_rad_s);
      }
    } else if (
      this.heading_source === HeadingSource.HEADING_IMU &&
      this.imu_yaw_rate_sample_valid
    ) {
      this.yaw_rate_rad_s = this.imu_yaw_rate_sample_rad_s;
    }
    this.imu_yaw_rate_sample_valid = false;

    const opposite_search_edge =
      this.pure_corner_searching &&
      obs.kind === GrayKind.GRAY_VALID &&
      obs.position * this.pure_corner_dir <= -5.0;
    const narrow = routeIsNarrowLine(obs) && !opposite_search_edge;
    if (narrow) {
      if (this.valid_count < LINE_CONFIRM_SAMPLES) ++this.valid_count;
    } else {
      this.valid_count = 0;
    }
    if (routeIsNarrowLine(obs)) {
      if (this.single_line_count < LINE_CONFIRM_SAMPLES) {
        ++this.single_line_count;
      }
    } else {
      this.single_line_count = 0;
    }
    const stable =
      this.valid_count >= LINE_CONFIRM_SAMPLES && this.gray_bus_healthy;
    const start_stable =
      this.single_line_count >= LINE_CONFIRM_SAMPLES && this.gray_bus_healthy;

    if (
      this.state === LineState.LINE_IDLE ||
      this.state === LineState.LINE_STOPPED
    ) {
      if (!start_request || !this.startAllowed()) return;
      if (this.preset_route_enabled) {
        if (!this.route.valid) {
          this.stop(LineStopReason.LINE_STOP_ROUTE);
          this.start_result = LineStartResult.LINE_START_REJECTED_ROUTE;
          return;
        }
        this.imu_heading_offset_rad =
          this.heading_source === HeadingSource.HEADING_IMU &&
          (sample === HeadingSample.HEADING_SAMPLE_OK ||
            sample === HeadingSample.HEADING_SAMPLE_STALE) &&
          Number.isFinite(imu_heading_used)
            ? imu_heading_used
            : 0.0;
        this.odometry.heading_rad = 0.0;
        this.odometry.x_cm = 0.0;
        this.odometry.y_cm = 0.0;
        this.odometry.sensor_x_cm = GRAY_FORWARD_OFFSET_CM;
        this.odometry.sensor_y_cm = 0.0;
        if (!start_stable) {
          this.odometry.distance_cm = 0.0;
          this.odometry.left_distance_cm = 0.0;
          this.odometry.right_distance_cm = 0.0;
          this.odometry.sensor_distance_cm = 0.0;
        }
        this.route.start(this.odometry.distance_cm, now_ms);
      } else if (!start_stable) {
        this.odometry.distance_cm = 0.0;
        this.odometry.left_distance_cm = 0.0;
        this.odometry.right_distance_cm = 0.0;
        this.odometry.sensor_distance_cm = 0.0;
        this.odometry.x_cm = 0.0;
        this.odometry.y_cm = 0.0;
      }
      this.start_result = LineStartResult.LINE_START_ACCEPTED;
      this.start_line_seeking = !start_stable;
      this.start_seek_ms = now_ms;
      this.start_seek_distance_cm = 0.0;
      this.hold_heading_rad = this.odometry.heading_rad;
      this.state = this.start_line_seeking
        ? LineState.LINE_GAP_HOLD
        : LineState.LINE_TRACKING;
      this.stop_reason = LineStopReason.LINE_STOP_NONE;
      this.last_reliable_ms = now_ms;
      this.have_reliable = start_stable;
      this.abnormal = false;
      this.base = 0.0;
      this.startup_elapsed_s = 0.0;
      this.braking_slew.reset();
      this.braking_active = false;
      this.braking_speed_primed = false;
      this.braking_reverse_ms = 0;
      this.braking_reverse_active = false;
      this.braking_required_cm_s2 = 0.0;
      this.braking_accel_cm_s2 = 0.0;
      this.braking_accel_min_cm_s2 = 0.0;
      this.turn_yaw_rate_rad_s = 0.0;
      this.yaw_rate_rad_s = 0.0;
      this.outer_omega_ref_rad_s = 0.0;
      this.pure_corner_dir = 0;
      this.pure_corner_armed_ms = now_ms;
      this.pure_corner_armed_cm = this.odometry.distance_cm;
      this.pure_corner_searching = false;
      this.headingHistoryReset();
      this.pid.reset();
      this.inner_yaw.reset();
      this.speed.reset();
      this.esc.stop();
    }

    if (this.start_line_seeking) {
      if (narrow && stable) {
        this.start_line_seeking = false;
        this.have_reliable = true;
        this.last_reliable_ms = now_ms;
        this.reliable_position = obs.position;
        this.abnormal = false;
        this.braking_active = false;
        this.braking_speed_primed = false;
        this.braking_reverse_ms = 0;
        this.braking_reverse_active = false;
        this.headingHistoryReset();
        this.pid.reset();
        if (this.preset_route_enabled) {
          this.route.start(this.odometry.distance_cm, now_ms);
        }
      } else {
        if (
          (Boolean(LOST_LINE_STOP_ENABLED) || this.preset_route_enabled) &&
          (((now_ms - this.start_seek_ms) >>> 0) >= START_LINE_SEEK_TIMEOUT_MS ||
            this.start_seek_distance_cm >= START_LINE_SEEK_MAX_CM)
        ) {
          this.stop(LineStopReason.LINE_STOP_LOST);
          return;
        }
        this.state = LineState.LINE_GAP_HOLD;
        this.abnormal = false;
        const seek_profile = this.profile;
        const launch_speed = Math.min(
          this.preset_route_enabled
            ? this.route.cruiseSpeed()
            : seek_profile.line_speed_cm_s,
          seek_profile.hold_speed_cm_s
        );
        const holdRes = this.computeHeadingHoldSteering(
          this.hold_heading_rad,
          0.0,
          launch_speed,
          dt
        );
        if (!holdRes.success) {
          this.stop(LineStopReason.LINE_STOP_FAULT);
          return;
        }
        this.outerTargets(launch_speed, holdRes.output, dt);
        this.speed.traction_accel_cm_s2 = this.preset_route_enabled
          ? 0.0
          : seek_profile.traction_accel_cm_s2;
        const speedRes = this.speed.updateDecel(
          this.left_target_cm_s,
          this.right_target_cm_s,
          this.odometry.left_speed_cm_s,
          this.odometry.right_speed_cm_s,
          dt,
          false,
          false
        );
        if (!speedRes.success) {
          this.stop(LineStopReason.LINE_STOP_ENCODER);
          return;
        }
        this.command = speedRes.command;
        if (this.esc_enabled) {
          this.esc.update(
            true,
            this.recommendedEscThrottle(),
            ESC_PRECHARGE_THROTTLE,
            ESC_PRECHARGE_TIME_S,
            ESC_SLEW_PER_S,
            dt
          );
        } else {
          this.esc.stop();
        }
        return;
      }
    }

    const bar_hold_loss =
      this.preset_route_enabled &&
      this.route.bar_hold_state !== RouteBarHoldState.ROUTE_BAR_HOLD_NONE &&
      this.route.bar_hold_index === this.route.index;
    const pose_bounded_loss =
      (this.route.pose_mode || bar_hold_loss) &&
      (this.route.state === RouteState.ROUTE_FOLLOW ||
        this.route.state === RouteState.ROUTE_CANDIDATE);
    const after_hexagon =
      this.preset_route_enabled &&
      this.route.pose_mode &&
      this.route.index > 0 &&
      this.route.steps[this.route.index - 1].action === Action.HEXAGON &&
      (this.route.state === RouteState.ROUTE_FOLLOW ||
        this.route.state === RouteState.ROUTE_CANDIDATE);
    let lost_ms = pose_bounded_loss
      ? POSE_BOUNDED_LOSS_MS
      : this.pure_corner_searching
      ? PURE_CORNER_SEARCH_TIMEOUT_MS
      : INTERFERENCE_TIMEOUT_MS;
    let lost_cm = pose_bounded_loss
      ? POSE_BOUNDED_LOSS_CM
      : this.pure_corner_searching
      ? PURE_CORNER_SEARCH_MAX_CM
      : INTERFERENCE_MAX_DISTANCE_CM;
    if (after_hexagon) {
      const row_len =
        this.route.index < this.route.count
          ? this.route.steps[this.route.index].segment_length_cm
          : 0.0;
      lost_cm = Math.max(
        lost_cm,
        row_len + ROUTE_WAYPOINT_MARGIN_CM + 10.0
      );
      const row_ms = Math.trunc((lost_cm / 10.0) * 1000.0);
      if (row_ms > lost_ms) lost_ms = row_ms;
    }
    const gray_loss_expired =
      (Boolean(LOST_LINE_STOP_ENABLED) || this.preset_route_enabled) &&
      this.abnormal &&
      (((now_ms - this.last_reliable_ms) >>> 0) >= lost_ms ||
        Math.abs(this.odometry.distance_cm - this.abnormal_origin_cm) >=
          lost_cm);

    const pure_corner_overturned =
      (Boolean(LOST_LINE_STOP_ENABLED) || this.preset_route_enabled) &&
      this.pure_corner_searching &&
      Math.abs(
        this.odometry.heading_rad - this.pure_corner_start_heading_rad
      ) >= PURE_CORNER_SEARCH_MAX_TURN_RAD;
    if (!this.preset_route_enabled) {
      if (gray_loss_expired || pure_corner_overturned) {
        this.stop(LineStopReason.LINE_STOP_LOST);
        return;
      }
    }

    let previous_route = this.route.state;
    let active_is_turn = false;
    let step: RouteStep | undefined;
    let planning_step: RouteStep | undefined;
    let raw_cruise_speed = 0.0;
    const profile = this.profile;
    let base_speed = profile.line_speed_cm_s;
    let entry_speed_limit = 0.0;
    let planning_entry_speed = 0.0;
    let navigation_wheel_cap = WHEEL_TARGET_MAX_CM_S;
    let envelope_cap = 0.0;
    let arc_settle_decel = false;

    if (this.preset_route_enabled) {
      const route_owned_gray_loss = this.routeOwnsGrayLoss();
      previous_route = this.route.state;
      const previous_index = this.route.index;
      const previous_exit_axis = this.route.turnExitHeadingRad();
      const right_angle_handoff =
        previous_route === RouteState.ROUTE_EXECUTING &&
        !this.route.passing_junction &&
        this.route.steps[previous_index].action !== Action.HEXAGON &&
        Math.abs(
          Math.abs(this.route.turnTargetRad()) - JUNCTION_TURN_TARGET_RAD
        ) < 0.0001;
      const completing_turn =
        previous_route === RouteState.ROUTE_CLEARING &&
        !this.route.passing_junction &&
        this.route.currentAction() !== Action.STRAIGHT &&
        !routeActionIsFork(this.route.currentAction());

      this.route.setSpeed(
        this.odometry.left_speed_cm_s,
        this.odometry.right_speed_cm_s
      );
      {
        const start_h = this.route.start_heading_rad;
        const cos_h = Math.cos(start_h);
        const sin_h = Math.sin(start_h);
        const axle_x =
          this.route.start_x_cm +
          this.odometry.x_cm * cos_h -
          this.odometry.y_cm * sin_h;
        const axle_y =
          this.route.start_y_cm +
          this.odometry.x_cm * sin_h +
          this.odometry.y_cm * cos_h;
        this.route.updatePose(
          obs,
          this.odometry.distance_cm,
          this.odometry.heading_rad,
          now_ms,
          axle_x,
          axle_y
        );
      }

      if (
        (gray_loss_expired || pure_corner_overturned) &&
        !route_owned_gray_loss &&
        !this.routeOwnsGrayLoss()
      ) {
        this.stop(LineStopReason.LINE_STOP_LOST);
        return;
      }
      const passing_corner_escape =
        this.route.state === RouteState.ROUTE_CLEARING &&
        this.route.passing_junction &&
        !this.route.search_pending &&
        !bar_hold_loss &&
        !this.route.arc_just_exited &&
        this.gray_bus_healthy &&
        obs.kind === GrayKind.GRAY_NONE &&
        this.pure_corner_dir !== 0 &&
        ((now_ms - this.pure_corner_armed_ms) >>> 0) <= PURE_CORNER_MEMORY_MS &&
        Math.abs(this.odometry.distance_cm - this.pure_corner_armed_cm) <=
          PURE_CORNER_MEMORY_CM;
      if (passing_corner_escape) {
        this.route.state = RouteState.ROUTE_FOLLOW;
        this.route.passing_junction = false;
        this.route.exit_count = 0;
        this.route.exit_candidate_pending = false;
      }

      if (
        this.route.state !== RouteState.ROUTE_FOLLOW &&
        this.route.state !== RouteState.ROUTE_CANDIDATE &&
        !(this.route.state === RouteState.ROUTE_CLEARING && this.route.passing_junction)
      ) {
        this.pure_corner_searching = false;
        this.pure_corner_dir = 0;
      } else if (
        !this.route.search_pending &&
        !bar_hold_loss &&
        !this.route.arc_just_exited &&
        this.gray_bus_healthy &&
        obs.kind !== GrayKind.GRAY_NONE
      ) {
        const cue = cornerCueDirection(obs.line_mask, obs.white_count);
        if ((obs.kind === GrayKind.GRAY_VALID && obs.position >= 3.5) || cue > 0) {
          this.pure_corner_dir = 1;
          this.pure_corner_armed_ms = now_ms;
          this.pure_corner_armed_cm = this.odometry.distance_cm;
        } else if ((obs.kind === GrayKind.GRAY_VALID && obs.position <= -3.5) || cue < 0) {
          this.pure_corner_dir = -1;
          this.pure_corner_armed_ms = now_ms;
          this.pure_corner_armed_cm = this.odometry.distance_cm;
        } else if (
          obs.kind === GrayKind.GRAY_VALID &&
          stable &&
          Math.abs(obs.position) <= 1.5 &&
          obs.white_count <= GRAY_CENTER_CLEAR_MAX_WIDTH &&
          Math.abs(this.odometry.distance_cm - this.pure_corner_armed_cm) >
            PURE_CORNER_CLEAR_CM
        ) {
          this.pure_corner_dir = 0;
        }
      }

      if (
        this.route.state === RouteState.ROUTE_EXECUTING &&
        !this.route.passing_junction &&
        previous_route !== RouteState.ROUTE_EXECUTING
      ) {
        this.exit_heading_pending = false;
      }
      if (right_angle_handoff && this.route.state === RouteState.ROUTE_CLEARING) {
        this.exit_heading_rad = previous_exit_axis;
        this.exit_heading_origin_cm = this.odometry.distance_cm;
        this.exit_heading_pending = true;
      }

      const active_action = this.route.currentAction();
      active_is_turn =
        active_action !== Action.STRAIGHT && !routeActionIsFork(active_action);
      if (
        previous_route !== RouteState.ROUTE_EXECUTING &&
        this.route.state === RouteState.ROUTE_EXECUTING &&
        !this.route.passing_junction &&
        active_action === Action.STRAIGHT
      ) {
        this.hold_heading_rad = this.headingHistoryLookup(
          now_ms,
          this.route.entry_heading
        );
      }
      if (
        previous_route === RouteState.ROUTE_EXECUTING &&
        this.route.state === RouteState.ROUTE_CLEARING &&
        !this.route.passing_junction &&
        active_is_turn
      ) {
        this.post_turn_heading_rad =
          this.route.steps[previous_index].action === Action.HEXAGON ||
          (this.route.steps[previous_index].corner_arc_enabled &&
            this.route.line_exit_confirmed)
            ? this.route.line_exit_heading_rad
            : previous_exit_axis;
        this.post_turn_align_samples = 0;
        this.post_turn_aligning = false;
        this.exit_accelerating = false;
      }

      if (
        this.route.state === RouteState.ROUTE_CLEARING &&
        !this.route.passing_junction &&
        active_is_turn
      ) {
        const ref_h = this.postTurnExpectedHeading();
        if (this.postTurnFrameAligned(obs, ref_h)) {
          if (this.post_turn_align_samples < LINE_CONFIRM_SAMPLES) {
            ++this.post_turn_align_samples;
          }
        } else {
          this.post_turn_align_samples = 0;
        }
      } else if (
        completing_turn &&
        this.route.index !== previous_index &&
        this.route.state !== RouteState.ROUTE_EXECUTING &&
        this.route.state !== RouteState.ROUTE_BRAKING &&
        this.route.state !== RouteState.ROUTE_RECOVERING &&
        this.route.state !== RouteState.ROUTE_FAILED &&
        this.route.state !== RouteState.ROUTE_FINISHED
      ) {
        if (
          this.route.state === RouteState.ROUTE_FOLLOW &&
          !this.route.barHoldActive(this.odometry.distance_cm)
        ) {
          const ref_h = this.postTurnExpectedHeading();
          const settled_straight =
            this.odometry.distance_cm - this.route.origin_cm >= 30.0 &&
            routeIsNarrowLine(obs) &&
            obs.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
            !routeGrayShowsBranch(obs) &&
            Math.abs(obs.position) <= POST_TURN_CENTER_LIMIT &&
            Math.abs(this.yaw_rate_rad_s) <= POST_TURN_ALIGNED_YAW_RATE_RAD_S;
          if (this.postTurnFrameAligned(obs, ref_h) || settled_straight) {
            if (this.post_turn_align_samples < LINE_CONFIRM_SAMPLES) {
              ++this.post_turn_align_samples;
            }
          } else {
            this.post_turn_align_samples = 0;
          }
        } else {
          this.post_turn_align_samples = 0;
        }
        if (TURN_EXIT_ACCEL_ENABLED) {
          if (this.post_turn_align_samples >= LINE_CONFIRM_SAMPLES) {
            this.post_turn_aligning = false;
            this.route.post_turn_slow = false;
            this.route.arc_just_exited = false;
            this.exit_accelerating = true;
          } else {
            this.post_turn_aligning = true;
            this.exit_accelerating = false;
          }
        } else {
          this.post_turn_aligning = false;
          this.exit_accelerating = false;
        }
      } else if (this.post_turn_aligning) {
        if (
          this.route.state === RouteState.ROUTE_FOLLOW &&
          !this.route.barHoldActive(this.odometry.distance_cm)
        ) {
          const ref_h = this.postTurnExpectedHeading();
          const settled_straight =
            this.odometry.distance_cm - this.route.origin_cm >= 30.0 &&
            routeIsNarrowLine(obs) &&
            obs.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
            !routeGrayShowsBranch(obs) &&
            Math.abs(obs.position) <= POST_TURN_CENTER_LIMIT &&
            Math.abs(this.yaw_rate_rad_s) <= POST_TURN_ALIGNED_YAW_RATE_RAD_S;
          if (this.postTurnFrameAligned(obs, ref_h) || settled_straight) {
            if (this.post_turn_align_samples < LINE_CONFIRM_SAMPLES) {
              ++this.post_turn_align_samples;
            }
            if (this.post_turn_align_samples >= LINE_CONFIRM_SAMPLES) {
              this.post_turn_aligning = false;
              this.route.post_turn_slow = false;
              this.route.arc_just_exited = false;
              this.exit_accelerating = Boolean(TURN_EXIT_ACCEL_ENABLED);
            }
          } else {
            this.post_turn_align_samples = 0;
          }
        } else {
          this.post_turn_align_samples = 0;
        }
      }

      if (
        (this.route.state === RouteState.ROUTE_EXECUTING &&
          !this.route.passing_junction) ||
        this.route.state === RouteState.ROUTE_BRAKING ||
        this.route.state === RouteState.ROUTE_RECOVERING
      ) {
        this.post_turn_aligning = false;
        this.post_turn_align_samples = 0;
      }

      if (
        this.exit_heading_pending &&
        Math.abs(this.odometry.distance_cm - this.exit_heading_origin_cm) >
          GRAY_FORWARD_OFFSET_CM
      ) {
        this.exit_heading_pending = false;
      }
      if (
        this.exit_heading_pending &&
        this.route.state === RouteState.ROUTE_FOLLOW &&
        !this.post_turn_aligning &&
        this.route.approach_center_count >= LINE_CONFIRM_SAMPLES &&
        (Math.abs(
          fastWrapRad(this.odometry.heading_rad - this.exit_heading_rad)
        ) <= JUNCTION_PASS_ALIGNED_RAD ||
          Math.abs(this.turn_yaw_rate_rad_s) <= JUNCTION_PASS_SETTLED_YAW_RAD_S)
      ) {
        this.exit_heading_pending = false;
      }

      if (
        this.route.state === RouteState.ROUTE_FAILED &&
        !this.route.recoverNavigation(
          this.odometry.distance_cm,
          this.odometry.heading_rad,
          now_ms
        )
      ) {
        this.stop(LineStopReason.LINE_STOP_ROUTE);
        return;
      }
      if (
        this.route.state === RouteState.ROUTE_RECOVERING &&
        previous_route !== RouteState.ROUTE_RECOVERING
      ) {
        this.pid.reset();
        this.abnormal = false;
        this.exit_heading_pending = false;
        this.post_turn_aligning = false;
        this.post_turn_align_samples = 0;
      }
      if (this.route.state === RouteState.ROUTE_FINISHED) {
        this.route.dispatchStopCallback();
        this.stop(LineStopReason.LINE_STOP_ROUTE_COMPLETE);
        return;
      }
      if (
        previous_route === RouteState.ROUTE_EXECUTING &&
        this.route.state === RouteState.ROUTE_CLEARING
      ) {
        this.exit_accelerating = false;
        this.abnormal = false;
        if (this.route.line_exit_confirmed) this.have_reliable = true;
        this.last_reliable_ms = now_ms;
      }

      step = this.route.steps[this.route.index];
      entry_speed_limit = this.route.entrySpeedLimit();
      raw_cruise_speed = this.route.cruiseSpeed();
      base_speed = raw_cruise_speed;
      planning_step = this.route.steps[this.route.planningIndex()];
      const planning_origin = this.route.planningOrigin();
      planning_entry_speed = this.route.planningEntrySpeedLimit();
      envelope_cap = raw_cruise_speed;

      if (
        TURN_APPROACH_SLOWDOWN_ENABLED &&
        planning_step.segment_length_cm > 0 &&
        this.route.final_segment_active &&
        (this.route.state === RouteState.ROUTE_FOLLOW ||
          this.route.state === RouteState.ROUTE_CANDIDATE ||
          this.route.state === RouteState.ROUTE_CLEARING)
      ) {
        if (!this.braking_active || this.braking_origin_cm !== planning_origin) {
          this.braking_slew.speed = Math.max(
            this.left_target_cm_s,
            this.right_target_cm_s
          );
          this.braking_slew.acceleration = 0;
          this.braking_origin_cm = planning_origin;
          this.braking_active = true;
          this.braking_speed_primed = false;
          this.braking_reverse_ms = 0;
          this.braking_reverse_active = false;
        }
        const speed = Math.max(
          Math.abs(this.odometry.left_speed_cm_s),
          Math.abs(this.odometry.right_speed_cm_s)
        );
        const raw_accel =
          this.braking_imu_sample_valid &&
          this.heading_source === HeadingSource.HEADING_IMU
            ? this.braking_imu_sample_cm_s2
            : this.braking_speed_primed
            ? (speed - this.braking_previous_speed_cm_s) / dt
            : 0.0;
        this.braking_imu_used =
          this.braking_imu_sample_valid &&
          this.heading_source === HeadingSource.HEADING_IMU;
        this.braking_previous_speed_cm_s = speed;
        if (!this.braking_speed_primed) this.braking_accel_cm_s2 = raw_accel;
        else {
          this.braking_accel_cm_s2 +=
            (dt / (BRAKING_ACCEL_FILTER_TAU_S + dt)) *
            (raw_accel - this.braking_accel_cm_s2);
        }
        this.braking_speed_primed = true;
        const exit_advance =
          this.route.planningIndex() > 0 ? WHEEL_TRACK_CM : 0.0;
        const target_distance = Math.max(
          0.0,
          planning_step.segment_length_cm -
            GRAY_FORWARD_OFFSET_CM -
            exit_advance
        );
        const plan = brakingPlan(
          base_speed,
          Math.min(base_speed, planning_entry_speed),
          target_distance,
          this.odometry.distance_cm - planning_origin,
          speed,
          BRAKING_SAFE_DECEL_CM_S2,
          BRAKING_DISTANCE_MARGIN_CM,
          Boolean(BRAKING_CALIBRATION_CONFIRMED)
        );
        if (!plan.valid) {
          this.stop(LineStopReason.LINE_STOP_ROUTE);
          return;
        }
        navigation_wheel_cap = Math.min(
          navigation_wheel_cap,
          plan.allowed_speed
        );
        envelope_cap = Math.min(envelope_cap, plan.allowed_speed);
        if (
          plan.allowed_speed < base_speed - 0.5 &&
          speed > 20.0 &&
          this.braking_accel_cm_s2 < this.braking_accel_min_cm_s2
        ) {
          this.braking_accel_min_cm_s2 = this.braking_accel_cm_s2;
        }
        const decision = brakingDecide(
          speed,
          planning_entry_speed,
          plan.remaining_cm,
          -this.braking_accel_cm_s2,
          BRAKING_SAFE_DECEL_CM_S2,
          BRAKING_REVERSE_GUARD_CM
        );
        this.braking_required_cm_s2 = decision.required_decel;
        this.braking_reverse_active = false;
        if (
          decision.distance_exhausted &&
          speed > planning_entry_speed + REVERSE_BRAKE_MARGIN_CM_S
        ) {
          this.route.navigation_warning =
            RouteFailure.ROUTE_FAILURE_BRAKE_DISTANCE;
        }
        if (
          BRAKING_REVERSE_HARDWARE_CONFIRMED &&
          MOTOR_REVERSE_BRAKE_ENABLED &&
          decision.reverse_needed &&
          !decision.distance_exhausted &&
          narrow &&
          stable &&
          step.cruise_speed >= REVERSE_BRAKE_MIN_CRUISE_CM_S &&
          this.route.state === RouteState.ROUTE_FOLLOW &&
          Math.min(
            this.odometry.left_speed_cm_s,
            this.odometry.right_speed_cm_s
          ) > BRAKING_REVERSE_MIN_SPEED_CM_S &&
          this.braking_reverse_ms < BRAKING_REVERSE_MAX_MS
        ) {
          const frame_ms = Math.trunc(dt * 1000.0 + 0.5);
          if (frame_ms <= BRAKING_REVERSE_MAX_MS - this.braking_reverse_ms) {
            this.braking_reverse_active = true;
          }
        }
        base_speed = brakingSlew(
          this.braking_slew,
          plan.allowed_speed,
          dt,
          TARGET_RISE_CM_S2,
          BRAKING_TARGET_JERK_CM_S3
        );
      } else {
        this.braking_active = false;
        this.braking_reverse_active = false;
      }

      if (this.route.search_pending && planning_step.segment_length_cm > 0) {
        base_speed = Math.min(base_speed, planning_entry_speed);
        envelope_cap = Math.min(envelope_cap, planning_entry_speed);
      }

      const rolled_corner =
        this.route.usesCornerArc() || this.route.arc_just_exited;
      if (!TURN_EXIT_ACCEL_ENABLED) {
        if (
          this.route.pose_mode &&
          this.route.post_turn_slow &&
          !rolled_corner &&
          !this.route.passing_junction
        ) {
          base_speed = Math.min(
            base_speed,
            Math.min(step.turn_speed, JUNCTION_EXIT_SPEED_CM_S)
          );
        }
      } else {
        if (
          this.post_turn_aligning &&
          (this.route.state !== RouteState.ROUTE_CLEARING ||
            this.route.passing_junction)
        ) {
          const arc_cap =
            this.route.arc_just_exited && this.route.arc_exit_speed_cm_s > 0.0
              ? this.route.arc_exit_speed_cm_s
              : Math.min(step.turn_speed, WHEEL_TARGET_MAX_CM_S);
          const unaligned_cap = rolled_corner
            ? Math.max(POST_TURN_UNALIGNED_SPEED_CM_S, arc_cap)
            : POST_TURN_UNALIGNED_SPEED_CM_S;
          base_speed = Math.min(base_speed, unaligned_cap);
        }
      }

      if (this.route.state === RouteState.ROUTE_CLEARING && active_is_turn) {
        base_speed = Math.min(
          base_speed,
          rolled_corner
            ? Math.min(step.turn_speed, WHEEL_TARGET_MAX_CM_S)
            : Math.min(step.turn_speed, JUNCTION_EXIT_SPEED_CM_S)
        );
      }
      if (
        this.route.state === RouteState.ROUTE_CANDIDATE &&
        this.route.targetReady(this.odometry.distance_cm, true)
      ) {
        base_speed = Math.min(base_speed, entry_speed_limit);
      }
      if (this.route.state === RouteState.ROUTE_BRAKING) {
        this.abnormal = false;
        this.pid.reset();
        this.inner_yaw.reset();
        this.headingHistoryReset();
        this.targets(0.0, 0.0, dt);
        this.state = LineState.LINE_JUNCTION;
        const speedRes = this.speed.update(
          0.0,
          0.0,
          this.odometry.left_speed_cm_s,
          this.odometry.right_speed_cm_s,
          dt
        );
        if (!speedRes.success) {
          this.stop(LineStopReason.LINE_STOP_FAULT);
          return;
        }
        this.command = speedRes.command;
        if (this.esc_enabled) {
          this.esc.update(
            true,
            this.recommendedEscThrottle(),
            ESC_PRECHARGE_THROTTLE,
            ESC_PRECHARGE_TIME_S,
            ESC_SLEW_PER_S,
            dt
          );
        } else {
          this.esc.stop();
        }
        return;
      }
    }

    let handled_by_route = false;
    if (this.preset_route_enabled && step) {
      const fork_bias = this.route.forkBiasDir(this.odometry.distance_cm);
      const keep_bias =
        fork_bias === 0 && this.route.state === RouteState.ROUTE_FOLLOW
          ? this.route.sideDashKeepDir()
          : 0;
      const active_bias = fork_bias !== 0 ? fork_bias : keep_bias;
      const fork_sel =
        active_bias !== 0
          ? graySelectForkPosition(obs.line_mask, active_bias)
          : { valid: false, position: 0 };
      const fork_track_ok =
        active_bias !== 0 &&
        (fork_bias !== 0
          ? this.route.state === RouteState.ROUTE_FOLLOW ||
            this.route.state === RouteState.ROUTE_CANDIDATE ||
            this.route.state === RouteState.ROUTE_EXECUTING ||
            this.route.state === RouteState.ROUTE_CLEARING
          : this.route.state === RouteState.ROUTE_FOLLOW &&
            obs.line_mask !== GRAY_MASK_ALL) &&
        fork_sel.valid;

      if (this.route.barHoldActive(this.odometry.distance_cm)) {
        handled_by_route = true;
        this.state = LineState.LINE_JUNCTION;
        this.pid.reset();
        if (!this.abnormal) {
          this.abnormal = true;
          this.abnormal_origin_cm = this.odometry.distance_cm;
        }
        const cap_to_turn =
          this.route.state === RouteState.ROUTE_EXECUTING ||
          this.route.barHoldCapsSpeed(this.odometry.distance_cm);
        const cap =
          this.route.state === RouteState.ROUTE_EXECUTING
            ? Math.min(step.turn_speed, WHEEL_TARGET_MAX_CM_S)
            : cap_to_turn
            ? Math.min(base_speed, step.turn_speed)
            : base_speed;
        const correction =
          HEADING_KP_CM_S_PER_RAD *
            fastWrapRad(
              this.route.bar_hold_heading_rad - this.odometry.heading_rad
            ) -
          JUNCTION_YAW_DAMPING * this.turn_yaw_rate_rad_s;
        this.straightTargets(cap, correction, dt);
        const peak = Math.max(this.left_target_cm_s, this.right_target_cm_s);
        if (peak > cap) {
          const scale = cap / peak;
          this.left_target_cm_s *= scale;
          this.right_target_cm_s *= scale;
          this.base = 0.5 * (this.left_target_cm_s + this.right_target_cm_s);
          this.correction =
            0.5 * (this.left_target_cm_s - this.right_target_cm_s);
        }
      } else if (
        (this.route.state === RouteState.ROUTE_FOLLOW ||
          this.route.state === RouteState.ROUTE_CANDIDATE) &&
        (this.route.isInsStraightPush() || this.route.isInsHexagonArc())
      ) {
        handled_by_route = true;
        this.state = LineState.LINE_JUNCTION;
        this.abnormal = false;
        this.have_reliable = true;
        this.last_reliable_ms = now_ms;
        this.pid.reset();
        const ins_speed = Math.min(
          base_speed,
          Math.min(step.turn_speed, WHEEL_TARGET_MAX_CM_S)
        );
        const holdRes = this.computeHeadingHoldSteering(
          this.route.line_exit_heading_rad,
          0.0,
          ins_speed,
          dt
        );
        if (!holdRes.success) {
          this.stop(LineStopReason.LINE_STOP_FAULT);
          return;
        }
        this.straightTargets(ins_speed, holdRes.output, dt);
      } else if (fork_track_ok) {
        handled_by_route = true;
        const fork_pos = fork_sel.position;
        if (this.abnormal) {
          this.pid.reset();
          if (
            !(
              this.odometry.left_speed_cm_s > 20.0 &&
              this.odometry.right_speed_cm_s > 20.0
            )
          ) {
            this.speed.reset();
          }
          this.abnormal = false;
        }
        this.state = LineState.LINE_TRACKING;
        this.have_reliable = true;
        this.last_reliable_ms = now_ms;
        this.reliable_position = fork_pos;
        if (narrow && !routeGrayShowsBranch(obs)) {
          this.headingHistoryPush(now_ms, this.odometry.heading_rad);
        }
        const fork_cap =
          this.route.state === RouteState.ROUTE_EXECUTING ||
          this.route.state === RouteState.ROUTE_CANDIDATE
            ? Math.min(base_speed, entry_speed_limit)
            : base_speed;
        const base =
          fork_cap * (1.0 - (POSITION_CURVE_SLOWDOWN * Math.abs(fork_pos)) / 7.0);
        const next = this.nextOuter(base, dt);
        const steerRes = this.computeTrackingSteering(
          fork_pos,
          base,
          0.5 * next,
          dt
        );
        if (!steerRes.success) {
          this.stop(LineStopReason.LINE_STOP_FAULT);
          return;
        }
        this.outerTargets(base, steerRes.output, dt);
      } else if (
        this.route.state === RouteState.ROUTE_CANDIDATE &&
        !this.route.targetReady(this.odometry.distance_cm, true)
      ) {
        handled_by_route = true;
        this.state = LineState.LINE_JUNCTION;
        this.abnormal = false;
        this.pid.reset();
        this.inner_yaw.reset();
        this.outerTargets(
          base_speed,
          HEADING_KP_CM_S_PER_RAD *
            fastWrapRad(
              this.passageHeading(this.route.entry_heading) -
                this.odometry.heading_rad
            ),
          dt
        );
      } else if (this.route.state === RouteState.ROUTE_RECOVERING) {
        handled_by_route = true;
        this.state = LineState.LINE_JUNCTION;
        this.abnormal = false;
        this.inner_yaw.reset();
        this.headingHistoryReset();
        if (narrow && stable) {
          const pdRes = steerOuterPdUpdate(
            this.pid,
            OUTER_KP1_RAD_S * STEER_YAW_FF_CM_S_PER_RAD_S,
            OUTER_KP2_RAD_S * STEER_YAW_FF_CM_S_PER_RAD_S,
            OUTER_KD_RAD_S * STEER_YAW_FF_CM_S_PER_RAD_S,
            OUTER_DERIVATIVE_TAU_S,
            obs.position,
            1.0,
            dt,
            NAVIGATION_RECOVERY_SPEED_CM_S * 0.5
          );
          if (!pdRes.success) {
            this.stop(LineStopReason.LINE_STOP_FAULT);
            return;
          }
          this.outerTargets(NAVIGATION_RECOVERY_SPEED_CM_S, pdRes.output, dt);
        } else {
          this.pid.reset();
          this.outerTargets(
            NAVIGATION_RECOVERY_SPEED_CM_S,
            HEADING_KP_CM_S_PER_RAD *
              fastWrapRad(
                this.route.entry_heading - this.odometry.heading_rad
              ) -
              JUNCTION_YAW_DAMPING * this.yaw_rate_rad_s,
            dt
          );
        }
      } else if (
        (this.route.state === RouteState.ROUTE_EXECUTING ||
          (this.route.state === RouteState.ROUTE_CLEARING &&
            this.route.pose_mode &&
            !this.route.passing_junction)) &&
        step.action === Action.HEXAGON &&
        !this.route.passing_junction
      ) {
        handled_by_route = true;
        const x = this.route.hexagon;
        this.state = LineState.LINE_JUNCTION;
        this.abnormal = false;
        this.have_reliable = true;
        this.last_reliable_ms = now_ms;
        this.pid.reset();
        this.inner_yaw.reset();
        this.headingHistoryReset();
        const requested =
          x.speed_cm_s > 0.0
            ? x.speed_cm_s
            : Math.min(step.turn_speed, WHEEL_TARGET_MAX_CM_S);
        const axle = this.nextBase(
          Math.min(WHEEL_TARGET_MAX_CM_S, requested),
          this.targetRise(),
          dt
        );
        let diff = 0.0;
        if (this.route.state === RouteState.ROUTE_EXECUTING && x.turning) {
          const target = this.route.turnTargetRad();
          const dir = target >= 0.0 ? 1.0 : -1.0;
          const R = routeStepHexagonRadiusCm(step);
          const yaw_scale =
            ODOMETRY_HEADING_SCALE > 0.1 ? ODOMETRY_HEADING_SCALE : 1.0;
          const exit_heading = this.route.entry_heading + target;
          const rem_err = (exit_heading - this.odometry.heading_rad) * dir;
          const settle_rad = routeCornerArcSettleRadR(target, axle, R);
          const tight_hex = R <= CORNER_ARC_RADIUS_CM + 4.0;
          const in_settle = tight_hex && rem_err < settle_rad;
          const blend = !in_settle
            ? 1.0
            : Math.sqrt(Math.max(0.0, rem_err / settle_rad));
          const ff = ((dir * axle * WHEEL_TRACK_CM) / (2.0 * R)) * blend;
          const omega_ref = dir * (axle / R) * blend;
          let err = fastWrapRad(x.target_heading - this.odometry.heading_rad);
          if (in_settle && dir * err > 0.0) err *= blend;
          const damping = in_settle
            ? CORNER_ARC_SETTLE_DAMPING
            : HEXAGON_ARC_YAW_DAMPING;
          diff =
            (ff +
              HEXAGON_ARC_HEADING_KP * err -
              damping * (this.yaw_rate_rad_s - omega_ref)) /
            yaw_scale;
          if (tight_hex && rem_err > 0.0 && dir * this.yaw_rate_rad_s < 0.8) {
            const min_diff = Math.min(
              CORNER_ARC_SETTLE_MIN_DIFF_CM_S,
              0.4 * axle
            );
            if (dir * diff < min_diff) diff = dir * min_diff;
          }
          arc_settle_decel = in_settle;
          diff = clampSym(diff, 0.9 * axle);
        } else {
          const ref_h =
            this.route.state === RouteState.ROUTE_CLEARING
              ? this.route.line_exit_heading_rad
              : x.target_heading;
          const err = fastWrapRad(ref_h - this.odometry.heading_rad);
          diff =
            HEADING_KP_CM_S_PER_RAD * err -
            JUNCTION_YAW_DAMPING * this.yaw_rate_rad_s;
          diff = clampSym(diff, 0.5 * axle);
        }
        let left = axle + diff;
        let right = axle - diff;
        const peak = Math.max(left, right);
        if (peak > WHEEL_TARGET_MAX_CM_S) {
          const sc = WHEEL_TARGET_MAX_CM_S / peak;
          left *= sc;
          right *= sc;
        }
        this.left_target_cm_s = Math.max(0.0, left);
        this.right_target_cm_s = Math.max(0.0, right);
        this.base = 0.5 * (this.left_target_cm_s + this.right_target_cm_s);
        this.correction =
          0.5 * (this.left_target_cm_s - this.right_target_cm_s);
        this.startup_elapsed_s = Math.min(
          STARTUP_RAMP_TIME_S,
          this.startup_elapsed_s + dt
        );
        this.exit_accelerating = this.route.state === RouteState.ROUTE_CLEARING;
      } else if (this.route.state === RouteState.ROUTE_EXECUTING) {
        handled_by_route = true;
        this.exit_accelerating = false;
        const arc_exec = this.route.usesCornerArc();
        if (previous_route !== RouteState.ROUTE_EXECUTING) {
          this.pid.reset();
          this.inner_yaw.reset();
          this.headingHistoryReset();
          if (
            !(
              arc_exec &&
              previous_route !== RouteState.ROUTE_BRAKING &&
              this.odometry.left_speed_cm_s > 5.0 &&
              this.odometry.right_speed_cm_s > 5.0
            )
          ) {
            this.speed.reset();
          }
        }
        this.abnormal = false;
        this.state = LineState.LINE_JUNCTION;
        const direction =
          this.route.currentAction() === Action.LEFT ? -1.0 : 1.0;
        const target = this.route.turnTargetRad();
        const outer = Math.min(step.turn_speed, WHEEL_TARGET_MAX_CM_S);
        const base = 0.5 * outer;
        if (this.route.turn_approaching) {
          this.pid.reset();
          this.straightTargets(
            outer,
            HEADING_KP_CM_S_PER_RAD *
              fastWrapRad(
                this.route.action_start_heading - this.odometry.heading_rad
              ),
            dt
          );
        } else if (
          this.route.currentAction() === Action.STRAIGHT ||
          routeActionIsFork(this.route.currentAction())
        ) {
          const pass = Math.min(
            base_speed,
            Math.max(outer, JUNCTION_PASS_SPEED_CM_S)
          );
          if (
            this.route.currentAction() === Action.STRAIGHT &&
            !this.route.passing_junction
          ) {
            this.abnormal = false;
            this.have_reliable = true;
            this.last_reliable_ms = now_ms;
            this.pid.reset();
            let cross_err_cm = 0.0;
            if (this.route.pose_mode && this.route.arc_anchor_valid) {
              const out_w =
                this.hold_heading_rad + this.route.start_heading_rad;
              const ox = Math.cos(out_w);
              const oy = Math.sin(out_w);
              cross_err_cm =
                (this.route.pose_axle_x_cm - this.route.arc_anchor_x_cm) *
                  -oy +
                (this.route.pose_axle_y_cm - this.route.arc_anchor_y_cm) * ox;
            }
            const next_spd = this.nextOuter(pass, dt);
            const holdRes = this.computeHeadingHoldSteering(
              this.hold_heading_rad,
              cross_err_cm,
              next_spd,
              dt
            );
            if (!holdRes.success) {
              this.stop(LineStopReason.LINE_STOP_FAULT);
              return;
            }
            this.outerTargets(pass, holdRes.output, dt);
          } else {
            this.straightTargets(
              pass,
              HEADING_KP_CM_S_PER_RAD *
                fastWrapRad(
                  this.route.entry_heading - this.odometry.heading_rad
                ),
              dt
            );
          }
        } else if (arc_exec) {
          this.pid.reset();
          this.abnormal = false;
          this.have_reliable = true;
          this.last_reliable_ms = now_ms;
          const v_nom = Math.min(step.turn_speed, WHEEL_TARGET_MAX_CM_S);
          let axle = v_nom;
          if (this.route.arc_active && this.route.arc_radius_err_cm > 0.5) {
            axle = Math.max(
              0.55 * v_nom,
              v_nom / (1.0 + 0.12 * (this.route.arc_radius_err_cm - 0.5))
            );
          }
          const yaw_scale =
            ODOMETRY_HEADING_SCALE > 0.1 ? ODOMETRY_HEADING_SCALE : 1.0;
          const arc_r = this.route.arcRadiusCm();
          const exit_heading = this.route.arc_base_heading_rad + target;
          const rem_err =
            (exit_heading - this.odometry.heading_rad) * direction;
          const omega_nom = axle / arc_r;
          const settle_rad = routeCornerArcSettleRadR(target, axle, arc_r);
          const in_settle = this.route.arc_active && rem_err < settle_rad;
          const blend = !this.route.arc_active
            ? 0.0
            : !in_settle
            ? 1.0
            : Math.sqrt(Math.max(0.0, rem_err / settle_rad));
          const omega_ref = this.route.arc_active
            ? direction * omega_nom * blend
            : 0.0;
          const speed_ratio = v_nom > 0.1 ? axle / v_nom : 1.0;
          const ff =
            direction * this.route.arc_diff_cm_s * speed_ratio * blend;
          let err = fastWrapRad(
            this.route.arc_desired_heading_rad - this.odometry.heading_rad
          );
          if (
            in_settle &&
            direction * err > 0.0 &&
            this.route.arc_radius_err_cm <= 2.0
          ) {
            err *= blend;
          }
          const damping = in_settle
            ? CORNER_ARC_SETTLE_DAMPING
            : CORNER_ARC_EXIT_DAMPING;
          let differential =
            (ff +
              CORNER_ARC_HEADING_KP * err -
              damping * (this.yaw_rate_rad_s - omega_ref)) /
            yaw_scale;
          if (
            this.route.arc_active &&
            rem_err > 0.0 &&
            direction * this.yaw_rate_rad_s < 0.8
          ) {
            const min_diff = Math.min(
              CORNER_ARC_SETTLE_MIN_DIFF_CM_S,
              0.4 * axle
            );
            if (direction * differential < min_diff) {
              differential = direction * min_diff;
            }
          }
          const nom_ff = (axle * WHEEL_TRACK_CM) / (2.0 * arc_r * yaw_scale);
          const max_diff_ratio =
            arc_r < CORNER_ARC_RADIUS_CM - 0.05
              ? Math.max(
                  CORNER_ARC_MAX_DIFF_RATIO,
                  Math.min(
                    0.92,
                    WHEEL_TRACK_CM / (2.0 * arc_r * yaw_scale) + 0.12
                  )
                )
              : CORNER_ARC_MAX_DIFF_RATIO;
          const max_pos_diff = Math.min(
            max_diff_ratio * axle,
            nom_ff + CORNER_ARC_MAX_EXTRA_DIFF_CM_S
          );
          const max_neg_diff = in_settle ? 0.45 * axle : max_pos_diff;
          let signed_diff = direction * differential;
          signed_diff = Math.max(
            -max_neg_diff,
            Math.min(max_pos_diff, signed_diff)
          );
          differential = direction * signed_diff;
          arc_settle_decel = in_settle;
          let left = axle + differential;
          let right = axle - differential;
          const peak = Math.max(left, right);
          if (peak > WHEEL_TARGET_MAX_CM_S) {
            const scale = WHEEL_TARGET_MAX_CM_S / peak;
            left *= scale;
            right *= scale;
          }
          this.left_target_cm_s = Math.max(0.0, left);
          this.right_target_cm_s = Math.max(0.0, right);
          this.base = 0.5 * (this.left_target_cm_s + this.right_target_cm_s);
          this.correction =
            0.5 * (this.left_target_cm_s - this.right_target_cm_s);
          this.startup_elapsed_s = Math.min(
            STARTUP_RAMP_TIME_S,
            this.startup_elapsed_s + dt
          );
        } else {
          this.pid.reset();
          const target_heading = this.route.turnExitHeadingRad();
          const err = target_heading - this.odometry.heading_rad;
          const eff_scale =
            ODOMETRY_HEADING_SCALE > 0.1 ? ODOMETRY_HEADING_SCALE : 1.0;
          const omega_full = (outer * eff_scale) / WHEEL_TRACK_CM;
          const dyn_band = (omega_full * omega_full) / (2.0 * 10.0);
          const band = Math.min(
            JUNCTION_SETTLE_BAND_RAD,
            Math.min(0.75 * Math.abs(target), Math.max(0.12, dyn_band))
          );
          let corr: number;
          if (Math.abs(err) >= band) {
            corr = err > 0.0 ? base : -base;
          } else {
            const profile = Math.sqrt(Math.abs(err) / band);
            const corr_ff = (err >= 0.0 ? base : -base) * profile;
            const omega_des =
              corr_ff * ((2.0 * eff_scale) / WHEEL_TRACK_CM);
            corr =
              corr_ff -
              JUNCTION_YAW_DAMPING * (this.yaw_rate_rad_s - omega_des);
            const dir_s = err >= 0.0 ? 1.0 : -1.0;
            if (
              Math.abs(err) > 0.01 &&
              dir_s * this.yaw_rate_rad_s < 0.35
            ) {
              const anti_stall = Math.min(
                JUNCTION_SETTLE_MIN_DIFF_CM_S,
                Math.max(1.5, base * (Math.abs(err) / band))
              );
              if (dir_s * corr < anti_stall) corr = dir_s * anti_stall;
            }
            corr = clampSym(corr, base);
          }
          this.turnTargets(outer, corr, dt);
        }
      } else if (
        this.route.state === RouteState.ROUTE_CLEARING &&
        this.route.currentAction() === Action.STRAIGHT
      ) {
        handled_by_route = true;
        this.state = LineState.LINE_JUNCTION;
        this.abnormal = false;
        const pass = base_speed;
        if (
          (routeIsClearLine(this.route, obs) &&
            stable &&
            this.route.exit_count >= LINE_CONFIRM_SAMPLES) ||
          ((this.route.passing_junction ||
            this.route.ins_gap_samples >= LINE_CONFIRM_SAMPLES) &&
            narrow &&
            stable &&
            obs.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
            !routeGrayShowsBranch(obs))
        ) {
          const lineRes = this.computeTrackingSteering(
            obs.position,
            pass,
            0.5 * pass,
            dt
          );
          if (!lineRes.success) {
            this.stop(LineStopReason.LINE_STOP_FAULT);
            return;
          }
          this.outerTargets(pass, lineRes.output, dt);
        } else {
          this.pid.reset();
          this.outerTargets(
            pass,
            HEADING_KP_CM_S_PER_RAD *
              fastWrapRad(
                (this.route.passing_junction
                  ? this.passageHeading(this.route.entry_heading)
                  : this.route.entry_heading) - this.odometry.heading_rad
              ),
            dt
          );
        }
      }
    }

    if (!handled_by_route) {
      if (
        narrow &&
        (stable || !this.abnormal) &&
        (!this.preset_route_enabled ||
          this.route.state !== RouteState.ROUTE_CANDIDATE)
      ) {
        if (this.abnormal) {
          this.pid.reset();
          if (
            !(
              this.preset_route_enabled &&
              (this.route.state === RouteState.ROUTE_FOLLOW ||
                (this.route.state === RouteState.ROUTE_CLEARING &&
                  this.route.passing_junction)) &&
              this.odometry.left_speed_cm_s > 20.0 &&
              this.odometry.right_speed_cm_s > 20.0
            )
          ) {
            this.speed.reset();
          }
          this.abnormal = false;
        }
        this.state = LineState.LINE_TRACKING;
        if (stable) {
          this.have_reliable = true;
          this.last_reliable_ms = now_ms;
          this.reliable_position = obs.position;
        }
        let base: number;
        if (!this.preset_route_enabled) {
          this.pure_corner_searching = false;
          if (this.gray_bus_healthy) {
            /* One-sided wide pattern (centre + branch extending to one side)
             * is a sharp-corner cue; the newest cue always wins so a stale
             * opposite arm cannot send the search the wrong way. */
            const cue = cornerCueDirection(obs.line_mask, obs.white_count);
            if (obs.position >= 3.5 || cue > 0) {
              this.pure_corner_dir = 1;
              this.pure_corner_armed_ms = now_ms;
              this.pure_corner_armed_cm = this.odometry.distance_cm;
            } else if (obs.position <= -3.5 || cue < 0) {
              this.pure_corner_dir = -1;
              this.pure_corner_armed_ms = now_ms;
              this.pure_corner_armed_cm = this.odometry.distance_cm;
            } else if (
              stable &&
              Math.abs(obs.position) <= 1.5 &&
              obs.white_count <= GRAY_CENTER_CLEAR_MAX_WIDTH &&
              Math.abs(this.odometry.distance_cm - this.pure_corner_armed_cm) >
                PURE_CORNER_CLEAR_CM
            ) {
              this.pure_corner_dir = 0;
            }
          }
          let pure_slow = 0.0;
          if (Math.abs(obs.position) > 3.5) {
            pure_slow =
              (PURE_CURVE_SLOWDOWN_MAX * (Math.abs(obs.position) - 3.5)) / 3.5;
          }
          base =
            base_speed *
            (1.0 - (POSITION_CURVE_SLOWDOWN * Math.abs(obs.position)) / 7.0) *
            (1.0 - pure_slow);
          /* Friction-limited curve governor (preview + measured curvature)
           * and corner-entry cap while a one-sided corner cue is armed. */
          base = curveSpeedLimit(
            obs.position,
            this.yaw_rate_rad_s,
            0.5 * (this.odometry.left_speed_cm_s + this.odometry.right_speed_cm_s),
            profile.lat_accel_cm_s2,
            base
          );
          if (this.pure_corner_dir !== 0) {
            base = Math.min(
              base,
              Math.max(
                PURE_CORNER_MIN_SPEED_CM_S,
                frictionCircleSpeed(cornerSearchRadius(0.0), profile.lat_accel_cm_s2)
              )
            );
          }
        } else {
          this.pure_corner_searching = false;
          base =
            base_speed *
            (1.0 - (POSITION_CURVE_SLOWDOWN * Math.abs(obs.position)) / 7.0);
        }
        const next = this.nextOuter(base, dt);
        if (!routeGrayShowsBranch(obs)) {
          this.headingHistoryPush(now_ms, this.odometry.heading_rad);
        }
        const steerRes = this.computeTrackingSteering(
          obs.position,
          base,
          0.5 * next,
          dt
        );
        if (!steerRes.success) {
          this.stop(LineStopReason.LINE_STOP_FAULT);
          return;
        }
        /* Preserve differential-drive yaw authority when steering is actively
         * saturating while decelerating and still under-turning: braking both
         * wheels at -maxDecel kills yaw acceleration. Once yaw rate catches up
         * to omega_ref, allow the outer wheel to slow to the curve limit. */
        const yaw_aligned =
          Math.abs(this.outer_omega_ref_rad_s) > 0.5 &&
          Math.sign(this.outer_omega_ref_rad_s) * this.yaw_rate_rad_s >=
            0.85 * Math.abs(this.outer_omega_ref_rad_s);
        if (
          !this.preset_route_enabled &&
          !yaw_aligned &&
          Math.abs(steerRes.output) >= 0.35 * Math.max(next, 1.0)
        ) {
          const outer_measured = Math.max(
            0.0,
            this.odometry.left_speed_cm_s,
            this.odometry.right_speed_cm_s
          );
          const outer_grip_cap = frictionOuterWheelCap(
            this.yaw_rate_rad_s,
            profile.lat_accel_cm_s2
          );
          const lifted = Math.max(
            base,
            Math.min(base_speed, Math.min(outer_measured, outer_grip_cap))
          );
          if (lifted > base) {
            if (Math.abs(steerRes.output) >= 0.48 * Math.max(next, 1.0)) {
              steerRes.output = (steerRes.output >= 0 ? 0.5 : -0.5) * lifted;
            }
            base = lifted;
          }
        }
        this.outerTargets(base, steerRes.output, dt);
      } else {
        if (!this.abnormal) {
          this.abnormal = true;
          this.hold_heading_rad = this.headingHistoryLookup(
            now_ms,
            this.odometry.heading_rad
          );
          if (this.preset_route_enabled) {
            if (
              this.route.state === RouteState.ROUTE_CLEARING &&
              this.route.line_exit_confirmed &&
              active_is_turn
            ) {
              this.hold_heading_rad = this.route.line_exit_heading_rad;
            } else if (
              this.route.state === RouteState.ROUTE_FOLLOW &&
              (this.route.arc_just_exited || this.post_turn_aligning)
            ) {
              this.hold_heading_rad = this.post_turn_heading_rad;
            }
          } else {
            this.pure_corner_searching = false;
          }
          this.abnormal_origin_cm = this.odometry.distance_cm;
        }
        const allow_route_bend_search = !this.preset_route_enabled;
        if (allow_route_bend_search) {
          /* Start the bounded corner search on the first all-white frame after
           * a fresh one-sided cue, even if the abnormal phase began with a wide
           * / ambiguous vertex pattern. A running search survives ambiguous
           * vertex frames (it keeps sweeping instead of snapping back to the
           * stale pre-corner heading); only a gray bus fault cancels it. */
          if (!this.gray_bus_healthy) {
            this.pure_corner_searching = false;
          } else if (
            !this.pure_corner_searching &&
            obs.kind === GrayKind.GRAY_NONE &&
            this.pure_corner_dir !== 0 &&
            ((now_ms - this.pure_corner_armed_ms) >>> 0) <= PURE_CORNER_MEMORY_MS &&
            Math.abs(this.odometry.distance_cm - this.pure_corner_armed_cm) <=
              PURE_CORNER_MEMORY_CM
          ) {
            this.pure_corner_searching = true;
            this.pure_corner_start_ms = now_ms;
            this.pure_corner_start_cm = this.odometry.distance_cm;
            this.pure_corner_start_heading_rad = this.odometry.heading_rad;
            this.pure_corner_start_speed_cm_s = Math.max(
              0.0,
              this.odometry.left_speed_cm_s,
              this.odometry.right_speed_cm_s
            );
            this.abnormal_origin_cm = this.odometry.distance_cm;
          }
        } else {
          this.pure_corner_searching = false;
        }
        this.state = LineState.LINE_GAP_HOLD;

        const hold_speed = profile.hold_speed_cm_s;
        const ambig_speed = profile.line_speed_cm_s;
        let base: number;
        if (this.preset_route_enabled) {
          const arc_clearing_hold =
            this.route.arc_just_exited &&
            this.route.state === RouteState.ROUTE_CLEARING;
          const straight_gap_hold =
            this.route.state === RouteState.ROUTE_CANDIDATE &&
            this.route.steps[this.route.index].action === Action.STRAIGHT;
          base =
            obs.kind === GrayKind.GRAY_NONE
              ? arc_clearing_hold || straight_gap_hold
                ? base_speed
                : Math.min(base_speed, hold_speed)
              : Math.min(base_speed, ambig_speed);
        } else {
          base =
            obs.kind === GrayKind.GRAY_NONE
              ? Math.min(base_speed, hold_speed)
              : Math.min(base_speed, ambig_speed);
        }

        let cross_err_cm = 0.0;
        if (
          this.preset_route_enabled &&
          this.route.arc_just_exited &&
          this.route.pose_mode &&
          this.route.arc_anchor_valid &&
          ((this.route.state === RouteState.ROUTE_CLEARING &&
            this.route.line_exit_confirmed &&
            active_is_turn) ||
            this.route.state === RouteState.ROUTE_FOLLOW)
        ) {
          const ref_h =
            this.route.state === RouteState.ROUTE_CLEARING
              ? this.route.line_exit_heading_rad
              : this.post_turn_heading_rad;
          const out_w = ref_h + this.route.start_heading_rad;
          const ox = Math.cos(out_w);
          const oy = Math.sin(out_w);
          cross_err_cm =
            (this.route.pose_axle_x_cm - this.route.arc_anchor_x_cm) * -oy +
            (this.route.pose_axle_y_cm - this.route.arc_anchor_y_cm) * ox;
        }

        let correction = 0.0;
        if (this.pure_corner_searching) {
          const turned = this.odometry.heading_rad - this.pure_corner_start_heading_rad;
          const search_radius = cornerSearchRadius(turned);
          const fwd_meas =
            0.5 * (this.odometry.left_speed_cm_s + this.odometry.right_speed_cm_s);
          const search_yaw_cap = Math.min(OUTER_MAX_YAW_RATE_RAD_S, 10.5);
          const target_w_mag = Math.min(
            search_yaw_cap,
            Math.max(fwd_meas, PURE_CORNER_MIN_SPEED_CM_S) / search_radius
          );
          const search_yaw_built =
            this.pure_corner_dir * this.yaw_rate_rad_s >= 0.9 * target_w_mag;
          /* Keep the outer wheel rolling while yaw rate is still ramping up so
           * inner-wheel braking produces maximum yaw acceleration; once yaw
           * rate reaches target, let the outer wheel slow down to the cornering
           * cap so the bar does not whip past the line on recapture. */
          const outer_measured = Math.max(
            0.0,
            this.odometry.left_speed_cm_s,
            this.odometry.right_speed_cm_s
          );
          const search_base_cap = search_yaw_built
            ? Math.min(
                base,
                frictionCircleSpeed(search_radius, profile.lat_accel_cm_s2) * 1.35
              )
            : Math.max(base, Math.min(outer_measured, this.pure_corner_start_speed_cm_s));
          base = Math.max(
            PURE_CORNER_MIN_SPEED_CM_S,
            Math.min(
              search_base_cap,
              frictionOuterWheelCap(this.yaw_rate_rad_s, profile.lat_accel_cm_s2)
            )
          );
          const next = this.nextOuter(base, dt);
          if (obs.kind === GrayKind.GRAY_VALID && !opposite_search_edge) {
            const steerRes = this.computeTrackingSteering(
              obs.position,
              base,
              0.5 * next,
              dt
            );
            if (!steerRes.success) {
              this.stop(LineStopReason.LINE_STOP_FAULT);
              return;
            }
            correction = steerRes.output;
          } else {
            const omega_ref = this.pure_corner_dir * target_w_mag;
            this.outer_omega_ref_rad_s = omega_ref;
            const innerRes = steerInnerUpdate(
              this.inner_yaw,
              omega_ref,
              this.yaw_rate_rad_s,
              fwd_meas,
              this.heading_source === HeadingSource.HEADING_IMU,
              dt,
              0.5 * Math.max(next, 1.0),
              this.inner_mode
            );
            if (!innerRes.success) {
              this.stop(LineStopReason.LINE_STOP_FAULT);
              return;
            }
            correction = innerRes.output;
          }
        } else {
          const holdRes = this.computeHeadingHoldSteering(
            this.hold_heading_rad,
            cross_err_cm,
            base,
            dt
          );
          if (!holdRes.success) {
            this.stop(LineStopReason.LINE_STOP_FAULT);
            return;
          }
          correction = holdRes.output;
        }
        this.outerTargets(base, correction, dt);
      }
    }

    if (this.preset_route_enabled) {
      const peak_target = Math.max(
        this.left_target_cm_s,
        this.right_target_cm_s
      );
      if (peak_target > navigation_wheel_cap && peak_target > 0) {
        const ratio = navigation_wheel_cap / peak_target;
        this.left_target_cm_s *= ratio;
        this.right_target_cm_s *= ratio;
        this.base = 0.5 * (this.left_target_cm_s + this.right_target_cm_s);
        this.correction =
          0.5 * (this.left_target_cm_s - this.right_target_cm_s);
      }
    }

    if (
      this.state !== LineState.LINE_TRACKING ||
      Math.min(
        this.odometry.left_speed_cm_s - this.left_target_cm_s,
        this.odometry.right_speed_cm_s - this.right_target_cm_s
      ) <= REVERSE_BRAKE_MARGIN_CM_S
    ) {
      this.braking_reverse_active = false;
    }
    if (this.braking_reverse_active) {
      this.braking_reverse_ms += Math.trunc(dt * 1000.0 + 0.5);
    }

    let decel_engaged = false;
    if (this.preset_route_enabled && planning_step) {
      if (
        (this.route.state === RouteState.ROUTE_EXECUTING &&
          this.route.usesCornerArc() &&
          this.route.arc_active) ||
        this.route.arc_just_exited
      ) {
        if (
          this.left_target_cm_s < this.odometry.left_speed_cm_s &&
          this.speed.left.integral < 0.0
        ) {
          this.speed.left.integral = 0.0;
        }
        if (
          this.right_target_cm_s < this.odometry.right_speed_cm_s &&
          this.speed.right.integral < 0.0
        ) {
          this.speed.right.integral = 0.0;
        }
      }
      const fast_measured = Math.max(
        0.0,
        this.odometry.left_speed_cm_s,
        this.odometry.right_speed_cm_s
      );
      decel_engaged =
        arc_settle_decel ||
        (this.route.arc_just_exited && fast_measured > base_speed + 2.0) ||
        (planning_step.segment_length_cm > 0.0 &&
          planning_step.action !== Action.STOP &&
          (this.route.state === RouteState.ROUTE_FOLLOW ||
            this.route.state === RouteState.ROUTE_CANDIDATE ||
            (this.route.state === RouteState.ROUTE_CLEARING &&
              this.route.passing_junction)) &&
          envelope_cap < raw_cruise_speed - 0.5 &&
          fast_measured + BRAKING_DECEL_ENGAGE_LEAD_CM_S >= envelope_cap);
    }

    /* Traction budget is enforced inside the speed loop (reference slew). */
    this.speed.traction_accel_cm_s2 = this.preset_route_enabled
      ? 0.0
      : profile.traction_accel_cm_s2;

    const speedRes = this.speed.updateDecel(
      this.left_target_cm_s,
      this.right_target_cm_s,
      this.odometry.left_speed_cm_s,
      this.odometry.right_speed_cm_s,
      dt,
      this.preset_route_enabled &&
        this.braking_reverse_active &&
        this.state === LineState.LINE_TRACKING &&
        narrow,
      decel_engaged
    );
    if (!speedRes.success) {
      this.stop(LineStopReason.LINE_STOP_ENCODER);
      return;
    }
    this.command = speedRes.command;

    const driving =
      this.state === LineState.LINE_TRACKING ||
      this.state === LineState.LINE_GAP_HOLD ||
      this.state === LineState.LINE_JUNCTION;
    if (this.esc_enabled && driving) {
      this.esc.update(
        true,
        this.recommendedEscThrottle(),
        ESC_PRECHARGE_THROTTLE,
        ESC_PRECHARGE_TIME_S,
        ESC_SLEW_PER_S,
        dt
      );
    } else {
      this.esc.stop();
    }
  }

  public haveRecentPosition(now_ms: number): boolean {
    return (
      this.have_reliable &&
      ((now_ms - this.last_reliable_ms) >>> 0) < INTERFERENCE_TIMEOUT_MS
    );
  }

  public recommendedEscThrottle(): number {
    if (
      this.state === LineState.LINE_IDLE ||
      this.state === LineState.LINE_STOPPED
    ) {
      return 0.0;
    }
    if (this.start_line_seeking) {
      return this.preset_route_enabled
        ? ESC_CRUISE_THROTTLE
        : this.profile.esc_cruise_throttle;
    }
    if (this.preset_route_enabled) {
      if (
        this.route.state === RouteState.ROUTE_BRAKING ||
        this.braking_reverse_active
      ) {
        return ESC_BRAKE_THROTTLE;
      }
      if (
        this.route.state === RouteState.ROUTE_EXECUTING ||
        this.route.arc_active ||
        this.route.arc_just_exited
      ) {
        return ESC_CORNER_THROTTLE;
      }
      const step = this.route.steps[this.route.index];
      const near_node =
        this.route.index < this.route.count &&
        step !== undefined &&
        step.segment_length_cm > 0.0 &&
        this.route.origin_cm +
          step.segment_length_cm -
          this.odometry.distance_cm <=
          25.0;
      if (
        (this.braking_active && this.braking_required_cm_s2 > 150.0) ||
        near_node
      ) {
        return Math.max(ESC_BRAKE_THROTTLE, ESC_CORNER_THROTTLE);
      }
    }
    if (
      (this.state === LineState.LINE_TRACKING &&
        Math.abs(this.observation.position) >= 3.0) ||
      Math.abs(this.yaw_rate_rad_s) >= 2.5
    ) {
      return ESC_CORNER_THROTTLE;
    }
    return this.preset_route_enabled ? ESC_CRUISE_THROTTLE : this.profile.esc_cruise_throttle;
  }
}
