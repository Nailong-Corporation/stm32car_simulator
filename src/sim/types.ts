/**
 * STM32 Smart Car Simulator - Type Definitions
 * Exact parity with stm32-car-lite include/{route.h, gray_sensor.h, odometry.h, line_follow.h, steer_control.h}
 */

export enum Action {
  LEFT = 0,
  RIGHT = 1,
  STRAIGHT = 2,
  STOP = 3,
  CUSTOM_TURN = 4,
  HEXAGON = 5,
  FORK_LEFT = 6,
  FORK_RIGHT = 7,
}

export enum CornerArcDisabledReason {
  CORNER_ARC_ENABLED_OK = 0,
  CORNER_ARC_DISABLED_CONFIG = 1,
  CORNER_ARC_DISABLED_RADIUS = 2,
  CORNER_ARC_DISABLED_ACTION = 3,
  CORNER_ARC_DISABLED_NEXT_LEG = 4,
  CORNER_ARC_DISABLED_BRAKE_OVERRUN = 5,
  /* Convenience aliases */
  NONE = 0,
  CONFIG = 1,
  RADIUS = 2,
  ACTION = 3,
  NEXT_LEG_SHORT = 4,
  BRAKE_OVERRUN = 5,
}

export enum SteerInnerMode {
  STEER_INNER_LADRC = 1,
  STEER_INNER_PID = 2,
}

export interface RouteStep {
  segment_length_cm: number;   /* 本段弧长里程门禁（cm，沿弯道/斜线累计）；0 表示仅按 junction_count 授权 */
  junction_count: number;      /* 仅当 segment_length_cm == 0 时作路口计数授权；正段距时仅作诊断 */
  action: Action;              /* 路口动作 */
  cruise_speed: number;        /* 本段巡航速度上限（cm/s，非 PWM） */
  turn_speed: number;          /* 入口/过弯/分叉过口轮速上限（cm/s） */
  angle_deg: number;           /* CUSTOM_TURN / HEXAGON：目标角（度，右正左负）；其余填 0 */
  corner_arc_enabled: boolean; /* 大角度转弯启用局部 INS 滚动圆弧；FORK/STRAIGHT/HEXAGON/STOP 填 false */
  turn_approach_cm: number;    /* 非圆弧枢轴直走距离（cm，0 用 TURN_PIVOT_APPROACH_CM）；HEXAGON 用其设定入环距离 */
  arc_radius_cm?: number;      /* 每步可选圆弧半径（cm，0/缺省使用 CORNER_ARC_RADIUS_CM） */
  short_link_cm?: number;      /* Optional legacy field */
  comment?: string;            /* Associated comment in route_table.c */
  rawLine?: string;
}

export enum RouteState {
  ROUTE_FOLLOW = 0,
  ROUTE_CANDIDATE = 1,
  ROUTE_EXECUTING = 2,
  ROUTE_CLEARING = 3,
  ROUTE_FINISHED = 4,
  ROUTE_FAILED = 5,
  ROUTE_DISABLED = 6,
  ROUTE_BRAKING = 7,
  ROUTE_RECOVERING = 8,
}

export enum RouteBarHoldState {
  ROUTE_BAR_HOLD_NONE = 0,
  ROUTE_BAR_HOLD_PENDING = 1,
  ROUTE_BAR_HOLD_PASS = 2,
  ROUTE_BAR_HOLD_TARGET = 3,
  ROUTE_BAR_HOLD_SIDE = 4, /* Partial passage evidence; no corner anchor until a fresh full bar */
}

export enum RouteFailure {
  ROUTE_FAILURE_NONE = 0,
  ROUTE_FAILURE_INVALID = 1,
  ROUTE_FAILURE_WINDOW = 2,
  ROUTE_FAILURE_CONFIRM_TIMEOUT = 4,
  ROUTE_FAILURE_ACTION_TIMEOUT = 5,
  ROUTE_FAILURE_TURN_LIMIT = 6,
  ROUTE_FAILURE_WRONG_WAY = 7,
  ROUTE_FAILURE_EXIT_RECAPTURE = 8,
  ROUTE_FAILURE_SEARCH = 9,
  ROUTE_FAILURE_ENTRY_SPEED = 10,
  ROUTE_FAILURE_EXIT_LOST = 11,
  ROUTE_FAILURE_CLEAR_LINE_LOST = 12,
  ROUTE_FAILURE_BRAKE_DISTANCE = 13,
}

export enum JunctionEvidence {
  JUNCTION_EVIDENCE_NONE = 0,
  JUNCTION_EVIDENCE_CENTER_BRANCH = 1,
  JUNCTION_EVIDENCE_EDGE = 2,
  JUNCTION_EVIDENCE_SEPARATED = 3,
}

export enum JunctionReject {
  JUNCTION_REJECT_NONE = 0,
  JUNCTION_REJECT_SHAPE = 1,
  JUNCTION_REJECT_HISTORY = 2,
  JUNCTION_REJECT_SAMPLE_GAP = 3,
  JUNCTION_REJECT_SIDE_CHANGE = 4,
  JUNCTION_REJECT_SMOOTH_EDGE = 5,
}

export enum HexagonState {
  HEXAGON_OFF = 0,
  HEXAGON_ENTERING = 1,
  HEXAGON_FOLLOWING = 2,
  HEXAGON_EXIT_CANDIDATE = 3,
  HEXAGON_EXITING = 4,
  HEXAGON_DONE = 5,
}

export interface HexagonNavigation {
  state: HexagonState;
  phase_ms: number;
  action_ms: number;
  line_ms: number;
  branch_ms: number;
  center_ms: number;
  phase_cm: number;
  line_cm: number;
  branch_cm: number;
  center_cm: number;
  hold_heading: number;
  line_samples: number;
  branch_samples: number;
  center_samples: number;
  line_seen: boolean;
  use_line: boolean;
  center_pending: boolean;
  exit_armed: boolean;
  target_heading: number;
  turning: boolean;
  speed_cm_s: number;
  /* Generic INS circular-arc state (R = HEXAGON_ARC_RADIUS_CM), dynamically anchored at entry. */
  center_x_cm: number;
  center_y_cm: number;
  radius_err_cm: number;
  arc_progress_rad: number;
  last_alpha_rad: number;
}

export enum GrayKind {
  GRAY_VALID = 0,
  GRAY_NONE = 1,
  GRAY_AMBIGUOUS = 2,
}

export interface GrayObservation {
  kind: GrayKind;
  raw_mask: number;       /* bit i = S_i; 1: line detected, 0: ground */
  line_mask: number;      /* After polarity & filter: 1 = target line */
  selected_mask: number;
  white_count: number;    /* 目标线路数 */
  region_count: number;
  position: number;       /* -7.0 to +7.0 weighted center */
  prefilter_mask: number;
  seam_mask: number;
}

export enum LineState {
  LINE_IDLE = 0,
  LINE_TRACKING = 1,
  LINE_GAP_HOLD = 2,
  LINE_JUNCTION = 3,
  LINE_STOPPED = 4,
}

export enum LineStopReason {
  LINE_STOP_NONE = 0,
  LINE_STOP_REQUEST = 1,
  LINE_STOP_LOST = 2,
  LINE_STOP_FAULT = 3,
  LINE_STOP_ENCODER = 4,
  LINE_STOP_CALIBRATION = 5,
  LINE_STOP_ROUTE = 6,
  LINE_STOP_ROUTE_COMPLETE = 7,
  LINE_STOP_IMU = 8,
  LINE_STOP_TILT = 9,
}

export enum LineStartResult {
  LINE_START_NONE = 0,
  LINE_START_ACCEPTED = 1,
  LINE_START_REJECTED_LINE = 2,
  LINE_START_REJECTED_CALIBRATION = 3,
  LINE_START_REJECTED_ROUTE = 4,
  LINE_START_REJECTED_FAULT = 5,
  LINE_START_ALREADY_RUNNING = 6,
  LINE_START_AUTO_RESUMED = 7,
}

export enum HeadingSource {
  HEADING_ENCODER = 0,
  HEADING_IMU = 1,
}

export enum HeadingFallbackReason {
  HEADING_FALLBACK_NONE = 0,
  HEADING_FALLBACK_STARTUP = 1,
  HEADING_FALLBACK_DATA = 2,
  HEADING_FALLBACK_I2C = 3,
}

export enum HeadingSample {
  HEADING_SAMPLE_OK = 0,
  HEADING_SAMPLE_STALE = 1,
  HEADING_SAMPLE_FAULT_I2C = 2,
  HEADING_SAMPLE_FAULT_DATA = 3,
}

export interface HeadingHistorySample {
  ms: number;
  heading_rad: number;
}

export interface EncoderCounts {
  left: number;   /* 16-bit uint */
  right: number;  /* 16-bit uint */
}

export interface OdometryCalibration {
  left_diameter_cm: number;
  right_diameter_cm: number;
  left_counts_per_rev: number;
  right_counts_per_rev: number;
  track_cm: number;
  left_sign: number;
  right_sign: number;
  confirmed: boolean;
}

export interface MotorCommand {
  left_pwm: number;   /* 0..255 (negative only when reverse braking enabled) */
  right_pwm: number;  /* 0..255 */
  left_forward: boolean;
  right_forward: boolean;
  standby: boolean;
}
