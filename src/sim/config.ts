/**
 * STM32 Smart Car Simulator - Parameters & Configuration
 * Exact 1:1 parity with stm32-car-lite include/{control_config.h, motion_config.h, board_config.h}
 */

/* ==================== Control Timing & Gray Sensor ==================== */
export const CONTROL_PERIOD_MS = 2;
export const CONTROL_PERIOD_S = 0.002;
export const CONTROL_MAX_INTERVAL_MS = 6;

export const GRAY_CHANNEL_COUNT = 16;
export const GRAY_MASK_ALL = 0xffff;
export const GRAY_CENTER_INNER_MASK = 0x0180;
export const GRAY_CENTER_MASK = 0x03c0;
export const GRAY_LEFT_HALF_MASK = 0x00ff;
export const GRAY_RIGHT_HALF_MASK = 0xff00;
export const GRAY_LEFT_OUTER_MASK = 0x003f;
export const GRAY_RIGHT_OUTER_MASK = 0xfc00;
export const GRAY_BRANCH_MIN_OUTER_BITS = 3;
export const GRAY_JUNCTION_MIN_BITS = 5;
export const GRAY_JUNCTION_WIDE_MIN_BITS = 7;
export const GRAY_PASS_BRANCH_MIN_WIDTH = 7;
export const GRAY_HISTORY_WIDE_MIN_BITS = 6;
export const GRAY_FORK_WIDE_MIN_BITS = 5;
export const GRAY_FORK_NARROW_MAX_WIDTH = 3;
export const GRAY_CENTER_CLEAR_MAX_WIDTH = 4;
export const GRAY_CORNER_CUE_MIN_BITS = 5;
export const GRAY_CORNER_CUE_ASYM_CH = 2.5;

export const SENSOR_FILTER_SAMPLES = 3;
export const SENSOR_MAX_REGION_WIDTH = 12;
export const SENSOR_CONTINUITY_DISTANCE = 3.0;
export const SENSOR_CONTINUITY_MARGIN = 1.0;
export const LINE_CONFIRM_SAMPLES = 3;

export const GRAY_BUS_FAULT_CONFIRM_FRAMES = 3;
export const GRAY_BUS_FAULT_TIMEOUT_MS = 200;

/* 仿真器 map_data.isWhiteAt() 已经直接输出 1 = 目标线，保持 0 避免二次反相 */
export const GRAY_INVERT_ENABLED = 0;
export const LOST_LINE_STOP_ENABLED = 1;
export const FLOOR_SEAM_FILTER_ENABLED = 0;

/* ==================== Wheel, Encoder & Vehicle Geometry ==================== */
export const LEFT_WHEEL_DIAMETER_CM = 2.5;
export const RIGHT_WHEEL_DIAMETER_CM = 2.5;
export const WHEEL_TRACK_CM = 12.0;
export const GRAY_FORWARD_OFFSET_CM = 17.0;
export const GRAY_SENSOR_PITCH_CM = 12.0 / 15.0; // 0.8 cm (16ch total span 12.0 cm)
export const GRAY_SENSOR_HALF_SPAN_CM = 0.5 * (GRAY_CHANNEL_COUNT - 1) * GRAY_SENSOR_PITCH_CM; // 6.0

export const LEFT_COUNTS_PER_WHEEL_REV = 10000.0;
export const RIGHT_COUNTS_PER_WHEEL_REV = 10000.0;
export const ENCODER_LEFT_SIGN = 1;
export const ENCODER_RIGHT_SIGN = -1;
export const ODOMETRY_DISTANCE_SCALE = 1.0;
export const ODOMETRY_HEADING_SCALE = 0.748;

export const VEHICLE_MAX_SPEED_CM_S = 240.0;
export const ODOMETRY_MAX_SPEED_CM_S = 650.0;
export const SPEED_FILTER_TAU_S = 0.010;
export const WHEEL_TARGET_MAX_CM_S = 500.0;

/* ==================== Speed PID Inner Loop ==================== */
export const SPEED_STEER_PRIORITY_ENABLED = 1;
export const SPEED_KP = 1.8;
export const SPEED_KI = 8.0;
export const SPEED_KD = 0.0;
export const SPEED_INTEGRAL_LIMIT = 10.0;
export const SPEED_FEEDFORWARD = 255.0 / VEHICLE_MAX_SPEED_CM_S;

export const MOTOR_PWM_LIMIT = 255.0;
export const PID_INTEGRAL_LIMIT = 20.0;
export const PID_DERIVATIVE_TAU_S = 0.010;

/* Simulator motor/chassis plant parameters (lightweight <200g car).
 * MOTOR_MAX_DECEL_CM_S2 represents TB6612 active short-brake wheel torque cap;
 * actual ground braking is bounded by ChassisDynamics Coulomb tire friction
 * (~463 cm/s^2 at ESC=0, matching firmware de0a89e BRAKING_SAFE_DECEL_CM_S2=450). */
export const MOTOR_RESPONSE_TAU_S = 0.040;
export const MOTOR_COAST_TAU_S = 0.350;
export const MOTOR_BRAKE_TAU_S = 0.045;
export const MOTOR_MAX_ACCEL_CM_S2 = 1200.0;
export const MOTOR_MAX_DECEL_CM_S2 = 700.0;
export const MOTOR_REVERSE_BRAKE_DECEL_CM_S2 = 900.0;

/* Stall & Reverse Protection */
export const SPEED_STALL_TARGET_CM_S = 3.0;
export const SPEED_STALL_MEASURED_CM_S = 0.5;
export const SPEED_STALL_TIMEOUT_S = 0.350;
export const SPEED_REVERSE_THRESHOLD_CM_S = 0.5;
export const SPEED_REVERSE_CONFIRM_S = 0.050;
export const SPEED_REVERSE_CONFIRM_CM = 0.10;
export const SPEED_REVERSE_IMMEDIATE_CM_S = 5.0;

/* ==================== Cascade Steering: Outer Quadratic PD + Inner 500 Hz LADRC/PID ==================== */
export const OUTER_KP1_RAD_S = 0.040;
export const OUTER_KP2_RAD_S = 0.032;
export const OUTER_EDGE_KP2_RAD_S = 0.270;
export const OUTER_KD_RAD_S = 0.0014;
export const OUTER_DERIVATIVE_TAU_S = 0.012;
export const OUTER_CURVE_SPEED_REF_CM_S = 90.0;
export const OUTER_CURVE_SPEED_MAX_SCALE = 2.2;
export const OUTER_MAX_YAW_RATE_RAD_S = 18.0;

export const STEER_YAW_FF_CM_S_PER_RAD_S = WHEEL_TRACK_CM / (2.0 * ODOMETRY_HEADING_SCALE);
export const LADRC_B0 = 6.0;
export const LADRC_WC_RAD_S = 28.0;
export const LADRC_WO_RAD_S = 90.0;
export const LADRC_Z2_LIMIT = 240.0;
export const LADRC_Z2_LEAK_PER_S = 23.5;

export const YAW_RATE_PID_KP = 3.2;
export const YAW_RATE_PID_KI = 20.0;
export const YAW_RATE_PID_KD = 0.015;
export const YAW_RATE_PID_INTEGRAL_LIMIT = 2.5;
export const YAW_RATE_PID_DERIVATIVE_TAU_S = 0.004;
export const ENCODER_YAW_DAMPING_CM_S_PER_RAD_S = 4.0;

export const STEERING_FEEDBACK_MIN_CM_S = 5.0;
export const STEERING_FEEDBACK_MIN_HALF_CM_S = 0.1;

/* ==================== Pure Line-Follow & Heading Hold ==================== */
export const PURE_CURVE_SLOWDOWN_MAX = 0.35;
export const PURE_CORNER_MEMORY_MS = 120;
export const PURE_CORNER_MEMORY_CM = 10.0;
export const PURE_CORNER_CLEAR_CM = 5.0;
export const PURE_CORNER_SEARCH_RADIUS_CM = 9.5;
export const PURE_CORNER_SEARCH_MAX_CM = 40.0;
export const PURE_CORNER_SEARCH_TIMEOUT_MS = 1200;
export const PURE_CORNER_SEARCH_MAX_TURN_RAD = 3.3;
/* Acute-corner search: after TIGHTEN_START the radius shrinks linearly to the
 * pivot radius (inner wheel ~stopped) so 120°..135° corners are reachable. */
export const PURE_CORNER_TIGHTEN_START_RAD = 1.0;
export const PURE_CORNER_TIGHTEN_END_RAD = 1.6;
export const PURE_CORNER_PIVOT_RADIUS_CM = 6.0;
export const PURE_CORNER_MIN_SPEED_CM_S = 25.0;

export const HEADING_HOLD_LOOKBACK_MS = 20;
export const HEADING_HOLD_KP_RAD_S_PER_RAD = 4.5; /* motion_config.h HEADING_HOLD_KP_RAD_S_PER_RAD */
export const HEADING_HOLD_KP_RAD_S = HEADING_HOLD_KP_RAD_S_PER_RAD;
export const HEADING_HOLD_MAX_YAW_RATE_RAD_S = 6.0;
export const HEADING_HISTORY_CAPACITY = 16;
export const HEADING_KP_CM_S_PER_RAD = 12.0;

export const LINE_FOLLOW_SPEED_NO_ESC_CM_S = 100.0;
export const HOLD_SPEED_NO_ESC_CM_S = 80.0;
export const AMBIGUOUS_SPEED_NO_ESC_CM_S = 100.0;
export const LINE_FOLLOW_SPEED_ESC_CM_S = 120.0;
export const HOLD_SPEED_ESC_CM_S = 100.0;
export const AMBIGUOUS_SPEED_ESC_CM_S = 120.0;

/* Default no-ESC aliases matching firmware default ESC_ENABLED=0 */
export const LINE_FOLLOW_SPEED_CM_S = LINE_FOLLOW_SPEED_NO_ESC_CM_S;
export const HOLD_SPEED_CM_S = HOLD_SPEED_NO_ESC_CM_S;
export const AMBIGUOUS_SPEED_CM_S = AMBIGUOUS_SPEED_NO_ESC_CM_S;

export const INTERFERENCE_TIMEOUT_MS = 400;
export const INTERFERENCE_MAX_DISTANCE_CM = 15.0;
export const START_LINE_SEEK_SPEED_CM_S = HOLD_SPEED_CM_S;
export const START_LINE_SEEK_TIMEOUT_MS = 3000;
export const START_LINE_SEEK_MAX_CM = 80.0;
export const POSE_BOUNDED_LOSS_MS = 2000;
export const POSE_BOUNDED_LOSS_CM = 30.0;

/* ==================== Physical Grip Model & Speed Profiles (motion_config.h) ==================== */
/* Design-time physics used by the firmware to derive friction-limited speeds.
 * They are NOT measured online: the stable profile assumes the worst case
 * (minimum fan downforce, kinetic friction), the faster profiles progressively
 * trust more grip. All values are generic and track-independent. */
export const VEHICLE_MASS_KG = 0.2;
export const GRAVITY_CM_S2 = 981.0;
export const DOWNFORCE_MIN_N = 1.0;
export const DOWNFORCE_MAX_N = 5.0;
export const TIRE_MU_STATIC = 0.75;
export const TIRE_MU_KINETIC = 0.55;

export const SPEED_PROFILE_STABLE = 1;
export const SPEED_PROFILE_FAST = 2;
export const SPEED_PROFILE_EXTREME = 3;
export const SPEED_PROFILE = SPEED_PROFILE_STABLE;

/** Per-profile tunables (portable: only curve/line handling, no track geometry). */
export interface SpeedProfileTable {
  name: string;
  line_speed_esc_cm_s: number;
  line_speed_no_esc_cm_s: number;
  hold_speed_esc_cm_s: number;
  hold_speed_no_esc_cm_s: number;
  /** Fan downforce the profile is allowed to rely on (N, only when ESC enabled). */
  downforce_assumed_n: number;
  /** Lateral (cornering) design friction coefficient. */
  grip_mu: number;
  /** Longitudinal / yaw-acceleration design friction coefficient. */
  traction_mu: number;
  /** Fan throttle on straights in pure line-follow (corners/braking use ESC_CORNER/BRAKE). */
  esc_cruise_throttle: number;
}

export const SPEED_PROFILE_TABLES: Record<number, SpeedProfileTable> = {
  [SPEED_PROFILE_STABLE]: {
    name: '稳定版 STABLE',
    line_speed_esc_cm_s: 120.0,
    line_speed_no_esc_cm_s: 100.0,
    hold_speed_esc_cm_s: 100.0,
    hold_speed_no_esc_cm_s: 80.0,
    downforce_assumed_n: DOWNFORCE_MIN_N,
    grip_mu: 0.8 * TIRE_MU_KINETIC,
    traction_mu: 0.85 * TIRE_MU_STATIC,
    esc_cruise_throttle: 0.35,
  },
  [SPEED_PROFILE_FAST]: {
    name: '快速版 FAST',
    line_speed_esc_cm_s: 150.0,
    line_speed_no_esc_cm_s: 125.0,
    hold_speed_esc_cm_s: 120.0,
    hold_speed_no_esc_cm_s: 100.0,
    downforce_assumed_n: 2.0,
    grip_mu: TIRE_MU_KINETIC,
    traction_mu: 0.5 * (TIRE_MU_KINETIC + TIRE_MU_STATIC),
    esc_cruise_throttle: 0.50,
  },
  [SPEED_PROFILE_EXTREME]: {
    name: '极速版 EXTREME',
    line_speed_esc_cm_s: 165.0,
    line_speed_no_esc_cm_s: 145.0,
    hold_speed_esc_cm_s: 140.0,
    hold_speed_no_esc_cm_s: 115.0,
    downforce_assumed_n: 3.5,
    grip_mu: 0.9 * TIRE_MU_STATIC,
    traction_mu: TIRE_MU_STATIC,
    esc_cruise_throttle: 0.70,
  },
};

/** Effective vertical acceleration (cm/s^2) seen by the tyres with downforce `f_n`. */
export function gripGravityCmS2(downforce_n: number): number {
  return GRAVITY_CM_S2 * (1.0 + downforce_n / (VEHICLE_MASS_KG * 9.81));
}

export interface SpeedProfile extends SpeedProfileTable {
  id: number;
  line_speed_cm_s: number;
  hold_speed_cm_s: number;
  /** Lateral acceleration budget for curve speed limits (cm/s^2). */
  lat_accel_cm_s2: number;
  /** Per-wheel target slew budget (cm/s^2). */
  traction_accel_cm_s2: number;
}

export function speedProfileParams(id: number, esc_enabled: boolean): SpeedProfile {
  const table = SPEED_PROFILE_TABLES[id] ?? SPEED_PROFILE_TABLES[SPEED_PROFILE_STABLE];
  const resolvedId = SPEED_PROFILE_TABLES[id] ? id : SPEED_PROFILE_STABLE;
  const f = esc_enabled ? table.downforce_assumed_n : 0.0;
  const g_eff = gripGravityCmS2(f);
  return {
    ...table,
    id: resolvedId,
    line_speed_cm_s: esc_enabled ? table.line_speed_esc_cm_s : table.line_speed_no_esc_cm_s,
    hold_speed_cm_s: esc_enabled ? table.hold_speed_esc_cm_s : table.hold_speed_no_esc_cm_s,
    lat_accel_cm_s2: table.grip_mu * g_eff,
    traction_accel_cm_s2: TRACTION_REAR_LOAD_SHARE * table.traction_mu * g_eff,
  };
}

/** Rear-axle share of the normal load used for the traction budget. */
export const TRACTION_REAR_LOAD_SHARE = 0.75;
/** Pure-mode curve governor: minimum speed it may command (cm/s). */
export const CURVE_GOVERNOR_MIN_SPEED_CM_S = 30.0;
/** Measured-curvature estimate ignores speeds below this (cm/s). */
export const CURVE_GOVERNOR_SPEED_FLOOR_CM_S = 20.0;

/* ==================== ESC Suction Fan ==================== */
export const ESC_ENABLED = 0;
export const ESC_PWM_HZ = 400;
export const ESC_BIDIRECTIONAL = 1;
export const ESC_MIN_US = 1000;
export const ESC_NEUTRAL_US = 1500;
export const ESC_MAX_US = 2000;
export const ESC_IDLE_US = ESC_BIDIRECTIONAL ? ESC_NEUTRAL_US : ESC_MIN_US;
export const ESC_PRECHARGE_THROTTLE = 0.35;
export const ESC_PRECHARGE_TIME_S = 0.25;
export const ESC_CRUISE_THROTTLE = 0.35;
export const ESC_BRAKE_THROTTLE = 0.65;
export const ESC_CORNER_THROTTLE = 0.65;
export const ESC_SLEW_PER_S = 3.5;

/* ==================== Acceleration, Braking & Speed Envelope ==================== */
export const STARTUP_RAMP_TIME_S = 0.30;
export const TARGET_RISE_CM_S2 = 1350.0;
export const TRACKING_SPEED_LEAD_CM_S = 80.0;

export const TURN_APPROACH_SLOWDOWN_ENABLED = 1;
export const TURN_EXIT_ACCEL_ENABLED = 1;
export const TURN_EXIT_ACCEL_CM_S2 = 1350.0;
export const POST_TURN_SLOW_ACCEL_CM_S2 = 380.0;
export const POST_TURN_UNALIGNED_SPEED_CM_S = 115.0;
export const POST_TURN_CENTER_LIMIT = 1.5;
export const POST_TURN_ALIGNED_HEADING_RAD = 0.06;
export const POST_TURN_ALIGNED_YAW_RATE_RAD_S = 0.50;

export const BRAKING_ACCEL_FILTER_TAU_S = 0.080;
export const BRAKING_CALIBRATION_CONFIRMED = 1;
export const BRAKING_SAFE_DECEL_CM_S2 = 450.0;
export const BRAKING_DISTANCE_MARGIN_CM = 2.0;
export const BRAKING_TARGET_JERK_CM_S3 = 12000.0;
export const BRAKING_ENVELOPE_MARGIN_CM = 4.0;

export const BRAKING_DECEL_ENGAGE_LEAD_CM_S = 4.0;
export const BRAKING_DECEL_FF_SCALE = 0.22;
export const BRAKING_DECEL_STEER_MIN_CM_S = 1.2;
export const BRAKING_DECEL_FADE_BAND_MIN_CM_S = 3.0;
export const BRAKING_DECEL_FADE_BAND_RATIO = 0.04;
export const BRAKING_DECEL_INTEGRAL_CLEAR_CM_S = 1.5;

export const MOTOR_REVERSE_BRAKE_ENABLED = 0;
export const BRAKING_REVERSE_HARDWARE_CONFIRMED = 0;
export const BRAKING_REVERSE_MAX_MS = 250;
export const REVERSE_BRAKE_MIN_CRUISE_CM_S = 200;
export const BRAKING_REVERSE_MIN_SPEED_CM_S = 8.0;
export const BRAKING_REVERSE_GUARD_CM = 3.0;
export const REVERSE_BRAKE_MARGIN_CM_S = 3.0;
export const REVERSE_BRAKE_KP = 4.0;
export const REVERSE_BRAKE_MAX_PWM = 80.0;

/* ==================== Corner Arc & Junction Parameters ==================== */
export const CORNER_RADIUS_CM = GRAY_FORWARD_OFFSET_CM;
export const CORNER_MAX_HALF_RATIO = 0.8;
export const CORNER_HEADING_KP = 8.0;

export const CORNER_ARC_RADIUS_CM = 11.5;
export const CORNER_ARC_GRID_RADIUS_CM = 9.5;
export const CORNER_ARC_SPEED_CM_S = 80.0;
export const CORNER_ARC_HEADING_KP = 28.0;
export const CORNER_ARC_RADIAL_KP = 0.16;
export const CORNER_ARC_RADIAL_MAX_RAD = 0.45;
export const CORNER_ARC_EXIT_DAMPING = 4.5;
export const CORNER_ARC_DIFF_SLEW_CM_S2 = 2400.0;
export const CORNER_ARC_ENTER_TOL_CM = 2.0;
export const CORNER_ARC_ENTRY_LEAD_S = 0.045;
export const CORNER_ARC_CONFIRM_LAG_CM = 1.0;
export const CORNER_ARC_MIN_LEG_MARGIN_CM = 4.0;
export const CORNER_ARC_MAX_DIFF_RATIO = 0.86;
export const CORNER_ARC_MAX_EXTRA_DIFF_CM_S = 18.0;
export const CORNER_ARC_SETTLE_RAD = 0.20;
export const CORNER_ARC_SETTLE_ACCEL_RAD_S2 = 32.0;
export const CORNER_ARC_SETTLE_DAMPING = 4.5;
export const CORNER_ARC_SETTLE_MIN_DIFF_CM_S = 3.5;
export const CORNER_ARC_EXIT_TOL_RAD = 0.02;
export const CORNER_ARC_MIN_PROGRESS_RATIO = 0.55;
export const CORNER_ARC_EXIT_LEAD_S = 0.05;
export const CORNER_ARC_EXIT_ANGLE_RAD = 0.05;
export const CORNER_ARC_EXIT_TOL_CM = 6.0;
export const CORNER_ARC_EXIT_ALONG_TOL_CM = 6.0;
export const CORNER_ARC_EXIT_PROGRESS_RAD = 0.06;

export const STRAIGHT_YAW_DAMPING = 2.8;

export const JUNCTION_APPROACH_SPEED_CM_S = 50.0;
export const JUNCTION_CONFIRM_SAMPLES = 3;
export const JUNCTION_CONFIRM_DISTANCE_CM = 0.10;
export const JUNCTION_EARLY_CONFIRM_SAMPLES = 2;
export const JUNCTION_EARLY_CONFIRM_CM = 0.05;
export const JUNCTION_EDGE_CONFIRM_SAMPLES = 4;
export const JUNCTION_EDGE_CONFIRM_CM = 0.15;
export const JUNCTION_EDGE_MAX_WIDTH = 4;
export const JUNCTION_SMOOTH_POSITION_STEP = 2.0;
export const JUNCTION_CONFIRM_TIMEOUT_MS = 100;
export const JUNCTION_CENTER_MEMORY_MS = 250;
export const JUNCTION_CENTER_MEMORY_CM = 1.5;
export const JUNCTION_ACTION_TIMEOUT_MS = 3000;
export const JUNCTION_STRAIGHT_TIMEOUT_MS = 4500;
export const JUNCTION_CLEAR_TIMEOUT_MS = 1500;
export const JUNCTION_TURN_MIN_RAD = 1.35;
export const JUNCTION_EXIT_CONFIRM_MS = 50;
export const JUNCTION_EXIT_CONFIRM_CM = 0.25;
export const JUNCTION_EXIT_ANGLE_MARGIN_RATIO = 0.05;
export const JUNCTION_PASS_SPEED_CM_S = 60.0;
export const JUNCTION_TURN_MAX_RAD = 2.1;
export const JUNCTION_WRONG_WAY_RAD = 0.35;
export const JUNCTION_CENTER_LIMIT = 2.0;
export const JUNCTION_CAPTURE_MIN_RAD = 0.70;
export const JUNCTION_EXIT_ALIGNMENT_RAD = 0.15;
export const TURN_PIVOT_APPROACH_CM = GRAY_FORWARD_OFFSET_CM;
export const JUNCTION_EXIT_REWIND_RAD = 0.17;
export const JUNCTION_APPROACH_TIMEOUT_MS = 3000;
export const JUNCTION_CLEAR_MAX_CM = 20.0;
export const JUNCTION_CAPTURE_MIN_TURN_CM_S = 0.8;
export const JUNCTION_CAPTURE_CENTER_BIAS_CM_S = 1.2;
export const JUNCTION_CAPTURE_HEADING_KP = 8.0;
export const JUNCTION_TURN_TARGET_RAD = 1.570796327;
export const JUNCTION_SETTLE_BAND_RAD = 0.60;
export const JUNCTION_PASS_ALIGNED_RAD = 0.10;
export const JUNCTION_PASS_SETTLED_YAW_RAD_S = 0.15;
export const JUNCTION_SETTLE_SPEED_CM_S = WHEEL_TARGET_MAX_CM_S;
export const JUNCTION_SETTLE_HEADING_KP = 24.0;
export const JUNCTION_SETTLE_MAX_ERR_RAD = 0.06;
export const JUNCTION_SETTLE_MIN_DIFF_CM_S = 6.0;
export const JUNCTION_YAW_DAMPING = 2.5;
export const JUNCTION_YAW_FILTER_TAU_S = 0.030;
export const JUNCTION_EXIT_SPEED_CM_S = 60.0;
export const JUNCTION_SEARCH_TIMEOUT_MS = 2000;
export const JUNCTION_SEARCH_MAX_CM = 12.0;
export const JUNCTION_ENTRY_BRAKE_TIMEOUT_MS = 2000;
export const JUNCTION_ENTRY_BRAKE_MAX_CM = 24.0;
export const JUNCTION_COUNT_CLEAR_MS = 50;
export const JUNCTION_COUNT_CLEAR_CM = 2.0;
export const JUNCTION_STRAIGHT_EXIT_MAX_WIDTH = 6;
export const JUNCTION_ADJACENT_EXIT_MS = 20;
export const JUNCTION_ADJACENT_EXIT_CM = 0.30;

export const FORK_PASS_MIN_CM = 4.0;
export const FORK_PASS_MAX_CM = 45.0;

/* ==================== Route Navigation & Generic INS Roundabout ==================== */
export const ROUTE_NO_EARLY_STRAIGHT_GATE = 1;
export const ROUTE_MAX_STEPS = 64;
export const ROUTE_START_X_CM = 0.0;
export const ROUTE_START_Y_CM = 110.0;
export const ROUTE_START_HEADING_RAD = -Math.PI / 2;
export const ROUTE_REPEAT_COUNT = 1;
export const ROUTE_WAYPOINT_MARGIN_CM = 5.0;
export const ROUTE_GATE_LOOKAHEAD_CM = GRAY_FORWARD_OFFSET_CM + GRAY_SENSOR_HALF_SPAN_CM; // 23.0
export const ROUTE_WAYPOINT_GATE_CM = 12.0;
export const ROUTE_WAYPOINT_EXIT_CM = 14.0;
export const ROUTE_WAYPOINT_EXIT_ANGLE_RAD = 0.12;
export const ROUTE_CLEAR_POSE_CM = 2.0;
export const JUNCTION_CROSS_KP = 2.0;
export const POSE_PURSUIT_LOOKAHEAD_CM = 30.0;

export const ROUTE_SHORT_SPEED_CM_S = 60.0;
export const ROUTE_LONG_SEGMENT_CM = 70.0;
export const NAVIGATION_RECOVERY_MS = 1200;
export const NAVIGATION_RECOVERY_CM = 12.0;
export const NAVIGATION_RECOVERY_SPEED_CM_S = 16.0;

export const HEXAGON_MAX_ANGLE_DEG = 720.0;
export const HEXAGON_ACTION_TIMEOUT_MS = 30000;
export const HEXAGON_ACTION_MAX_CM = 400.0;
export const HEXAGON_OVERANGLE_RAD = 2.0943951;

export const HEXAGON_ARC_RADIUS_CM = 32.5;
export const HEXAGON_ARC_APPROACH_CM = GRAY_FORWARD_OFFSET_CM + 6.0; // 23.0
export const HEXAGON_ARC_HEADING_KP = 24.0;
export const HEXAGON_ARC_RADIAL_KP = 0.04;
export const HEXAGON_ARC_RADIAL_MAX_RAD = 0.25;
export const HEXAGON_ARC_YAW_DAMPING = 1.5;
export const HEXAGON_ARC_EXIT_TOL_RAD = 0.05;
export const HEXAGON_ARC_MIN_PROGRESS_RATIO = 0.75;

/* ==================== Compatibility Exports (for unmigrated legacy modules/tests) ==================== */
export const POSITION_KP_CM_S = 1.8;
export const POSITION_KI_CM_S = 0.0;
export const POSITION_KD_CM_S = 0.025;
export const POSITION_CURVE_SLOWDOWN = 0.0;
export const COMPONENT_CROSS_MAX_CM = 20.0;
export const COMPONENT_CROSS_MS = 1000;
export const COMPONENT_RECOVERY_SPEED_CM_S = 60.0;
export const COMPONENT_RECOVERY_MAX_CM = 12.0;
export const COMPONENT_RECOVERY_TIMEOUT_MS = 1200;
export const JUNCTION_SHORT_LINK_EXIT_POSITION_LIMIT = 3.0;
export const JUNCTION_EXIT_SEARCH_SPEED_CM_S = 16.0;
export const JUNCTION_EXIT_SEARCH_MAX_CM = 12.0;
export const JUNCTION_EXIT_SEARCH_TIMEOUT_MS = 1200;
export const JUNCTION_EXIT_SEARCH_EDGE_STABLE_MS = 250;
export const JUNCTION_EXIT_SEARCH_EDGE_STABLE_CM = 6.0;
export const JUNCTION_POSE_GRAY_SPREAD = 4.0;
export const POSE_GRAY_TRIM = 0.25;
export const ROUTE_WAYPOINT_CONFIRM_CM = 2.5;
export const ROUTE_WAYPOINT_FALLBACK_CM = 18.0;
export const ROUTE_WAYPOINT_RING_CONFIRM_CM = 6.0;
export const ROUTE_WAYPOINT_MAX_PASSED_LAG_CM = 30.0;
export const HEXAGON_SPEED_CM_S = 28.0;
export const HEXAGON_LEG_SPEED_CM_S = 45.0;
export const HEXAGON_PIVOT_LEAD_CM = 4.0;
export const HEXAGON_TURN_KP = 40.0;
export const HEXAGON_TURN_DAMPING = 2.0;
export const HEXAGON_ENTRY_MIN_RAD = 0.35;
export const HEXAGON_ENTRY_TIMEOUT_MS = 3000;
export const HEXAGON_ENTRY_MAX_CM = 30.0;
export const HEXAGON_EXIT_TIMEOUT_MS = 3000;
export const HEXAGON_EXIT_MAX_CM = 30.0;
export const HEXAGON_EXIT_CONFIRM_MS = 100;
export const HEXAGON_EXIT_CONFIRM_CM = 0.5;
export const HEXAGON_ENTRY_LOST_MS = 1200;
export const HEXAGON_ENTRY_LOST_CM = 12.0;
export const HEXAGON_CENTER_X_CM = 310.0;
export const HEXAGON_CENTER_Y_CM = 165.0;
export const HEXAGON_SIDE_CM = 35.0;
export const HEXAGON_TURN_RAD = Math.PI / 3.0;
export const HEXAGON_ENTRY_TURN_RAD = Math.PI / 6.0;
export const HEXAGON_TURN_TOL_RAD = 0.06;
export const HEXAGON_LEG_START_MARGIN_CM = 1.5;
export const HEXAGON_EXIT_LINE_SAMPLES = LINE_CONFIRM_SAMPLES;
export const HEXAGON_ENTRY_APPROACH_MAX_CM = 35.0;
export const HEXAGON_LEG_CROSS_MAX_CM = 10.0;
