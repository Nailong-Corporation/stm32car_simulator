import {
  Action,
  CornerArcDisabledReason,
  GrayKind,
  HexagonState,
  JunctionEvidence,
  JunctionReject,
  RouteBarHoldState,
  RouteFailure,
  RouteState,
  type GrayObservation,
  type HexagonNavigation,
  type RouteStep,
} from './types';
import {
  BRAKING_CALIBRATION_CONFIRMED,
  BRAKING_SAFE_DECEL_CM_S2,
  CONTROL_MAX_INTERVAL_MS,
  CORNER_ARC_CONFIRM_LAG_CM,
  CORNER_ARC_DIFF_SLEW_CM_S2,
  CORNER_ARC_ENTER_TOL_CM,
  CORNER_ARC_ENTRY_LEAD_S,
  CORNER_ARC_EXIT_TOL_CM,
  CORNER_ARC_EXIT_TOL_RAD,
  CORNER_ARC_MIN_LEG_MARGIN_CM,
  CORNER_ARC_MIN_PROGRESS_RATIO,
  CORNER_ARC_RADIAL_KP,
  CORNER_ARC_RADIAL_MAX_RAD,
  CORNER_ARC_RADIUS_CM,
  CORNER_ARC_SETTLE_ACCEL_RAD_S2,
  CORNER_ARC_SETTLE_RAD,
  CORNER_ARC_SPEED_CM_S,
  FORK_PASS_MAX_CM,
  FORK_PASS_MIN_CM,
  GRAY_BRANCH_MIN_OUTER_BITS,
  GRAY_CENTER_INNER_MASK,
  GRAY_CENTER_MASK,
  GRAY_CHANNEL_COUNT,
  GRAY_FORK_WIDE_MIN_BITS,
  GRAY_FORWARD_OFFSET_CM,
  GRAY_HISTORY_WIDE_MIN_BITS,
  GRAY_JUNCTION_MIN_BITS,
  GRAY_JUNCTION_WIDE_MIN_BITS,
  GRAY_LEFT_HALF_MASK,
  GRAY_LEFT_OUTER_MASK,
  GRAY_MASK_ALL,
  GRAY_PASS_BRANCH_MIN_WIDTH,
  GRAY_RIGHT_HALF_MASK,
  GRAY_RIGHT_OUTER_MASK,
  HEXAGON_ACTION_MAX_CM,
  HEXAGON_ACTION_TIMEOUT_MS,
  HEXAGON_ARC_APPROACH_CM,
  HEXAGON_ARC_EXIT_TOL_RAD,
  HEXAGON_ARC_MIN_PROGRESS_RATIO,
  HEXAGON_ARC_RADIAL_KP,
  HEXAGON_ARC_RADIAL_MAX_RAD,
  HEXAGON_ARC_RADIUS_CM,
  HEXAGON_MAX_ANGLE_DEG,
  HEXAGON_OVERANGLE_RAD,
  JUNCTION_ACTION_TIMEOUT_MS,
  JUNCTION_ADJACENT_EXIT_CM,
  JUNCTION_ADJACENT_EXIT_MS,
  JUNCTION_APPROACH_TIMEOUT_MS,
  JUNCTION_CENTER_LIMIT,
  JUNCTION_CENTER_MEMORY_CM,
  JUNCTION_CENTER_MEMORY_MS,
  JUNCTION_CLEAR_MAX_CM,
  JUNCTION_CLEAR_TIMEOUT_MS,
  JUNCTION_CONFIRM_DISTANCE_CM,
  JUNCTION_CONFIRM_SAMPLES,
  JUNCTION_CONFIRM_TIMEOUT_MS,
  JUNCTION_COUNT_CLEAR_CM,
  JUNCTION_COUNT_CLEAR_MS,
  JUNCTION_EARLY_CONFIRM_CM,
  JUNCTION_EARLY_CONFIRM_SAMPLES,
  JUNCTION_EDGE_CONFIRM_CM,
  JUNCTION_EDGE_CONFIRM_SAMPLES,
  JUNCTION_EDGE_MAX_WIDTH,
  JUNCTION_ENTRY_BRAKE_MAX_CM,
  JUNCTION_ENTRY_BRAKE_TIMEOUT_MS,
  JUNCTION_SMOOTH_POSITION_STEP,
  JUNCTION_STRAIGHT_EXIT_MAX_WIDTH,
  JUNCTION_STRAIGHT_TIMEOUT_MS,
  JUNCTION_TURN_MAX_RAD,
  JUNCTION_TURN_TARGET_RAD,
  JUNCTION_WRONG_WAY_RAD,
  JUNCTION_YAW_FILTER_TAU_S,
  LINE_CONFIRM_SAMPLES,
  NAVIGATION_RECOVERY_CM,
  NAVIGATION_RECOVERY_MS,
  ODOMETRY_HEADING_SCALE,
  POST_TURN_ALIGNED_HEADING_RAD,
  POST_TURN_CENTER_LIMIT,
  ROUTE_CLEAR_POSE_CM,
  ROUTE_GATE_LOOKAHEAD_CM,
  ROUTE_MAX_STEPS,
  ROUTE_NO_EARLY_STRAIGHT_GATE,
  ROUTE_REPEAT_COUNT,
  ROUTE_START_HEADING_RAD,
  ROUTE_START_X_CM,
  ROUTE_START_Y_CM,
  ROUTE_WAYPOINT_MARGIN_CM,
  SENSOR_MAX_REGION_WIDTH,
  TURN_PIVOT_APPROACH_CM,
  VEHICLE_MAX_SPEED_CM_S,
  WHEEL_TARGET_MAX_CM_S,
  WHEEL_TRACK_CM,
} from './config';

const DEG_TO_RAD = 0.0174532925;
const UINT16_MAX = 0xffff;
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

function emptyHexagon(): HexagonNavigation {
  return {
    state: HexagonState.HEXAGON_OFF,
    phase_ms: 0,
    action_ms: 0,
    line_ms: 0,
    branch_ms: 0,
    center_ms: 0,
    phase_cm: 0,
    line_cm: 0,
    branch_cm: 0,
    center_cm: 0,
    hold_heading: 0,
    line_samples: 0,
    branch_samples: 0,
    center_samples: 0,
    line_seen: false,
    use_line: false,
    center_pending: false,
    exit_armed: false,
    target_heading: 0,
    turning: false,
    speed_cm_s: 0,
    center_x_cm: 0,
    center_y_cm: 0,
    radius_err_cm: 0,
    arc_progress_rad: 0,
    last_alpha_rad: 0,
  };
}

export function routeStepArcRadiusCm(s?: RouteStep): number {
  return s &&
    s.arc_radius_cm !== undefined &&
    Number.isFinite(s.arc_radius_cm) &&
    s.arc_radius_cm > 0.0
    ? s.arc_radius_cm
    : CORNER_ARC_RADIUS_CM;
}

export function routeStepHexagonRadiusCm(s?: RouteStep): number {
  return s &&
    s.arc_radius_cm !== undefined &&
    Number.isFinite(s.arc_radius_cm) &&
    s.arc_radius_cm > 0.0
    ? s.arc_radius_cm
    : HEXAGON_ARC_RADIUS_CM;
}

export function stepIsInsHexagonArc(s?: RouteStep): boolean {
  return Boolean(
    s &&
      s.action === Action.HEXAGON &&
      (s.junction_count ?? 0) === 0 &&
      s.segment_length_cm > 0.0 &&
      (s.arc_radius_cm ?? 0) > 0.0
  );
}

export function cornerArcCheck(
  s: RouteStep | undefined,
  next?: RouteStep
): { ok: boolean; reason: CornerArcDisabledReason } {
  let reason = CornerArcDisabledReason.CORNER_ARC_ENABLED_OK;
  let ok = true;
  const R = routeStepArcRadiusCm(s);
  if (!s || !s.corner_arc_enabled) {
    reason = CornerArcDisabledReason.CORNER_ARC_DISABLED_CONFIG;
    ok = false;
  } else if (!(Number.isFinite(R) && R > WHEEL_TRACK_CM * 0.5)) {
    reason = CornerArcDisabledReason.CORNER_ARC_DISABLED_RADIUS;
    ok = false;
  } else {
    let turn_rad = 0.0;
    if (s.action === Action.LEFT || s.action === Action.RIGHT) {
      turn_rad = JUNCTION_TURN_TARGET_RAD;
    } else if (
      s.action === Action.CUSTOM_TURN &&
      Math.abs(s.angle_deg) >= 15.0 &&
      Math.abs(s.angle_deg) <= 180.0
    ) {
      turn_rad = Math.abs(s.angle_deg) * DEG_TO_RAD;
    } else {
      reason = CornerArcDisabledReason.CORNER_ARC_DISABLED_ACTION;
      ok = false;
    }
    if (ok) {
      const leg = 2.0 * R * Math.tan(0.5 * Math.min(turn_rad, 2.6));
      if (
        next &&
        !stepIsInsHexagonArc(next) &&
        next.segment_length_cm > 0.0 &&
        next.segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM <
          leg + CORNER_ARC_MIN_LEG_MARGIN_CM
      ) {
        reason = CornerArcDisabledReason.CORNER_ARC_DISABLED_NEXT_LEG;
        ok = false;
      }
    }
  }
  return { ok, reason };
}

export function cornerArcRow(s: RouteStep | undefined, next?: RouteStep): boolean {
  return cornerArcCheck(s, next).ok;
}

export function routeCornerArcSettleRadR(
  target_rad: number,
  axle_speed_cm_s: number,
  radius_cm: number
): number {
  const target = Math.abs(target_rad);
  if (target <= 0.0) return CORNER_ARC_SETTLE_RAD;
  const yaw_scale = ODOMETRY_HEADING_SCALE > 0.1 ? ODOMETRY_HEADING_SCALE : 1.0;
  const R =
    Number.isFinite(radius_cm) && radius_cm > 0.1
      ? radius_cm
      : CORNER_ARC_RADIUS_CM > 0.1
      ? CORNER_ARC_RADIUS_CM
      : 11.5;
  const omega_nom = Math.max(0.0, axle_speed_cm_s) / R;
  const dyn =
    (omega_nom * omega_nom) / (2.0 * CORNER_ARC_SETTLE_ACCEL_RAD_S2 * yaw_scale);
  return Math.min(0.65 * target, Math.max(CORNER_ARC_SETTLE_RAD, dyn));
}

export function routeCornerArcSettleRad(
  target_rad: number,
  axle_speed_cm_s: number
): number {
  return routeCornerArcSettleRadR(
    target_rad,
    axle_speed_cm_s,
    CORNER_ARC_RADIUS_CM
  );
}

export function routeIsNarrowLine(o: GrayObservation): boolean {
  return (
    o.kind === GrayKind.GRAY_VALID &&
    o.region_count === 1 &&
    o.white_count > 0 &&
    o.white_count <= SENSOR_MAX_REGION_WIDTH
  );
}

export function routeActionIsFork(action: Action): boolean {
  return action === Action.FORK_LEFT || action === Action.FORK_RIGHT;
}

export function routeIsClearLine(
  planner: RoutePlannerModel,
  o: GrayObservation
): boolean {
  if (!routeIsNarrowLine(o)) return false;
  const a = planner.currentAction();
  if (routeActionIsFork(a)) {
    return (
      o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
      !routeGrayShowsBranch(o)
    );
  }
  return (
    a !== Action.STRAIGHT ||
    (Math.abs(o.position) <= JUNCTION_CENTER_LIMIT &&
      o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH)
  );
}

function popcount16(mask: number): number {
  let m = mask & 0xffff;
  let count = 0;
  while (m !== 0) {
    m &= m - 1;
    count++;
  }
  return count;
}

function branchSides(o: GrayObservation): number {
  const left = popcount16(o.line_mask & GRAY_LEFT_OUTER_MASK);
  const right = popcount16(o.line_mask & GRAY_RIGHT_OUTER_MASK);
  return (
    (left >= GRAY_BRANCH_MIN_OUTER_BITS ? 1 : 0) |
    (right >= GRAY_BRANCH_MIN_OUTER_BITS ? 2 : 0)
  );
}

function junctionShape(o: GrayObservation): {
  kind: JunctionEvidence;
  sides: number;
} {
  if (
    o.region_count === 2 &&
    o.white_count >= GRAY_JUNCTION_MIN_BITS &&
    (o.line_mask & GRAY_CENTER_MASK) !== 0
  ) {
    let sides =
      ((o.line_mask & GRAY_LEFT_OUTER_MASK) ? 1 : 0) |
      ((o.line_mask & GRAY_RIGHT_OUTER_MASK) ? 2 : 0);
    if (!sides) sides = 3;
    return { kind: JunctionEvidence.JUNCTION_EVIDENCE_SEPARATED, sides };
  }
  if (o.region_count !== 1) {
    return { kind: JunctionEvidence.JUNCTION_EVIDENCE_NONE, sides: 0 };
  }
  let sides = branchSides(o);
  if (
    o.white_count >= GRAY_JUNCTION_WIDE_MIN_BITS &&
    (o.line_mask & GRAY_CENTER_INNER_MASK) === GRAY_CENTER_INNER_MASK &&
    !sides
  ) {
    sides = 3;
  }
  if (
    sides &&
    (o.line_mask & GRAY_CENTER_MASK) !== 0 &&
    o.white_count >= GRAY_JUNCTION_MIN_BITS
  ) {
    return { kind: JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH, sides };
  }
  return { kind: JunctionEvidence.JUNCTION_EVIDENCE_NONE, sides: 0 };
}

export function routeGrayShowsBranch(o: GrayObservation): boolean {
  const { kind, sides } = junctionShape(o);
  return kind !== JunctionEvidence.JUNCTION_EVIDENCE_NONE && sides !== 0;
}

function postTurnSampleOk(
  o: GrayObservation,
  h: number,
  ref_heading: number
): boolean {
  const heading_ok =
    Math.abs(fastWrapRad(ref_heading - h)) <= POST_TURN_ALIGNED_HEADING_RAD;
  const line_ok =
    routeIsNarrowLine(o) &&
    o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
    !routeGrayShowsBranch(o) &&
    Math.abs(o.position) <= POST_TURN_CENTER_LIMIT;
  return heading_ok && line_ok;
}

/**
 * Exact 1:1 port of src/route.c (stm32-car-lite)
 */
export class RoutePlannerModel {
  public steps: RouteStep[] = [];
  public count = 0;
  public index = 0;
  public state: RouteState = RouteState.ROUTE_FOLLOW;
  public failure: RouteFailure = RouteFailure.ROUTE_FAILURE_NONE;

  public hexagon: HexagonNavigation = emptyHexagon();
  public navigation_warning: RouteFailure = RouteFailure.ROUTE_FAILURE_NONE;
  public navigation_recoveries = 0;

  public next_segment_origin_cm = 0;
  public next_segment_ms = 0;
  public next_segment_origin_valid = false;

  public junctions_seen = 0;
  public passing_junction = false;
  public final_segment_active = false;
  public search_pending = false;
  public final_segment_origin_cm = 0;
  public search_origin_cm = 0;
  public search_ms = 0;
  public last_sample_ms = 0;
  public measured_left_cm_s = 0;
  public measured_right_cm_s = 0;

  public origin_cm = 0;
  public entry_cm = 0;
  public entry_heading = 0;
  public clear_cm = 0;
  public approach_center_cm = 0;
  public action_start_heading = 0;
  public turn_approach_origin_cm = 0;
  public turn_approach_cm = 0;

  public bar_hold_index = 0;
  public bar_hold_origin_cm = 0;
  public bar_hold_heading_rad = 0;
  public bar_hold_ms = 0;
  public bar_hold_state: RouteBarHoldState =
    RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
  public bar_hold_clear_count = 0;
  public bar_hold_complete = false;
  public turn_approaching = false;

  public segment_ms = 0;
  public phase_ms = 0;
  public approach_center_ms = 0;
  public exit_candidate_ms = 0;
  public exit_candidate_cm = 0;
  public exit_candidate_pending = false;

  public repeat_action: Action = Action.LEFT;
  public repeat_count = ROUTE_REPEAT_COUNT;
  public completed_laps = 0;

  public candidate_count = 0;
  public exit_count = 0;
  public approach_center_count = 0;
  public have_approach_center = false;
  public valid = false;
  public stop_pending = false;
  public callback_dispatched = false;
  public corner_arc_complete = false;

  public arc_active = false;
  public arc_just_exited = false;
  public arc_confirm_valid = false;
  public arc_anchor_valid = false;
  public arc_confirm_x_cm = 0;
  public arc_confirm_y_cm = 0;
  public arc_confirm_cm = 0;
  public arc_confirm_heading_rad = 0;
  public arc_base_heading_rad = 0;
  public arc_corner_cm = 0;
  public arc_start_cm = 0;
  public arc_exit_speed_cm_s = 0;
  public arc_anchor_x_cm = 0;
  public arc_anchor_y_cm = 0;
  public arc_roll_cm = 0;
  public arc_progress_rad = 0;
  public arc_radius_err_cm = 0;
  public arc_desired_heading_rad = 0;
  public arc_outer_cm_s = 0;
  public arc_diff_cm_s = 0;
  public arc_diff_slew_cm_s = 0;
  public arc_lateral_cm = 0;
  public arc_along_cm = 0;
  public arc_across_cm = 0;
  public arc_heading_err_rad = 0;
  public arc_yaw_rate_rad_s = 0;
  public arc_last_heading = 0;
  public arc_settle_rad = CORNER_ARC_SETTLE_RAD;
  public arc_exit_lead_rad = 0;
  public arc_entry_lead_rad = 0;
  public arc_entry_x_cm = 0;
  public arc_entry_y_cm = 0;
  public arc_entry_override = false;
  public arc_brake_fallback_pivot = false;
  public arc_disabled_reason: CornerArcDisabledReason =
    CornerArcDisabledReason.CORNER_ARC_ENABLED_OK;
  public last_arc_ms = 0;

  public turn_capturing = false;
  public lap_boundary = false;
  public capture_line_seen = false;
  public line_exit_confirmed = false;
  public capture_line_samples = 0;
  public capture_line_ms = 0;
  public capture_line_cm = 0;
  public line_exit_heading_rad = 0;
  public turn_ended_on_line = false;
  public candidate_separated = false;
  public line_confirmed_exit_used = false;
  public candidate_kind: JunctionEvidence =
    JunctionEvidence.JUNCTION_EVIDENCE_NONE;
  public last_confirmed_kind: JunctionEvidence =
    JunctionEvidence.JUNCTION_EVIDENCE_NONE;
  public candidate_reject: JunctionReject = JunctionReject.JUNCTION_REJECT_NONE;
  public candidate_sides = 0;
  public previous_line_mask = 0;
  public smooth_edge_sides = 0;
  public previous_line_valid = false;
  public previous_line_position = 0;
  public candidate_restarts = 0;
  public smooth_edge_rejections = 0;

  public start_x_cm = ROUTE_START_X_CM;
  public start_y_cm = ROUTE_START_Y_CM;
  public start_heading_rad = ROUTE_START_HEADING_RAD;
  public pose_enabled = true;
  public pose_mode = false;
  public pose_valid = false;
  public pose_axle_x_cm = 0;
  public pose_axle_y_cm = 0;
  public post_turn_slow = false;
  public post_turn_samples = 0;
  public ins_gap_samples = 0;

  public stop_callback?: (step_index: number) => void;

  public init(
    steps: RouteStep[],
    callback?: (step_index: number) => void,
    repeatCount: number = ROUTE_REPEAT_COUNT
  ): void {
    this.steps = Array.isArray(steps)
      ? steps.map((s) => ({
          ...s,
          turn_approach_cm: s.turn_approach_cm ?? 0,
          arc_radius_cm: s.arc_radius_cm ?? 0,
        }))
      : [];
    this.count = this.steps.length;
    this.index = 0;
    this.repeat_count = repeatCount;
    this.start_x_cm = ROUTE_START_X_CM;
    this.start_y_cm = ROUTE_START_Y_CM;
    this.start_heading_rad = ROUTE_START_HEADING_RAD;
    this.repeat_action = Action.LEFT;
    this.stop_callback = callback;

    this.hexagon = emptyHexagon();
    this.navigation_warning = RouteFailure.ROUTE_FAILURE_NONE;
    this.navigation_recoveries = 0;
    this.next_segment_origin_cm = 0;
    this.next_segment_ms = 0;
    this.next_segment_origin_valid = false;
    this.junctions_seen = 0;
    this.passing_junction = false;
    this.final_segment_active = false;
    this.search_pending = false;
    this.final_segment_origin_cm = 0;
    this.search_origin_cm = 0;
    this.search_ms = 0;
    this.last_sample_ms = 0;
    this.measured_left_cm_s = 0;
    this.measured_right_cm_s = 0;
    this.origin_cm = 0;
    this.entry_cm = 0;
    this.entry_heading = 0;
    this.clear_cm = 0;
    this.approach_center_cm = 0;
    this.action_start_heading = 0;
    this.turn_approach_origin_cm = 0;
    this.turn_approach_cm = 0;
    this.bar_hold_index = 0;
    this.bar_hold_origin_cm = 0;
    this.bar_hold_heading_rad = 0;
    this.bar_hold_ms = 0;
    this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
    this.bar_hold_clear_count = 0;
    this.bar_hold_complete = false;
    this.turn_approaching = false;
    this.segment_ms = 0;
    this.phase_ms = 0;
    this.approach_center_ms = 0;
    this.exit_candidate_ms = 0;
    this.exit_candidate_cm = 0;
    this.exit_candidate_pending = false;
    this.completed_laps = 0;
    this.candidate_count = 0;
    this.exit_count = 0;
    this.approach_center_count = 0;
    this.have_approach_center = false;
    this.stop_pending = false;
    this.callback_dispatched = false;
    this.corner_arc_complete = false;
    this.arc_active = false;
    this.arc_just_exited = false;
    this.arc_confirm_valid = false;
    this.arc_anchor_valid = false;
    this.arc_confirm_x_cm = 0;
    this.arc_confirm_y_cm = 0;
    this.arc_confirm_cm = 0;
    this.arc_confirm_heading_rad = 0;
    this.arc_base_heading_rad = 0;
    this.arc_corner_cm = 0;
    this.arc_start_cm = 0;
    this.arc_exit_speed_cm_s = 0;
    this.arc_anchor_x_cm = 0;
    this.arc_anchor_y_cm = 0;
    this.arc_roll_cm = 0;
    this.arc_progress_rad = 0;
    this.arc_radius_err_cm = 0;
    this.arc_desired_heading_rad = 0;
    this.arc_outer_cm_s = 0;
    this.arc_diff_cm_s = 0;
    this.arc_diff_slew_cm_s = 0;
    this.arc_lateral_cm = 0;
    this.arc_along_cm = 0;
    this.arc_across_cm = 0;
    this.arc_heading_err_rad = 0;
    this.arc_yaw_rate_rad_s = 0;
    this.arc_last_heading = 0;
    this.arc_settle_rad = CORNER_ARC_SETTLE_RAD;
    this.arc_exit_lead_rad = 0;
    this.arc_entry_lead_rad = 0;
    this.arc_entry_x_cm = 0;
    this.arc_entry_y_cm = 0;
    this.arc_entry_override = false;
    this.arc_brake_fallback_pivot = false;
    this.arc_disabled_reason = CornerArcDisabledReason.CORNER_ARC_ENABLED_OK;
    this.last_arc_ms = 0;
    this.turn_capturing = false;
    this.lap_boundary = false;
    this.capture_line_seen = false;
    this.line_exit_confirmed = false;
    this.capture_line_samples = 0;
    this.capture_line_ms = 0;
    this.capture_line_cm = 0;
    this.line_exit_heading_rad = 0;
    this.turn_ended_on_line = false;
    this.candidate_separated = false;
    this.line_confirmed_exit_used = false;
    this.candidate_kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
    this.last_confirmed_kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
    this.candidate_reject = JunctionReject.JUNCTION_REJECT_NONE;
    this.candidate_sides = 0;
    this.previous_line_mask = 0;
    this.smooth_edge_sides = 0;
    this.previous_line_valid = false;
    this.previous_line_position = 0;
    this.candidate_restarts = 0;
    this.smooth_edge_rejections = 0;
    this.pose_mode = false;
    this.pose_valid = false;
    this.pose_axle_x_cm = 0;
    this.pose_axle_y_cm = 0;
    this.post_turn_slow = false;
    this.post_turn_samples = 0;
    this.ins_gap_samples = 0;

    this.valid = this.count > 0 && this.count <= ROUTE_MAX_STEPS;
    const max_cruise = Math.min(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S);
    for (let i = 0; this.valid && i < this.count; ++i) {
      const s = this.steps[i];
      const arc_r = routeStepArcRadiusCm(s);
      this.valid =
        (s.junction_count > 0 || s.segment_length_cm > 0.0) &&
        s.action >= Action.LEFT &&
        s.action <= Action.FORK_RIGHT &&
        s.cruise_speed > 0 &&
        s.cruise_speed <= max_cruise &&
        Number.isFinite(s.turn_speed) &&
        s.turn_speed > 0.0 &&
        s.turn_speed <= s.cruise_speed &&
        Number.isFinite(s.turn_approach_cm) &&
        s.turn_approach_cm >= 0.0 &&
        Number.isFinite(s.arc_radius_cm ?? 0) &&
        (s.arc_radius_cm ?? 0) >= 0.0 &&
        Number.isFinite(s.segment_length_cm) &&
        s.segment_length_cm >= 0.0 &&
        (s.segment_length_cm === 0.0 ||
          (Boolean(BRAKING_CALIBRATION_CONFIRMED) &&
            Number.isFinite(BRAKING_SAFE_DECEL_CM_S2) &&
            BRAKING_SAFE_DECEL_CM_S2 > 0.0)) &&
        (s.action !== Action.CUSTOM_TURN ||
          (Number.isFinite(s.angle_deg) &&
            s.angle_deg !== 0.0 &&
            Math.abs(s.angle_deg) <= 360.0)) &&
        (s.action !== Action.HEXAGON ||
          (Number.isFinite(s.angle_deg) &&
            Math.abs(s.angle_deg) >= 60.0 &&
            Math.abs(s.angle_deg) <= HEXAGON_MAX_ANGLE_DEG &&
            !s.corner_arc_enabled &&
            ((s.arc_radius_cm ?? 0) === 0.0 ||
              (s.arc_radius_cm ?? 0) > WHEEL_TRACK_CM * 0.5))) &&
        (!routeActionIsFork(s.action) || !s.corner_arc_enabled) &&
        (s.action !== Action.STOP || i === this.count - 1) &&
        (!s.corner_arc_enabled ||
          (Number.isFinite(arc_r) && arc_r > WHEEL_TRACK_CM * 0.5));
    }

    if (
      this.valid &&
      (this.steps[this.count - 1].action !== Action.STOP ||
        (this.count === 1 && this.repeat_count === 0))
    ) {
      this.valid = false;
    }

    this.state = this.valid ? RouteState.ROUTE_FOLLOW : RouteState.ROUTE_FAILED;
    this.failure = this.valid
      ? RouteFailure.ROUTE_FAILURE_NONE
      : RouteFailure.ROUTE_FAILURE_INVALID;
    if (this.valid) this.updateArcDisabledReason();
  }

  public start(d: number, now: number): void {
    this.turn_approaching = false;
    this.arc_confirm_valid = false;
    this.arc_anchor_valid = false;
    this.arc_brake_fallback_pivot = false;
    this.arc_confirm_cm = 0.0;
    this.arc_confirm_heading_rad = 0.0;
    this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
    this.bar_hold_clear_count = 0;
    this.post_turn_slow = false;
    this.post_turn_samples = 0;
    this.ins_gap_samples = 0;
    this.arc_just_exited = false;
    this.arc_active = false;
    this.arc_exit_speed_cm_s = 0.0;
    this.index = 0;
    this.completed_laps = 0;
    this.junctions_seen = 0;
    this.origin_cm = d;
    this.final_segment_origin_cm = d;
    this.segment_ms = now;
    this.passing_junction = false;
    this.lap_boundary = false;
    this.search_pending = false;
    this.stop_pending = false;
    this.callback_dispatched = false;
    this.final_segment_active = this.valid;
    this.navigation_warning = RouteFailure.ROUTE_FAILURE_NONE;
    this.navigation_recoveries = 0;
    this.failure = RouteFailure.ROUTE_FAILURE_NONE;
    this.last_confirmed_kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
    this.candidate_restarts = 0;
    this.smooth_edge_rejections = 0;
    const single_stop_loop =
      this.count === 1 &&
      this.steps.length > 0 &&
      this.steps[0].action === Action.STOP &&
      this.repeat_count === 0;
    this.state =
      this.valid && !single_stop_loop && Number.isFinite(d)
        ? RouteState.ROUTE_FOLLOW
        : RouteState.ROUTE_FAILED;
    if (this.state === RouteState.ROUTE_FAILED) {
      this.failure = RouteFailure.ROUTE_FAILURE_INVALID;
    }
    this.resetEvidence(now);
    this.updateArcDisabledReason();
  }

  public setSpeed(left: number, right: number): void {
    this.measured_left_cm_s = left;
    this.measured_right_cm_s = right;
  }

  public fail(reason: RouteFailure): void {
    if (this.failure === RouteFailure.ROUTE_FAILURE_NONE) this.failure = reason;
    this.state = RouteState.ROUTE_FAILED;
  }

  private updateArcDisabledReason(): void {
    if (this.index >= this.count) return;
    if (this.arc_brake_fallback_pivot) {
      this.arc_disabled_reason =
        CornerArcDisabledReason.CORNER_ARC_DISABLED_BRAKE_OVERRUN;
      return;
    }
    const next_idx = this.lap_boundary ? 0 : this.index + 1;
    const next = next_idx < this.count ? this.steps[next_idx] : undefined;
    this.arc_disabled_reason = cornerArcCheck(
      this.steps[this.index],
      next
    ).reason;
  }

  public anotherLap(): boolean {
    return (
      this.repeat_count === 0 || this.completed_laps + 1 < this.repeat_count
    );
  }

  public currentAction(): Action {
    if (this.index >= this.count) return Action.STOP;
    if (this.passing_junction) return Action.STRAIGHT;
    const s = this.steps[this.index];
    if (s.action === Action.CUSTOM_TURN || s.action === Action.HEXAGON) {
      return s.angle_deg < 0.0 ? Action.LEFT : Action.RIGHT;
    }
    return s.action === Action.STOP && (this.lap_boundary || this.anotherLap())
      ? this.repeat_action
      : s.action;
  }

  public isInsStraightPush(): boolean {
    if (this.index >= this.count || this.passing_junction) return false;
    const s = this.steps[this.index];
    return (
      s.action === Action.CUSTOM_TURN &&
      !s.corner_arc_enabled &&
      s.segment_length_cm > 0.0 &&
      (s.turn_approach_cm ?? 0) >= 20.0
    );
  }

  public isInsHexagonArc(): boolean {
    if (this.index >= this.count || this.passing_junction) return false;
    return stepIsInsHexagonArc(this.steps[this.index]);
  }

  public arcRadiusCm(): number {
    if (this.index >= this.count) return CORNER_ARC_RADIUS_CM;
    return routeStepArcRadiusCm(this.steps[this.index]);
  }

  public usesCornerArc(): boolean {
    if (
      this.index >= this.count ||
      this.passing_junction ||
      this.arc_brake_fallback_pivot
    ) {
      return false;
    }
    const next_idx = this.lap_boundary ? 0 : this.index + 1;
    const next = next_idx < this.count ? this.steps[next_idx] : undefined;
    return cornerArcCheck(this.steps[this.index], next).ok;
  }

  public turnTargetRad(): number {
    if (this.index >= this.count) return 0.0;
    if (this.passing_junction) return 0.0;
    const s = this.steps[this.index];
    if (s.action === Action.CUSTOM_TURN || s.action === Action.HEXAGON) {
      return s.angle_deg * DEG_TO_RAD;
    }
    const a = this.currentAction();
    return a === Action.LEFT
      ? -JUNCTION_TURN_TARGET_RAD
      : a === Action.RIGHT
      ? JUNCTION_TURN_TARGET_RAD
      : 0.0;
  }

  public turnExitHeadingRad(): number {
    if (this.index >= this.count) return 0.0;
    return this.entry_heading + this.turnTargetRad();
  }

  public turnThresholdRad(threshold: number): number {
    const target = Math.abs(this.turnTargetRad());
    if (target <= 0.0) return threshold;
    const scaled = threshold * (target / JUNCTION_TURN_TARGET_RAD);
    if (threshold > JUNCTION_TURN_TARGET_RAD) {
      const min_limit = target + JUNCTION_WRONG_WAY_RAD;
      if (scaled < min_limit) return min_limit;
    }
    return scaled;
  }

  public actionTimeoutMs(): number {
    const a = this.currentAction();
    if (a === Action.STRAIGHT || routeActionIsFork(a)) {
      return JUNCTION_STRAIGHT_TIMEOUT_MS;
    }
    const target = Math.abs(this.turnTargetRad());
    if (target <= JUNCTION_TURN_TARGET_RAD) return JUNCTION_ACTION_TIMEOUT_MS;
    return Math.trunc(
      JUNCTION_ACTION_TIMEOUT_MS * (target / JUNCTION_TURN_TARGET_RAD) + 0.5
    );
  }

  public resume(
    _phase: RouteState,
    _d: number,
    _h: number,
    _now: number
  ): boolean {
    return false;
  }

  public entrySpeedLimit(): number {
    return this.index < this.count
      ? Math.min(this.steps[this.index].turn_speed, WHEEL_TARGET_MAX_CM_S)
      : 0.0;
  }

  private entrySpeedReady(): boolean {
    const limit = this.entrySpeedLimit();
    return (
      Math.abs(this.measured_left_cm_s) <= limit &&
      Math.abs(this.measured_right_cm_s) <= limit
    );
  }

  private rowPivotApproachCm(): number {
    const approach = this.steps[this.index].turn_approach_cm ?? 0;
    return approach > 0.0 ? approach : TURN_PIVOT_APPROACH_CM;
  }

  public sideDashKeepDir(): number {
    if (this.index >= this.count || this.passing_junction) return 0;
    const s = this.steps[this.index];
    if ((s.action !== Action.LEFT && s.action !== Action.RIGHT) || s.angle_deg === 0.0) {
      return 0;
    }
    return s.angle_deg < 0.0 ? -1 : 1;
  }

  public forkBiasDir(d: number): number {
    if (this.index >= this.count || this.passing_junction) return 0;
    const a = this.steps[this.index].action;
    if (!routeActionIsFork(a)) return 0;
    if (
      this.state === RouteState.ROUTE_EXECUTING ||
      this.state === RouteState.ROUTE_CLEARING
    ) {
      return a === Action.FORK_LEFT ? -1 : 1;
    }
    if (
      (this.state === RouteState.ROUTE_FOLLOW ||
        this.state === RouteState.ROUTE_CANDIDATE) &&
      this.targetReady(d, true)
    ) {
      return a === Action.FORK_LEFT ? -1 : 1;
    }
    return 0;
  }

  public barHoldActive(d: number): boolean {
    if (
      this.index >= this.count ||
      this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_NONE ||
      this.bar_hold_index !== this.index ||
      this.bar_hold_complete
    ) {
      return false;
    }
    const phase =
      this.state === RouteState.ROUTE_FOLLOW ||
      this.state === RouteState.ROUTE_CANDIDATE ||
      this.state === RouteState.ROUTE_BRAKING ||
      (this.state === RouteState.ROUTE_CLEARING && this.passing_junction) ||
      (this.state === RouteState.ROUTE_EXECUTING && this.turn_approaching);
    return (
      phase &&
      d >= this.bar_hold_origin_cm &&
      d - this.bar_hold_origin_cm < (this.steps[this.index].turn_approach_cm ?? 0)
    );
  }

  private unbindBarHold(): void {
    if (
      this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_PENDING ||
      this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_SIDE
    ) {
      this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_PASS;
    }
  }

  private barMarksCorner(): boolean {
    if (
      this.bar_hold_state !== RouteBarHoldState.ROUTE_BAR_HOLD_PENDING ||
      this.bar_hold_index !== this.index
    ) {
      return false;
    }
    const s = this.steps[this.index];
    const approach = s.turn_approach_cm ?? 0;
    if (s.segment_length_cm <= 0.0 || approach <= 0.0) return false;
    const pivot = this.bar_hold_origin_cm + approach;
    if (
      pivot + GRAY_FORWARD_OFFSET_CM <
      this.origin_cm + s.segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM
    ) {
      return false;
    }
    return this.targetReady(pivot, false);
  }

  public barHoldCapsSpeed(d: number): boolean {
    if (this.index >= this.count) return true;
    if (
      this.state === RouteState.ROUTE_EXECUTING ||
      this.state === RouteState.ROUTE_BRAKING ||
      this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_TARGET
    ) {
      return true;
    }
    if (this.barMarksCorner()) return true;
    return (
      this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_PENDING &&
      this.targetReady(d, true)
    );
  }

  private updateBarHold(
    o: GrayObservation,
    d: number,
    h: number,
    now: number
  ): void {
    const s = this.steps[this.index];
    const approach = s.turn_approach_cm ?? 0;
    const phase =
      this.state === RouteState.ROUTE_FOLLOW ||
      this.state === RouteState.ROUTE_CANDIDATE ||
      (this.state === RouteState.ROUTE_CLEARING && this.passing_junction) ||
      (this.state === RouteState.ROUTE_EXECUTING && this.turn_approaching) ||
      this.state === RouteState.ROUTE_BRAKING;
    const eligible =
      approach > 0.0 &&
      !s.corner_arc_enabled &&
      !this.isInsStraightPush() &&
      (s.action === Action.LEFT ||
        s.action === Action.RIGHT ||
        s.action === Action.CUSTOM_TURN);
    if (!eligible || !phase || this.bar_hold_index !== this.index) {
      this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
      this.bar_hold_clear_count = 0;
    }
    if (this.bar_hold_state !== RouteBarHoldState.ROUTE_BAR_HOLD_NONE) {
      if (!this.bar_hold_complete) {
        if (((now - this.bar_hold_ms) >>> 0) >= JUNCTION_APPROACH_TIMEOUT_MS) {
          this.fail(RouteFailure.ROUTE_FAILURE_EXIT_RECAPTURE);
          return;
        }
        if (d - this.bar_hold_origin_cm >= approach) {
          this.bar_hold_complete = true;
        }
      }
      if (this.bar_hold_complete) {
        const center =
          this.state === RouteState.ROUTE_FOLLOW &&
          routeIsNarrowLine(o) &&
          o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
          Math.abs(o.position) <= JUNCTION_CENTER_LIMIT &&
          ((now - this.last_sample_ms) >>> 0) <= CONTROL_MAX_INTERVAL_MS;
        if (!center) this.bar_hold_clear_count = 0;
        else if (this.bar_hold_clear_count < LINE_CONFIRM_SAMPLES) {
          ++this.bar_hold_clear_count;
        }
        if (
          this.bar_hold_clear_count >= LINE_CONFIRM_SAMPLES &&
          this.bar_hold_state !== RouteBarHoldState.ROUTE_BAR_HOLD_PENDING
        ) {
          this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
        }
      }
      if (
        this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_SIDE &&
        !this.bar_hold_complete &&
        this.state === RouteState.ROUTE_CANDIDATE &&
        o.line_mask === GRAY_MASK_ALL &&
        ((now - this.last_sample_ms) >>> 0) <= CONTROL_MAX_INTERVAL_MS
      ) {
        this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
      } else {
        return;
      }
    }
    if (
      !eligible ||
      !phase ||
      this.state === RouteState.ROUTE_BRAKING ||
      this.state === RouteState.ROUTE_EXECUTING
    ) {
      return;
    }
    const full_bar = o.line_mask === GRAY_MASK_ALL;
    const pass_branch =
      !this.post_turn_slow &&
      !this.targetReady(d, true) &&
      o.white_count >= GRAY_PASS_BRANCH_MIN_WIDTH &&
      routeGrayShowsBranch(o) &&
      branchSides(o) === 3;
    const oblique_cross =
      s.action === Action.CUSTOM_TURN &&
      Math.abs(s.angle_deg) < 15.0 &&
      this.targetReady(d, true) &&
      ((o.region_count === 2 && o.white_count >= GRAY_JUNCTION_MIN_BITS) ||
        (o.region_count === 1 &&
          o.white_count >= GRAY_JUNCTION_MIN_BITS &&
          branchSides(o) !== 0));
    if (!full_bar && !pass_branch && !oblique_cross) return;
    this.bar_hold_index = this.index;
    this.bar_hold_origin_cm = d;
    this.bar_hold_heading_rad = h;
    this.bar_hold_ms = now;
    this.bar_hold_clear_count = 0;
    this.bar_hold_complete = false;
    this.bar_hold_state =
      this.state === RouteState.ROUTE_CLEARING
        ? RouteBarHoldState.ROUTE_BAR_HOLD_PASS
        : full_bar
        ? RouteBarHoldState.ROUTE_BAR_HOLD_PENDING
        : RouteBarHoldState.ROUTE_BAR_HOLD_SIDE;
  }

  private resetEvidence(now: number): void {
    this.next_segment_origin_valid = false;
    this.candidate_count = 0;
    this.exit_count = 0;
    this.approach_center_count = 0;
    this.have_approach_center = false;
    this.exit_candidate_pending = false;
    this.turn_capturing = false;
    this.corner_arc_complete = false;
    this.arc_active = false;
    this.arc_anchor_valid = false;
    this.arc_roll_cm = 0.0;
    this.arc_progress_rad = 0.0;
    this.arc_radius_err_cm = 0.0;
    this.arc_diff_slew_cm_s = 0.0;
    this.arc_desired_heading_rad = this.entry_heading;
    this.arc_base_heading_rad = this.entry_heading;
    this.arc_last_heading = this.entry_heading;
    this.arc_corner_cm = this.entry_cm;
    this.arc_start_cm = this.entry_cm;
    this.arc_outer_cm_s =
      this.steps.length > 0 && this.index < this.count
        ? Math.min(this.steps[this.index].turn_speed, WHEEL_TARGET_MAX_CM_S)
        : CORNER_ARC_SPEED_CM_S;
    this.arc_diff_cm_s = 0.0;
    this.arc_lateral_cm = 0.0;
    this.arc_along_cm = 0.0;
    this.arc_across_cm = 0.0;
    this.arc_heading_err_rad = 0.0;
    this.arc_yaw_rate_rad_s = 0.0;
    this.arc_exit_lead_rad = 0.0;
    this.arc_entry_lead_rad = 0.0;
    this.arc_entry_x_cm = 0.0;
    this.arc_entry_y_cm = 0.0;
    this.arc_entry_override = false;
    this.arc_settle_rad = CORNER_ARC_SETTLE_RAD;
    this.line_exit_confirmed = false;
    this.turn_ended_on_line = false;
    this.capture_line_seen = false;
    this.ins_gap_samples = 0;
    this.candidate_separated = false;
    this.candidate_kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
    this.candidate_sides = 0;
    this.candidate_reject = JunctionReject.JUNCTION_REJECT_NONE;
    this.previous_line_valid = false;
    this.smooth_edge_sides = 0;
    this.last_sample_ms = now;
    this.hexagon = emptyHexagon();
  }

  private beginAction(d: number, h: number, now: number): void {
    const was_braking = this.state === RouteState.ROUTE_BRAKING;
    this.arc_brake_fallback_pivot = false;
    const configured = (this.steps[this.index].turn_approach_cm ?? 0) > 0.0;
    let approach_origin = configured && was_braking ? this.entry_cm : d;
    let approach_heading = configured && was_braking ? this.entry_heading : h;
    if (
      configured &&
      this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_TARGET &&
      this.bar_hold_index === this.index
    ) {
      approach_origin = this.bar_hold_origin_cm;
      approach_heading = this.bar_hold_heading_rad;
    }
    this.state = RouteState.ROUTE_EXECUTING;
    this.phase_ms = now;
    this.entry_cm = d;
    this.entry_heading = approach_heading;
    this.action_start_heading = this.entry_heading;
    this.turn_approach_origin_cm = approach_origin;
    this.turn_approach_cm = this.isInsStraightPush()
      ? d - this.origin_cm >= this.steps[this.index].segment_length_cm
        ? 0.5
        : 15.0
      : this.rowPivotApproachCm();
    let uses_arc = this.usesCornerArc();
    if (uses_arc) this.turn_approach_cm = 0.0;
    const eff_action = this.currentAction();
    this.turn_approaching =
      !this.passing_junction &&
      !uses_arc &&
      this.steps[this.index].action !== Action.HEXAGON &&
      eff_action !== Action.STRAIGHT &&
      eff_action !== Action.STOP &&
      !routeActionIsFork(eff_action);
    const have_confirm = this.arc_confirm_valid;
    const confirm_cm = this.arc_confirm_cm;
    const confirm_h = this.arc_confirm_heading_rad;
    const confirm_x = this.arc_confirm_x_cm;
    const confirm_y = this.arc_confirm_y_cm;
    this.arc_confirm_valid = false;
    if (uses_arc && have_confirm) {
      this.entry_heading = confirm_h;
      this.action_start_heading = confirm_h;
    }
    this.resetEvidence(now);
    this.ins_gap_samples = 0;
    if (eff_action === Action.STRAIGHT && !this.passing_junction && this.pose_valid) {
      const ax = have_confirm && Number.isFinite(confirm_x) ? confirm_x : this.pose_axle_x_cm;
      const ay = have_confirm && Number.isFinite(confirm_y) ? confirm_y : this.pose_axle_y_cm;
      if (Number.isFinite(ax) && Number.isFinite(ay)) {
        this.arc_anchor_x_cm = ax;
        this.arc_anchor_y_cm = ay;
        this.arc_anchor_valid = true;
      }
    }
    if (uses_arc) {
      const R = this.arcRadiusCm();
      const hbase = this.entry_heading;
      const corner_lead_cm = Math.max(
        R,
        GRAY_FORWARD_OFFSET_CM - CORNER_ARC_CONFIRM_LAG_CM
      );
      const base_confirm_cm = have_confirm ? confirm_cm : d;
      const target_abs = Math.abs(this.turnTargetRad());
      const tan_len = R * Math.tan(0.5 * Math.min(target_abs, 2.6));
      const v_turn = Math.min(
        this.steps[this.index].turn_speed,
        WHEEL_TARGET_MAX_CM_S
      );
      const enter_tol = Math.min(
        0.5 * target_abs * R,
        Math.max(CORNER_ARC_ENTER_TOL_CM, v_turn * CORNER_ARC_ENTRY_LEAD_S)
      );
      const e_confirm_cm = base_confirm_cm + corner_lead_cm - tan_len;
      const k_confirm_cm = base_confirm_cm + corner_lead_cm;
      const overrun_cm = d - e_confirm_cm;
      if (was_braking && have_confirm && overrun_cm > 0.0) {
        if (d > k_confirm_cm + enter_tol) {
          this.fail(RouteFailure.ROUTE_FAILURE_ENTRY_SPEED);
          return;
        }
        if (overrun_cm > enter_tol) {
          this.arc_brake_fallback_pivot = true;
          this.turn_approach_cm = this.rowPivotApproachCm();
          this.turn_approach_origin_cm = confirm_cm;
          this.turn_approaching =
            !this.passing_junction &&
            this.steps[this.index].action !== Action.HEXAGON &&
            eff_action !== Action.STRAIGHT &&
            eff_action !== Action.STOP &&
            !routeActionIsFork(eff_action) &&
            d - confirm_cm < this.turn_approach_cm;
          uses_arc = false;
        } else if (
          this.pose_valid &&
          Number.isFinite(this.pose_axle_x_cm) &&
          Number.isFinite(this.pose_axle_y_cm)
        ) {
          this.arc_entry_override = true;
          this.arc_entry_x_cm = this.pose_axle_x_cm;
          this.arc_entry_y_cm = this.pose_axle_y_cm;
        }
      }
      if (uses_arc) {
        this.arc_base_heading_rad = hbase;
        this.arc_desired_heading_rad = hbase;
        this.arc_last_heading = h;
        this.arc_corner_cm = k_confirm_cm;
        this.arc_start_cm = d;
        if (this.pose_valid) {
          const ax =
            have_confirm && Number.isFinite(confirm_x)
              ? confirm_x
              : this.pose_axle_x_cm;
          const ay =
            have_confirm && Number.isFinite(confirm_y)
              ? confirm_y
              : this.pose_axle_y_cm;
          if (Number.isFinite(ax) && Number.isFinite(ay)) {
            const wh0 = hbase + this.start_heading_rad;
            const ux = Math.cos(wh0);
            const uy = Math.sin(wh0);
            this.arc_anchor_x_cm = ax + corner_lead_cm * ux;
            this.arc_anchor_y_cm = ay + corner_lead_cm * uy;
            this.arc_anchor_valid = true;
          }
        }
      }
    }
    this.updateArcDisabledReason();
    if (!this.passing_junction) {
      this.post_turn_slow = false;
      this.post_turn_samples = 0;
    }
    this.last_arc_ms = now;
    this.arc_just_exited = false;
    this.arc_exit_speed_cm_s = 0.0;
    if (
      this.steps[this.index].action === Action.HEXAGON &&
      !this.passing_junction
    ) {
      this.hexagon = {
        ...emptyHexagon(),
        state: HexagonState.HEXAGON_ENTERING,
        phase_ms: now,
        action_ms: now,
        line_ms: now,
        phase_cm: d,
        line_cm: d,
        branch_cm: d,
        hold_heading: h,
        target_heading: h,
        speed_cm_s: Math.min(
          this.steps[this.index].turn_speed,
          WHEEL_TARGET_MAX_CM_S
        ),
      };
    }
  }

  private acceptTarget(d: number, h: number, now: number): void {
    if (this.steps[this.index].action === Action.STOP) {
      if (this.anotherLap()) {
        ++this.completed_laps;
        this.lap_boundary = true;
        this.beginAction(d, h, now);
        return;
      }
      ++this.completed_laps;
      this.state = RouteState.ROUTE_FINISHED;
      this.stop_pending = true;
      return;
    }
    this.beginAction(d, h, now);
  }

  private anchorNextSegment(d: number, now: number): void {
    this.next_segment_origin_cm = d;
    this.next_segment_ms = now;
    if (!this.passing_junction && this.usesCornerArc()) {
      const R = this.arcRadiusCm();
      const half_t = 0.5 * Math.min(Math.abs(this.turnTargetRad()), 2.6);
      const arc_out =
        this.pose_valid && this.arc_anchor_valid
          ? this.arc_along_cm
          : R * Math.tan(half_t);
      const extra_out = Math.min(
        R + 4.0,
        Math.max(0.0, arc_out - WHEEL_TRACK_CM * 0.5)
      );
      this.next_segment_origin_cm -= extra_out;
    }
    this.next_segment_origin_valid = true;
    this.search_pending = false;
  }

  private enterClear(d: number, now: number): void {
    const a = this.currentAction();
    const is_turn = a !== Action.STRAIGHT && !routeActionIsFork(a);
    this.state = RouteState.ROUTE_CLEARING;
    if (!this.passing_junction && is_turn) {
      this.post_turn_slow = this.pose_mode;
      this.post_turn_samples = 0;
    } else if (!this.passing_junction) {
      this.post_turn_slow = false;
      this.post_turn_samples = 0;
    }
    this.phase_ms = now;
    this.clear_cm = d;
    this.exit_count = 0;
    this.exit_candidate_pending = false;
    this.turn_capturing = false;
    this.turn_ended_on_line = true;
    if (!this.passing_junction && is_turn) this.anchorNextSegment(d, now);
    if (!is_turn) {
      this.capture_line_ms = now;
      this.capture_line_cm = d;
    }
  }

  private completeClear(d: number, _h: number, now: number): boolean {
    const passed = this.passing_junction;
    if (passed) {
      this.passing_junction = false;
    } else {
      this.index = this.lap_boundary ? 0 : this.index + 1;
      this.lap_boundary = false;
      if (this.index >= this.count) {
        this.fail(RouteFailure.ROUTE_FAILURE_INVALID);
        return false;
      }
      this.junctions_seen = 0;
      if (this.post_turn_samples >= LINE_CONFIRM_SAMPLES) {
        this.post_turn_slow = false;
        this.arc_just_exited = false;
      }
      this.origin_cm = this.next_segment_origin_valid
        ? this.next_segment_origin_cm
        : this.clear_cm;
      this.segment_ms = this.next_segment_origin_valid
        ? this.next_segment_ms
        : this.phase_ms;
      this.final_segment_origin_cm = this.origin_cm;
      this.search_pending =
        this.steps[this.index].segment_length_cm > 0.0 &&
        d - this.origin_cm >= this.steps[this.index].segment_length_cm;
      if (this.search_pending) {
        this.search_ms = now;
        this.search_origin_cm = d;
      }
    }
    this.final_segment_active = true;
    this.state = RouteState.ROUTE_FOLLOW;
    this.arc_brake_fallback_pivot = false;
    this.resetEvidence(now);
    this.updateArcDisabledReason();
    return true;
  }

  private hexagonUpdate(
    o: GrayObservation,
    d: number,
    h: number,
    now: number,
    adjacent: boolean
  ): void {
    const x = this.hexagon;
    const dir = this.turnTargetRad() >= 0.0 ? 1 : -1;
    const target_rad = Math.abs(this.turnTargetRad());
    const h0 = this.entry_heading;
    const hbase = h0;
    const axle_x = this.pose_axle_x_cm;
    const axle_y = this.pose_axle_y_cm;
    x.speed_cm_s = Math.min(
      this.steps[this.index].turn_speed,
      WHEEL_TARGET_MAX_CM_S
    );
    if (
      ((now - x.action_ms) >>> 0) >= HEXAGON_ACTION_TIMEOUT_MS ||
      Math.abs(d - this.entry_cm) >= HEXAGON_ACTION_MAX_CM
    ) {
      this.fail(RouteFailure.ROUTE_FAILURE_ACTION_TIMEOUT);
      return;
    }
    const net = (h - h0) * dir;
    if (net < -JUNCTION_WRONG_WAY_RAD) {
      this.fail(RouteFailure.ROUTE_FAILURE_WRONG_WAY);
      return;
    }
    if (net > target_rad + HEXAGON_OVERANGLE_RAD) {
      this.fail(RouteFailure.ROUTE_FAILURE_TURN_LIMIT);
      return;
    }
    if (o.line_mask !== 0 && adjacent) {
      x.line_ms = now;
      x.line_cm = d;
    }
    if (x.state === HexagonState.HEXAGON_ENTERING) {
      const hs = this.steps[this.index];
      const ins_arc = this.isInsHexagonArc();
      const approach = hs.turn_approach_cm ?? 0;
      const approach_cm =
        approach > 0.0 ? approach : ins_arc ? 0.0 : HEXAGON_ARC_APPROACH_CM;
      const v0_d =
        this.origin_cm + hs.segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM;
      const reached =
        d - this.entry_cm >= approach_cm ||
        (!ins_arc && hs.segment_length_cm > 0.0 && d >= v0_d);
      if (!reached) {
        x.turning = false;
        x.use_line = false;
        x.target_heading = hbase;
        return;
      }
      const R = routeStepHexagonRadiusCm(hs);
      const wh0 = hbase + this.start_heading_rad;
      const nx = -dir * Math.sin(wh0);
      const ny = dir * Math.cos(wh0);
      if (this.pose_valid) {
        x.center_x_cm = axle_x + R * nx;
        x.center_y_cm = axle_y + R * ny;
        x.last_alpha_rad = Math.atan2(-ny, -nx);
      }
      x.phase_ms = now;
      x.phase_cm = d;
      x.arc_progress_rad = 0.0;
      x.radius_err_cm = 0.0;
      x.turning = true;
      x.use_line = false;
      x.target_heading = hbase;
      x.state = HexagonState.HEXAGON_FOLLOWING;
      return;
    }
    if (x.state === HexagonState.HEXAGON_FOLLOWING) {
      const R = routeStepHexagonRadiusCm(this.steps[this.index]);
      const s_arc = Math.max(0.0, d - x.phase_cm);
      let phi = s_arc / R;
      let radial_trim = 0.0;
      if (this.pose_valid) {
        const rx = axle_x - x.center_x_cm;
        const ry = axle_y - x.center_y_cm;
        const r = Math.hypot(rx, ry);
        x.radius_err_cm = r - R;
        if (r > 5.0) {
          const alpha = Math.atan2(ry, rx);
          x.arc_progress_rad += fastWrapRad(alpha - x.last_alpha_rad) * dir;
          x.last_alpha_rad = alpha;
          phi = Math.max(0.0, x.arc_progress_rad);
        } else {
          x.arc_progress_rad = phi;
        }
        const max_trim =
          target_rad - phi < 0.35 ? 0.10 : HEXAGON_ARC_RADIAL_MAX_RAD;
        radial_trim = clampSym(
          HEXAGON_ARC_RADIAL_KP * x.radius_err_cm,
          max_trim
        );
        if (target_rad - phi < 0.25) {
          radial_trim *= Math.max(0.0, (target_rad - phi) / 0.25);
        }
      } else {
        x.arc_progress_rad = phi;
        x.radius_err_cm = 0.0;
      }
      x.target_heading = hbase + dir * (Math.min(target_rad, phi) + radial_trim);
      x.turning = true;
      const yaw_progress = (h - hbase) * dir;
      if (
        yaw_progress >= target_rad - HEXAGON_ARC_EXIT_TOL_RAD &&
        s_arc >= HEXAGON_ARC_MIN_PROGRESS_RATIO * R * target_rad &&
        (!this.pose_valid || x.arc_progress_rad >= target_rad - 0.35)
      ) {
        x.turning = false;
        x.state = HexagonState.HEXAGON_DONE;
        this.line_exit_confirmed = true;
        this.line_exit_heading_rad = hbase + dir * target_rad;
        this.arc_just_exited = true;
        this.arc_exit_speed_cm_s = Math.min(
          this.steps[this.index].turn_speed,
          WHEEL_TARGET_MAX_CM_S
        );
        this.enterClear(d, now);
      }
    }
  }

  public planningIndex(): number {
    if (
      this.state === RouteState.ROUTE_CLEARING &&
      !this.passing_junction &&
      this.next_segment_origin_valid
    ) {
      const next = this.lap_boundary ? 0 : this.index + 1;
      if (next < this.count) return next;
    }
    return this.index;
  }

  public planningOrigin(): number {
    return this.planningIndex() === this.index
      ? this.origin_cm
      : this.next_segment_origin_cm;
  }

  public planningEntrySpeedLimit(): number {
    const idx = this.planningIndex();
    return idx < this.count
      ? Math.min(this.steps[idx].turn_speed, WHEEL_TARGET_MAX_CM_S)
      : 0.0;
  }

  private refreshDistance(d: number, now: number): void {
    this.final_segment_active = true;
    this.final_segment_origin_cm = this.origin_cm;
    if (
      this.state === RouteState.ROUTE_FOLLOW &&
      !this.search_pending &&
      this.steps[this.index].segment_length_cm > 0.0 &&
      d - this.origin_cm >= this.steps[this.index].segment_length_cm
    ) {
      this.search_pending = true;
      this.search_ms = now;
      this.search_origin_cm = d;
    }
  }

  public cruiseSpeed(): number {
    if (this.index >= this.count) return 0.0;
    return this.steps[this.index].cruise_speed;
  }

  public targetReady(d: number, next: boolean): boolean {
    if (this.index >= this.count) return false;
    const s = this.steps[this.index];
    if (s.segment_length_cm > 0.0) {
      return d + ROUTE_GATE_LOOKAHEAD_CM - this.origin_cm >= s.segment_length_cm;
    }
    return this.junctions_seen + (next ? 1 : 0) >= s.junction_count;
  }

  public recoverNavigation(d: number, h: number, now: number): boolean {
    if (
      this.state !== RouteState.ROUTE_FAILED ||
      this.index >= this.count ||
      !Number.isFinite(d) ||
      !Number.isFinite(h) ||
      this.failure === RouteFailure.ROUTE_FAILURE_INVALID ||
      this.failure === RouteFailure.ROUTE_FAILURE_WRONG_WAY ||
      this.failure === RouteFailure.ROUTE_FAILURE_TURN_LIMIT ||
      this.failure === RouteFailure.ROUTE_FAILURE_EXIT_LOST ||
      this.failure === RouteFailure.ROUTE_FAILURE_CLEAR_LINE_LOST ||
      this.failure === RouteFailure.ROUTE_FAILURE_EXIT_RECAPTURE
    ) {
      return false;
    }
    this.navigation_warning = this.failure;
    if (this.navigation_recoveries < UINT32_MAX) ++this.navigation_recoveries;
    this.failure = RouteFailure.ROUTE_FAILURE_NONE;
    this.resetEvidence(now);
    this.state = RouteState.ROUTE_RECOVERING;
    this.phase_ms = now;
    this.clear_cm = d;
    this.entry_heading = h;
    this.capture_line_ms = now;
    this.capture_line_cm = d;
    return true;
  }

  private cornerArcUpdate(
    d: number,
    h: number,
    px: number,
    py: number,
    dt: number
  ): void {
    const dir = this.turnTargetRad() < 0.0 ? -1.0 : 1.0;
    const target = Math.abs(this.turnTargetRad());
    const R = this.arcRadiusCm();
    const track = WHEEL_TRACK_CM;
    const v = Math.min(this.steps[this.index].turn_speed, WHEEL_TARGET_MAX_CM_S);
    const tan_len = R * Math.tan(0.5 * Math.min(target, 2.6));
    const h0 = this.arc_base_heading_rad;
    const wh0 = h0 + this.start_heading_rad;
    const ux = Math.cos(wh0);
    const uy = Math.sin(wh0);
    const nx = dir > 0.0 ? -uy : uy;
    const ny = dir > 0.0 ? ux : -ux;
    const use_2d = this.pose_valid && this.arc_anchor_valid;
    let Kx = 0.0;
    let Ky = 0.0;
    let Cx = 0.0;
    let Cy = 0.0;
    let Ex = 0.0;
    let Ey = 0.0;
    let proj = 0.0;
    if (use_2d) {
      Kx = this.arc_anchor_x_cm;
      Ky = this.arc_anchor_y_cm;
      if (this.arc_entry_override) {
        Ex = this.arc_entry_x_cm;
        Ey = this.arc_entry_y_cm;
      } else {
        Ex = Kx - tan_len * ux;
        Ey = Ky - tan_len * uy;
      }
      Cx = Ex + R * nx;
      Cy = Ey + R * ny;
      proj = (Kx - px) * ux + (Ky - py) * uy;
      this.arc_lateral_cm = (px - Ex) * nx + (py - Ey) * ny;
    } else {
      proj = this.arc_corner_cm - d;
      this.arc_lateral_cm = 0.0;
    }
    this.arc_roll_cm = proj - tan_len;
    const enter_tol = Math.min(
      0.5 * target * R,
      Math.max(CORNER_ARC_ENTER_TOL_CM, v * CORNER_ARC_ENTRY_LEAD_S)
    );
    if (
      !this.arc_active &&
      this.arc_roll_cm <= enter_tol &&
      (!use_2d || Math.abs(this.arc_lateral_cm) <= CORNER_ARC_EXIT_TOL_CM * 4.0)
    ) {
      this.arc_active = true;
      this.arc_start_cm = d;
      this.arc_last_heading = h;
      this.arc_yaw_rate_rad_s = 0.0;
      this.arc_progress_rad = 0.0;
      this.arc_entry_lead_rad = Math.min(
        0.5 * target,
        Math.max(0.0, this.arc_roll_cm) / R
      );
    }
    const s_arc = this.arc_active ? Math.max(0.0, d - this.arc_start_cm) : 0.0;
    if (use_2d) {
      const rx = px - Cx;
      const ry = py - Cy;
      const alpha = Math.atan2(ry, rx);
      const alpha_in = Math.atan2(Ey - Cy, Ex - Cx);
      this.arc_radius_err_cm = Math.hypot(rx, ry) - R;
      let dphi = fastWrapRad(alpha - alpha_in) * dir;
      if (dphi < -0.5 && this.arc_progress_rad > 0.5 * target) {
        dphi += 6.2831853;
      }
      const phi_geom = dphi < 0.0 ? 0.0 : dphi > target ? target : dphi;
      const phi_s = this.arc_active ? Math.min(target, s_arc / R) : 0.0;
      let raw_prog: number;
      if (!this.arc_active) {
        raw_prog = 0.0;
      } else if (dphi < 0.0) {
        const pre_cap =
          this.arc_entry_lead_rad > 0.0 ? this.arc_entry_lead_rad : target;
        raw_prog = Math.min(pre_cap, phi_s);
      } else {
        raw_prog = Math.min(target, phi_geom + this.arc_entry_lead_rad);
      }
      this.arc_progress_rad = this.arc_active
        ? Math.max(this.arc_progress_rad, raw_prog)
        : 0.0;
      const out_w = wh0 + dir * target;
      const ox = Math.cos(out_w);
      const oy = Math.sin(out_w);
      this.arc_along_cm = (px - Kx) * ox + (py - Ky) * oy;
      this.arc_across_cm = (px - Kx) * -oy + (py - Ky) * ox;
    } else {
      this.arc_radius_err_cm = 0.0;
      this.arc_progress_rad = this.arc_active ? Math.min(target, s_arc / R) : 0.0;
      this.arc_along_cm = tan_len;
      this.arc_across_cm = 0.0;
    }
    const arc_turn = (h - h0) * dir;
    const settle_rad = routeCornerArcSettleRadR(target, v, R);
    this.arc_settle_rad = settle_rad;
    const rem_rad = Math.max(
      0.0,
      target - Math.max(this.arc_progress_rad, arc_turn)
    );
    let radial_trim = 0.0;
    if (use_2d && this.arc_active) {
      const out_err = -dir * this.arc_across_cm;
      let rad_cmd = CORNER_ARC_RADIAL_KP * this.arc_radius_err_cm;
      if (this.arc_progress_rad >= 0.45 * target && out_err > 0.0) {
        rad_cmd = Math.max(rad_cmd, 0.16 * out_err);
      }
      radial_trim = clampSym(rad_cmd, CORNER_ARC_RADIAL_MAX_RAD);
      if (
        rem_rad < settle_rad &&
        this.arc_radius_err_cm <= 1.5 &&
        out_err <= 1.0
      ) {
        radial_trim *= rem_rad / settle_rad;
      }
    }
    this.arc_desired_heading_rad = this.arc_active
      ? h0 + dir * (this.arc_progress_rad + radial_trim)
      : h0;
    this.arc_outer_cm_s = this.arc_active
      ? v * (1.0 + track / (2.0 * R))
      : v;
    const diff_target = this.arc_active ? (v * track) / (2.0 * R) : 0.0;
    const step = CORNER_ARC_DIFF_SLEW_CM_S2 * dt;
    this.arc_diff_slew_cm_s =
      diff_target > this.arc_diff_slew_cm_s
        ? Math.min(diff_target, this.arc_diff_slew_cm_s + step)
        : Math.max(diff_target, this.arc_diff_slew_cm_s - step);
    this.arc_diff_cm_s = this.arc_diff_slew_cm_s;
    this.arc_heading_err_rad = fastWrapRad(h - (h0 + dir * target));
    if (dt > 0.0) {
      const raw = fastWrapRad(h - this.arc_last_heading) / dt;
      this.arc_yaw_rate_rad_s +=
        (dt / (JUNCTION_YAW_FILTER_TAU_S + dt)) *
        (raw - this.arc_yaw_rate_rad_s);
    }
    this.arc_last_heading = h;
    const actual_turn = (h - this.entry_heading) * dir;
    if (
      this.arc_active &&
      s_arc >= CORNER_ARC_MIN_PROGRESS_RATIO * R * target &&
      arc_turn >= target - CORNER_ARC_EXIT_TOL_RAD &&
      actual_turn >=
        target - POST_TURN_ALIGNED_HEADING_RAD - CORNER_ARC_EXIT_TOL_RAD
    ) {
      this.corner_arc_complete = true;
    }
  }

  public updatePose(
    o: GrayObservation,
    d: number,
    h: number,
    now: number,
    axle_x_cm = NaN,
    axle_y_cm = NaN
  ): void {
    this.update(o, d, h, now, axle_x_cm, axle_y_cm);
  }

  public update(
    o: GrayObservation,
    d: number,
    h: number,
    now: number,
    axle_x_cm = NaN,
    axle_y_cm = NaN
  ): void {
    if (
      this.state === RouteState.ROUTE_FINISHED ||
      this.state === RouteState.ROUTE_FAILED ||
      this.state === RouteState.ROUTE_DISABLED
    ) {
      return;
    }
    if (
      !this.valid ||
      this.index >= this.count ||
      !Number.isFinite(d) ||
      !Number.isFinite(h) ||
      !Number.isFinite(this.measured_left_cm_s) ||
      !Number.isFinite(this.measured_right_cm_s)
    ) {
      this.fail(RouteFailure.ROUTE_FAILURE_INVALID);
      return;
    }

    this.pose_valid =
      this.pose_enabled &&
      Number.isFinite(axle_x_cm) &&
      Number.isFinite(axle_y_cm) &&
      this.count > 0 &&
      this.count <= ROUTE_MAX_STEPS;
    this.pose_mode = this.pose_valid;
    this.pose_axle_x_cm = axle_x_cm;
    this.pose_axle_y_cm = axle_y_cm;

    const s = this.steps[this.index];
    this.updateBarHold(o, d, h, now);
    if ((this.state as RouteState) === RouteState.ROUTE_FAILED) return;

    const adjacent = ((now - this.last_sample_ms) >>> 0) <= CONTROL_MAX_INTERVAL_MS;
    this.last_sample_ms = now;

    if (this.state === RouteState.ROUTE_RECOVERING) {
      if (
        ((now - this.capture_line_ms) >>> 0) >= NAVIGATION_RECOVERY_MS ||
        Math.abs(d - this.capture_line_cm) >= NAVIGATION_RECOVERY_CM
      ) {
        this.fail(RouteFailure.ROUTE_FAILURE_EXIT_LOST);
        return;
      }
      const narrow = routeIsNarrowLine(o);
      if (!narrow || !adjacent) {
        this.exit_count = 0;
        this.exit_candidate_pending = false;
      }
      if (narrow && !this.exit_candidate_pending) {
        this.exit_candidate_pending = true;
        this.exit_candidate_ms = now;
        this.exit_candidate_cm = d;
      }
      if (narrow && this.exit_count < LINE_CONFIRM_SAMPLES) ++this.exit_count;
      if (narrow && this.exit_count >= LINE_CONFIRM_SAMPLES) {
        this.capture_line_ms = now;
        this.capture_line_cm = d;
      }
      if (
        this.exit_count >= LINE_CONFIRM_SAMPLES &&
        ((now - this.exit_candidate_ms) >>> 0) >= JUNCTION_COUNT_CLEAR_MS &&
        d - this.exit_candidate_cm >= JUNCTION_COUNT_CLEAR_CM
      ) {
        this.passing_junction = false;
        this.state = RouteState.ROUTE_FOLLOW;
        this.resetEvidence(now);
      }
      return;
    }

    if (
      this.state === RouteState.ROUTE_FOLLOW ||
      this.state === RouteState.ROUTE_CANDIDATE ||
      this.state === RouteState.ROUTE_CLEARING
    ) {
      this.refreshDistance(d, now);
    }

    if (
      this.state === RouteState.ROUTE_FOLLOW ||
      this.state === RouteState.ROUTE_CANDIDATE
    ) {
      if (this.isInsStraightPush()) {
        if (o.kind === GrayKind.GRAY_NONE) {
          if (this.ins_gap_samples < LINE_CONFIRM_SAMPLES) {
            ++this.ins_gap_samples;
          }
        }
        const ins_gate = this.targetReady(d, true);
        const ins_dist_done = d - this.origin_cm >= s.segment_length_cm;
        const ins_line_hit =
          ins_gate &&
          this.ins_gap_samples >= LINE_CONFIRM_SAMPLES &&
          o.white_count >= 2;
        if (!ins_line_hit && !ins_dist_done) {
          this.candidate_count = 0;
          this.state = RouteState.ROUTE_FOLLOW;
          return;
        }
        if (this.state === RouteState.ROUTE_FOLLOW) {
          this.state = RouteState.ROUTE_CANDIDATE;
          this.phase_ms = now;
          this.entry_cm = d;
          this.entry_heading = h;
          this.candidate_count = 0;
          this.candidate_kind = JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
          this.candidate_sides = s.angle_deg > 0.0 ? 2 : 1;
        }
        if (this.candidate_count < JUNCTION_EARLY_CONFIRM_SAMPLES) {
          ++this.candidate_count;
        }
        if (
          !ins_dist_done &&
          (this.candidate_count < JUNCTION_EARLY_CONFIRM_SAMPLES ||
            d - this.entry_cm < JUNCTION_EARLY_CONFIRM_CM)
        ) {
          return;
        }
        this.last_confirmed_kind =
          JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
        if (this.junctions_seen < UINT16_MAX) ++this.junctions_seen;
        this.passing_junction = false;
        this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
        this.search_pending = false;
        if (!this.entrySpeedReady()) {
          this.state = RouteState.ROUTE_BRAKING;
          this.phase_ms = now;
          this.entry_cm = d;
          this.entry_heading = h;
          return;
        }
        this.acceptTarget(d, h, now);
        return;
      }
      if (this.isInsHexagonArc()) {
        if (d - this.origin_cm < s.segment_length_cm) {
          this.candidate_count = 0;
          this.state = RouteState.ROUTE_FOLLOW;
          return;
        }
        this.last_confirmed_kind =
          JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
        if (this.junctions_seen < UINT16_MAX) ++this.junctions_seen;
        this.passing_junction = false;
        this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
        this.search_pending = false;
        this.entry_cm = d;
        this.entry_heading = h;
        if (!this.entrySpeedReady()) {
          this.state = RouteState.ROUTE_BRAKING;
          this.phase_ms = now;
          return;
        }
        this.acceptTarget(d, h, now);
        return;
      }
      const keep_dir = this.sideDashKeepDir();
      const narrow = routeIsNarrowLine(o);
      if (
        narrow ||
        (keep_dir !== 0 &&
          o.kind !== GrayKind.GRAY_NONE &&
          o.line_mask !== GRAY_MASK_ALL)
      ) {
        this.capture_line_seen = true;
      }
      const center = narrow && Math.abs(o.position) <= JUNCTION_CENTER_LIMIT;
      if (this.post_turn_slow) {
        if (
          this.state === RouteState.ROUTE_FOLLOW &&
          this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_NONE
        ) {
          const ref_h = this.line_exit_heading_rad;
          const settled_straight =
            d - this.origin_cm >= 30.0 &&
            routeIsNarrowLine(o) &&
            o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
            !routeGrayShowsBranch(o) &&
            Math.abs(o.position) <= POST_TURN_CENTER_LIMIT;
          if (adjacent && (postTurnSampleOk(o, h, ref_h) || settled_straight)) {
            if (++this.post_turn_samples >= LINE_CONFIRM_SAMPLES) {
              this.post_turn_slow = false;
              this.arc_just_exited = false;
            }
          } else {
            this.post_turn_samples = 0;
          }
        } else {
          this.post_turn_samples = 0;
        }
      }
      if (
        adjacent &&
        narrow &&
        o.white_count <= JUNCTION_EDGE_MAX_WIDTH &&
        !center &&
        this.previous_line_valid &&
        (this.previous_line_mask & o.line_mask) !== 0 &&
        Math.abs(o.position - this.previous_line_position) <=
          JUNCTION_SMOOTH_POSITION_STEP &&
        Math.abs(o.position) > Math.abs(this.previous_line_position)
      ) {
        this.smooth_edge_sides |= o.position < 0.0 ? 1 : 2;
      }
      this.previous_line_valid =
        adjacent && narrow && o.white_count <= JUNCTION_EDGE_MAX_WIDTH;
      this.previous_line_mask = o.line_mask;
      this.previous_line_position = o.position;

      if (center) {
        if (!adjacent) this.approach_center_count = 0;
        if (this.approach_center_count < LINE_CONFIRM_SAMPLES) {
          ++this.approach_center_count;
        }
        if (this.approach_center_count >= LINE_CONFIRM_SAMPLES) {
          this.have_approach_center = true;
          this.approach_center_ms = now;
          this.approach_center_cm = d;
          this.smooth_edge_sides = 0;
        }
      } else {
        this.approach_center_count = 0;
      }

      const recent_center =
        this.have_approach_center &&
        ((now - this.approach_center_ms) >>> 0) < JUNCTION_CENTER_MEMORY_MS &&
        d >= this.approach_center_cm &&
        d - this.approach_center_cm <= JUNCTION_CENTER_MEMORY_CM;
      let gate_ready = this.targetReady(d, true);
      const straight_max_bits = GRAY_CHANNEL_COUNT === 16 ? 5 : 3;
      const pure_straight_obs =
        o.region_count === 1 &&
        o.white_count <= straight_max_bits &&
        o.line_mask !== GRAY_MASK_ALL;
      if (
        ROUTE_NO_EARLY_STRAIGHT_GATE &&
        gate_ready &&
        s.segment_length_cm > 0.0 &&
        pure_straight_obs &&
        (s.action === Action.LEFT ||
          s.action === Action.RIGHT ||
          (s.action === Action.CUSTOM_TURN &&
            Math.abs(o.position) <= JUNCTION_CENTER_LIMIT &&
            d - this.origin_cm < s.segment_length_cm - GRAY_FORWARD_OFFSET_CM))
      ) {
        gate_ready = false;
      }
      const target_wide_history =
        gate_ready &&
        o.white_count >= GRAY_HISTORY_WIDE_MIN_BITS &&
        ((o.region_count === 1 &&
          ((o.line_mask & GRAY_CENTER_MASK) !== 0 || branchSides(o) !== 0)) ||
          (o.region_count === 2 && (o.line_mask & GRAY_CENTER_MASK) !== 0) ||
          (GRAY_CHANNEL_COUNT === 16 &&
            o.region_count >= 2 &&
            o.white_count >= 8 &&
            (o.line_mask & GRAY_CENTER_MASK) !== 0 &&
            branchSides(o) !== 0));
      let history =
        (this.state === RouteState.ROUTE_CANDIDATE && d >= this.entry_cm) ||
        recent_center ||
        o.line_mask === GRAY_MASK_ALL ||
        target_wide_history;
      if (
        ((this.index > 0 &&
          this.steps[this.index - 1].action === Action.HEXAGON) ||
          s.action === Action.HEXAGON) &&
        gate_ready &&
        o.white_count >= GRAY_PASS_BRANCH_MIN_WIDTH
      ) {
        history = true;
        this.smooth_edge_sides = 0;
      }

      let { kind, sides } = junctionShape(o);
      if (
        ROUTE_NO_EARLY_STRAIGHT_GATE &&
        (s.action === Action.LEFT || s.action === Action.RIGHT) &&
        s.segment_length_cm > 0.0 &&
        pure_straight_obs
      ) {
        kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
        sides = 0;
      }
      const hasWideGap16 = (mask: number): boolean => {
        const bridged = (mask | ((mask << 1) & (mask >> 1))) & 0xffff;
        const starts = bridged & (~(bridged << 1) & 0xffff);
        return popcount16(starts) >= 2;
      };
      if (
        GRAY_CHANNEL_COUNT === 16 &&
        gate_ready &&
        o.region_count >= 2 &&
        o.white_count >= 8 &&
        (o.line_mask & GRAY_CENTER_MASK) !== 0
      ) {
        const outer = branchSides(o);
        if (outer !== 0 && (outer === 3 || !hasWideGap16(o.line_mask))) {
          kind = JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
          sides = outer;
        }
      }
      if (
        GRAY_CHANNEL_COUNT === 16 &&
        (s.action === Action.LEFT || s.action === Action.RIGHT) &&
        kind === JunctionEvidence.JUNCTION_EVIDENCE_SEPARATED &&
        hasWideGap16(o.line_mask)
      ) {
        kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
        sides = 0;
      }
      const fork_ready = routeActionIsFork(s.action) && gate_ready;
      const bend_angle =
        s.action === Action.CUSTOM_TURN ? Math.abs(s.angle_deg) : 0.0;
      const bend_gate =
        s.action === Action.CUSTOM_TURN &&
        s.segment_length_cm > 0.0 &&
        bend_angle >= 15.0 &&
        bend_angle <= 90.0 &&
        gate_ready;
      const bend_pos_thresh = bend_angle >= 60.0 ? 2.0 : 3.0;
      const bend_deflected_dist_ok =
        Boolean(s.corner_arc_enabled) ||
        bend_angle >= 60.0 ||
        d - this.origin_cm >= s.segment_length_cm - GRAY_FORWARD_OFFSET_CM;
      const bend_deflected =
        bend_gate &&
        bend_deflected_dist_ok &&
        o.kind === GrayKind.GRAY_VALID &&
        o.region_count === 1 &&
        o.white_count >= 1 &&
        ((s.angle_deg > 0.0 &&
          o.position >= bend_pos_thresh &&
          (o.line_mask & GRAY_LEFT_OUTER_MASK) === 0) ||
          (s.angle_deg < 0.0 &&
            o.position <= -bend_pos_thresh &&
            (o.line_mask & GRAY_RIGHT_OUTER_MASK) === 0));
      const bend_line_end =
        bend_gate &&
        bend_angle >= 60.0 &&
        bend_angle < 90.0 &&
        o.kind === GrayKind.GRAY_NONE &&
        (this.capture_line_seen ||
          this.have_approach_center ||
          (this.state === RouteState.ROUTE_CANDIDATE && d >= this.entry_cm)) &&
        d - this.origin_cm >= s.segment_length_cm - GRAY_FORWARD_OFFSET_CM;
      const straight_gap_entry =
        s.action === Action.STRAIGHT &&
        s.segment_length_cm > 0.0 &&
        gate_ready &&
        o.kind === GrayKind.GRAY_NONE &&
        (this.capture_line_seen ||
          this.have_approach_center ||
          (this.state === RouteState.ROUTE_CANDIDATE && d >= this.entry_cm)) &&
        d - this.origin_cm >= s.segment_length_cm - GRAY_FORWARD_OFFSET_CM;
      const keep_line_end =
        keep_dir !== 0 &&
        gate_ready &&
        o.kind === GrayKind.GRAY_NONE &&
        (this.capture_line_seen ||
          this.have_approach_center ||
          (this.state === RouteState.ROUTE_CANDIDATE && d >= this.entry_cm)) &&
        d - this.origin_cm >= s.segment_length_cm - GRAY_FORWARD_OFFSET_CM;
      if (
        straight_gap_entry ||
        keep_line_end ||
        ((bend_deflected || bend_line_end) &&
          d - this.origin_cm >= s.segment_length_cm - GRAY_FORWARD_OFFSET_CM)
      ) {
        history = true;
      }
      const sharp_fork_ready =
        s.action === Action.CUSTOM_TURN &&
        bend_angle > 90.0 &&
        bend_angle < 175.0 &&
        gate_ready;
      if (
        (fork_ready || sharp_fork_ready) &&
        kind === JunctionEvidence.JUNCTION_EVIDENCE_NONE
      ) {
        if (o.region_count === 2 && o.white_count >= 2) {
          kind = JunctionEvidence.JUNCTION_EVIDENCE_SEPARATED;
          sides = 3;
        } else if (
          fork_ready &&
          o.region_count === 1 &&
          o.white_count >= GRAY_FORK_WIDE_MIN_BITS
        ) {
          kind = JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
          sides =
            ((o.line_mask & GRAY_LEFT_HALF_MASK) ? 1 : 0) |
            ((o.line_mask & GRAY_RIGHT_HALF_MASK) ? 2 : 0);
          if (!sides) sides = 3;
        }
      } else if (
        (bend_deflected || bend_line_end) &&
        kind === JunctionEvidence.JUNCTION_EVIDENCE_NONE
      ) {
        kind = JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
        sides = s.angle_deg > 0.0 ? 2 : 1;
      } else if (
        straight_gap_entry &&
        kind === JunctionEvidence.JUNCTION_EVIDENCE_NONE
      ) {
        kind = JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
        sides = 3;
      } else if (
        keep_line_end &&
        kind === JunctionEvidence.JUNCTION_EVIDENCE_NONE
      ) {
        kind = JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
        sides = s.action === Action.LEFT ? 1 : 2;
      } else if (
        (s.action === Action.LEFT || s.action === Action.RIGHT) &&
        gate_ready &&
        s.segment_length_cm <= 60.0 &&
        kind === JunctionEvidence.JUNCTION_EVIDENCE_NONE &&
        o.region_count === 1 &&
        o.white_count >= GRAY_JUNCTION_MIN_BITS &&
        o.white_count > JUNCTION_EDGE_MAX_WIDTH
      ) {
        const outer = branchSides(o);
        if (
          (s.action === Action.LEFT && (outer & 1) !== 0) ||
          (s.action === Action.RIGHT && (outer & 2) !== 0)
        ) {
          kind = JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH;
          sides = outer;
        }
      }

      if (GRAY_CHANNEL_COUNT === 16 && keep_dir !== 0 && !gate_ready) {
        kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
        sides = 0;
      }
      if (
        GRAY_CHANNEL_COUNT === 16 &&
        keep_dir !== 0 &&
        gate_ready &&
        !keep_line_end &&
        kind !== JunctionEvidence.JUNCTION_EVIDENCE_NONE
      ) {
        const same_side_dash =
          (s.action === Action.RIGHT && keep_dir < 0) ||
          (s.action === Action.LEFT && keep_dir > 0);
        const far_target_mask = s.action === Action.RIGHT ? 0xc000 : 0x0003;
        if (
          same_side_dash &&
          o.line_mask !== GRAY_MASK_ALL &&
          (o.white_count < GRAY_JUNCTION_WIDE_MIN_BITS ||
            (o.line_mask & far_target_mask) === 0)
        ) {
          kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
          sides = 0;
        } else if (
          this.capture_line_seen &&
          o.white_count >= GRAY_JUNCTION_WIDE_MIN_BITS
        ) {
          history = true;
        }
      }
      if (
        GRAY_CHANNEL_COUNT === 16 &&
        gate_ready &&
        (s.action === Action.LEFT || s.action === Action.RIGHT) &&
        kind !== JunctionEvidence.JUNCTION_EVIDENCE_NONE &&
        ((s.action === Action.LEFT && (sides & 1) === 0) ||
          (s.action === Action.RIGHT && (sides & 2) === 0))
      ) {
        kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
        sides = 0;
      }

      const smooth =
        !(fork_ready || bend_gate) &&
        (kind === JunctionEvidence.JUNCTION_EVIDENCE_EDGE ||
          (kind === JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH &&
            o.white_count <= JUNCTION_EDGE_MAX_WIDTH)) &&
        (sides & this.smooth_edge_sides) !== 0;
      const shape =
        history &&
        kind !== JunctionEvidence.JUNCTION_EVIDENCE_NONE &&
        !smooth;
      if (!shape || !adjacent) {
        this.candidate_reject = !adjacent
          ? JunctionReject.JUNCTION_REJECT_SAMPLE_GAP
          : smooth
          ? JunctionReject.JUNCTION_REJECT_SMOOTH_EDGE
          : !history
          ? JunctionReject.JUNCTION_REJECT_HISTORY
          : JunctionReject.JUNCTION_REJECT_SHAPE;
        this.unbindBarHold();
        if (smooth) ++this.smooth_edge_rejections;
        this.candidate_count = 0;
        this.candidate_separated = false;
        this.candidate_kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
        this.candidate_sides = 0;
        this.state = RouteState.ROUTE_FOLLOW;
        return;
      }

      this.candidate_reject = JunctionReject.JUNCTION_REJECT_NONE;
      if (
        this.state === RouteState.ROUTE_CANDIDATE &&
        (this.candidate_sides & sides) === 0
      ) {
        this.unbindBarHold();
        ++this.candidate_restarts;
        this.candidate_reject = JunctionReject.JUNCTION_REJECT_SIDE_CHANGE;
        this.candidate_count = 0;
        this.candidate_separated = false;
        this.state = RouteState.ROUTE_FOLLOW;
        this.candidate_kind = JunctionEvidence.JUNCTION_EVIDENCE_NONE;
        this.candidate_sides = 0;
        if (!recent_center) return;
      }

      const same_sides =
        this.state === RouteState.ROUTE_CANDIDATE &&
        this.candidate_sides === sides;
      if (this.state === RouteState.ROUTE_FOLLOW) {
        this.state = RouteState.ROUTE_CANDIDATE;
        this.phase_ms = now;
        this.entry_cm = d;
        this.entry_heading = h;
        this.candidate_count = 0;
        this.candidate_kind = kind;
        this.candidate_sides = sides;
      } else {
        this.candidate_sides &= sides;
        if (kind !== JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH) {
          this.candidate_kind = kind;
        }
      }

      if (((now - this.phase_ms) >>> 0) >= JUNCTION_CONFIRM_TIMEOUT_MS) {
        this.fail(RouteFailure.ROUTE_FAILURE_CONFIRM_TIMEOUT);
        return;
      }

      const weak =
        this.candidate_kind !== JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH &&
        !this.candidate_separated;
      const early =
        fork_ready ||
        bend_gate ||
        straight_gap_entry ||
        keep_line_end ||
        (s.action === Action.STRAIGHT &&
          gate_ready &&
          this.candidate_kind ===
            JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH) ||
        (same_sides &&
          this.candidate_kind ===
            JunctionEvidence.JUNCTION_EVIDENCE_CENTER_BRANCH &&
          this.targetReady(d, true) &&
          ((s.action === Action.LEFT && sides === 1) ||
            (s.action === Action.RIGHT && sides === 2) ||
            (GRAY_CHANNEL_COUNT === 16 &&
              (s.action === Action.LEFT || s.action === Action.RIGHT) &&
              sides === 3 &&
              o.white_count >= 10)));
      const samples = early
        ? JUNCTION_EARLY_CONFIRM_SAMPLES
        : weak
        ? JUNCTION_EDGE_CONFIRM_SAMPLES
        : JUNCTION_CONFIRM_SAMPLES;
      const distance = early
        ? JUNCTION_EARLY_CONFIRM_CM
        : weak
        ? JUNCTION_EDGE_CONFIRM_CM
        : JUNCTION_CONFIRM_DISTANCE_CM;
      if (this.candidate_count < samples) ++this.candidate_count;
      if (this.candidate_count < samples || d - this.entry_cm < distance) return;

      this.last_confirmed_kind = this.candidate_kind;
      if (this.junctions_seen < UINT16_MAX) ++this.junctions_seen;
      this.passing_junction =
        !this.targetReady(d, false) && !this.barMarksCorner();
      if (this.passing_junction) {
        this.unbindBarHold();
      } else if (
        this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_PENDING &&
        this.bar_hold_index === this.index
      ) {
        this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_TARGET;
      } else if (
        this.bar_hold_state !== RouteBarHoldState.ROUTE_BAR_HOLD_TARGET
      ) {
        this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
      }
      this.search_pending = false;
      if (this.passing_junction) {
        this.beginAction(d, h, now);
        this.enterClear(d, now);
        return;
      }
      this.arc_confirm_valid = true;
      this.arc_confirm_cm = d;
      this.arc_confirm_heading_rad = h;
      this.arc_confirm_x_cm = axle_x_cm;
      this.arc_confirm_y_cm = axle_y_cm;
      const eff = this.currentAction();
      if (
        eff !== Action.STRAIGHT &&
        !routeActionIsFork(eff) &&
        !this.entrySpeedReady()
      ) {
        this.state = RouteState.ROUTE_BRAKING;
        this.phase_ms = now;
        this.entry_cm = d;
        this.entry_heading = h;
        return;
      }
      this.acceptTarget(d, h, now);
      return;
    }

    if (this.state === RouteState.ROUTE_BRAKING) {
      if (
        ((now - this.phase_ms) >>> 0) >= JUNCTION_ENTRY_BRAKE_TIMEOUT_MS ||
        Math.abs(d - this.entry_cm) > JUNCTION_ENTRY_BRAKE_MAX_CM ||
        Math.abs(h - this.entry_heading) > JUNCTION_WRONG_WAY_RAD
      ) {
        this.fail(RouteFailure.ROUTE_FAILURE_ENTRY_SPEED);
        return;
      }
      if (
        this.entrySpeedReady() &&
        (o.line_mask !== 0 || this.pose_mode)
      ) {
        this.acceptTarget(d, h, now);
      }
      return;
    }

    if (
      s.action === Action.HEXAGON &&
      !this.passing_junction &&
      this.state === RouteState.ROUTE_EXECUTING
    ) {
      this.hexagonUpdate(o, d, h, now, adjacent);
      return;
    }

    if (this.state === RouteState.ROUTE_EXECUTING && this.turn_approaching) {
      if (((now - this.phase_ms) >>> 0) >= JUNCTION_APPROACH_TIMEOUT_MS) {
        this.fail(RouteFailure.ROUTE_FAILURE_ACTION_TIMEOUT);
        return;
      }
      if (d - this.turn_approach_origin_cm < this.turn_approach_cm) return;
      this.turn_approaching = false;
      this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
      this.phase_ms = now;
      this.entry_cm = d;
      this.resetEvidence(now);
    }

    const action = this.currentAction();
    const is_fork = routeActionIsFork(action);
    const is_turn = action !== Action.STRAIGHT && !is_fork;
    const sign = this.turnTargetRad() < 0.0 ? -1.0 : 1.0;
    const turn = (h - this.entry_heading) * sign;
    const target = Math.abs(this.turnTargetRad());
    const arc_row =
      is_turn && !this.passing_junction && this.usesCornerArc();

    if (
      is_turn &&
      (turn < -JUNCTION_WRONG_WAY_RAD ||
        turn > this.turnThresholdRad(JUNCTION_TURN_MAX_RAD))
    ) {
      this.fail(
        turn < 0.0
          ? RouteFailure.ROUTE_FAILURE_WRONG_WAY
          : RouteFailure.ROUTE_FAILURE_TURN_LIMIT
      );
      return;
    }

    if (this.state === RouteState.ROUTE_EXECUTING) {
      if (((now - this.phase_ms) >>> 0) >= this.actionTimeoutMs()) {
        this.fail(RouteFailure.ROUTE_FAILURE_ACTION_TIMEOUT);
        return;
      }
      if (is_fork) {
        if (d - this.entry_cm >= FORK_PASS_MAX_CM) {
          this.fail(RouteFailure.ROUTE_FAILURE_ACTION_TIMEOUT);
          return;
        }
        const exit =
          d - this.entry_cm >= FORK_PASS_MIN_CM && routeIsClearLine(this, o);
        if (!exit || !adjacent) this.exit_count = 0;
        if (exit && this.exit_count < LINE_CONFIRM_SAMPLES) ++this.exit_count;
        if (this.exit_count >= LINE_CONFIRM_SAMPLES) {
          this.line_exit_confirmed = true;
          this.line_exit_heading_rad = h;
          this.enterClear(d, now);
          if (!this.passing_junction) this.anchorNextSegment(d, now);
        }
        return;
      }
      if (action === Action.STRAIGHT) {
        if (!this.passing_junction && o.kind === GrayKind.GRAY_NONE) {
          if (this.ins_gap_samples < LINE_CONFIRM_SAMPLES) ++this.ins_gap_samples;
        }
        if (
          !this.passing_junction &&
          s.turn_approach_cm > 0.0 &&
          d - this.entry_cm < s.turn_approach_cm
        ) {
          this.exit_count = 0;
          return;
        }
        const exit =
          !this.passing_junction &&
          (this.ins_gap_samples >= LINE_CONFIRM_SAMPLES ||
            s.turn_approach_cm > 0.0)
            ? routeIsNarrowLine(o) &&
              o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
              !routeGrayShowsBranch(o)
            : routeIsClearLine(this, o);
        if (!exit || !adjacent) this.exit_count = 0;
        if (exit && this.exit_count < LINE_CONFIRM_SAMPLES) ++this.exit_count;
        if (this.exit_count >= LINE_CONFIRM_SAMPLES) {
          this.line_exit_confirmed = true;
          this.line_exit_heading_rad = h;
          this.enterClear(d, now);
          if (!this.passing_junction) this.anchorNextSegment(d, now);
        }
        return;
      }
      if (arc_row) {
        let arc_dt = ((now - this.last_arc_ms) >>> 0) / 1000.0;
        if (arc_dt < 0.001) arc_dt = 0.001;
        if (arc_dt > 0.020) arc_dt = 0.020;
        this.cornerArcUpdate(d, h, axle_x_cm, axle_y_cm, arc_dt);
        this.last_arc_ms = now;
        if (this.corner_arc_complete) {
          this.line_exit_confirmed = true;
          this.line_exit_heading_rad =
            this.arc_base_heading_rad + this.turnTargetRad();
          this.arc_just_exited = true;
          this.arc_exit_speed_cm_s = Math.min(
            s.turn_speed,
            WHEEL_TARGET_MAX_CM_S
          );
          this.enterClear(d, now);
        }
        return;
      }
      const ordinary_right =
        s.action !== Action.CUSTOM_TURN ||
        Math.abs(target - JUNCTION_TURN_TARGET_RAD) < 0.0001;
      const exit_tol = ordinary_right ? CORNER_ARC_EXIT_TOL_RAD * 2.0 : 0.02;
      if (turn >= target - exit_tol) {
        this.line_exit_confirmed = true;
        this.line_exit_heading_rad = h;
        this.enterClear(d, now);
      }
      return;
    }

    /* ROUTE_CLEARING */
    if (
      ((now - this.phase_ms) >>> 0) >= JUNCTION_CLEAR_TIMEOUT_MS ||
      d - this.clear_cm > JUNCTION_CLEAR_MAX_CM
    ) {
      this.fail(RouteFailure.ROUTE_FAILURE_ACTION_TIMEOUT);
      return;
    }

    if (this.pose_mode && this.passing_junction) {
      const branch =
        junctionShape(o).kind !== JunctionEvidence.JUNCTION_EVIDENCE_NONE;
      const center =
        routeIsNarrowLine(o) &&
        !branch &&
        o.white_count <= JUNCTION_STRAIGHT_EXIT_MAX_WIDTH &&
        Math.abs(o.position) <= JUNCTION_CENTER_LIMIT;
      if (adjacent && center) {
        if (!this.exit_candidate_pending) {
          this.exit_candidate_pending = true;
          this.exit_candidate_ms = now;
          this.exit_candidate_cm = d;
          this.exit_count = 0;
        }
        if (this.exit_count < LINE_CONFIRM_SAMPLES) ++this.exit_count;
        if (
          this.exit_count >= LINE_CONFIRM_SAMPLES &&
          ((now - this.exit_candidate_ms) >>> 0) >= JUNCTION_ADJACENT_EXIT_MS &&
          d - this.exit_candidate_cm >= JUNCTION_ADJACENT_EXIT_CM
        ) {
          this.have_approach_center = true;
          this.approach_center_ms = now;
          this.approach_center_cm = d;
        }
      } else {
        this.exit_count = 0;
        this.exit_candidate_pending = false;
        if (!adjacent || !branch) this.have_approach_center = false;
      }
      const history =
        adjacent &&
        this.have_approach_center &&
        ((now - this.approach_center_ms) >>> 0) < JUNCTION_CENTER_MEMORY_MS &&
        d >= this.approach_center_cm &&
        d - this.approach_center_cm <= JUNCTION_CENTER_MEMORY_CM;
      if (!history) this.unbindBarHold();
      if (
        d - this.clear_cm < ROUTE_CLEAR_POSE_CM ||
        ((!routeIsNarrowLine(o) || branch) && !history)
      ) {
        return;
      }
      const center_ms = this.approach_center_ms;
      const center_cm = this.approach_center_cm;
      if (
        this.bar_hold_state === RouteBarHoldState.ROUTE_BAR_HOLD_PASS &&
        history &&
        (branch || this.targetReady(d, false))
      ) {
        this.bar_hold_state = RouteBarHoldState.ROUTE_BAR_HOLD_NONE;
      }
      if (!this.completeClear(d, h, now) || !history) return;
      this.have_approach_center = true;
      this.approach_center_count = LINE_CONFIRM_SAMPLES;
      this.approach_center_ms = center_ms;
      this.approach_center_cm = center_cm;
      this.update(o, d, h, now, axle_x_cm, axle_y_cm);
      return;
    }

    if (this.post_turn_slow && !this.passing_junction && is_turn) {
      const ref_h =
        s.action === Action.HEXAGON || arc_row
          ? this.line_exit_heading_rad
          : this.entry_heading + this.turnTargetRad();
      if (adjacent && postTurnSampleOk(o, h, ref_h)) {
        if (this.post_turn_samples < LINE_CONFIRM_SAMPLES) {
          ++this.post_turn_samples;
        }
      } else {
        this.post_turn_samples = 0;
      }
    }

    if (this.pose_mode && d - this.clear_cm >= ROUTE_CLEAR_POSE_CM) {
      this.completeClear(d, h, now);
      return;
    }

    if (!this.pose_mode) {
      const clear = routeIsClearLine(this, o);
      if (!clear || !adjacent) {
        this.exit_count = 0;
        this.exit_candidate_pending = false;
      }
      if (clear && !this.exit_candidate_pending) {
        this.exit_candidate_pending = true;
        this.exit_candidate_ms = now;
        this.exit_candidate_cm = d;
      }
      if (clear && this.exit_count < LINE_CONFIRM_SAMPLES) ++this.exit_count;
      if (
        this.exit_count >= LINE_CONFIRM_SAMPLES &&
        ((now - this.exit_candidate_ms) >>> 0) >= JUNCTION_COUNT_CLEAR_MS &&
        d - this.exit_candidate_cm >= JUNCTION_COUNT_CLEAR_CM
      ) {
        this.completeClear(d, h, now);
      }
    }
  }

  public dispatchStopCallback(): void {
    if (!this.stop_pending || this.callback_dispatched) return;
    this.callback_dispatched = true;
    this.stop_pending = false;
    if (this.stop_callback) this.stop_callback(this.index);
  }
}
