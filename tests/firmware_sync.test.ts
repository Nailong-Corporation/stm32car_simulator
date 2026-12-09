import assert from 'node:assert/strict';
import { LineFollowModel } from '../src/sim/line_follow';
import {
  RoutePlannerModel,
  cornerArcCheck,
  routeCornerArcSettleRad,
  routeCornerArcSettleRadR,
  routeGrayShowsBranch,
  routeStepArcRadiusCm,
} from '../src/sim/route';
import { FINALS_2026_ROUTE_C } from '../src/track/finals_2026';
import {
  GraySensorModel,
  grayClassify,
  graySelectForkPosition,
  graySensorUpdate,
} from '../src/sim/gray_sensor';
import { Pid } from '../src/sim/pid';
import {
  SteerInnerLoopModel,
  steerInnerUpdate,
  steerOuterPdUpdate,
} from '../src/sim/steer_control';
import { EscModel, escThrottleToUs } from '../src/sim/esc';
import { parseRouteTableC, DEFAULT_ROUTE_TABLE_C } from '../src/sim/route_parser';
import {
  AMBIGUOUS_SPEED_ESC_CM_S,
  AMBIGUOUS_SPEED_NO_ESC_CM_S,
  BRAKING_SAFE_DECEL_CM_S2,
  CONTROL_MAX_INTERVAL_MS,
  CONTROL_PERIOD_MS,
  CONTROL_PERIOD_S,
  CORNER_ARC_CONFIRM_LAG_CM,
  CORNER_ARC_ENTER_TOL_CM,
  CORNER_ARC_GRID_RADIUS_CM,
  CORNER_ARC_RADIUS_CM,
  ENCODER_LEFT_SIGN,
  ENCODER_RIGHT_SIGN,
  ESC_BRAKE_THROTTLE,
  ESC_CORNER_THROTTLE,
  ESC_CRUISE_THROTTLE,
  ESC_IDLE_US,
  ESC_MIN_US,
  ESC_NEUTRAL_US,
  ESC_PRECHARGE_THROTTLE,
  ESC_PRECHARGE_TIME_S,
  ESC_PWM_HZ,
  GRAY_BUS_FAULT_CONFIRM_FRAMES,
  GRAY_BUS_FAULT_TIMEOUT_MS,
  GRAY_CHANNEL_COUNT,
  GRAY_FORWARD_OFFSET_CM,
  GRAY_HISTORY_WIDE_MIN_BITS,
  GRAY_SENSOR_HALF_SPAN_CM,
  GRAY_SENSOR_PITCH_CM,
  HEADING_HOLD_LOOKBACK_MS,
  HEXAGON_ARC_APPROACH_CM,
  HEXAGON_ARC_RADIUS_CM,
  HOLD_SPEED_ESC_CM_S,
  HOLD_SPEED_NO_ESC_CM_S,
  JUNCTION_EDGE_MAX_WIDTH,
  LADRC_B0,
  LADRC_WC_RAD_S,
  LADRC_WO_RAD_S,
  LADRC_Z2_LEAK_PER_S,
  LADRC_Z2_LIMIT,
  LEFT_COUNTS_PER_WHEEL_REV,
  LEFT_WHEEL_DIAMETER_CM,
  LINE_CONFIRM_SAMPLES,
  LINE_FOLLOW_SPEED_ESC_CM_S,
  LINE_FOLLOW_SPEED_NO_ESC_CM_S,
  ODOMETRY_DISTANCE_SCALE,
  ODOMETRY_HEADING_SCALE,
  OUTER_CURVE_SPEED_MAX_SCALE,
  OUTER_CURVE_SPEED_REF_CM_S,
  OUTER_DERIVATIVE_TAU_S,
  OUTER_EDGE_KP2_RAD_S,
  OUTER_KD_RAD_S,
  OUTER_KP1_RAD_S,
  OUTER_KP2_RAD_S,
  OUTER_MAX_YAW_RATE_RAD_S,
  RIGHT_COUNTS_PER_WHEEL_REV,
  RIGHT_WHEEL_DIAMETER_CM,
  ROUTE_GATE_LOOKAHEAD_CM,
  ROUTE_MAX_STEPS,
  ROUTE_NO_EARLY_STRAIGHT_GATE,
  ROUTE_REPEAT_COUNT,
  SENSOR_FILTER_SAMPLES,
  STARTUP_RAMP_TIME_S,
  TRACKING_SPEED_LEAD_CM_S,
  VEHICLE_MAX_SPEED_CM_S,
  WHEEL_TARGET_MAX_CM_S,
  WHEEL_TRACK_CM,
  YAW_RATE_PID_DERIVATIVE_TAU_S,
  YAW_RATE_PID_INTEGRAL_LIMIT,
  YAW_RATE_PID_KD,
  YAW_RATE_PID_KI,
  YAW_RATE_PID_KP,
} from '../src/sim/config';
import {
  Action,
  CornerArcDisabledReason,
  GrayKind,
  HeadingSample,
  HeadingSource,
  LineStartResult,
  LineState,
  LineStopReason,
  RouteFailure,
  RouteState,
  SteerInnerMode,
  type EncoderCounts,
  type RouteStep,
} from '../src/sim/types';

/* ============================================================================
 * 1) Exact 500 Hz stm32-car-lite Constants
 * ========================================================================== */
assert.equal(CONTROL_PERIOD_MS, 2);
assert.equal(CONTROL_PERIOD_S, 0.002);
assert.equal(CONTROL_MAX_INTERVAL_MS, 6);
assert.equal(SENSOR_FILTER_SAMPLES, 3);
assert.equal(LEFT_WHEEL_DIAMETER_CM, 2.5);
assert.equal(RIGHT_WHEEL_DIAMETER_CM, 2.5);
assert.equal(WHEEL_TRACK_CM, 12.0);
assert.equal(GRAY_FORWARD_OFFSET_CM, 17.0);
assert.ok(Math.abs(GRAY_SENSOR_PITCH_CM - 0.8) < 1e-9);
assert.ok(Math.abs(GRAY_SENSOR_HALF_SPAN_CM - 6.0) < 1e-9);
assert.ok(Math.abs(ROUTE_GATE_LOOKAHEAD_CM - 23.0) < 1e-9);
assert.equal(CORNER_ARC_RADIUS_CM, 11.5);
assert.equal(CORNER_ARC_GRID_RADIUS_CM, 9.5);
assert.equal(LEFT_COUNTS_PER_WHEEL_REV, 10000.0);
assert.equal(RIGHT_COUNTS_PER_WHEEL_REV, 10000.0);
assert.equal(ENCODER_LEFT_SIGN, 1);
assert.equal(ENCODER_RIGHT_SIGN, -1);
assert.equal(ODOMETRY_DISTANCE_SCALE, 1.0);
assert.equal(ODOMETRY_HEADING_SCALE, 0.748);
assert.equal(VEHICLE_MAX_SPEED_CM_S, 240.0);
assert.equal(WHEEL_TARGET_MAX_CM_S, 500.0);
assert.equal(OUTER_KP1_RAD_S, 0.040);
assert.equal(OUTER_KP2_RAD_S, 0.032);
assert.equal(OUTER_EDGE_KP2_RAD_S, 0.270);
assert.equal(OUTER_KD_RAD_S, 0.0014);
assert.equal(OUTER_DERIVATIVE_TAU_S, 0.012);
assert.equal(OUTER_CURVE_SPEED_REF_CM_S, 90.0);
assert.equal(OUTER_CURVE_SPEED_MAX_SCALE, 2.2);
assert.equal(OUTER_MAX_YAW_RATE_RAD_S, 18.0);
assert.equal(LADRC_B0, 6.0);
assert.equal(LADRC_WC_RAD_S, 28.0);
assert.equal(LADRC_WO_RAD_S, 90.0);
assert.equal(LADRC_Z2_LIMIT, 240.0);
assert.equal(LADRC_Z2_LEAK_PER_S, 23.5);
assert.equal(YAW_RATE_PID_KP, 3.2);
assert.equal(YAW_RATE_PID_KI, 20.0);
assert.equal(YAW_RATE_PID_KD, 0.015);
assert.equal(YAW_RATE_PID_INTEGRAL_LIMIT, 2.5);
assert.equal(YAW_RATE_PID_DERIVATIVE_TAU_S, 0.004);
assert.equal(HEADING_HOLD_LOOKBACK_MS, 20);
assert.equal(ROUTE_REPEAT_COUNT, 1);
assert.equal(ROUTE_MAX_STEPS, 64);
assert.equal(ROUTE_NO_EARLY_STRAIGHT_GATE, 1);
assert.equal(BRAKING_SAFE_DECEL_CM_S2, 450.0);
assert.equal(TRACKING_SPEED_LEAD_CM_S, 80.0);
assert.equal(GRAY_HISTORY_WIDE_MIN_BITS, 6);
assert.equal(JUNCTION_EDGE_MAX_WIDTH, 4);
assert.equal(LINE_FOLLOW_SPEED_NO_ESC_CM_S, 100);
assert.equal(HOLD_SPEED_NO_ESC_CM_S, 80);
assert.equal(AMBIGUOUS_SPEED_NO_ESC_CM_S, 100);
assert.equal(LINE_FOLLOW_SPEED_ESC_CM_S, 120);
assert.equal(HOLD_SPEED_ESC_CM_S, 100);
assert.equal(AMBIGUOUS_SPEED_ESC_CM_S, 120);
assert.equal(ESC_PWM_HZ, 400);
assert.equal(ESC_NEUTRAL_US, 1500);
assert.equal(ESC_IDLE_US, 1500);
assert.equal(ESC_PRECHARGE_THROTTLE, 0.35);
assert.equal(ESC_CRUISE_THROTTLE, 0.35);
assert.equal(ESC_BRAKE_THROTTLE, 0.65);
assert.equal(ESC_CORNER_THROTTLE, 0.65);
console.log('PASS: 500Hz stm32-car-lite constants match firmware 1:1');

/* ============================================================================
 * Helpers for closed-loop C-parity plant fixtures
 * ========================================================================== */
type Seg = { ax: number; ay: number; bx: number; by: number };
const CM_PER_COUNT =
  ((Math.PI * LEFT_WHEEL_DIAMETER_CM) / LEFT_COUNTS_PER_WHEEL_REV) *
  ODOMETRY_DISTANCE_SCALE;

function distPointToSeg(px: number, py: number, s: Seg): number {
  const dx = s.bx - s.ax;
  const dy = s.by - s.ay;
  const l2 = dx * dx + dy * dy;
  let t = l2 > 1e-6 ? ((px - s.ax) * dx + (py - s.ay) * dy) / l2 : 0;
  t = Math.max(0, Math.min(1, t));
  return Math.hypot(px - (s.ax + t * dx), py - (s.ay + t * dy));
}

function segsMask(
  axleX: number,
  axleY: number,
  worldH: number,
  segs: Seg[]
): number {
  const fx = Math.cos(worldH);
  const fy = Math.sin(worldH);
  const rx = -Math.sin(worldH);
  const ry = Math.cos(worldH);
  const sx = axleX + GRAY_FORWARD_OFFSET_CM * fx;
  const sy = axleY + GRAY_FORWARD_OFFSET_CM * fy;
  let mask = 0;
  const halfIdx = 0.5 * (GRAY_CHANNEL_COUNT - 1);
  for (let i = 0; i < GRAY_CHANNEL_COUNT; i++) {
    const lat = (i - halfIdx) * GRAY_SENSOR_PITCH_CM;
    const cx = sx + lat * rx;
    const cy = sy + lat * ry;
    let md = 1e9;
    for (const seg of segs) {
      const d = distPointToSeg(cx, cy, seg);
      if (d < md) md = d;
    }
    if (md <= 0.95) mask |= 1 << i;
  }
  return mask;
}

function stepPlant2d(
  p: { vl: number; vr: number; al: number; ar: number; x: number; y: number; h: number; c: EncoderCounts },
  lt: number,
  rt: number,
  dt: number
): void {
  const tau = 0.025;
  const alpha = dt / (tau + dt);
  p.vl += alpha * (lt - p.vl);
  p.vr += alpha * (rt - p.vr);
  const dl = p.vl * dt;
  const dr = p.vr * dt;
  p.al += dl;
  p.ar += dr;
  const cl = Math.round(p.al / CM_PER_COUNT);
  const cr = Math.round(p.ar / CM_PER_COUNT);
  p.c.left = (30000 + ENCODER_LEFT_SIGN * cl) & 0xffff;
  p.c.right = (30000 + ENCODER_RIGHT_SIGN * cr) & 0xffff;
  const ds = 0.5 * (dl + dr);
  const dh = ((dl - dr) / WHEEL_TRACK_CM) * ODOMETRY_HEADING_SCALE;
  const mid = p.h + 0.5 * dh;
  p.x += ds * Math.cos(mid);
  p.y += ds * Math.sin(mid);
  p.h += dh;
}

function primeAndStart(
  steps: RouteStep[] = [],
  presetRouteEnabled = steps.length > 0
): { f: LineFollowModel; gs: GraySensorModel } {
  const f = new LineFollowModel(steps, presetRouteEnabled);
  const gs = new GraySensorModel();
  const counts: EncoderCounts = { left: 30000, right: 30000 };
  let now = 0;
  for (let i = 0; i < 4; i++) {
    now += CONTROL_PERIOD_MS;
    const obs = graySensorUpdate(gs, 0x0180, false, 0);
    f.setImuYawRate(true, 0);
    f.updateHeadingSample(
      obs,
      counts,
      now,
      CONTROL_PERIOD_S,
      i === 3,
      HeadingSample.HEADING_SAMPLE_OK,
      0
    );
  }
  assert.equal(f.start_result, LineStartResult.LINE_START_ACCEPTED);
  assert.equal(f.state, LineState.LINE_TRACKING);
  return { f, gs };
}

/* ============================================================================
 * 2) START Pose Realignment
 * ========================================================================== */
{
  const scheme1 = parseRouteTableC(DEFAULT_ROUTE_TABLE_C).schemes.find(
    (s) => s.id === 1
  )!;
  assert.ok(scheme1 && scheme1.steps.length > 0);
  const f = new LineFollowModel(scheme1.steps, true);
  const obs = grayClassify(0x0180, true, 0);
  const counts: EncoderCounts = { left: 30000, right: 30000 };
  const powerOnHeading = Math.PI;
  for (let i = 0; i < LINE_CONFIRM_SAMPLES; i++) {
    f.update(
      obs,
      counts,
      (i + 1) * CONTROL_PERIOD_MS,
      CONTROL_PERIOD_S,
      i === LINE_CONFIRM_SAMPLES - 1,
      true,
      powerOnHeading
    );
  }
  assert.equal(f.state, LineState.LINE_TRACKING);
  assert.equal(f.route.state, RouteState.ROUTE_FOLLOW);
  assert.equal(f.route.index, 0);
  assert.ok(Math.abs(f.imu_heading_offset_rad - powerOnHeading) < 1e-9);
  assert.ok(Math.abs(f.odometry.heading_rad) < 1e-9);
  assert.ok(Math.abs(f.odometry.x_cm) < 1e-9 && Math.abs(f.odometry.y_cm) < 1e-9);
  assert.ok(
    Math.abs(f.odometry.sensor_x_cm - GRAY_FORWARD_OFFSET_CM) < 1e-9 &&
      Math.abs(f.odometry.sensor_y_cm) < 1e-9
  );

  // Advance > 5 cm forward using new signs (left=+1, right=-1)
  let now = LINE_CONFIRM_SAMPLES * CONTROL_PERIOD_MS;
  for (let i = 0; i < 120; i++) {
    now += CONTROL_PERIOD_MS;
    counts.left = (counts.left + 60 * ENCODER_LEFT_SIGN) & 0xffff;
    counts.right = (counts.right + 60 * ENCODER_RIGHT_SIGN) & 0xffff;
    f.update(obs, counts, now, CONTROL_PERIOD_S, false, true, powerOnHeading);
    assert.equal(f.route.index, 0);
    assert.notEqual(f.route.state, RouteState.ROUTE_EXECUTING);
  }
  assert.ok(f.odometry.distance_cm > 5.0);
  console.log('PASS: START realigns IMU/odometry pose and does not fire row 0 at d=0');
}

/* ============================================================================
 * 3) steerOuterPdUpdate: |e|>3 edge boost, C1 continuity, and I=0
 * ========================================================================== */
{
  const pd = new Pid({
    kp: OUTER_KP1_RAD_S,
    ki: 0,
    kd: OUTER_KD_RAD_S,
    integral_limit: 0,
    derivative_tau: OUTER_DERIVATIVE_TAU_S,
  });
  const dt = CONTROL_PERIOD_S;
  const rSmall = steerOuterPdUpdate(
    pd,
    OUTER_KP1_RAD_S,
    OUTER_KP2_RAD_S,
    OUTER_KD_RAD_S,
    OUTER_DERIVATIVE_TAU_S,
    1.0,
    1.0,
    dt,
    OUTER_MAX_YAW_RATE_RAD_S
  );
  pd.reset();
  const rLarge = steerOuterPdUpdate(
    pd,
    OUTER_KP1_RAD_S,
    OUTER_KP2_RAD_S,
    OUTER_KD_RAD_S,
    OUTER_DERIVATIVE_TAU_S,
    5.0,
    1.0,
    dt,
    OUTER_MAX_YAW_RATE_RAD_S
  );
  pd.reset();
  const rFast = steerOuterPdUpdate(
    pd,
    OUTER_KP1_RAD_S,
    OUTER_KP2_RAD_S,
    OUTER_KD_RAD_S,
    OUTER_DERIVATIVE_TAU_S,
    5.0,
    1.8,
    dt,
    OUTER_MAX_YAW_RATE_RAD_S
  );
  assert.ok(rSmall.success && rLarge.success && rFast.success);
  assert.ok(rSmall.output > 0 && rSmall.output < 0.2);
  assert.ok(rLarge.output > 10 * rSmall.output, 'edge boost at |e|=5 must burst >10x e=1');
  assert.ok(rFast.output > 1.5 * rLarge.output);

  // Verify C1 continuity across |e| = 3.0
  pd.reset();
  const rJustBelow = steerOuterPdUpdate(
    pd, OUTER_KP1_RAD_S, OUTER_KP2_RAD_S, 0, OUTER_DERIVATIVE_TAU_S, 2.999, 1.0, dt, 18
  );
  pd.reset();
  const rJustAbove = steerOuterPdUpdate(
    pd, OUTER_KP1_RAD_S, OUTER_KP2_RAD_S, 0, OUTER_DERIVATIVE_TAU_S, 3.001, 1.0, dt, 18
  );
  assert.ok(Math.abs(rJustAbove.output - rJustBelow.output) < 0.001);

  // Custom kp2 !== OUTER_KP2_RAD_S does not apply edge boost
  pd.reset();
  const rCustomKp2 = steerOuterPdUpdate(
    pd, OUTER_KP1_RAD_S, 0.05, 0, OUTER_DERIVATIVE_TAU_S, 5.0, 1.0, dt, 18
  );
  assert.ok(Math.abs(rCustomKp2.output - (OUTER_KP1_RAD_S * 5 + 0.05 * 25)) < 1e-6);

  // Zero integral windup
  pd.reset();
  for (let i = 0; i < 300; i++) {
    const res = steerOuterPdUpdate(
      pd,
      OUTER_KP1_RAD_S,
      OUTER_KP2_RAD_S,
      OUTER_KD_RAD_S,
      OUTER_DERIVATIVE_TAU_S,
      7.0,
      1.5,
      dt,
      OUTER_MAX_YAW_RATE_RAD_S
    );
    assert.ok(res.success);
    assert.equal(pd.integral, 0);
  }
  let exitOut = 0;
  for (let i = 0; i < 60; i++) {
    exitOut = steerOuterPdUpdate(
      pd,
      OUTER_KP1_RAD_S,
      OUTER_KP2_RAD_S,
      OUTER_KD_RAD_S,
      OUTER_DERIVATIVE_TAU_S,
      0.0,
      1.5,
      dt,
      OUTER_MAX_YAW_RATE_RAD_S
    ).output;
  }
  assert.ok(Math.abs(exitOut) < 0.02);

  // Outer PD curvature authority at e=7 (Issue #3)
  pd.reset();
  const w60 = steerOuterPdUpdate(
    pd, OUTER_KP1_RAD_S, OUTER_KP2_RAD_S, OUTER_KD_RAD_S, OUTER_DERIVATIVE_TAU_S,
    7.0, 1.0, dt, OUTER_MAX_YAW_RATE_RAD_S
  ).output;
  pd.reset();
  const w120 = steerOuterPdUpdate(
    pd, OUTER_KP1_RAD_S, OUTER_KP2_RAD_S, OUTER_KD_RAD_S, OUTER_DERIVATIVE_TAU_S,
    7.0, 2.0, dt, OUTER_MAX_YAW_RATE_RAD_S
  ).output;
  assert.ok(w60 >= 6.0 && w120 >= 11.5);
  console.log('PASS: steerOuterPdUpdate |e|>3 C1 edge boost, I=0, and tight-arc authority');
}

/* ============================================================================
 * 4) 500 Hz LADRC vs PID Bump & Slip Rejection + IMU-off fallback
 * ========================================================================== */
{
  function simBump500Hz(mode: SteerInnerMode) {
    const inner = new SteerInnerLoopModel();
    const dt = CONTROL_PERIOD_S; // 0.002s = 500 Hz
    let omega = 0;
    let heading = 0;
    let maxHeading = 0;
    let firstStepU = 0;
    let sixMsU = 0;
    for (let k = 0; k < 150; k++) {
      const res = steerInnerUpdate(inner, 0, omega, 120, true, dt, 60, mode);
      assert.ok(res.success);
      if (k === 11) firstStepU = res.output;
      if (k === 13) sixMsU = res.output;
      let dist = 0;
      if (k >= 10 && k < 13) dist += 120; // 6 ms bump impulse
      if (k >= 10) dist += 25;             // sustained slip
      const omegaCmd = res.output * ((2 * ODOMETRY_HEADING_SCALE) / WHEEL_TRACK_CM);
      omega += ((omegaCmd - omega) / 0.025 + dist) * dt;
      heading += omega * dt;
      maxHeading = Math.max(maxHeading, Math.abs(heading));
    }
    assert.ok(firstStepU < -0.1, `mode ${mode}: immediate counter-torque expected`);
    assert.ok(sixMsU < -2.0, `mode ${mode}: rapid ramp expected`);
    return { maxHeading, omega, z2: inner.z2 };
  }

  const ladrc = simBump500Hz(SteerInnerMode.STEER_INNER_LADRC);
  const pidMode = simBump500Hz(SteerInnerMode.STEER_INNER_PID);
  assert.ok(ladrc.z2 > 5.0, `LADRC ESO must estimate positive disturbance, got ${ladrc.z2}`);
  assert.ok(Math.abs(ladrc.omega) < 0.25, `LADRC must cancel sustained slip, got ${ladrc.omega}`);
  assert.ok(ladrc.maxHeading < 0.08, `LADRC maxHeading expected < 0.08, got ${ladrc.maxHeading}`);
  assert.ok(Math.abs(pidMode.omega) < 0.85);
  assert.ok(pidMode.maxHeading < 0.12);
  assert.ok(ladrc.maxHeading < 0.7 * pidMode.maxHeading);

  // IMU-off fallback check
  const fbLoop = new SteerInnerLoopModel();
  const fb = steerInnerUpdate(fbLoop, 2.0, 0.5, 60, false, CONTROL_PERIOD_S, 40);
  assert.ok(fb.success);
  const expectedFb = (WHEEL_TRACK_CM / (2 * ODOMETRY_HEADING_SCALE)) * 2.0 - 4.0 * 0.5;
  assert.ok(Math.abs(fb.output - expectedFb) < 1e-6);
  console.log(
    `PASS: 500Hz LADRC (maxH=${ladrc.maxHeading.toFixed(4)}, z2=${ladrc.z2.toFixed(1)}) vs PID (maxH=${pidMode.maxHeading.toFixed(4)})`
  );
}

/* ============================================================================
 * 5) 20 ms Heading Hold Across Interference (0x0000, 0xFFFF, 0x6666, 0x5555)
 * ========================================================================== */
{
  for (const pat of [0x0000, 0xffff, 0x6666, 0x5555]) {
    const f = new LineFollowModel([], false);
    const gs = new GraySensorModel();
    const plant = { vl: 0, vr: 0, al: 0, ar: 0, x: 0, y: 0, h: 0, c: { left: 30000, right: 30000 } };
    let now = 0;
    for (let k = 0; k < 60; k++) {
      now += CONTROL_PERIOD_MS;
      const prevH = plant.h;
      const lt = f.left_target_cm_s;
      const rt = f.right_target_cm_s;
      stepPlant2d(plant, lt, rt, CONTROL_PERIOD_S);
      if (k >= 57) plant.h += 0.012; // late glitch 6 ms before interference
      const obs = graySensorUpdate(gs, 0x0180, f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (plant.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, plant.c, now, CONTROL_PERIOD_S, k === 4, HeadingSample.HEADING_SAMPLE_OK, plant.h);
    }
    assert.equal(f.state, LineState.LINE_TRACKING);

    let savedHold = 0;
    for (let k = 0; k < 40; k++) {
      now += CONTROL_PERIOD_MS;
      const prevH = plant.h;
      stepPlant2d(plant, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
      const obs = graySensorUpdate(gs, pat, f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (plant.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, plant.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, plant.h);
      if (k >= 2) {
        assert.equal(f.state, LineState.LINE_GAP_HOLD);
        if (k === 2) savedHold = f.hold_heading_rad;
      }
    }
    assert.ok(Math.abs(savedHold) < 0.025, `pat 0x${pat.toString(16)} must lock clean 20ms-ago heading, got ${savedHold}`);
    for (let k = 0; k < 15; k++) {
      now += CONTROL_PERIOD_MS;
      const prevH = plant.h;
      stepPlant2d(plant, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
      const obs = graySensorUpdate(gs, 0x0180, f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (plant.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, plant.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, plant.h);
    }
    assert.equal(f.state, LineState.LINE_TRACKING);
    assert.equal(f.abnormal, false);
  }
  console.log('PASS: 20 ms historical gyro heading hold across 0x0000/0xFFFF/0x6666/0x5555');
}

/* ============================================================================
 * 6) DeepSeek Issues #1 - #14 Invariants
 * ========================================================================== */

// Issue #1: bend_gate 45 deg turn confirms and unlocks cruise
{
  for (const angle of [-45, 45]) {
    const rad = (angle * Math.PI) / 180;
    const steps: RouteStep[] = [
      { segment_length_cm: 80, junction_count: 0, action: Action.CUSTOM_TURN, cruise_speed: 160, turn_speed: 60, angle_deg: angle, corner_arc_enabled: true, turn_approach_cm: 0 },
      { segment_length_cm: 100, junction_count: 0, action: Action.STOP, cruise_speed: 160, turn_speed: 60, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
    ];
    const segs: Seg[] = [
      { ax: 0, ay: 0, bx: 80, by: 0 },
      { ax: 80, ay: 0, bx: 80 + 120 * Math.cos(rad), by: 120 * Math.sin(rad) },
    ];
    const { f, gs } = primeAndStart(steps, true);
    f.route.repeat_count = 1;
    const p = { vl: 0, vr: 0, al: 0, ar: 0, x: 0, y: 0, h: 0, c: { left: 30000, right: 30000 } };
    let now = 8;
    let advanced = false;
    let postBendPeak = 0;
    for (let step = 0; step < 3000; step++) {
      const prevH = p.h;
      stepPlant2d(p, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
      now += CONTROL_PERIOD_MS;
      const m = segsMask(p.x, p.y, p.h, segs);
      const obs = graySensorUpdate(gs, m, f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (p.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, p.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, p.h);
      if (f.state === LineState.LINE_STOPPED) {
        assert.equal(f.stop_reason, LineStopReason.LINE_STOP_ROUTE_COMPLETE);
        break;
      }
      if (f.route.index >= 1) {
        advanced = true;
        postBendPeak = Math.max(postBendPeak, f.left_target_cm_s, f.right_target_cm_s);
        if (postBendPeak >= 120) break;
      }
    }
    assert.ok(advanced && !f.route.search_pending && postBendPeak > 100);
  }
  console.log('PASS: Issue #1 45 deg bend_gate confirms and unlocks cruise');
}

// Issue #2 & #3: Pure corner search (90R, 90L, 45), dashed gap hold, dead-end stop, tight arc tracking
{
  const runPureCorner = (segs: Seg[], expMaxX: number) => {
    const { f, gs } = primeAndStart([], false);
    const p = { vl: 0, vr: 0, al: 0, ar: 0, x: 0, y: 0, h: 0, c: { left: 30000, right: 30000 } };
    let now = 8;
    let maxX = 0;
    let reacquired = false;
    for (let step = 0; step < 3000; step++) {
      const prevH = p.h;
      stepPlant2d(p, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
      now += CONTROL_PERIOD_MS;
      const m = segsMask(p.x, p.y, p.h, segs);
      const obs = graySensorUpdate(gs, m, f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (p.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, p.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, p.h);
      assert.notEqual(f.state, LineState.LINE_STOPPED);
      maxX = Math.max(maxX, p.x);
      if (
        Math.abs(p.h) > 0.55 &&
        f.state === LineState.LINE_TRACKING &&
        distPointToSeg(p.x, p.y, segs[1]) < 2.0 &&
        Math.hypot(p.x - segs[1].ax, p.y - segs[1].ay) > 25.0
      ) {
        reacquired = true;
        break;
      }
    }
    assert.ok(reacquired && maxX < expMaxX, `reacquired=${reacquired}, maxX=${maxX}`);
  };

  runPureCorner([{ ax: 0, ay: 0, bx: 80, by: 0 }, { ax: 80, ay: 0, bx: 80, by: 90 }], 83.0);
  runPureCorner([{ ax: 0, ay: 0, bx: 80, by: 0 }, { ax: 80, ay: 0, bx: 80, by: -90 }], 83.0);
  runPureCorner([{ ax: 0, ay: 0, bx: 80, by: 0 }, { ax: 80, ay: 0, bx: 150, by: 70 }], 102.0);

  // Dashed 10 cm gap stays LINE_GAP_HOLD without pure_corner_searching
  {
    const dashed: Seg[] = [{ ax: 0, ay: 0, bx: 60, by: 0 }, { ax: 70, ay: 0, bx: 160, by: 0 }];
    const { f, gs } = primeAndStart([], false);
    const p = { vl: 0, vr: 0, al: 0, ar: 0, x: 0, y: 0, h: 0, c: { left: 30000, right: 30000 } };
    let now = 8;
    let sawGapHold = false;
    let passedGap = false;
    for (let step = 0; step < 2000; step++) {
      const prevH = p.h;
      stepPlant2d(p, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
      now += CONTROL_PERIOD_MS;
      const obs = graySensorUpdate(gs, segsMask(p.x, p.y, p.h, dashed), f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (p.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, p.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, p.h);
      assert.notEqual(f.state, LineState.LINE_STOPPED);
      if (f.state === LineState.LINE_GAP_HOLD) {
        sawGapHold = true;
        assert.equal(f.pure_corner_searching, false);
      }
      if (p.x > 90 && f.state === LineState.LINE_TRACKING) {
        passedGap = true;
        break;
      }
    }
    assert.ok(sawGapHold && passedGap && Math.abs(p.y) < 1.5);
  }

  // Dead-end stops with LINE_STOP_LOST
  {
    const deadEnd: Seg[] = [{ ax: 0, ay: 0, bx: 60, by: 0 }];
    const { f, gs } = primeAndStart([], false);
    const p = { vl: 0, vr: 0, al: 0, ar: 0, x: 0, y: 0, h: 0, c: { left: 30000, right: 30000 } };
    let now = 8;
    for (let step = 0; step < 2000 && f.state !== LineState.LINE_STOPPED; step++) {
      const prevH = p.h;
      stepPlant2d(p, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
      now += CONTROL_PERIOD_MS;
      const obs = graySensorUpdate(gs, segsMask(p.x, p.y, p.h, deadEnd), f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (p.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, p.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, p.h);
    }
    assert.equal(f.state, LineState.LINE_STOPPED);
    assert.equal(f.stop_reason, LineStopReason.LINE_STOP_LOST);
  }

  // Issue #3: Closed-loop R=20cm 120 deg tight arc
  {
    const R = 20.0;
    const sweep = (2 * Math.PI) / 3;
    const arcSegs: Seg[] = [{ ax: 0, ay: 0, bx: 50, by: 0 }];
    for (let i = 0; i < 24; i++) {
      const a0 = (sweep * i) / 24;
      const a1 = (sweep * (i + 1)) / 24;
      arcSegs.push({
        ax: 50 + R * Math.sin(a0), ay: R * (1 - Math.cos(a0)),
        bx: 50 + R * Math.sin(a1), by: R * (1 - Math.cos(a1)),
      });
    }
    arcSegs.push({
      ax: 50 + R * Math.sin(sweep), ay: R * (1 - Math.cos(sweep)),
      bx: 50 + R * Math.sin(sweep) + 40 * Math.cos(sweep), by: R * (1 - Math.cos(sweep)) + 40 * Math.sin(sweep),
    });
    const { f, gs } = primeAndStart([], false);
    const p = { vl: 0, vr: 0, al: 0, ar: 0, x: 0, y: 0, h: 0, c: { left: 30000, right: 30000 } };
    let now = 8;
    let completed = false;
    for (let step = 0; step < 4000; step++) {
      const prevH = p.h;
      stepPlant2d(p, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
      now += CONTROL_PERIOD_MS;
      const obs = graySensorUpdate(gs, segsMask(p.x, p.y, p.h, arcSegs), f.haveRecentPosition(now), f.reliable_position);
      f.setImuYawRate(true, (p.h - prevH) / CONTROL_PERIOD_S);
      f.updateHeadingSample(obs, p.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, p.h);
      assert.notEqual(f.state, LineState.LINE_STOPPED);
      if (p.h >= sweep - 0.1 && f.state === LineState.LINE_TRACKING && f.odometry.distance_cm > 50 + R * sweep + 15) {
        completed = true;
        break;
      }
    }
    assert.ok(completed);
  }
  console.log('PASS: Issue #2/#3 pure corner search, dashed gap hold, dead-end stop, tight arc tracking');
}

// Issue #4 & #6: Short segment <=70cm respects cruise_speed=200; >240 rejected
{
  const steps: RouteStep[] = [
    { segment_length_cm: 60, junction_count: 0, action: Action.RIGHT, cruise_speed: 200, turn_speed: 120, angle_deg: 0, corner_arc_enabled: true, turn_approach_cm: 0 },
    { segment_length_cm: 60, junction_count: 0, action: Action.STOP, cruise_speed: 120, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
  ];
  const { f, gs } = primeAndStart(steps, true);
  assert.equal(f.route.cruiseSpeed(), 200);
  const p = { vl: 0, vr: 0, al: 0, ar: 0, x: 0, y: 0, h: 0, c: { left: 30000, right: 30000 } };
  let now = 8;
  let peakTarget = 0;
  for (let i = 0; i < 150; i++) {
    stepPlant2d(p, f.left_target_cm_s, f.right_target_cm_s, CONTROL_PERIOD_S);
    now += CONTROL_PERIOD_MS;
    const obs = graySensorUpdate(gs, 0x0180, true, 0);
    f.setImuYawRate(true, 0);
    f.updateHeadingSample(obs, p.c, now, CONTROL_PERIOD_S, false, HeadingSample.HEADING_SAMPLE_OK, p.h);
    peakTarget = Math.max(peakTarget, f.left_target_cm_s, f.right_target_cm_s);
  }
  assert.ok(peakTarget > 110);

  const pBad = new RoutePlannerModel();
  pBad.init([{ segment_length_cm: 80, junction_count: 1, action: Action.STOP, cruise_speed: VEHICLE_MAX_SPEED_CM_S + 1, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 }]);
  assert.equal(pBad.valid, false);
  assert.equal(pBad.failure, RouteFailure.ROUTE_FAILURE_INVALID);

  const pOk = new RoutePlannerModel();
  pOk.init([{ segment_length_cm: 80, junction_count: 1, action: Action.STOP, cruise_speed: VEHICLE_MAX_SPEED_CM_S, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 }]);
  assert.equal(pOk.valid, true);
  console.log('PASS: Issue #4/#6 no 70cm/60cm/s clamp and >240 cruise_speed rejection');
}

// Issue #5: Angle-dependent cornerArcCheck + CornerArcDisabledReason
{
  const s45ok: RouteStep[] = [
    { segment_length_cm: 80, junction_count: 1, action: Action.CUSTOM_TURN, cruise_speed: 120, turn_speed: 60, angle_deg: 45, corner_arc_enabled: true, turn_approach_cm: 0 },
    { segment_length_cm: 18, junction_count: 1, action: Action.STOP, cruise_speed: 120, turn_speed: 60, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
  ];
  const r = new RoutePlannerModel();
  r.init(s45ok);
  assert.ok(r.valid && r.usesCornerArc());
  assert.equal(r.arc_disabled_reason, CornerArcDisabledReason.CORNER_ARC_ENABLED_OK);

  const s45short: RouteStep[] = [
    { ...s45ok[0] },
    { ...s45ok[1], segment_length_cm: 6 },
  ];
  r.init(s45short);
  assert.ok(r.valid && !r.usesCornerArc());
  assert.equal(r.arc_disabled_reason, CornerArcDisabledReason.CORNER_ARC_DISABLED_NEXT_LEG);

  const s90short: RouteStep[] = [
    { segment_length_cm: 80, junction_count: 1, action: Action.RIGHT, cruise_speed: 120, turn_speed: 60, angle_deg: 0, corner_arc_enabled: true, turn_approach_cm: 0 },
    { segment_length_cm: 18, junction_count: 1, action: Action.STOP, cruise_speed: 120, turn_speed: 60, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
  ];
  r.init(s90short);
  assert.ok(r.valid && !r.usesCornerArc());
  assert.equal(r.arc_disabled_reason, CornerArcDisabledReason.CORNER_ARC_DISABLED_NEXT_LEG);

  assert.equal(cornerArcCheck({ ...s45ok[0], corner_arc_enabled: false }).reason, CornerArcDisabledReason.CORNER_ARC_DISABLED_CONFIG);
  assert.equal(cornerArcCheck({ ...s45ok[0], action: Action.STRAIGHT }).reason, CornerArcDisabledReason.CORNER_ARC_DISABLED_ACTION);
  console.log('PASS: Issue #5 angle-dependent cornerArcCheck & CornerArcDisabledReason');
}

// Issue #7: Braking overrun re-anchor / pivot fallback / ROUTE_FAILURE_ENTRY_SPEED
{
  const steps: RouteStep[] = [
    { segment_length_cm: 100, junction_count: 1, action: Action.RIGHT, cruise_speed: 120, turn_speed: 50, angle_deg: 0, corner_arc_enabled: true, turn_approach_cm: 5.5 },
    { segment_length_cm: 80, junction_count: 1, action: Action.STOP, cruise_speed: 120, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
  ];
  const kDist = GRAY_FORWARD_OFFSET_CM - CORNER_ARC_CONFIRM_LAG_CM;
  const eDist = Math.max(0.0, kDist - CORNER_ARC_RADIUS_CM);
  const triggerBraking = (p: RoutePlannerModel) => {
    p.init(steps);
    p.start_heading_rad = 0;
    p.start(0, 0);
    p.setSpeed(80, 80);
    let d = 85;
    let now = 100;
    for (let i = 0; i < 4; i++) {
      d += 0.2; now += 2;
      p.updatePose(grayClassify(0x0180, true, 0), d, 0, now, d, 0);
    }
    for (let i = 0; i < 6 && p.state !== RouteState.ROUTE_BRAKING; i++) {
      d += 0.2; now += 2;
      p.updatePose(grayClassify(0xff80, true, 0), d, 0, now, d, 0);
    }
    assert.equal(p.state, RouteState.ROUTE_BRAKING);
    return { dConfirm: p.arc_confirm_cm, now };
  };

  // Case A: 1.5 cm past E -> stays arc, zero jump
  {
    const p = new RoutePlannerModel();
    const { dConfirm, now } = triggerBraking(p);
    const d = dConfirm + eDist + 1.5;
    p.setSpeed(48, 48);
    p.updatePose(grayClassify(0x0180, true, 0), d, 0, now + 20, d, 0);
    assert.equal(p.state, RouteState.ROUTE_EXECUTING);
    assert.ok(p.usesCornerArc() && p.arc_entry_override);
    p.updatePose(grayClassify(0x0180, true, 0), d + 0.1, 0, now + 22, d + 0.1, 0);
    assert.ok(p.arc_active && p.arc_progress_rad < 0.05);
  }
  // Case B: 8.0 cm past E -> pivot fallback
  {
    const p = new RoutePlannerModel();
    const { dConfirm, now } = triggerBraking(p);
    const d = dConfirm + eDist + 8.0;
    p.setSpeed(48, 48);
    p.updatePose(grayClassify(0x0180, true, 0), d, 0, now + 100, d, 0);
    assert.equal(p.state, RouteState.ROUTE_EXECUTING);
    assert.ok(!p.usesCornerArc());
    assert.equal(p.arc_disabled_reason, CornerArcDisabledReason.CORNER_ARC_DISABLED_BRAKE_OVERRUN);
  }
  // Case C: past K + enter_tol -> ROUTE_FAILURE_ENTRY_SPEED + recoverNavigation
  {
    const p = new RoutePlannerModel();
    const { dConfirm, now } = triggerBraking(p);
    const d = dConfirm + kDist + CORNER_ARC_ENTER_TOL_CM + 2.5;
    p.setSpeed(48, 48);
    p.updatePose(grayClassify(0x0180, true, 0), d, 0, now + 200, d, 0);
    assert.equal(p.state, RouteState.ROUTE_FAILED);
    assert.equal(p.failure, RouteFailure.ROUTE_FAILURE_ENTRY_SPEED);
    assert.ok(p.recoverNavigation(d, 0, now + 200));
    assert.equal(p.state, RouteState.ROUTE_RECOVERING);
  }
  console.log('PASS: Issue #7 braking coast overrun re-anchor, pivot fallback & entry speed recovery');
}

// Issue #8 & #10: Monotonic arc_progress_rad across E & unified routeCornerArcSettleRad
{
  for (const angle of [30, 45, 60]) {
    for (const spd of [50, 120]) {
      const targetRad = (angle * Math.PI) / 180;
      const expectedSettle = routeCornerArcSettleRad(targetRad, spd);
      const steps: RouteStep[] = [
        { segment_length_cm: 80, junction_count: 1, action: Action.CUSTOM_TURN, cruise_speed: 140, turn_speed: spd, angle_deg: angle, corner_arc_enabled: true, turn_approach_cm: 0 },
        { segment_length_cm: 80, junction_count: 1, action: Action.STOP, cruise_speed: 140, turn_speed: spd, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
      ];
      const p = new RoutePlannerModel();
      p.init(steps);
      p.start(0, 0);
      p.setSpeed(spd - 2, spd - 2);
      let d = 70;
      let now = 100;
      for (let i = 0; i < 4; i++) {
        d += 0.2; now += 2;
        p.updatePose(grayClassify(0x0180, true, 0), d, 0, now, d, 0);
      }
      for (let i = 0; i < 6 && p.state !== RouteState.ROUTE_EXECUTING; i++) {
        d += 0.2; now += 2;
        p.updatePose(grayClassify(0xff80, true, 0), d, 0, now, d, 0);
      }
      assert.equal(p.state, RouteState.ROUTE_EXECUTING);
      let prevProg = 0;
      let prevDes = p.arc_desired_heading_rad;
      let sawBeforeE = false;
      let sawAfterE = false;
      for (let i = 0; i < 120 && p.state === RouteState.ROUTE_EXECUTING; i++) {
        d += spd * 0.002;
        now += 2;
        if (p.arc_roll_cm > 0) sawBeforeE = true;
        else sawAfterE = true;
        const h = p.arc_active ? Math.min(targetRad, p.arc_progress_rad) : 0;
        p.updatePose(grayClassify(0x00, false, 0), d, h, now, d, 0);
        assert.ok(p.arc_progress_rad >= prevProg - 1e-5);
        assert.ok(p.arc_desired_heading_rad >= prevDes - 0.05);
        if (p.arc_active) {
          assert.ok(Math.abs(p.arc_settle_rad - expectedSettle) < 1e-4);
        }
        prevProg = p.arc_progress_rad;
        prevDes = p.arc_desired_heading_rad;
      }
      assert.ok(sawBeforeE && sawAfterE);
    }
  }
  console.log('PASS: Issue #8/#10 monotonic arc_progress_rad across E & unified routeCornerArcSettleRad');
}

// Issue #9: Smooth sqrt pivot settle (no step >= 2.5 cm/s around 3.4 deg)
{
  for (const angle of [90, 45]) {
    const steps: RouteStep[] = [
      { segment_length_cm: 60, junction_count: 1, action: Action.CUSTOM_TURN, cruise_speed: 100, turn_speed: 50, angle_deg: angle, corner_arc_enabled: false, turn_approach_cm: 0 },
      { segment_length_cm: 60, junction_count: 1, action: Action.STOP, cruise_speed: 100, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
    ];
    const { f } = primeAndStart(steps, true);
    f.route.state = RouteState.ROUTE_EXECUTING;
    f.route.turn_approaching = false;
    f.route.entry_heading = 0;
    f.route.phase_ms = 1000;
    f.odometry.left_speed_cm_s = 48;
    f.odometry.right_speed_cm_s = 2;

    const targetRad = (angle * Math.PI) / 180;
    let prevCorr = 0;
    let havePrev = false;
    let maxStep = 0;
    let now = 1000;
    for (let k = 0; k < 200 && f.route.state === RouteState.ROUTE_EXECUTING; k++) {
      const err = targetRad * (1 - k / 200);
      if (err < 0.015) break;
      const h = targetRad - err;
      now += 2;
      f.setImuYawRate(true, 2.5 * Math.min(1, err / 0.25));
      f.updateHeadingSample(grayClassify(0x00, false, 0), { left: 30000, right: 30000 }, now, 0.002, false, HeadingSample.HEADING_SAMPLE_OK, h);
      if (f.route.state !== RouteState.ROUTE_EXECUTING) break;
      if (havePrev && err < 0.12 && err > 0.02) {
        maxStep = Math.max(maxStep, Math.abs(f.correction - prevCorr));
      }
      prevCorr = f.correction;
      havePrev = true;
    }
    assert.ok(maxStep < 2.5, `pivot settle step too large: ${maxStep}`);
  }
  console.log('PASS: Issue #9 smooth sqrt pivot settle');
}

// Issue #11 & #12: HEXAGON ODOMETRY_HEADING_SCALE & zero-lag gyro damping
{
  const hexSteps: RouteStep[] = [
    { segment_length_cm: 50, junction_count: 1, action: Action.HEXAGON, cruise_speed: 100, turn_speed: 50, angle_deg: 360, corner_arc_enabled: false, turn_approach_cm: HEXAGON_ARC_APPROACH_CM },
    { segment_length_cm: 50, junction_count: 1, action: Action.STOP, cruise_speed: 100, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
  ];
  const corrs = [0, 0];
  for (const imu of [0, 1]) {
    const { f } = primeAndStart(hexSteps, true);
    f.heading_source = imu ? HeadingSource.HEADING_IMU : HeadingSource.HEADING_ENCODER;
    f.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    f.base = f.left_target_cm_s = f.right_target_cm_s = 50;
    f.route.start_x_cm = 0;
    f.route.start_y_cm = 0;
    f.route.start_heading_rad = 0;
    f.route.state = RouteState.ROUTE_EXECUTING;
    f.route.hexagon.state = 2; // HEXAGON_FOLLOWING
    f.route.hexagon.turning = true;
    f.route.hexagon.speed_cm_s = 50;
    f.route.hexagon.target_heading = 0;
    f.route.hexagon.phase_cm = f.odometry.distance_cm;
    f.route.hexagon.action_ms = 100;
    f.route.hexagon.center_x_cm = 0;
    f.route.hexagon.center_y_cm = HEXAGON_ARC_RADIUS_CM;
    f.route.hexagon.last_alpha_rad = -Math.PI / 2;
    f.odometry.heading_rad = 0;
    f.yaw_rate_rad_s = 0;
    f.setImuYawRate(imu !== 0, 0);
    f.updateHeadingSample(
      grayClassify(0x00, false, 0),
      { left: 30000, right: 30000 },
      102,
      0.002,
      false,
      imu ? HeadingSample.HEADING_SAMPLE_OK : HeadingSample.HEADING_SAMPLE_FAULT_DATA,
      0
    );
    corrs[imu] = f.correction;
  }
  assert.ok(Math.abs(corrs[0] - corrs[1]) < 1e-4);
  const expectedFf = (50 * WHEEL_TRACK_CM) / (2 * HEXAGON_ARC_RADIUS_CM) / ODOMETRY_HEADING_SCALE;
  assert.ok(corrs[1] > expectedFf);

  // Issue #12: Zero-lag gyro damping during corner arc even while turn_yaw_rate_rad_s == 0
  const arcSteps: RouteStep[] = [
    { segment_length_cm: 80, junction_count: 1, action: Action.RIGHT, cruise_speed: 120, turn_speed: 50, angle_deg: 0, corner_arc_enabled: true, turn_approach_cm: 5.5 },
    { segment_length_cm: 80, junction_count: 1, action: Action.STOP, cruise_speed: 120, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
  ];
  const models = [0, 1].map((k) => {
    const { f } = primeAndStart(arcSteps, true);
    f.route.state = RouteState.ROUTE_EXECUTING;
    f.route.arc_active = true;
    f.route.arc_base_heading_rad = 0;
    f.route.arc_desired_heading_rad = 0;
    f.route.arc_diff_cm_s = 15;
    f.route.phase_ms = 100;
    f.turn_yaw_rate_rad_s = 0;
    f.setImuYawRate(true, k ? 8.0 : 0.0);
    f.updateHeadingSample(
      grayClassify(0x00, false, 0),
      { left: 30000, right: 30000 },
      102,
      0.002,
      false,
      HeadingSample.HEADING_SAMPLE_OK,
      0
    );
    return f;
  });
  assert.ok(models[0].correction - models[1].correction > 10.0);
  console.log('PASS: Issue #11/#12 HEXAGON ODOMETRY_HEADING_SCALE & zero-lag gyro damping');
}

// Issue #13 & #14: Gray bus fault protection & 1-row STOP repeat_count=0 rejection
{
  const fReject = new LineFollowModel([], false);
  const gs = new GraySensorModel();
  fReject.setGrayHealth(false);
  for (let i = 0; i < 4; i++) {
    fReject.updateHeadingSample(
      graySensorUpdate(gs, 0x0180, false, 0),
      { left: 30000, right: 30000 },
      (i + 1) * 2,
      0.002,
      i === 3,
      HeadingSample.HEADING_SAMPLE_OK,
      0
    );
  }
  assert.equal(fReject.state, LineState.LINE_IDLE);
  assert.equal(fReject.start_result, LineStartResult.LINE_START_REJECTED_LINE);

  const { f, gs: gs2 } = primeAndStart([], false);
  let accum = 0;
  let now = 8;
  const c: EncoderCounts = { left: 30000, right: 30000 };
  for (let i = 0; i < 40; i++) {
    accum += 60 * 0.002;
    c.left = (30000 + ENCODER_LEFT_SIGN * Math.round(accum / CM_PER_COUNT)) & 0xffff;
    c.right = (30000 + ENCODER_RIGHT_SIGN * Math.round(accum / CM_PER_COUNT)) & 0xffff;
    now += 2;
    f.updateHeadingSample(graySensorUpdate(gs2, 0x0180, true, 0), c, now, 0.002, false, HeadingSample.HEADING_SAMPLE_OK, 0);
  }
  f.setGrayHealth(false);
  let sawHold = false;
  let sawFault = false;
  for (let i = 0; i < 200; i++) {
    accum += 40 * 0.002;
    c.left = (30000 + ENCODER_LEFT_SIGN * Math.round(accum / CM_PER_COUNT)) & 0xffff;
    c.right = (30000 + ENCODER_RIGHT_SIGN * Math.round(accum / CM_PER_COUNT)) & 0xffff;
    now += 2;
    f.updateHeadingSample(graySensorUpdate(gs2, 0x0180, true, 0), c, now, 0.002, false, HeadingSample.HEADING_SAMPLE_OK, 0);
    if (f.state === LineState.LINE_GAP_HOLD) {
      sawHold = true;
      assert.equal(f.observation.kind, GrayKind.GRAY_NONE);
      assert.ok(f.base <= HOLD_SPEED_NO_ESC_CM_S + 0.05);
    }
    if (f.state === LineState.LINE_STOPPED) {
      assert.equal(f.stop_reason, LineStopReason.LINE_STOP_FAULT);
      sawFault = true;
      break;
    }
  }
  assert.ok(sawHold && sawFault);
  assert.ok(f.gray_fault_count >= GRAY_BUS_FAULT_CONFIRM_FRAMES);
  assert.ok(GRAY_BUS_FAULT_TIMEOUT_MS === 200);

  // Issue #14: 1-row STOP with repeat_count=1 finishes; repeat_count=0 rejected
  const oneStop: RouteStep[] = [
    { segment_length_cm: 40, junction_count: 0, action: Action.STOP, cruise_speed: 80, turn_speed: 50, angle_deg: 0, corner_arc_enabled: false, turn_approach_cm: 0 },
  ];
  const r14 = new RoutePlannerModel();
  r14.init(oneStop);
  assert.equal(r14.valid, true);
  assert.equal(r14.repeat_count, 1);
  r14.start(0, 0);
  r14.setSpeed(40, 40);
  let d = 30;
  let t = 100;
  for (let i = 0; i < 6; i++) {
    d += 0.2; t += 2;
    r14.updatePose(grayClassify(0x0180, true, 0), d, 0, t, d, 0);
  }
  for (let i = 0; i < 6 && r14.state !== RouteState.ROUTE_FINISHED; i++) {
    d += 0.2; t += 2;
    r14.updatePose(grayClassify(0xffff, true, 0), d, 0, t, d, 0);
  }
  assert.equal(r14.state, RouteState.ROUTE_FINISHED);
  assert.equal(r14.stop_pending, true);

  r14.repeat_count = 0;
  r14.start(0, 0);
  assert.equal(r14.state, RouteState.ROUTE_FAILED);
  assert.equal(r14.failure, RouteFailure.ROUTE_FAILURE_INVALID);
  console.log('PASS: Issue #13/#14 gray bus fault guard & 1-row STOP repeat_count=0 rejection');
}

/* ============================================================================
 * 7) ESC, Fork Selection, Runtime Rule Switches & Route Parser
 * ========================================================================== */
{
  const esc = new EscModel();
  assert.equal(esc.pulse_us, ESC_IDLE_US);
  assert.equal(escThrottleToUs(0), 1500);
  assert.equal(escThrottleToUs(1), 2000);
  assert.equal(escThrottleToUs(0, ESC_MIN_US, 2000), 1000);
  let t = 0;
  for (let i = 0; i < Math.round(ESC_PRECHARGE_TIME_S / CONTROL_PERIOD_S); i++) {
    t = esc.update(true, ESC_CRUISE_THROTTLE);
  }
  assert.ok(Math.abs(t - ESC_PRECHARGE_THROTTLE) < 0.02);
  assert.equal(esc.precharge_done, true);
  for (let i = 0; i < 150; i++) t = esc.update(true, ESC_CORNER_THROTTLE);
  assert.ok(Math.abs(t - ESC_CORNER_THROTTLE) < 0.01);
  assert.equal(esc.update(false, ESC_BRAKE_THROTTLE), 0);
  assert.equal(esc.pulse_us, ESC_IDLE_US);

  // Fork selection
  const leftPos = graySelectForkPosition(0xc003, -1);
  const rightPos = graySelectForkPosition(0xc003, 1);
  assert.ok(leftPos.valid && rightPos.valid);
  assert.ok(leftPos.position < -4 && rightPos.position > 4);

  // Runtime switches on LineFollowModel
  const parsed = parseRouteTableC(DEFAULT_ROUTE_TABLE_C);
  const s1 = parsed.schemes.find((s) => s.id === 1)!;
  const lf = new LineFollowModel(s1.steps, false);
  assert.equal(lf.preset_route_enabled, false);
  assert.equal(lf.route.state, RouteState.ROUTE_DISABLED);
  lf.setPresetRouteEnabled(true);
  assert.equal(lf.preset_route_enabled, true);
  assert.equal(lf.route.state, RouteState.ROUTE_FOLLOW);
  lf.setRepeatCount(2);
  assert.equal(lf.route.repeat_count, 2);
  lf.setEscEnabled(true);
  assert.equal(lf.esc_enabled, true);
  lf.setEscEnabled(false);
  assert.equal(lf.esc_enabled, false);
  lf.setInnerMode(SteerInnerMode.STEER_INNER_PID);
  assert.equal(lf.inner_mode, SteerInnerMode.STEER_INNER_PID);
  lf.setInnerMode(SteerInnerMode.STEER_INNER_LADRC);
  assert.equal(lf.inner_mode, SteerInnerMode.STEER_INNER_LADRC);

  // Parser checks: macros & comments
  assert.equal(parsed.activeSchemeId, 0);
  assert.equal(routeGrayShowsBranch(grayClassify(0x3f80, true, 3)), true);
  assert.equal(routeGrayShowsBranch(grayClassify(0x0180, true, 0)), false);

  // Per-step arc_radius_cm validation, settle helper, parser macros & 6-scheme 9-grid check
  assert.equal(routeStepArcRadiusCm(undefined), CORNER_ARC_RADIUS_CM);
  assert.equal(
    routeStepArcRadiusCm({
      segment_length_cm: 28,
      junction_count: 0,
      action: Action.RIGHT,
      cruise_speed: 55,
      turn_speed: 55,
      angle_deg: 0,
      corner_arc_enabled: true,
      turn_approach_cm: 0,
      arc_radius_cm: 0,
    }),
    CORNER_ARC_RADIUS_CM
  );
  assert.equal(
    routeStepArcRadiusCm({
      segment_length_cm: 28,
      junction_count: 0,
      action: Action.RIGHT,
      cruise_speed: 55,
      turn_speed: 55,
      angle_deg: 0,
      corner_arc_enabled: true,
      turn_approach_cm: 0,
      arc_radius_cm: 10.5,
    }),
    10.5
  );
  assert.equal(
    routeStepArcRadiusCm({
      segment_length_cm: 28,
      junction_count: 0,
      action: Action.RIGHT,
      cruise_speed: 55,
      turn_speed: 55,
      angle_deg: 0,
      corner_arc_enabled: true,
      turn_approach_cm: 0,
      arc_radius_cm: CORNER_ARC_GRID_RADIUS_CM,
    }),
    CORNER_ARC_GRID_RADIUS_CM
  );
  assert.ok(
    Math.abs(
      routeCornerArcSettleRad(Math.PI * 0.5, 55) -
        routeCornerArcSettleRadR(Math.PI * 0.5, 55, CORNER_ARC_RADIUS_CM)
    ) < 1e-9
  );
  assert.ok(
    routeCornerArcSettleRadR(Math.PI * 0.5, 80, 10.0) >=
      routeCornerArcSettleRadR(Math.PI * 0.5, 80, 11.5)
  );
  // Reject invalid arc_radius_cm (<= WHEEL_TRACK_CM / 2, negative, NaN)
  for (const badR of [-1, 5.5, 6.0, Number.NaN]) {
    const rpBad = new RoutePlannerModel();
    rpBad.init([
      {
        segment_length_cm: 28,
        junction_count: 0,
        action: Action.RIGHT,
        cruise_speed: 55,
        turn_speed: 55,
        angle_deg: 0,
        corner_arc_enabled: true,
        turn_approach_cm: 0,
        arc_radius_cm: badR,
      },
      {
        segment_length_cm: 40,
        junction_count: 0,
        action: Action.STOP,
        cruise_speed: 60,
        turn_speed: 50,
        angle_deg: 0,
        corner_arc_enabled: false,
        turn_approach_cm: 0,
        arc_radius_cm: 0,
      },
    ]);
    assert.equal(rpBad.valid, false, `arc_radius_cm=${badR} must be rejected`);
  }
  // Parse ROUTE_ARC_LEFT_R / ROUTE_ARC_RIGHT_R / ROUTE_HEXAGON_R / ROUTE_CUSTOM_TURN_R
  // and verify all 6 finals schemes (34 steps, straight U-gap row 2, 9-grid rows 7..22, figure-8 rows 29/31)
  const finalsParsed = parseRouteTableC(FINALS_2026_ROUTE_C);
  for (const sid of [1, 2, 3, 4, 5, 6]) {
    const sc = finalsParsed.schemes.find((x) => x.id === sid)!;
    assert.ok(sc && sc.steps.length === 34, `scheme ${sid} must have 34 steps`);
    const rp = new RoutePlannerModel();
    rp.init(sc.steps);
    assert.equal(rp.valid, true, `scheme ${sid} must init valid`);
    assert.equal(sc.steps[2].action, Action.STRAIGHT, `S${sid} row 2 is straight U-gap sprint`);
    assert.equal(sc.steps[2].cruise_speed, 240, `S${sid} row 2 cruise=240`);
    assert.equal(sc.steps[2].turn_speed, 240, `S${sid} row 2 turn=240`);
    assert.equal(sc.steps[29].action, Action.HEXAGON, `S${sid} row 29 is INS HEXAGON_R`);
    assert.equal(sc.steps[29].arc_radius_cm, 28.5, `S${sid} row 29 R=28.5`);
    assert.equal(sc.steps[31].action, Action.CUSTOM_TURN, `S${sid} row 31 is CUSTOM_TURN`);
    assert.equal(sc.steps[31].corner_arc_enabled, false, `S${sid} row 31 compact pivot`);
    assert.equal(sc.steps[31].turn_approach_cm, 5.0, `S${sid} row 31 ap=5.0`);
    for (let i = 7; i <= 22; i++) {
      const step = sc.steps[i];
      const next = sc.steps[i + 1];
      assert.equal(step.corner_arc_enabled, true, `S${sid} row ${i} arc enabled`);
      assert.equal(step.arc_radius_cm, CORNER_ARC_GRID_RADIUS_CM, `S${sid} row ${i} R=11.5`);
      const chk = cornerArcCheck(step, next);
      assert.equal(chk.ok, true, `S${sid} row ${i} cornerArcCheck ok`);
      assert.equal(
        chk.reason,
        CornerArcDisabledReason.CORNER_ARC_ENABLED_OK,
        `S${sid} row ${i} disabled_reason == 0`
      );
    }
  }
  console.log('PASS: ESC ramp, fork selection, runtime switches, per-step arc_radius_cm & route_table parser');
}
