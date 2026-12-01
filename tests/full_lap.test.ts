import assert from 'node:assert/strict';
import { LineFollowModel } from '../src/sim/line_follow';
import { VehicleSimulator } from '../src/sim/physics';
import { parseRouteTableC, DEFAULT_ROUTE_TABLE_C } from '../src/sim/route_parser';
import {
  getActiveTrackMap,
  setActiveTrackMap,
  setInterferenceEnabled,
  setLineWidthOverrideCm,
} from '../src/track/map_data';
import { ESC_CORNER_THROTTLE, ESC_CRUISE_THROTTLE } from '../src/sim/config';
import {
  LineState,
  LineStopReason,
  RouteFailure,
  RouteState,
  SteerInnerMode,
} from '../src/sim/types';

function runPureLoop(
  mapId: string,
  opts: {
    mode?: SteerInnerMode;
    esc?: boolean;
    interference?: boolean;
    minLoopDistanceCm: number;
    maxSteps?: number;
    laps?: number;
  }
) {
  setActiveTrackMap(mapId);
  setLineWidthOverrideCm(null);
  setInterferenceEnabled(opts.interference ?? true);
  const map = getActiveTrackMap();
  const f = new LineFollowModel([], false);
  f.setInnerMode(opts.mode ?? SteerInnerMode.STEER_INNER_LADRC);
  f.setEscEnabled(opts.esc ?? false);
  const sim = new VehicleSimulator(f);
  sim.requestStart();

  const targetLaps = opts.laps ?? 1;
  let completedLaps = 0;
  let leftStartZone = false;
  let gapHolds = 0;
  let maxSpeed = 0;
  let maxEsc = 0;
  let maxAbsZ2 = 0;
  let wasGapHold = false;
  const maxSteps = opts.maxSteps ?? 45000;

  for (let i = 0; i < maxSteps; i++) {
    sim.step();
    const speed = Math.max(sim.actual_left_speed, sim.actual_right_speed);
    if (speed > maxSpeed) maxSpeed = speed;
    if (f.esc_enabled && f.esc.throttle > maxEsc) maxEsc = f.esc.throttle;
    if (Math.abs(f.steer_ladrc.z2) > maxAbsZ2) {
      maxAbsZ2 = Math.abs(f.steer_ladrc.z2);
    }
    const inHold = f.state === LineState.LINE_GAP_HOLD;
    if (inHold && !wasGapHold) gapHolds++;
    wasGapHold = inHold;

    const distToStart = Math.hypot(
      sim.pose.x - map.start_point.x,
      sim.pose.y - map.start_point.y
    );
    if (distToStart > 50) leftStartZone = true;
    if (
      leftStartZone &&
      f.odometry.distance_cm > opts.minLoopDistanceCm * (completedLaps + 0.85) &&
      distToStart < 15.0
    ) {
      completedLaps++;
      leftStartZone = false;
      if (completedLaps >= targetLaps) {
        return {
          completedLaps,
          f,
          sim,
          gapHolds,
          maxSpeed,
          maxEsc,
          maxAbsZ2,
        };
      }
    }
    assert.notEqual(
      f.state,
      LineState.LINE_STOPPED,
      `${mapId} stopped early at t=${(sim.sim_time_ms / 1000).toFixed(2)}s, d=${f.odometry.distance_cm.toFixed(1)}cm, reason=${LineStopReason[f.stop_reason]}`
    );
  }
  assert.fail(
    `${mapId} did not complete ${targetLaps} lap(s) within ${maxSteps} steps (d=${f.odometry.distance_cm.toFixed(1)}cm)`
  );
}

try {
  // 1) Scheme 0 (PRESET_ROUTE_ENABLED=0) pure line-follow on blue_competition_v1 with interferences ON
  for (const mode of [
    SteerInnerMode.STEER_INNER_LADRC,
    SteerInnerMode.STEER_INNER_PID,
  ]) {
    const res = runPureLoop('blue_competition_v1', {
      mode,
      esc: false,
      minLoopDistanceCm: 1750,
      maxSteps: 30000,
    });
    assert.equal(res.completedLaps, 1);
    assert.equal(res.f.stop_reason, LineStopReason.LINE_STOP_NONE);
    assert.ok(res.gapHolds >= 10, `expected >= 10 gapHolds, got ${res.gapHolds}`);
    console.log(
      `PASS: Scheme 0 (${SteerInnerMode[mode]}) completed full blue_competition_v1 lap in ${(res.sim.sim_time_ms / 1000).toFixed(2)}s, d=${res.f.odometry.distance_cm.toFixed(1)}cm, gapHolds=${res.gapHolds}`
    );
  }

  // 2) Continuous multi-lap pure mode on blue_figure8_interference & blue_calibration_oval
  {
    const fig8 = runPureLoop('blue_figure8_interference', {
      mode: SteerInnerMode.STEER_INNER_LADRC,
      esc: false,
      minLoopDistanceCm: 1350,
      maxSteps: 25000,
    });
    assert.equal(fig8.completedLaps, 1);
    console.log(
      `PASS: blue_figure8_interference pure lap in ${(fig8.sim.sim_time_ms / 1000).toFixed(2)}s, d=${fig8.f.odometry.distance_cm.toFixed(1)}cm, gapHolds=${fig8.gapHolds}`
    );

    const oval2 = runPureLoop('blue_calibration_oval', {
      mode: SteerInnerMode.STEER_INNER_LADRC,
      esc: false,
      minLoopDistanceCm: 610,
      maxSteps: 20000,
      laps: 2,
    });
    assert.equal(oval2.completedLaps, 2);
    console.log(
      `PASS: blue_calibration_oval 2 continuous pure laps in ${(oval2.sim.sim_time_ms / 1000).toFixed(2)}s, d=${oval2.f.odometry.distance_cm.toFixed(1)}cm`
    );
  }

  // 3) Scheme 1 (PRESET_ROUTE_ENABLED=1) Y-fork + Hexagon island + interferences ON
  // Verify BOTH DEFAULT_ROUTE_TABLE_C and BLUE_COMPETITION_V1.recommended_route_c!
  {
    setActiveTrackMap('blue_competition_v1');
    setLineWidthOverrideCm(null);
    setInterferenceEnabled(true);
    const map = getActiveTrackMap();
    assert.ok(
      map.recommended_route_c && map.recommended_route_c.trim().length > 0,
      'blue_competition_v1 must provide recommended_route_c'
    );
    const sources = [
      { label: 'DEFAULT_ROUTE_TABLE_C', src: DEFAULT_ROUTE_TABLE_C },
      { label: 'BLUE_COMPETITION_V1.recommended_route_c', src: map.recommended_route_c },
    ];
    for (const { label, src } of sources) {
      const parsed = parseRouteTableC(src);
      const scheme1 = parsed.schemes.find((s) => s.id === 1)!;
      assert.ok(
        scheme1 && scheme1.presetRouteEnabled && scheme1.steps.length > 0,
        `${label} must expose valid Scheme 1`
      );

      const f = new LineFollowModel(scheme1.steps, true);
      f.setRepeatCount(1);
      const sim = new VehicleSimulator(f);
      sim.requestStart();

      let maxIndex = 0;
      let sawFork = false;
      let sawHexagon = false;
      for (let i = 0; i < 40000; i++) {
        sim.step();
        maxIndex = Math.max(maxIndex, f.route.index);
        if (f.route.steps[f.route.index]?.action === 7 /* FORK_RIGHT */) sawFork = true;
        if (f.route.hexagon.state !== 0) sawHexagon = true;
        if (
          f.state === LineState.LINE_STOPPED ||
          f.route.state === RouteState.ROUTE_FINISHED
        ) {
          break;
        }
      }
      assert.equal(
        f.route.state,
        RouteState.ROUTE_FINISHED,
        `${label}: expected ROUTE_FINISHED, got ${RouteState[f.route.state]} (index=${f.route.index}, failure=${RouteFailure[f.route.failure]})`
      );
      assert.equal(f.route.failure, RouteFailure.ROUTE_FAILURE_NONE);
      assert.equal(f.state, LineState.LINE_STOPPED);
      assert.equal(f.stop_reason, LineStopReason.LINE_STOP_ROUTE_COMPLETE);
      assert.equal(maxIndex, scheme1.steps.length - 1);
      assert.ok(sawFork && sawHexagon, `${label}: Scheme 1 must traverse FORK_RIGHT and HEXAGON`);
      const finalDist = Math.hypot(
        sim.pose.x - map.start_point.x,
        sim.pose.y - map.start_point.y
      );
      assert.ok(
        finalDist < 25.0,
        `${label}: Scheme 1 must finish near START_POINT, got dist=${finalDist.toFixed(1)} cm`
      );
      console.log(
        `PASS: Scheme 1 [${label}] (Y-fork + hexagon + interferences) finished ROUTE_FINISHED in ${(sim.sim_time_ms / 1000).toFixed(2)}s, d=${f.odometry.distance_cm.toFixed(1)}cm, distFromStart=${finalDist.toFixed(1)}cm`
      );
    }
  }

  // 4) Scheme 2 (ESC=1 high-speed check)
  {
    const parsed = parseRouteTableC(DEFAULT_ROUTE_TABLE_C);
    const scheme2 = parsed.schemes.find((s) => s.id === 2)!;
    assert.ok(scheme2 && scheme2.defaultEscEnabled === true);

    // 4a) On blue_competition_v1: verify ESC=1 ramps through precharge to 0.85 & reaches >= 115 cm/s
    setActiveTrackMap('blue_competition_v1');
    setInterferenceEnabled(true);
    const f2 = new LineFollowModel(scheme2.steps, scheme2.presetRouteEnabled);
    f2.setEscEnabled(true);
    const sim2 = new VehicleSimulator(f2);
    sim2.requestStart();
    let peakSpeed = 0;
    let peakEsc = 0;
    let sawCruise = false;
    for (let i = 0; i < 1200; i++) {
      sim2.step();
      peakSpeed = Math.max(peakSpeed, sim2.actual_left_speed, sim2.actual_right_speed);
      peakEsc = Math.max(peakEsc, f2.esc.throttle);
      if (Math.abs(f2.esc.throttle - ESC_CRUISE_THROTTLE) < 0.05) sawCruise = true;
      if (f2.state === LineState.LINE_STOPPED) break;
    }
    assert.equal(f2.esc_enabled, true);
    assert.ok(peakSpeed >= 115.0, `Scheme 2 peak speed expected >= 115, got ${peakSpeed}`);
    assert.ok(sawCruise || peakEsc >= ESC_CORNER_THROTTLE - 0.02);
    assert.ok(peakEsc >= ESC_CORNER_THROTTLE - 0.02);

    // 4b) On blue_calibration_oval: ESC=1 (120 cm/s) completes a full high-speed lap cleanly
    const ovalEsc = runPureLoop('blue_calibration_oval', {
      mode: SteerInnerMode.STEER_INNER_LADRC,
      esc: true,
      interference: false,
      minLoopDistanceCm: 610,
      maxSteps: 12000,
    });
    assert.equal(ovalEsc.completedLaps, 1);
    assert.ok(ovalEsc.maxSpeed >= 115.0);
    assert.ok(ovalEsc.maxEsc >= ESC_CORNER_THROTTLE - 0.02);
    console.log(
      `PASS: Scheme 2 ESC=1 high-speed verified (v1 peak=${peakSpeed.toFixed(1)} cm/s; oval full lap peak=${ovalEsc.maxSpeed.toFixed(1)} cm/s, esc=${ovalEsc.maxEsc.toFixed(2)})`
    );
  }
} finally {
  setActiveTrackMap('blue_competition_v1');
  setLineWidthOverrideCm(null);
  setInterferenceEnabled(true);
}
