import assert from 'node:assert/strict';
import { LineFollowModel } from '../src/sim/line_follow';
import { VehicleSimulator } from '../src/sim/physics';
import { parseRouteTableC } from '../src/sim/route_parser';
import {
  getActiveTrackMap,
  setActiveTrackMap,
  setInterferenceEnabled,
  setLineWidthOverrideCm,
} from '../src/track/map_data';
import {
  FINALS_2026_A,
  FINALS_2026_A_GEOM,
  FINALS_2026_B,
  FINALS_2026_B_GEOM,
  FINALS_2026_GRID_PATHS,
  FINALS_HEIGHT_CM,
} from '../src/track/finals_2026';
import {
  CornerArcDisabledReason,
  LineState,
  LineStopReason,
  RouteFailure,
  RouteState,
} from '../src/sim/types';

// 1) Exact analytical geometry & vertical mirror symmetry verification
{
  assert.equal(FINALS_2026_A.segments.length, FINALS_2026_B.segments.length);
  for (let i = 0; i < FINALS_2026_A.segments.length; i++) {
    const a = FINALS_2026_A.segments[i];
    const b = FINALS_2026_B.segments[i];
    assert.equal(a.id, b.id);
    assert.ok(Math.abs(a.p1.x - b.p1.x) < 1e-9);
    assert.ok(Math.abs(a.p2.x - b.p2.x) < 1e-9);
    assert.ok(Math.abs(a.p1.y + b.p1.y - FINALS_HEIGHT_CM) < 1e-9);
    assert.ok(Math.abs(a.p2.y + b.p2.y - FINALS_HEIGHT_CM) < 1e-9);
  }
  assert.ok(
    Math.abs(FINALS_2026_A.start_heading_rad + FINALS_2026_B.start_heading_rad) < 1e-9
  );
  // Dense U-step midpoint dashed shortcut must match solid line width and mirror cleanly
  const dashA = FINALS_2026_A.segments.find((s) => s.id === 'step_mid_dashed_60');
  const dashB = FINALS_2026_B.segments.find((s) => s.id === 'step_mid_dashed_60');
  assert.ok(dashA && dashB, 'both tracks must include step_mid_dashed_60');
  assert.equal(dashA.dashed, true);
  assert.equal(dashB.dashed, true);
  assert.equal(dashA.width, undefined, 'dashed shortcut must use same line width as solid lines');
  assert.equal(dashB.width, undefined, 'dashed shortcut must use same line width as solid lines');
  assert.equal(dashA.dashLength, 2.0);
  assert.equal(dashA.gapLength, 2.0);
  assert.equal(dashB.dashLength, 2.0);
  assert.equal(dashB.gapLength, 2.0);
  assert.ok(
    Math.abs(
      dashA.p1.y -
        0.5 *
          (FINALS_2026_A_GEOM.vertices.step_L_top.y +
            FINALS_2026_A_GEOM.vertices.step_L_bot.y)
    ) < 1e-9
  );
  // Scheme parsing & UI dropdown visibility metadata
  const parsed = parseRouteTableC(FINALS_2026_A.recommended_route_c!);
  assert.equal(parsed.schemes.length, 7, 'finals route_table.c must expose schemes 0..6');
  assert.deepEqual(FINALS_2026_A.visible_scheme_ids, [1, 2, 3, 0]);
  assert.deepEqual(FINALS_2026_B.visible_scheme_ids, [4, 5, 6, 0]);
  assert.equal(FINALS_2026_A.default_scheme_id, 1);
  assert.equal(FINALS_2026_B.default_scheme_id, 4);
  console.log('PASS: finals_2026_a and finals_2026_b mirror symmetry & scheme metadata verified');
}

interface FinalsCase {
  mapId: 'finals_2026_a' | 'finals_2026_b';
  schemeId: number;
  gridMode: '138' | '349' | '248';
}

const FINALS_CASES: FinalsCase[] = [
  { mapId: 'finals_2026_a', schemeId: 1, gridMode: '138' },
  { mapId: 'finals_2026_a', schemeId: 2, gridMode: '349' },
  { mapId: 'finals_2026_a', schemeId: 3, gridMode: '248' },
  { mapId: 'finals_2026_b', schemeId: 4, gridMode: '138' },
  { mapId: 'finals_2026_b', schemeId: 5, gridMode: '349' },
  { mapId: 'finals_2026_b', schemeId: 6, gridMode: '248' },
];

const prevMapId = getActiveTrackMap().id;
try {
  // Firmware de0a89e runs no-downforce (ESC_ENABLED=0); step 30 (145 cm on 140 cm CAD)
  // accounts for real zero-downforce launch wheel-spin odometry over-read.
  for (const escEnabled of [false]) {
    for (const tc of FINALS_CASES) {
      setActiveTrackMap(tc.mapId);
      setLineWidthOverrideCm(null);
      setInterferenceEnabled(false);

      const map = getActiveTrackMap();
      const geom = tc.mapId === 'finals_2026_a' ? FINALS_2026_A_GEOM : FINALS_2026_B_GEOM;
      assert.ok(map.recommended_route_c, `${tc.mapId} must define recommended_route_c`);

      const parsed = parseRouteTableC(map.recommended_route_c);
      const scheme = parsed.schemes.find((s) => s.id === tc.schemeId);
      assert.ok(
        scheme && scheme.presetRouteEnabled && scheme.steps.length === 34,
        `${tc.mapId} scheme ${tc.schemeId} must have 34 finals route steps`
      );

      const f = new LineFollowModel(scheme.steps, true);
      f.route.start_x_cm = map.start_point.x;
      f.route.start_y_cm = map.start_point.y;
      f.route.start_heading_rad = map.start_heading_rad;
      f.setEscEnabled(escEnabled);
      f.setRepeatCount(1);
      const sim = new VehicleSimulator(f);
      sim.requestStart();

      // Expected 18 grid edge midpoints in exact traversal order
      const gridPath = FINALS_2026_GRID_PATHS[tc.gridMode].path;
      const edgeMidpoints = [];
      for (let k = 0; k < gridPath.length - 1; k++) {
        const p1 = geom.grid[`${gridPath[k][0]},${gridPath[k][1]}`];
        const p2 = geom.grid[`${gridPath[k + 1][0]},${gridPath[k + 1][1]}`];
        edgeMidpoints.push({ x: 0.5 * (p1.x + p2.x), y: 0.5 * (p1.y + p2.y) });
      }
      let nextEdgeIdx = 0;
      let maxDownforceN = 0;
      let minGridInnerTarget = Infinity;
      let minGridInnerActual = Infinity;
      let crossedStepTopGap = false;
      let enteredStepBottom = false;
      let minGapTargetSpeed = Infinity;
      const gapMidX =
        0.5 * (geom.vertices.step_L_top.x + geom.vertices.step_R_top.x);
      const gapTopY = geom.vertices.step_L_top.y;
      const stepBotY = geom.vertices.step_L_bot.y;

      for (let tick = 0; tick < 60000; tick++) {
        sim.step();
        maxDownforceN = Math.max(maxDownforceN, sim.environment.last_downforce_n);

        if (
          f.route.index === 2 &&
          sim.pose.x >= geom.vertices.step_L_top.x + 10.0 &&
          sim.pose.x <= geom.vertices.step_R_top.x - 10.0
        ) {
          if (Math.hypot(sim.pose.x - gapMidX, sim.pose.y - gapTopY) <= 4.0) {
            crossedStepTopGap = true;
          }
          if (Math.abs(sim.pose.y - stepBotY) <= 10.0) {
            enteredStepBottom = true;
          }
          minGapTargetSpeed = Math.min(
            minGapTargetSpeed,
            0.5 * (f.left_target_cm_s + f.right_target_cm_s)
          );
        }

        if (f.route.index >= 7 && f.route.index <= 22) {
          assert.equal(
            f.route.arc_disabled_reason,
            CornerArcDisabledReason.CORNER_ARC_ENABLED_OK,
            `${tc.mapId} [${tc.gridMode}] row ${f.route.index} arc disabled: ${f.route.arc_disabled_reason}`
          );
          assert.equal(
            f.route.arc_brake_fallback_pivot,
            false,
            `${tc.mapId} [${tc.gridMode}] row ${f.route.index} unexpected arc brake fallback`
          );
          if (f.route.state === RouteState.ROUTE_EXECUTING && f.route.arc_active) {
            minGridInnerTarget = Math.min(
              minGridInnerTarget,
              f.left_target_cm_s,
              f.right_target_cm_s
            );
            minGridInnerActual = Math.min(
              minGridInnerActual,
              sim.actual_left_speed,
              sim.actual_right_speed
            );
          }
        }

        if (nextEdgeIdx < edgeMidpoints.length) {
          const target = edgeMidpoints[nextEdgeIdx];
          const dMid = Math.hypot(sim.pose.x - target.x, sim.pose.y - target.y);
          if (dMid <= 8.0) {
            nextEdgeIdx++;
          }
        }

        if (
          f.state === LineState.LINE_STOPPED ||
          f.route.state === RouteState.ROUTE_FINISHED
        ) {
          break;
        }
      }

      const finishDist = Math.hypot(
        sim.pose.x - geom.finish_point.x,
        sim.pose.y - geom.finish_point.y
      );

      assert.equal(
        f.route.state,
        RouteState.ROUTE_FINISHED,
        `${tc.mapId} [${tc.gridMode} S${tc.schemeId} ESC=${escEnabled ? 1 : 0}] failed: route=${RouteState[f.route.state]} idx=${f.route.index}/${scheme.steps.length} fail=${RouteFailure[f.route.failure]} stop=${LineStopReason[f.stop_reason]} pose=(${sim.pose.x.toFixed(1)},${sim.pose.y.toFixed(1)}) d=${f.odometry.distance_cm.toFixed(1)} gridEdge=${nextEdgeIdx}/18`
      );
      assert.equal(f.route.failure, RouteFailure.ROUTE_FAILURE_NONE);
      assert.equal(f.route.navigation_recoveries, 0);
      assert.equal(
        crossedStepTopGap,
        true,
        `${tc.mapId} [${tc.gridMode}] must sprint straight across the 60 cm U-step top gap`
      );
      assert.equal(
        enteredStepBottom,
        false,
        `${tc.mapId} [${tc.gridMode}] must bypass step_bottom_60`
      );
      assert.ok(
        minGapTargetSpeed >= 120.0,
        `${tc.mapId} [${tc.gridMode}] must not slow down in U-step gap (min target=${minGapTargetSpeed.toFixed(1)})`
      );
      assert.ok(
        minGridInnerTarget >= 3.5 && minGridInnerActual >= 2.0,
        `${tc.mapId} [${tc.gridMode}] 9-grid arc inner wheel dipped too low: target=${minGridInnerTarget.toFixed(1)}, actual=${minGridInnerActual.toFixed(1)}`
      );
      assert.equal(f.state, LineState.LINE_STOPPED);
      assert.equal(f.stop_reason, LineStopReason.LINE_STOP_ROUTE_COMPLETE);
      assert.equal(
        nextEdgeIdx,
        edgeMidpoints.length,
        `${tc.mapId} [${tc.gridMode}] did not traverse all 18 ordered grid edges (got ${nextEdgeIdx}/18)`
      );
      assert.ok(
        finishDist <= 25.0,
        `${tc.mapId} [${tc.gridMode}] stopped too far from finish T-bar: ${finishDist.toFixed(1)} cm`
      );
      if (!escEnabled) {
        assert.equal(maxDownforceN, 0, `${tc.mapId} [${tc.gridMode}] ESC=0 must have 0 N downforce`);
      }

      console.log(
        `PASS: ${tc.mapId} Grid ${tc.gridMode} (S${tc.schemeId}, ESC=${escEnabled ? 1 : 0}) -> ROUTE_FINISHED in ${(sim.sim_time_ms / 1000).toFixed(2)}s, d=${f.odometry.distance_cm.toFixed(1)}cm, grid=18/18, finishDist=${finishDist.toFixed(1)}cm`
      );
    }
  }
} finally {
  setActiveTrackMap(prevMapId);
  setLineWidthOverrideCm(null);
  setInterferenceEnabled(true);
}
