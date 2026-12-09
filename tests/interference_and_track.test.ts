import assert from 'node:assert/strict';
import { readdirSync, readFileSync, statSync } from 'node:fs';
import { join } from 'node:path';
import {
  PRESET_TRACK_MAPS,
  START_POINT,
  TRACK_LOOP_METRICS,
  exportTrackMapJson,
  getActiveTrackMap,
  getAvailableTrackMaps,
  getEffectiveLineWidthCm,
  isInterferenceEnabled,
  isWhiteAt,
  setActiveTrackMap,
  setInterferenceEnabled,
  setLineWidthOverrideCm,
  pointToSegmentDistance,
  validateAndParseTrackMapJson,
  type TrackMap,
} from '../src/track/map_data';
import { TrackRenderer } from '../src/track/track_renderer';
import { LineFollowModel } from '../src/sim/line_follow';
import { VehicleSimulator } from '../src/sim/physics';
import { grayClassify } from '../src/sim/gray_sensor';
import {
  GRAY_CENTER_INNER_MASK,
  GRAY_FORWARD_OFFSET_CM,
  GRAY_SENSOR_PITCH_CM,
} from '../src/sim/config';
import { LineState } from '../src/sim/types';

function makeMockCanvas(width = 1000, height = 700): HTMLCanvasElement {
  const noop = () => {};
  const grad = { addColorStop: noop };
  const ctx = {
    save: noop,
    restore: noop,
    clearRect: noop,
    fillRect: noop,
    strokeRect: noop,
    beginPath: noop,
    moveTo: noop,
    lineTo: noop,
    arc: noop,
    closePath: noop,
    fill: noop,
    stroke: noop,
    translate: noop,
    rotate: noop,
    fillText: noop,
    strokeText: noop,
    measureText: () => ({ width: 20 }),
    setLineDash: noop,
    createLinearGradient: () => grad,
    createRadialGradient: () => grad,
  };
  return {
    width,
    height,
    getContext: () => ctx,
  } as unknown as HTMLCanvasElement;
}

try {
  // 1) All preset maps: default map is finals_2026_a, start points on white line, geometry & closure checks
  assert.equal(getActiveTrackMap().id, 'finals_2026_a', 'default active track must be finals_2026_a');
  setActiveTrackMap('blue_competition_v1');
  setLineWidthOverrideCm(null);
  setInterferenceEnabled(true);

  assert.ok(PRESET_TRACK_MAPS.length >= 5, 'at least 5 preset maps expected (2 finals + 3 legacy blue-mat)');
  const v1 = getActiveTrackMap();
  assert.equal(v1.id, 'blue_competition_v1');
  assert.ok(
    v1.interference_ticks.length >= 30,
    `expected >= 30 interference ticks, got ${v1.interference_ticks.length}`
  );
  assert.ok(TRACK_LOOP_METRICS.mainLoopLengthCm > 1500);
  assert.equal(isWhiteAt(START_POINT.x, START_POINT.y), true);

  // Verify start_point on white line and geometry closure / mirror symmetry across all preset maps
  for (const map of PRESET_TRACK_MAPS) {
    setActiveTrackMap(map.id);
    assert.equal(
      isWhiteAt(map.start_point.x, map.start_point.y),
      true,
      `${map.id}: isWhiteAt(start_point) must be true`
    );
    if (map.id === 'finals_2026_a' || map.id === 'finals_2026_b') {
      // Open-course pure-segment formal finals track (45 segments incl. step_mid_dashed_60 & 3 post-grid side dashes, 0 arcs)
      assert.equal(map.width_cm, 840.0);
      assert.equal(map.height_cm, 280.0);
      assert.equal(map.segments.length, 45);
      assert.equal(map.arcs.length, 0);
      continue;
    }
    // Main loop segments exclude crossbar / fork / hexagon detour primitives
    const loopSegs = map.segments.filter(
      (s) =>
        !s.id.includes('crossbar') &&
        !s.id.includes('fork') &&
        !s.id.includes('hex')
    );
    const loopArcs = map.arcs.filter((a) => !a.id.includes('hex'));
    assert.ok(loopSegs.length > 0 && loopArcs.length > 0);
    // Verify the first loop segment start and last loop arc/segment end connect within < 0.01 cm
    const firstP1 = loopSegs[0].p1;
    const lastArc = loopArcs[loopArcs.length - 1];
    const lastArcEnd = {
      x: lastArc.cx + lastArc.radius * Math.cos(lastArc.endAngle),
      y: lastArc.cy + lastArc.radius * Math.sin(lastArc.endAngle),
    };
    const closureGap = Math.hypot(
      lastArcEnd.x - firstP1.x,
      lastArcEnd.y - firstP1.y
    );
    assert.ok(
      closureGap < 0.01,
      `${map.id} loop closure gap must be < 0.01 cm, got ${closureGap}`
    );
  }
  console.log('PASS: all preset blue-mat tracks close < 0.01 cm and have start_point on white line');

  // 2) Interference toggle & near-edge tick region_count == 2 detection
  setActiveTrackMap('blue_competition_v1');
  setInterferenceEnabled(true);
  const nearEdgeTick = v1.interference_ticks.find((t) => t.kind === 'near_edge');
  assert.ok(nearEdgeTick, 'blue_competition_v1 must include near_edge ticks');
  assert.equal(isWhiteAt(nearEdgeTick.x, nearEdgeTick.y), true);
  setInterferenceEnabled(false);
  assert.equal(isInterferenceEnabled(), false);
  assert.equal(isWhiteAt(nearEdgeTick.x, nearEdgeTick.y), false);
  setInterferenceEnabled(true);
  assert.equal(isInterferenceEnabled(), true);

  // Find the host segment for nearEdgeTick dynamically (zero hardcoded coordinates)
  let hostSeg = v1.segments[0];
  let bestHostDist = Infinity;
  for (const seg of v1.segments) {
    const res = pointToSegmentDistance(
      nearEdgeTick.x,
      nearEdgeTick.y,
      seg.p1.x,
      seg.p1.y,
      seg.p2.x,
      seg.p2.y
    );
    if (res.t > 0.05 && res.t < 0.95 && res.distance < bestHostDist) {
      bestHostDist = res.distance;
      hostSeg = seg;
    }
  }
  const hostProj = pointToSegmentDistance(
    nearEdgeTick.x,
    nearEdgeTick.y,
    hostSeg.p1.x,
    hostSeg.p1.y,
    hostSeg.p2.x,
    hostSeg.p2.y
  );
  const hostH = Math.atan2(hostSeg.p2.y - hostSeg.p1.y, hostSeg.p2.x - hostSeg.p1.x);
  {
    const f = new LineFollowModel([], false);
    const sim = new VehicleSimulator(f);
    sim.reset({
      x: hostProj.projX - GRAY_FORWARD_OFFSET_CM * Math.cos(hostH),
      y: hostProj.projY - GRAY_FORWARD_OFFSET_CM * Math.sin(hostH),
      heading: hostH,
    });
    const maskOn = sim.updateSensors();
    const obsOn = grayClassify(maskOn, true, 0);
    assert.equal(
      obsOn.region_count,
      2,
      `near-edge tick must produce region_count === 2, got ${obsOn.region_count} (mask=0x${maskOn.toString(16)})`
    );

    setInterferenceEnabled(false);
    const maskOff = sim.updateSensors();
    const obsOff = grayClassify(maskOff, true, 0);
    assert.equal(obsOff.region_count, 1);
    assert.ok(Math.abs(obsOff.position) < 0.01);
    assert.equal(maskOff & GRAY_CENTER_INNER_MASK, GRAY_CENTER_INNER_MASK);
    setInterferenceEnabled(true);
  }
  console.log('PASS: near-edge tick triggers region_count == 2 and setInterferenceEnabled toggles cleanly');

  // 3) Live closed-loop crossing tests: dashed gap (0x00), X-crossing, and near-edge tick drift < 1.2 cm
  // 3a) Near-edge tick traversal along hostSeg
  {
    const f = new LineFollowModel([], false);
    const sim = new VehicleSimulator(f);
    const startOffset = Math.max(2.0, hostProj.t * Math.hypot(hostSeg.p2.x - hostSeg.p1.x, hostSeg.p2.y - hostSeg.p1.y) - 22.0);
    const sx = hostSeg.p1.x + startOffset * Math.cos(hostH);
    const sy = hostSeg.p1.y + startOffset * Math.sin(hostH);
    sim.reset({ x: sx, y: sy, heading: hostH });
    sim.requestStart();
    let sawGapHoldOnTick = false;
    let maxLateralDrift = 0;
    for (let i = 0; i < 600; i++) {
      sim.step();
      assert.notEqual(f.state, LineState.LINE_STOPPED);
      if (f.state === LineState.LINE_GAP_HOLD && f.observation.region_count === 2) {
        sawGapHoldOnTick = true;
      }
      const lateral = pointToSegmentDistance(
        sim.pose.x,
        sim.pose.y,
        hostSeg.p1.x,
        hostSeg.p1.y,
        hostSeg.p2.x,
        hostSeg.p2.y
      ).distance;
      maxLateralDrift = Math.max(maxLateralDrift, lateral);
      const alongFromStart =
        (sim.pose.x - sx) * Math.cos(hostH) + (sim.pose.y - sy) * Math.sin(hostH);
      if (alongFromStart > 35.0) break;
    }
    assert.ok(sawGapHoldOnTick, 'near-edge tick must activate LINE_GAP_HOLD');
    assert.ok(
      maxLateralDrift < 1.2,
      `lateral drift across near-edge tick must be < 1.2 cm, got ${maxLateralDrift.toFixed(3)} cm`
    );
  }

  // 3b) Dashed white line stretch crossing (0x00 LINE_GAP_HOLD)
  {
    const dashedSeg = v1.segments.find((s) => s.dashed);
    assert.ok(dashedSeg, 'must have dashed segment');
    const dirX = dashedSeg.p2.x - dashedSeg.p1.x;
    const dirY = dashedSeg.p2.y - dashedSeg.p1.y;
    const segHeading = Math.atan2(dirY, dirX);
    const f = new LineFollowModel([], false);
    const sim = new VehicleSimulator(f);
    // Place 25 cm before dashed segment start along its tangent
    sim.reset({
      x: dashedSeg.p1.x - 25 * Math.cos(segHeading),
      y: dashedSeg.p1.y - 25 * Math.sin(segHeading),
      heading: segHeading,
    });
    sim.requestStart();
    let sawDashedZero = false;
    let exitedClean = false;
    for (let i = 0; i < 1500; i++) {
      sim.step();
      assert.notEqual(f.state, LineState.LINE_STOPPED);
      if (f.state === LineState.LINE_GAP_HOLD && f.observation.line_mask === 0) {
        sawDashedZero = true;
      }
      const along =
        (sim.pose.x - dashedSeg.p1.x) * Math.cos(segHeading) +
        (sim.pose.y - dashedSeg.p1.y) * Math.sin(segHeading);
      if (along > Math.hypot(dirX, dirY) + 5 && f.state === LineState.LINE_TRACKING) {
        exitedClean = true;
        break;
      }
    }
    assert.ok(sawDashedZero && exitedClean, 'must bridge 0x00 dashed gaps via LINE_GAP_HOLD');
  }

  // 3c) X-Crossing straight shooting (seg_wsw_cross_1 crosses seg_nnw_diagonal)
  {
    const crossSeg = v1.segments.find((s) => s.id === 'seg_wsw_cross_1')!;
    assert.ok(crossSeg);
    const segH = Math.atan2(crossSeg.p2.y - crossSeg.p1.y, crossSeg.p2.x - crossSeg.p1.x);
    const f = new LineFollowModel([], false);
    const sim = new VehicleSimulator(f);
    sim.reset({
      x: crossSeg.p1.x + 15 * Math.cos(segH),
      y: crossSeg.p1.y + 15 * Math.sin(segH),
      heading: segH,
    });
    sim.requestStart();
    let sawCrossingHold = false;
    for (let i = 0; i < 1800; i++) {
      sim.step();
      assert.notEqual(f.state, LineState.LINE_STOPPED);
      if (f.state === LineState.LINE_GAP_HOLD && f.observation.white_count >= 4) {
        sawCrossingHold = true;
      }
      const along =
        (sim.pose.x - crossSeg.p1.x) * Math.cos(segH) +
        (sim.pose.y - crossSeg.p1.y) * Math.sin(segH);
      if (along > 190) break;
    }
    assert.ok(sawCrossingHold, 'X-crossing must trigger LINE_GAP_HOLD');
    assert.ok(
      Math.abs(sim.pose.heading - segH) < 0.08,
      `X-crossing must shoot straight across, delta=${Math.abs(sim.pose.heading - segH)}`
    );
  }
  console.log('PASS: dashed 0x00, X-crossing, and near-edge tick (< 1.2 cm drift) crossings verified');

  // 4) Dynamic TrackMap switching, custom JSON import, line width override & TrackRenderer
  {
    const canvas = makeMockCanvas(1200, 800);
    const renderer = new TrackRenderer(canvas);

    setActiveTrackMap('blue_calibration_oval');
    renderer.fitViewport();
    const ovalScale = renderer.transform.scale;
    const f = new LineFollowModel([], false);
    const sim = new VehicleSimulator(f);
    const oval = getActiveTrackMap();
    assert.equal(sim.pose.x, oval.start_point.x);
    assert.equal(sim.pose.y, oval.start_point.y);
    assert.equal(sim.pose.heading, oval.start_heading_rad);

    // Import custom JSON map with different dimensions and start point
    const customObj: TrackMap = {
      id: 'custom_test_oval',
      name: 'Custom JSON Oval',
      width_cm: 220,
      height_cm: 140,
      line_width_cm: 2.2,
      start_point: { x: 80, y: 100 },
      start_heading_rad: 0,
      segments: [
        { id: 'c_bot', p1: { x: 40, y: 100 }, p2: { x: 180, y: 100 } },
        { id: 'c_top', p1: { x: 180, y: 40 }, p2: { x: 40, y: 40 } },
      ],
      arcs: [
        { id: 'c_r', cx: 180, cy: 70, radius: 30, startAngle: Math.PI / 2, endAngle: -Math.PI / 2, anticlockwise: true },
        { id: 'c_l', cx: 40, cy: 70, radius: 30, startAngle: -Math.PI / 2, endAngle: Math.PI / 2, anticlockwise: true },
      ],
      interference_ticks: [],
      cones: [],
    };
    const parsedCustom = validateAndParseTrackMapJson(exportTrackMapJson(customObj));
    setActiveTrackMap(parsedCustom);
    assert.ok(getAvailableTrackMaps().some((m) => m.id === 'custom_test_oval'));
    assert.equal(isWhiteAt(80, 100), true);
    assert.equal(isWhiteAt(START_POINT.x, START_POINT.y), false);

    sim.reset();
    assert.equal(sim.pose.x, 80);
    assert.equal(sim.pose.y, 100);

    renderer.fitViewport();
    assert.notEqual(renderer.transform.scale, ovalScale);
    assert.equal(getEffectiveLineWidthCm(), 2.2);

    // Line width override dynamically affects isWhiteAt edge reach
    assert.equal(isWhiteAt(80, 101.5), false);
    setLineWidthOverrideCm(4.0);
    assert.equal(getEffectiveLineWidthCm(), 4.0);
    assert.equal(isWhiteAt(80, 101.5), true);
    setLineWidthOverrideCm(null);
    assert.equal(getEffectiveLineWidthCm(), 2.2);
  }
  console.log('PASS: dynamic TrackMap switching, JSON import/export, lineWidthOverride, and TrackRenderer');

  // 5) Anti-hardcoding check across src/ and tests/
  {
    const rootDir = new URL('..', import.meta.url).pathname;
    const forbiddenUserPath = new RegExp(['/', 'Users', '/'].join(''));
    const forbiddenWorktree = new RegExp(['work', 'trees', '/'].join(''));
    const checkDirs = ['src', 'tests'];
    const exts = new Set(['.ts', '.mts', '.js', '.mjs', '.html', '.css']);
    const walk = (dir: string) => {
      for (const entry of readdirSync(dir)) {
        const full = join(dir, entry);
        const st = statSync(full);
        if (st.isDirectory()) {
          if (entry === 'node_modules' || entry === '.vite-test-cache') continue;
          walk(full);
        } else if ([...exts].some((e) => entry.endsWith(e))) {
          const text = readFileSync(full, 'utf8');
          assert.equal(
            forbiddenUserPath.test(text),
            false,
            `Hardcoded local user path found in ${full}`
          );
          assert.equal(
            forbiddenWorktree.test(text),
            false,
            `Hardcoded local worktree path found in ${full}`
          );
        }
      }
    };
    for (const d of checkDirs) walk(join(rootDir, d));
    console.log('PASS: zero hardcoded local user or worktree paths in src/ and tests/');
  }
} finally {
  setActiveTrackMap('finals_2026_a');
  setLineWidthOverrideCm(null);
  setInterferenceEnabled(true);
}
