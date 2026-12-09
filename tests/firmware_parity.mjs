import { createServer } from 'vite';
import { spawnSync } from 'node:child_process';
import {
  existsSync,
  mkdtempSync,
  readFileSync,
  rmSync,
  writeFileSync,
} from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import assert from 'node:assert/strict';

const simRoot = resolve(new URL('..', import.meta.url).pathname);
const allowMissingFw = process.argv.includes('--allow-missing-fw');

function hasFirmwareFiles(dir) {
  return (
    Boolean(dir) &&
    existsSync(join(dir, 'include', 'motion_config.h')) &&
    existsSync(join(dir, 'src', 'line_follow.c'))
  );
}

function resolveFirmwareDir() {
  const envFw = process.env.FW_DIR?.trim();
  if (envFw) {
    const resolved = resolve(simRoot, envFw);
    if (!hasFirmwareFiles(resolved)) {
      console.error(
        `错误: FW_DIR="${envFw}" 无效（未找到 include/motion_config.h 与 src/line_follow.c）。\n` +
          `用法: FW_DIR=/path/to/stm32-car-lite npm run parity`
      );
      process.exit(allowMissingFw ? 0 : 1);
    }
    return resolved;
  }

  const candidates = [
    '../car_stm32',
    '../stm32-car-lite',
    '../../PlatformIO/Projects/car_stm32',
    '../../PlatformIO/Projects/stm32-car-lite',
  ];
  for (const rel of candidates) {
    const candidate = resolve(simRoot, rel);
    if (hasFirmwareFiles(candidate)) {
      return candidate;
    }
  }

  console.error(
    '错误: 未自动探测到 stm32-car-lite / car_stm32 固件仓库目录（已检查相对路径 ../car_stm32, ../stm32-car-lite, ../../PlatformIO/Projects/car_stm32, ../../PlatformIO/Projects/stm32-car-lite）。\n' +
      '请设置 FW_DIR=/path/to/stm32-car-lite npm run parity'
  );
  process.exit(allowMissingFw ? 0 : 1);
}

function formatFloatC(val) {
  const n = Number(val);
  if (!Number.isFinite(n)) return '0.0f';
  const s = String(n);
  return s.includes('.') || s.includes('e') || s.includes('E')
    ? `${s}f`
    : `${s}.0f`;
}

function generateReplayHarnessC(steps, presetRouteEnabled) {
  const stepLines =
    steps.length > 0
      ? steps
          .map(
            (s) =>
              `    { ${formatFloatC(s.segment_length_cm)}, ${Math.trunc(s.junction_count ?? 0)}U, ` +
              `(Action)${Math.trunc(s.action)}, ${Math.trunc(s.cruise_speed)}, ${formatFloatC(s.turn_speed)}, ` +
              `${formatFloatC(s.angle_deg ?? 0)}, ${s.corner_arc_enabled ? 'true' : 'false'}, ` +
              `${formatFloatC(s.turn_approach_cm ?? 0)}, ${formatFloatC(s.arc_radius_cm ?? 0)} }`
          )
          .join(',\n')
      : '    { 100.0f, 0U, STOP, 80, 50.0f, 0.0f, false, 0.0f, 0.0f }';

  return `/* Auto-generated temporary parity replay harness in /tmp */
#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include <stdio.h>

const RouteStep replay_steps[] = {
${stepLines}
};
const size_t replay_count = ${steps.length}U;

int main(void)
{
    LineFollow f;
    OdometryCalibration calibration = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN,
        ODOMETRY_CALIBRATION_CONFIRMED
    };
    line_follow_init(&f, calibration,
                     ${presetRouteEnabled ? 'replay_steps, replay_count' : 'NULL, 0U'},
                     NULL, NULL);
    f.route.repeat_count = 1U;

    unsigned now, kind, raw, line, selected, width, regions, prefilter, seam;
    unsigned left, right, start, imu_sample, yaw_valid;
    float position, dt, heading, yaw_rate;
    while (scanf("%u %f %u %u %u %u %u %u %f %u %u %u %u %u %u %f %u %f",
                 &now, &dt, &kind, &raw, &line, &selected, &width, &regions,
                 &position, &prefilter, &seam, &left, &right, &start,
                 &imu_sample, &heading, &yaw_valid, &yaw_rate) == 18) {
        GrayObservation o = {
            .kind = (GrayKind)kind,
            .raw_mask = (uint16_t)raw,
            .line_mask = (uint16_t)line,
            .selected_mask = (uint16_t)selected,
            .white_count = (uint8_t)width,
            .region_count = (uint8_t)regions,
            .position = position,
            .prefilter_mask = (uint16_t)prefilter,
            .seam_mask = (uint16_t)seam
        };
        line_follow_set_imu_yaw_rate(&f, yaw_valid != 0U, yaw_rate);
        line_follow_update_heading_sample(&f, o,
            (EncoderCounts){(uint16_t)left, (uint16_t)right},
            now, dt, start != 0U, (HeadingSample)imu_sample, heading);
        printf("%zu %u %u %u %u %.7g %.7g %.9g %.9g\\n",
               f.route.index,
               (unsigned)f.route.state,
               f.route.junctions_seen,
               (unsigned)f.route.failure,
               (unsigned)f.state,
               f.left_target_cm_s,
               f.right_target_cm_s,
               f.odometry.distance_cm,
               f.odometry.heading_rad);
    }
    return ferror(stdin) ? 1 : 0;
}
`;
}

function generateFirmwareRouteHarnessC() {
  return `/* Auto-generated temporary parity replay harness linking firmware src/route_table.c */
#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include <stdio.h>

extern const RouteStep route[];
extern const size_t route_count;

int main(void)
{
    LineFollow f;
    OdometryCalibration calibration = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN,
        ODOMETRY_CALIBRATION_CONFIRMED
    };
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    f.route.repeat_count = 1U;

    unsigned now, kind, raw, line, selected, width, regions, prefilter, seam;
    unsigned left, right, start, imu_sample, yaw_valid;
    float position, dt, heading, yaw_rate;
    while (scanf("%u %f %u %u %u %u %u %u %f %u %u %u %u %u %u %f %u %f",
                 &now, &dt, &kind, &raw, &line, &selected, &width, &regions,
                 &position, &prefilter, &seam, &left, &right, &start,
                 &imu_sample, &heading, &yaw_valid, &yaw_rate) == 18) {
        GrayObservation o = {
            .kind = (GrayKind)kind,
            .raw_mask = (uint16_t)raw,
            .line_mask = (uint16_t)line,
            .selected_mask = (uint16_t)selected,
            .white_count = (uint8_t)width,
            .region_count = (uint8_t)regions,
            .position = position,
            .prefilter_mask = (uint16_t)prefilter,
            .seam_mask = (uint16_t)seam
        };
        line_follow_set_imu_yaw_rate(&f, yaw_valid != 0U, yaw_rate);
        line_follow_update_heading_sample(&f, o,
            (EncoderCounts){(uint16_t)left, (uint16_t)right},
            now, dt, start != 0U, (HeadingSample)imu_sample, heading);
        printf("%zu %u %u %u %u %u %.7g %.7g %.9g %.9g\\n",
               f.route.index,
               (unsigned)f.route.state,
               f.route.junctions_seen,
               (unsigned)f.route.failure,
               (unsigned)f.state,
               (unsigned)f.route.turn_approaching,
               f.left_target_cm_s,
               f.right_target_cm_s,
               f.odometry.distance_cm,
               f.odometry.heading_rad);
    }
    return ferror(stdin) ? 1 : 0;
}
`;
}

const firmware = resolveFirmwareDir();
const temp = mkdtempSync(join(tmpdir(), 'car-parity-'));
const server = await createServer({
  server: { middlewareMode: true },
  logLevel: 'error',
  cacheDir: '.vite-test-cache',
  optimizeDeps: { noDiscovery: true, include: [] },
});

try {
  const { LineFollowModel } = await server.ssrLoadModule('/src/sim/line_follow.ts');
  const { VehicleSimulator } = await server.ssrLoadModule('/src/sim/physics.ts');
  const { parseRouteTableC, DEFAULT_ROUTE_TABLE_C } = await server.ssrLoadModule(
    '/src/sim/route_parser.ts'
  );
  const { LineState, RouteState } = await server.ssrLoadModule('/src/sim/types.ts');
  const {
    getActiveTrackMap,
    setActiveTrackMap,
    setInterferenceEnabled,
    setLineWidthOverrideCm,
  } = await server.ssrLoadModule('/src/track/map_data.ts');

  setActiveTrackMap('blue_competition_v1');
  setLineWidthOverrideCm(null);
  setInterferenceEnabled(true);
  const activeMap = getActiveTrackMap();

  const tableSource = process.env.ROUTE_TABLE_C
    ? readFileSync(process.env.ROUTE_TABLE_C, 'utf8')
    : DEFAULT_ROUTE_TABLE_C;
  const parsed = parseRouteTableC(tableSource);

  // Verify parity on Scheme 0 (PRESET_ROUTE_ENABLED=0) and Scheme 1 (PRESET_ROUTE_ENABLED=1)
  const targetSchemes = parsed.schemes.filter((s) => s.id === 0 || s.id === 1);
  assert.equal(targetSchemes.length, 2, 'Scheme 0 and Scheme 1 must both exist');

  const cSources = [
    'src/steer_control.c',
    'src/esc.c',
    'src/fast_math.c',
    'src/line_follow.c',
    'src/route.c',
    'src/gray_sensor.c',
    'src/pid.c',
    'src/odometry.c',
    'src/braking_planner.c',
    'src/speed_control.c',
  ].map((p) => join(firmware, p));

  for (const scheme of targetSchemes) {
    const harnessPath = join(temp, `replay_harness_${scheme.id}.c`);
    const executable = join(temp, `controller_${scheme.id}`);
    writeFileSync(
      harnessPath,
      generateReplayHarnessC(scheme.steps, scheme.presetRouteEnabled)
    );

    const compile = spawnSync(
      'cc',
      [
        '-std=c11',
        '-Wall',
        '-Wextra',
        '-Wno-missing-field-initializers',
        '-Werror',
        '-pedantic',
        '-DHOST_UNIT_TEST',
        '-DGRAY_INVERT_ENABLED=0',
        `-DPRESET_ROUTE_ENABLED=${scheme.presetRouteEnabled ? 1 : 0}`,
        `-DESC_ENABLED=${scheme.defaultEscEnabled ? 1 : 0}`,
        '-DSPEED_PROFILE=1',
        '-DMPU6050_ENABLED=1',
        '-DPOSE_NAV_ENABLED=1',
        '-DSTEER_INNER_MODE=1',
        '-DROUTE_START_X_CM=0.0f',
        '-DROUTE_START_Y_CM=110.0f',
        '-DROUTE_START_HEADING_RAD=-1.57079632679f',
        '-I' + join(firmware, 'include'),
        harnessPath,
        ...cSources,
        '-lm',
        '-o',
        executable,
      ],
      { encoding: 'utf8' }
    );
    assert.equal(compile.status, 0, compile.stderr);

    const f = new LineFollowModel(scheme.steps, scheme.presetRouteEnabled);
    f.setEscEnabled(Boolean(scheme.defaultEscEnabled));
    f.setRepeatCount(1);
    const sim = new VehicleSimulator(f);

    const inputs = [];
    const expected = [];
    let lastYawValid = 0;
    let lastYawRate = 0;
    const origSetYaw = f.setImuYawRate.bind(f);
    f.setImuYawRate = (valid, rate) => {
      lastYawValid = valid ? 1 : 0;
      lastYawRate = rate;
      origSetYaw(valid, rate);
    };
    const origSample = f.updateHeadingSample.bind(f);
    f.updateHeadingSample = (o, c, now, dt, start, imuSample, heading) => {
      inputs.push(
        [
          now,
          dt,
          o.kind,
          o.raw_mask,
          o.line_mask,
          o.selected_mask,
          o.white_count,
          o.region_count,
          o.position,
          o.prefilter_mask ?? o.line_mask,
          o.seam_mask ?? 0,
          c.left,
          c.right,
          +start,
          imuSample,
          heading,
          lastYawValid,
          lastYawRate,
        ].join(' ')
      );
      origSample(o, c, now, dt, start, imuSample, heading);
      expected.push([
        f.route.index,
        f.route.state,
        f.route.junctions_seen,
        f.route.failure,
        f.state,
        f.left_target_cm_s,
        f.right_target_cm_s,
        f.odometry.distance_cm,
        f.odometry.heading_rad,
      ]);
    };

    sim.requestStart();
    let leftStart = false;
    for (let tick = 0; tick < 40000; tick++) {
      sim.step();
      if (scheme.presetRouteEnabled) {
        if (
          f.state === LineState.LINE_STOPPED ||
          f.route.state === RouteState.ROUTE_FINISHED
        ) {
          break;
        }
      } else {
        const distToStart = Math.hypot(
          sim.pose.x - activeMap.start_point.x,
          sim.pose.y - activeMap.start_point.y
        );
        if (distToStart > 50) leftStart = true;
        if (leftStart && f.odometry.distance_cm > 1750 && distToStart < 15.0) {
          break;
        }
        assert.notEqual(
          f.state,
          LineState.LINE_STOPPED,
          `Scheme 0 stopped unexpectedly at tick ${tick}`
        );
      }
    }

    if (scheme.presetRouteEnabled) {
      assert.equal(
        f.route.state,
        RouteState.ROUTE_FINISHED,
        `Scheme 1 must reach ROUTE_FINISHED, got ${RouteState[f.route.state]}`
      );
    }

    const result = spawnSync(executable, [], {
      input: inputs.join('\n') + '\n',
      encoding: 'utf8',
      maxBuffer: 128 * 1024 * 1024,
    });
    assert.equal(result.status, 0, result.stderr);
    const actual = result.stdout
      .trim()
      .split('\n')
      .map((row) => row.split(' ').map(Number));
    assert.equal(actual.length, expected.length);

    // Discrete FSM event sequence parity: (index, route_state, junctions_seen, failure, line_state)
    const extractEvents = (rows) => {
      const out = [];
      let prev = null;
      for (let i = 0; i < rows.length; i++) {
        const key = rows[i].slice(0, 5).join(',');
        if (key !== prev) {
          out.push({ key, tick: i });
          prev = key;
        }
      }
      return out;
    };

    const evA = extractEvents(actual);
    const evE = extractEvents(expected);
    assert.equal(
      evA.length,
      evE.length,
      `scheme ${scheme.id}: C has ${evA.length} FSM events vs TS ${evE.length} FSM events`
    );
    for (let i = 0; i < evA.length; i++) {
      assert.equal(
        evA[i].key,
        evE[i].key,
        `scheme ${scheme.id} event ${i} at tick ${evE[i].tick}: C=${evA[i].key}, TS=${evE[i].key}`
      );
      const skewTicks = Math.abs(evA[i].tick - evE[i].tick);
      assert.ok(
        skewTicks <= 2,
        `scheme ${scheme.id} event ${i} (${evE[i].key}) tick skew ${skewTicks} > 2`
      );
    }

    // Per-frame speed-target & odometry parity
    let maxSpeedError = 0;
    let totalSpeedError = 0;
    let outlierFrames = 0;
    let comparedFrames = 0;
    for (let i = 0; i < actual.length; i++) {
      if (actual[i].slice(0, 5).join(',') !== expected[i].slice(0, 5).join(',')) {
        continue;
      }
      comparedFrames++;
      for (let field = 5; field < 7; field++) {
        const error = Math.abs(actual[i][field] - expected[i][field]);
        maxSpeedError = Math.max(maxSpeedError, error);
        totalSpeedError += error;
        if (error >= 1.0) {
          outlierFrames++;
          assert.ok(
            error < 25.0,
            `scheme ${scheme.id} tick ${i} target error ${error}: C=${actual[i]}, TS=${expected[i]}`
          );
        }
      }
      assert.ok(
        Math.abs(actual[i][7] - expected[i][7]) < 0.5,
        `scheme ${scheme.id} odometry drift at tick ${i}: C=${actual[i][7]}, TS=${expected[i][7]}`
      );
      assert.ok(
        Math.abs(actual[i][8] - expected[i][8]) < 0.02,
        `scheme ${scheme.id} heading drift at tick ${i}: C=${actual[i][8]}, TS=${expected[i][8]}`
      );
    }

    const meanSpeedError = totalSpeedError / Math.max(comparedFrames * 2, 1);
    // A single 2 ms float32/float64 boundary tick during a 1000 cm/s^2 ramp yields ~36 wheel-frames at ~2 cm/s.
    assert.ok(
      outlierFrames <= 50,
      `scheme ${scheme.id}: ${outlierFrames} frames diverge >= 1.0 cm/s (limit 50)`
    );
    assert.ok(
      meanSpeedError < 0.05,
      `scheme ${scheme.id}: mean target error ${meanSpeedError.toFixed(6)} cm/s exceeds 0.05`
    );

    console.log(
      `PASS parity scheme ${scheme.id} (preset=${scheme.presetRouteEnabled ? 1 : 0}): ` +
        `${actual.length} frames, ${evA.length} identical FSM events, ` +
        `max target err=${maxSpeedError.toFixed(6)} cm/s (${outlierFrames} outlier frames), ` +
        `mean=${meanSpeedError.toFixed(6)} cm/s`
    );
  }

  // Verify C vs TS frame-for-frame parity on all 6 formal 2026 finals routes linking firmware src/route_table.c directly
  const finalsCases = [
    { mapId: 'finals_2026_a', schemeId: 1, label: 'Track A Grid 138' },
    { mapId: 'finals_2026_a', schemeId: 2, label: 'Track A Grid 349' },
    { mapId: 'finals_2026_a', schemeId: 3, label: 'Track A Grid 248' },
    { mapId: 'finals_2026_b', schemeId: 4, label: 'Track B Grid 138' },
    { mapId: 'finals_2026_b', schemeId: 5, label: 'Track B Grid 349' },
    { mapId: 'finals_2026_b', schemeId: 6, label: 'Track B Grid 248' },
  ];
  const finalsHarnessPath = join(temp, 'replay_finals_harness.c');
  writeFileSync(finalsHarnessPath, generateFirmwareRouteHarnessC());
  const fwRouteTableC = join(firmware, 'src', 'route_table.c');

  // Firmware de0a89e defaults to ESC_ENABLED=0 (no downforce)
  for (const escEnabled of [false]) {
  for (const fc of finalsCases) {
    setActiveTrackMap(fc.mapId);
    setLineWidthOverrideCm(null);
    setInterferenceEnabled(false);
    const fmap = getActiveTrackMap();
    const fParsed = parseRouteTableC(fmap.recommended_route_c);
    const fScheme = fParsed.schemes.find((s) => s.id === fc.schemeId);
    assert.ok(fScheme && fScheme.steps.length === 37, `Finals scheme ${fc.schemeId} missing`);

    const executable = join(temp, `controller_finals_${fc.schemeId}_esc${escEnabled ? 1 : 0}`);
    const compile = spawnSync(
      'cc',
      [
        '-std=c11',
        '-Wall',
        '-Wextra',
        '-Wno-missing-field-initializers',
        '-Werror',
        '-pedantic',
        '-DHOST_UNIT_TEST',
        '-DGRAY_INVERT_ENABLED=0',
        '-DPRESET_ROUTE_ENABLED=1',
        `-DROUTE_SCHEME_SELECT=${fc.schemeId}`,
        `-DESC_ENABLED=${escEnabled ? 1 : 0}`,
        '-DSPEED_PROFILE=1',
        '-DMPU6050_ENABLED=1',
        '-DPOSE_NAV_ENABLED=1',
        '-DSTEER_INNER_MODE=1',
        '-I' + join(firmware, 'include'),
        finalsHarnessPath,
        fwRouteTableC,
        ...cSources,
        '-lm',
        '-o',
        executable,
      ],
      { encoding: 'utf8' }
    );
    assert.equal(compile.status, 0, compile.stderr);

    const f = new LineFollowModel(fScheme.steps, true);
    f.route.start_x_cm = fmap.start_point.x;
    f.route.start_y_cm = fmap.start_point.y;
    f.route.start_heading_rad = fmap.start_heading_rad;
    f.setEscEnabled(escEnabled);
    f.setRepeatCount(1);
    const sim = new VehicleSimulator(f);

    const inputs = [];
    const expected = [];
    let lastYawValid = 0;
    let lastYawRate = 0;
    const origSetYaw = f.setImuYawRate.bind(f);
    f.setImuYawRate = (valid, rate) => {
      lastYawValid = valid ? 1 : 0;
      lastYawRate = rate;
      origSetYaw(valid, rate);
    };
    const origSample = f.updateHeadingSample.bind(f);
    f.updateHeadingSample = (o, c, now, dt, start, imuSample, heading) => {
      inputs.push(
        [
          now, dt, o.kind, o.raw_mask, o.line_mask, o.selected_mask,
          o.white_count, o.region_count, o.position,
          o.prefilter_mask ?? o.line_mask, o.seam_mask ?? 0,
          c.left, c.right, +start, imuSample, heading, lastYawValid, lastYawRate,
        ].join(' ')
      );
      origSample(o, c, now, dt, start, imuSample, heading);
      expected.push([
        f.route.index, f.route.state, f.route.junctions_seen,
        f.route.failure, f.state, f.route.turn_approaching ? 1 : 0,
        f.left_target_cm_s, f.right_target_cm_s,
        f.odometry.distance_cm, f.odometry.heading_rad,
      ]);
    };

    sim.requestStart();
    for (let tick = 0; tick < 60000; tick++) {
      sim.step();
      if (f.state === LineState.LINE_STOPPED || f.route.state === RouteState.ROUTE_FINISHED) {
        break;
      }
    }
    assert.equal(
      f.route.state,
      RouteState.ROUTE_FINISHED,
      `Finals ${fc.label} (S${fc.schemeId}) must reach ROUTE_FINISHED, got ${RouteState[f.route.state]}`
    );

    const result = spawnSync(executable, [], {
      input: inputs.join('\n') + '\n',
      encoding: 'utf8',
      maxBuffer: 128 * 1024 * 1024,
    });
    assert.equal(result.status, 0, result.stderr);
    const actual = result.stdout
      .trim()
      .split('\n')
      .map((row) => row.split(' ').map(Number));
    assert.equal(actual.length, expected.length);

    const extractEvents = (rows) => {
      const out = [];
      let prev = null;
      for (let i = 0; i < rows.length; i++) {
        const key = rows[i].slice(0, 6).join(',');
        if (key !== prev) {
          out.push({ key, tick: i });
          prev = key;
        }
      }
      return out;
    };
    const evA = extractEvents(actual);
    const evE = extractEvents(expected);
    assert.equal(
      evA.length,
      evE.length,
      `finals S${fc.schemeId}: C has ${evA.length} FSM events vs TS ${evE.length} FSM events`
    );
    for (let i = 0; i < evA.length; i++) {
      assert.equal(
        evA[i].key,
        evE[i].key,
        `finals S${fc.schemeId} event ${i} at tick ${evE[i].tick}: C=${evA[i].key}, TS=${evE[i].key}`
      );
      assert.ok(
        Math.abs(evA[i].tick - evE[i].tick) <= 2,
        `finals S${fc.schemeId} event ${i} (${evE[i].key}) tick skew > 2`
      );
    }

    let maxSpeedError = 0;
    let totalSpeedError = 0;
    let outlierFrames = 0;
    let comparedFrames = 0;
    for (let i = 0; i < actual.length; i++) {
      if (actual[i].slice(0, 6).join(',') !== expected[i].slice(0, 6).join(',')) {
        continue;
      }
      comparedFrames++;
      for (let field = 6; field < 8; field++) {
        const error = Math.abs(actual[i][field] - expected[i][field]);
        maxSpeedError = Math.max(maxSpeedError, error);
        totalSpeedError += error;
        if (error >= 1.0) {
          outlierFrames++;
          assert.ok(
            error < 25.0,
            `finals S${fc.schemeId} tick ${i} target error ${error}: C=${actual[i]}, TS=${expected[i]}`
          );
        }
      }
      assert.ok(Math.abs(actual[i][8] - expected[i][8]) < 0.5);
      assert.ok(Math.abs(actual[i][9] - expected[i][9]) < 0.02);
    }
    const meanSpeedError = totalSpeedError / Math.max(comparedFrames * 2, 1);
    assert.ok(outlierFrames <= 10, `finals S${fc.schemeId}: ${outlierFrames} outlier frames > 10`);
    assert.ok(meanSpeedError < 0.05, `finals S${fc.schemeId}: mean err ${meanSpeedError} >= 0.05`);

    console.log(
      `PASS parity finals S${fc.schemeId} (${fc.label}, ESC=${escEnabled ? 1 : 0}): ` +
        `${actual.length} frames, ${evA.length} identical FSM events, ` +
        `max target err=${maxSpeedError.toFixed(6)} cm/s (${outlierFrames} outlier frames), ` +
        `mean=${meanSpeedError.toFixed(6)} cm/s`
    );
  }
  }
} finally {
  await server.close();
  rmSync(temp, { recursive: true, force: true });
}
