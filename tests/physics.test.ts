import assert from 'node:assert/strict';
import { advanceWheel, VehicleSimulator } from '../src/sim/physics';
import { LineFollowModel } from '../src/sim/line_follow';
import {
  CONTROL_PERIOD_S,
  MOTOR_MAX_ACCEL_CM_S2,
  MOTOR_MAX_DECEL_CM_S2,
  WHEEL_TRACK_CM,
  SPEED_PROFILE_STABLE,
  SPEED_PROFILE_FAST,
  SPEED_PROFILE_EXTREME,
  speedProfileParams,
} from '../src/sim/config';
import { Action, LineState, LineStopReason } from '../src/sim/types';
import {
  ChassisDynamics,
  DEFAULT_PHYSICS_PARAMS,
  normalizePhysicsParams,
  PhysicsEnvironment,
} from '../src/sim/vehicle_dynamics';
import { curveGalleryCases } from '../src/track/curve_gallery';
import { runGalleryCase } from './lib/gallery_runner';

// Electrical stop is not a mechanical stop. A 100 cm/s rolling vehicle
// must continue moving; coast and single-wheel short brake are distinct.
for (const dt of [0.001, 0.002, 0.005, 0.01]) {
  let coast = 100;
  let brake = 100;
  let dCoast = 0;
  let dBrake = 0;
  for (let i = 0; i < Math.round(0.5 / dt); i++) {
    const c = advanceWheel(coast, 0, false, dt);
    const b = advanceWheel(brake, 0, true, dt);
    assert.ok(c > 0 && c <= coast && b <= brake);
    assert.ok(coast - c <= MOTOR_MAX_DECEL_CM_S2 * dt + 1e-9);
    dCoast += (coast + c) * 0.5 * dt;
    dBrake += (brake + b) * 0.5 * dt;
    coast = c;
    brake = b;
  }
  assert.ok(dCoast > 20 && dCoast > dBrake);
  assert.ok(advanceWheel(0, 500, true, dt) <= MOTOR_MAX_ACCEL_CM_S2 * dt + 1e-9);
}

// Use fixed driver outputs to exercise the real 500 Hz encoder + pose integration,
// independent of any route/controller success assumptions.
const f = new LineFollowModel([
  {
    segment_length_cm: 0,
    junction_count: 1,
    action: Action.STOP,
    cruise_speed: 60,
    turn_speed: 16,
    angle_deg: 0,
    corner_arc_enabled: false,
    turn_approach_cm: 0,
  },
]);
const s = new VehicleSimulator(f);
f.update = () => {};
s.actual_left_speed = 100;
s.actual_right_speed = 100;
f.command = {
  left_pwm: 0,
  right_pwm: 0,
  left_forward: true,
  right_forward: true,
  standby: false,
};
const start = { ...s.pose };
s.step();
assert.ok(
  s.actual_left_speed > 99 && s.actual_right_speed > 99,
  'stop cannot zero physical velocity at 500 Hz'
);
assert.ok(Math.hypot(s.pose.x - start.x, s.pose.y - start.y) > 0.19);
assert.ok(
  s.encoder_counts.left !== 0 && s.encoder_counts.right !== 0,
  'coasting still produces encoder pulses'
);
const before = { ...s.pose };
const lv = s.actual_left_speed;
const rv = s.actual_right_speed;
f.command = {
  left_pwm: 0,
  right_pwm: 20,
  left_forward: true,
  right_forward: true,
  standby: true,
};
s.step();
const expected =
  ((lv + s.actual_left_speed - (rv + s.actual_right_speed)) *
    0.5 *
    CONTROL_PERIOD_S) /
  WHEEL_TRACK_CM;
assert.ok(Math.abs(s.pose.heading - before.heading - expected) < 1e-12);
assert.ok(
  Math.hypot(s.pose.x - before.x, s.pose.y - before.y) > 0.18,
  'steering keeps forward momentum'
);

// Bump impulse injection & gray bus fault injection
s.reset();
assert.equal(s.actual_left_speed, 0);
assert.equal(s.actual_right_speed, 0);
s.injectBumpImpulse(4.5, 10);
s.step();
assert.ok(
  Math.abs(s.actual_yaw_rate_rad_s - 4.5) < 0.2,
  `expected bump yaw rate ~4.5 rad/s, got ${s.actual_yaw_rate_rad_s}`
);

const fFault = new LineFollowModel([], false);
const sFault = new VehicleSimulator(fFault);
sFault.requestStart();
for (let i = 0; i < 10; i++) sFault.step();
assert.equal(fFault.state, LineState.LINE_TRACKING);
sFault.setGrayBusOk(false);
for (let i = 0; i < 150 && fFault.state !== LineState.LINE_STOPPED; i++) {
  sFault.step();
}
assert.equal(fFault.state, LineState.LINE_STOPPED);
assert.equal(fFault.stop_reason, LineStopReason.LINE_STOP_FAULT);
assert.ok(fFault.gray_fault_count >= 3);

// Rigid-body Coulomb friction, downforce 1..5N, mass 200g & seeded fluctuation
{
  assert.equal(DEFAULT_PHYSICS_PARAMS.mass_kg, 0.2);
  assert.equal(DEFAULT_PHYSICS_PARAMS.downforce_min_n, 1.0);
  assert.equal(DEFAULT_PHYSICS_PARAMS.downforce_max_n, 5.0);
  assert.equal(DEFAULT_PHYSICS_PARAMS.mu_static, 0.75);
  assert.equal(DEFAULT_PHYSICS_PARAMS.mu_kinetic, 0.55);

  // Normalization clamps mu_kinetic <= mu_static and downforce_min <= downforce_max
  const norm = normalizePhysicsParams({
    mu_static: 0.4,
    mu_kinetic: 0.9,
    downforce_min_n: 4.0,
    downforce_max_n: 2.0,
    mass_kg: Number.NaN,
  });
  assert.equal(norm.mu_static, 0.4);
  assert.equal(norm.mu_kinetic, 0.4);
  assert.equal(norm.downforce_min_n, 4.0);
  assert.equal(norm.downforce_max_n, 4.0);
  assert.equal(norm.mass_kg, 0.2);

  // Seeded fluctuation reproducibility vs variation across seeds
  const envA = new PhysicsEnvironment(
    normalizePhysicsParams({ fluctuation_enabled: true, fluct_seed: 42 })
  );
  const envB = new PhysicsEnvironment(
    normalizePhysicsParams({ fluctuation_enabled: true, fluct_seed: 42 })
  );
  const envC = new PhysicsEnvironment(
    normalizePhysicsParams({ fluctuation_enabled: true, fluct_seed: 99 })
  );
  assert.equal(envA.massKg(), envB.massKg());
  assert.notEqual(envA.massKg(), envC.massKg());
  assert.equal(envA.muScale(120, 45), envB.muScale(120, 45));
  assert.notEqual(envA.muScale(120, 45), envC.muScale(120, 45));
  const fA = envA.step(0.002, 0.85);
  const fB = envB.step(0.002, 0.85);
  assert.equal(fA, fB);
  assert.equal(envA.last_mu_scale, envA.muScale(120, 45));

  // Mid-run setPhysicsParams preserves live fan downforce instead of zeroing it
  for (let i = 0; i < 60; i++) envA.step(0.002, 0.85);
  const liveDf = envA.last_downforce_n;
  assert.ok(liveDf > 2.0, `expected built-up downforce > 2N, got ${liveDf}`);
  envA.updateParams(normalizePhysicsParams({ ...envA.params, mass_kg: 0.25 }));
  assert.ok(
    Math.abs(envA.last_downforce_n - liveDf) < 1e-6,
    `updating mass mid-run must preserve live downforce (${liveDf} -> ${envA.last_downforce_n})`
  );

  // High lateral acceleration breaks static friction at 0N downforce, sticks at 5N downforce
  const dynLow = new ChassisDynamics();
  const envLow = new PhysicsEnvironment(
    normalizePhysicsParams({ downforce_source: 'fixed', downforce_fixed_n: 0 })
  );
  const poseLow = { x: 0, y: 0, heading: 0 };
  dynLow.advance(poseLow, envLow.params, envLow, 180, 180, 60, 60, 0.002, 0.0, 0);
  assert.equal(dynLow.telemetry.sliding, true, '0N downforce must slip under extreme lateral accel');
  assert.ok(dynLow.telemetry.grip_usage >= 1.0, 'SLIP telemetry grip_usage must remain >= 1.0');

  const dynHigh = new ChassisDynamics();
  const envHigh = new PhysicsEnvironment(
    normalizePhysicsParams({ downforce_source: 'fixed', downforce_fixed_n: 5.0 })
  );
  const poseHigh = { x: 0, y: 0, heading: 0 };
  dynHigh.advance(poseHigh, envHigh.params, envHigh, 180, 180, 60, 60, 0.002, 5.0, 0);
  assert.equal(dynHigh.telemetry.sliding, false, '5N downforce must hold static grip');
}

// Speed profiles (STABLE / FAST / EXTREME) & curve gallery spot-check under fluctuation
{
  const p1 = speedProfileParams(SPEED_PROFILE_STABLE, true);
  const p2 = speedProfileParams(SPEED_PROFILE_FAST, true);
  const p3 = speedProfileParams(SPEED_PROFILE_EXTREME, true);
  assert.ok(p1.line_speed_cm_s < p2.line_speed_cm_s && p2.line_speed_cm_s < p3.line_speed_cm_s);
  assert.ok(p1.lat_accel_cm_s2 < p2.lat_accel_cm_s2 && p2.lat_accel_cm_s2 < p3.lat_accel_cm_s2);

  const cases = curveGalleryCases();
  const findCase = (id: string) => {
    const c = cases.find((x) => x.id === id);
    assert.ok(c, `missing gallery case ${id}`);
    return c!;
  };
  const fluct = { model: 'friction' as const, fluctuation_enabled: true, fluct_seed: 1001 };
  // STABLE passes tight arc, sharp 90° and acute 135° even with worst-case 1N downforce + fluctuation
  for (const id of ['arc90_r10_R', 'corner90_L', 'corner135_R', 's_r18_R']) {
    const r = runGalleryCase(findCase(id), {
      profile: SPEED_PROFILE_STABLE,
      esc: true,
      physics: { ...fluct, downforce_source: 'fixed', downforce_fixed_n: 1.0 },
    });
    assert.equal(r.passed, true, `STABLE must pass ${id} at 1N downforce, got ${r.reason}`);
  }
  // FAST & EXTREME are strictly faster than STABLE on smooth arcs (including R20)
  for (const arcId of ['arc90_r50_R', 'arc90_r30_R', 'arc90_r20_R']) {
    const rArc1 = runGalleryCase(findCase(arcId), { profile: SPEED_PROFILE_STABLE, esc: true, physics: fluct });
    const rArc2 = runGalleryCase(findCase(arcId), { profile: SPEED_PROFILE_FAST, esc: true, physics: fluct });
    const rArc3 = runGalleryCase(findCase(arcId), { profile: SPEED_PROFILE_EXTREME, esc: true, physics: fluct });
    assert.ok(rArc1.passed && rArc2.passed && rArc3.passed, `${arcId} must pass all 3 profiles`);
    assert.ok(rArc3.time_s < rArc2.time_s && rArc2.time_s < rArc1.time_s, `${arcId} timing must be EXTREME < FAST < STABLE`);
  }
}

console.log(
  'PASS: 500Hz finite drive/coast/brake inertia, Coulomb friction/downforce/fluctuation, speed profiles and curve gallery'
);
