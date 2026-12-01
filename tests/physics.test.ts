import assert from 'node:assert/strict';
import { advanceWheel, VehicleSimulator } from '../src/sim/physics';
import { LineFollowModel } from '../src/sim/line_follow';
import {
  CONTROL_PERIOD_S,
  MOTOR_MAX_ACCEL_CM_S2,
  MOTOR_MAX_DECEL_CM_S2,
  WHEEL_TRACK_CM,
} from '../src/sim/config';
import { Action, LineState, LineStopReason } from '../src/sim/types';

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

console.log(
  'PASS: 500Hz finite drive/coast/brake inertia, encoder/pose consistency, bump impulse and gray bus fault'
);
