import assert from 'node:assert/strict';
import { LineFollowModel } from '../src/sim/line_follow';
import { VehicleSimulator } from '../src/sim/physics';
import { parseRouteTableC, DEFAULT_ROUTE_TABLE_C } from '../src/sim/route_parser';
import { getActiveTrackMap, setActiveTrackMap } from '../src/track/map_data';
import { CONTROL_PERIOD_MS, CONTROL_PERIOD_S, LINE_CONFIRM_SAMPLES } from '../src/sim/config';
import { LineState } from '../src/sim/types';

const prevMapId = getActiveTrackMap().id;
setActiveTrackMap('blue_competition_v1');
try {
const parsed = parseRouteTableC(DEFAULT_ROUTE_TABLE_C);
const scheme1 = parsed.schemes.find((s) => s.id === 1)!;
const follow = new LineFollowModel(scheme1.steps, false);
const sim = new VehicleSimulator(follow);
const tick = () => sim.step(CONTROL_PERIOD_S);
const reset = () => {
  follow.init(scheme1.steps, undefined, false);
  sim.reset();
};

// A single click must start the controller after its actual sample confirmation.
sim.requestStart();
for (let i = 0; i < LINE_CONFIRM_SAMPLES - 1; i++) {
  tick();
  assert.equal(follow.state, LineState.LINE_IDLE);
  assert.equal(follow.command.standby, false);
}
tick();
assert.equal(follow.state, LineState.LINE_TRACKING);
for (let i = 0; i < 200; i++) tick();
const active = getActiveTrackMap();
const forwardMove =
  (sim.pose.x - active.start_point.x) * Math.cos(active.start_heading_rad) +
  (sim.pose.y - active.start_point.y) * Math.sin(active.start_heading_rad);
assert.ok(forwardMove > 1.0, `Expected forward movement > 1 cm, got ${forwardMove}`);
assert.ok(follow.odometry.distance_cm > 1.0);
assert.ok(sim.actual_left_speed > 0 && sim.actual_right_speed > 0);
console.log(`PASS: one START moves the car ${forwardMove.toFixed(1)} cm after 0.4 s at 500 Hz`);

// Pause is no ticks. A second play request must continue the existing progress.
const previousTime = sim.sim_time_ms;
const previousDistance = follow.odometry.distance_cm;
sim.requestStart();
tick();
assert.equal(sim.sim_time_ms, previousTime + CONTROL_PERIOD_MS);
assert.ok(follow.odometry.distance_cm >= previousDistance);
console.log('PASS: pause / continue preserves controller progress');

// The UI single-step path must warm up without resetting its pending request.
reset();
for (let i = 0; i < LINE_CONFIRM_SAMPLES; i++) {
  sim.requestStart();
  tick();
  assert.equal(sim.sim_time_ms, (i + 1) * CONTROL_PERIOD_MS);
}
assert.equal(follow.state, LineState.LINE_TRACKING);
console.log('PASS: single-step advances exactly 2 ms and starts after confirmation');

// Playing after idle samples must also start, regardless of elapsed time.
reset();
tick();
tick();
sim.requestStart();
for (let i = 0; i < LINE_CONFIRM_SAMPLES; i++) tick();
assert.equal(follow.state, LineState.LINE_TRACKING);
console.log('PASS: START works after time has already advanced in idle');

// Reset must cancel a pending request and allow an explicit new START.
reset();
sim.requestStart();
tick();
reset();
for (let i = 0; i < 10; i++) tick();
assert.equal(follow.state, LineState.LINE_IDLE);
sim.requestStart();
for (let i = 0; i < LINE_CONFIRM_SAMPLES; i++) tick();
assert.equal(follow.state, LineState.LINE_TRACKING);
console.log('PASS: reset cancels stale START and a new click starts normally');

// No-line rejection must stay rejected; a later line must not auto-start.
reset();
sim.reset({ x: -50, y: -50 });
sim.requestStart();
for (let i = 0; i < 10; i++) tick();
assert.equal(follow.state, LineState.LINE_IDLE);
assert.equal(follow.command.standby, false);
sim.pose.x = active.start_point.x;
sim.pose.y = active.start_point.y;
sim.pose.heading = active.start_heading_rad;
for (let i = 0; i < 10; i++) tick();
assert.equal(follow.state, LineState.LINE_IDLE);
sim.requestStart();
for (let i = 0; i < LINE_CONFIRM_SAMPLES; i++) tick();
assert.equal(follow.state, LineState.LINE_TRACKING);
console.log('PASS: stable-line guard remains enforced; rejected START is not retried');
} finally {
  setActiveTrackMap(prevMapId);
}
