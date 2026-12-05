import { LineFollowModel } from '../../src/sim/line_follow';
import { VehicleSimulator } from '../../src/sim/physics';
import type { PhysicsParams } from '../../src/sim/vehicle_dynamics';
import { getActiveTrackMap, setActiveTrackMap, setInterferenceEnabled, setLineWidthOverrideCm } from '../../src/track/map_data';
import { buildGalleryCourse, type GalleryCase, type GalleryCourse } from '../../src/track/curve_gallery';
import { LineState, LineStopReason, SteerInnerMode } from '../../src/sim/types';

export interface GalleryRunResult {
  id: string;
  passed: boolean;
  time_s: number;
  reason: string;
  max_speed: number;
  slip_steps: number;
  slip_entries: number;
  feature_length_cm: number;
}

export interface GalleryRunOptions {
  profile?: number;
  esc?: boolean;
  physics?: Partial<PhysicsParams>;
  maxTimeS?: number;
  innerMode?: SteerInnerMode;
}

const courseCache = new Map<string, GalleryCourse>();

export function courseFor(c: GalleryCase): GalleryCourse {
  let course = courseCache.get(c.id);
  if (!course) {
    course = buildGalleryCourse(`gallery_${c.id}`, c.name, c.feature);
    courseCache.set(c.id, course);
  }
  return course;
}

export function runGalleryCase(c: GalleryCase, opts: GalleryRunOptions = {}): GalleryRunResult {
  const prevMapId = getActiveTrackMap().id;
  const course = courseFor(c);
  setActiveTrackMap(course.map);
  setLineWidthOverrideCm(null);
  setInterferenceEnabled(true);
  try {
  const f = new LineFollowModel([], false);
  f.setInnerMode(opts.innerMode ?? SteerInnerMode.STEER_INNER_LADRC);
  f.setEscEnabled(opts.esc ?? false);
  const anyF = f as unknown as { setSpeedProfile?: (p: number) => void };
  if (opts.profile !== undefined && anyF.setSpeedProfile) anyF.setSpeedProfile(opts.profile);
  const sim = new VehicleSimulator(f, opts.physics);
  sim.requestStart();
  const { p1, heading } = course.exit;
  const ex = Math.cos(heading);
  const ey = Math.sin(heading);
  const maxSteps = Math.round((opts.maxTimeS ?? 25) / 0.002);
  let maxSpeed = 0;
  for (let i = 0; i < maxSteps; i++) {
    sim.step();
    maxSpeed = Math.max(maxSpeed, sim.actual_left_speed, sim.actual_right_speed);
    const dx = sim.pose.x - p1.x;
    const dy = sim.pose.y - p1.y;
    const along = dx * ex + dy * ey;
    const lateral = -dx * ey + dy * ex;
    if (along >= course.finish_along_cm && Math.abs(lateral) < 6.0 && f.state !== LineState.LINE_STOPPED) {
      return {
        id: c.id,
        passed: true,
        time_s: sim.sim_time_ms / 1000,
        reason: 'finished',
        max_speed: maxSpeed,
        slip_steps: sim.chassis.telemetry.slip_steps,
        slip_entries: sim.chassis.telemetry.slip_entries,
        feature_length_cm: course.feature_length_cm,
      };
    }
    if (f.state === LineState.LINE_STOPPED) {
      return {
        id: c.id,
        passed: false,
        time_s: sim.sim_time_ms / 1000,
        reason: LineStopReason[f.stop_reason],
        max_speed: maxSpeed,
        slip_steps: sim.chassis.telemetry.slip_steps,
        slip_entries: sim.chassis.telemetry.slip_entries,
        feature_length_cm: course.feature_length_cm,
      };
    }
  }
  return {
    id: c.id,
    passed: false,
    time_s: sim.sim_time_ms / 1000,
    reason: 'timeout',
    max_speed: maxSpeed,
    slip_steps: sim.chassis.telemetry.slip_steps,
    slip_entries: sim.chassis.telemetry.slip_entries,
    feature_length_cm: course.feature_length_cm,
  };
  } finally {
    setActiveTrackMap(prevMapId);
  }
}
