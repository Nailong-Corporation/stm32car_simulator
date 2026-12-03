import { LineFollowModel } from './line_follow';
import { graySensorUpdate, GraySensorModel } from './gray_sensor';
import {
  getActiveTrackMap,
  isWhiteAt,
  type Point2D,
} from '../track/map_data';
import {
  CONTROL_PERIOD_S,
  LINE_CONFIRM_SAMPLES,
  GRAY_CHANNEL_COUNT,
  GRAY_FORWARD_OFFSET_CM,
  GRAY_SENSOR_PITCH_CM,
  WHEEL_TRACK_CM,
  VEHICLE_MAX_SPEED_CM_S,
  MOTOR_RESPONSE_TAU_S,
  MOTOR_COAST_TAU_S,
  MOTOR_BRAKE_TAU_S,
  MOTOR_MAX_ACCEL_CM_S2,
  MOTOR_MAX_DECEL_CM_S2,
  MOTOR_REVERSE_BRAKE_DECEL_CM_S2,
} from './config';
import { LineState, type EncoderCounts, type GrayObservation } from './types';
import {
  ChassisDynamics,
  DEFAULT_PHYSICS_PARAMS,
  normalizePhysicsParams,
  PhysicsEnvironment,
  type PhysicsParams,
} from './vehicle_dynamics';

export interface CarPose {
  x: number;          // cm
  y: number;          // cm
  heading: number;    // rad (standard 2D: 0 = +x East, PI/2 = +y South, -PI/2 = -y North)
}

export interface SensorPoint {
  index: number;
  x: number;
  y: number;
  active: boolean;
}

/** Lumped wheel + chassis inertia under rolling contact, all units cm/s.
 *  `reverse` selects the negative-PWM branch: the H-bridge torque opposes the
 *  current motion, so the wheel is pulled towards the (negative) free-run speed
 *  of the command, limited by grip/current (MOTOR_REVERSE_BRAKE_DECEL_CM_S2) and
 *  floored at zero. A reverse command can never spin the wheel backwards. */
export function advanceWheel(
  speed: number,
  pwmFreeSpeed: number,
  enabled: boolean,
  dt: number,
  reverse = false,
  maxDecel = MOTOR_MAX_DECEL_CM_S2
): number {
  if (reverse && enabled) {
    const decel = MOTOR_REVERSE_BRAKE_DECEL_CM_S2 * dt;
    const change = (pwmFreeSpeed - speed) * (1 - Math.exp(-dt / MOTOR_RESPONSE_TAU_S));
    return Math.max(0, speed + Math.max(-decel, Math.min(0.0, change)));
  }
  const tau = !enabled
    ? MOTOR_COAST_TAU_S
    : pwmFreeSpeed === 0
    ? MOTOR_BRAKE_TAU_S
    : MOTOR_RESPONSE_TAU_S;
  const equilibrium = enabled ? pwmFreeSpeed : 0;
  const change = (equilibrium - speed) * (1 - Math.exp(-dt / tau));
  const limit = (change >= 0 ? MOTOR_MAX_ACCEL_CM_S2 : maxDecel) * dt;
  return Math.max(0, speed + Math.max(-limit, Math.min(limit, change)));
}

export class VehicleSimulator {
  public pose: CarPose = {
    x: 0,
    y: 0,
    heading: 0,
  };

  public actual_left_speed = 0;   // cm/s
  public actual_right_speed = 0;  // cm/s
  public actual_yaw_rate_rad_s = 0; // rad/s (zero-lag chassis yaw rate, clockwise positive)
  public encoder_counts: EncoderCounts = { left: 0, right: 0 };
  private left_tick_accum = 0;
  private right_tick_accum = 0;
  private startupSamplesRemaining = 0;
  public raw_sensor_mask = 0;
  public sensor_points: SensorPoint[] = [];

  public gray_bus_ok = true;
  private bump_yaw_rate_rad_s = 0;
  private bump_remaining_s = 0;

  public follow: LineFollowModel;
  public gray_sensor: GraySensorModel = new GraySensorModel();

  public sensor_pitch_cm = GRAY_SENSOR_PITCH_CM; // 0.8 cm (12.0 cm total span for 16ch)
  public sim_time_s = 0;
  public sim_time_ms = 0;
  public trajectory: Point2D[] = [];
  public max_trajectory_points = 8000;

  /** Physical plant: mass, downforce, tyre friction and their fluctuation. */
  public physics: PhysicsParams = normalizePhysicsParams(DEFAULT_PHYSICS_PARAMS);
  public environment: PhysicsEnvironment = new PhysicsEnvironment(this.physics);
  public chassis: ChassisDynamics = new ChassisDynamics();

  constructor(follow: LineFollowModel, physics?: Partial<PhysicsParams>) {
    this.follow = follow;
    if (physics) {
      this.physics = normalizePhysicsParams({ ...DEFAULT_PHYSICS_PARAMS, ...physics });
      this.environment = new PhysicsEnvironment(this.physics);
    }
    this.reset();
  }

  /** Update (part of) the physical parameters; takes effect immediately without zeroing live downforce. */
  public setPhysicsParams(patch: Partial<PhysicsParams>): PhysicsParams {
    this.physics = normalizePhysicsParams({ ...this.physics, ...patch });
    this.environment.updateParams(this.physics);
    return this.physics;
  }

  public reset(pose?: Partial<CarPose>): void {
    const activeMap = getActiveTrackMap();
    this.pose = {
      x: pose?.x ?? activeMap.start_point.x,
      y: pose?.y ?? activeMap.start_point.y,
      heading: pose?.heading ?? activeMap.start_heading_rad,
    };
    this.actual_left_speed = 0;
    this.actual_right_speed = 0;
    this.actual_yaw_rate_rad_s = 0;
    this.left_tick_accum = 0;
    this.right_tick_accum = 0;
    this.startupSamplesRemaining = 0;
    this.encoder_counts = { left: 0, right: 0 };
    this.raw_sensor_mask = 0;
    this.gray_bus_ok = true;
    this.bump_yaw_rate_rad_s = 0;
    this.bump_remaining_s = 0;
    this.sim_time_s = 0;
    this.sim_time_ms = 0;
    this.trajectory = [{ x: this.pose.x, y: this.pose.y }];
    this.environment.params = this.physics;
    this.environment.reset();
    this.chassis.reset();
    this.follow.setGrayHealth(true);
    this.gray_sensor.reset();
    this.updateSensors();
  }

  /** Inject a lateral/speed-bump yaw-rate impulse (rad/s) for durationMs milliseconds. */
  public injectBumpImpulse(yawKickRadS: number, durationMs: number): void {
    if (
      !Number.isFinite(yawKickRadS) ||
      !Number.isFinite(durationMs) ||
      durationMs <= 0
    ) {
      this.bump_yaw_rate_rad_s = 0;
      this.bump_remaining_s = 0;
      return;
    }
    this.bump_yaw_rate_rad_s = yawKickRadS;
    this.bump_remaining_s = durationMs / 1000.0;
  }

  /** Fault injection for grayscale sensor I2C/USART bus health. */
  public setGrayBusOk(ok: boolean): void {
    this.gray_bus_ok = ok;
    this.follow.setGrayHealth(ok);
  }

  public updateSensors(): number {
    const fx = Math.cos(this.pose.heading);
    const fy = Math.sin(this.pose.heading);

    // Front sensor array center (17.0 cm ahead of rear axle)
    const cx = this.pose.x + GRAY_FORWARD_OFFSET_CM * fx;
    const cy = this.pose.y + GRAY_FORWARD_OFFSET_CM * fy;

    // Lateral rightward vector (perpendicular to heading)
    const lx = -fy;
    const ly = fx;

    let mask = 0;
    this.sensor_points = [];
    const halfIdx = 0.5 * (GRAY_CHANNEL_COUNT - 1);

    for (let i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
      // S0 is leftmost (-halfIdx), S_{N-1} is rightmost (+halfIdx)
      const offset = (i - halfIdx) * this.sensor_pitch_cm;
      const sx = cx + offset * lx;
      const sy = cy + offset * ly;

      const onLine = isWhiteAt(sx, sy);
      if (onLine) {
        mask |= 1 << i;
      }

      this.sensor_points.push({
        index: i,
        x: sx,
        y: sy,
        active: onLine,
      });
    }

    this.raw_sensor_mask = mask;
    return mask;
  }

  /** One user START: sample the line first, then submit a single controller request. */
  public requestStart(): void {
    if (
      (this.follow.state === LineState.LINE_IDLE ||
        this.follow.state === LineState.LINE_STOPPED) &&
      this.startupSamplesRemaining === 0
    ) {
      this.startupSamplesRemaining = LINE_CONFIRM_SAMPLES;
    }
  }

  public step(dt = CONTROL_PERIOD_S, start_request = false): void {
    this.sim_time_s += dt;
    this.sim_time_ms += Math.round(dt * 1000);

    // 1. Sample track under the optical sensor bar
    const raw_mask = this.updateSensors();

    // 2. Filter & classify gray sensors through STM32 algorithm
    const obs: GrayObservation = graySensorUpdate(
      this.gray_sensor,
      raw_mask,
      this.follow.haveRecentPosition(this.sim_time_ms),
      this.follow.reliable_position
    );

    // 3. Compute relative heading for STM32 algorithm (0 at start, clockwise positive)
    const activeMap = getActiveTrackMap();
    const relative_heading_rad = this.pose.heading - activeMap.start_heading_rad;

    if (start_request) this.startupSamplesRemaining = 0;
    if (this.startupSamplesRemaining > 0) {
      this.startupSamplesRemaining--;
      start_request = this.startupSamplesRemaining === 0;
    }

    // 4. Feed runtime gray bus health & zero-lag gyro yaw-rate, then run STM32 control loop
    this.follow.setGrayHealth(this.gray_bus_ok);
    this.follow.setImuYawRate(true, this.actual_yaw_rate_rad_s);
    this.follow.update(
      obs,
      this.encoder_counts,
      this.sim_time_ms,
      dt,
      start_request,
      true,
      relative_heading_rad
    );

    // 5. Convert motor PWM + suction-fan downforce to physical wheel response
    const cmd = this.follow.command;
    const target_v_left = cmd.standby
      ? (cmd.left_pwm / 255.0) * VEHICLE_MAX_SPEED_CM_S
      : 0;
    const target_v_right = cmd.standby
      ? (cmd.right_pwm / 255.0) * VEHICLE_MAX_SPEED_CM_S
      : 0;

    const enabled = cmd.standby && (cmd.left_pwm !== 0 || cmd.right_pwm !== 0);
    const reverseLeft = enabled && cmd.left_pwm < 0;
    const reverseRight = enabled && cmd.right_pwm < 0;
    const escThrottle = this.follow.esc_enabled ? this.follow.esc.throttle : 0;
    const maxDecel = MOTOR_MAX_DECEL_CM_S2 + 220 * escThrottle;

    const oldLeft = this.actual_left_speed;
    const oldRight = this.actual_right_speed;
    this.actual_left_speed = advanceWheel(
      oldLeft,
      target_v_left,
      enabled,
      dt,
      reverseLeft,
      maxDecel
    );
    this.actual_right_speed = advanceWheel(
      oldRight,
      target_v_right,
      enabled,
      dt,
      reverseRight,
      maxDecel
    );
    const leftTravel = (oldLeft + this.actual_left_speed) * 0.5 * dt;
    const rightTravel = (oldRight + this.actual_right_speed) * 0.5 * dt;

    // 6. Update hardware encoder count registers (25 mm wheel, 10000 counts/rev)
    const fallbackCpc = (Math.PI * 2.5) / 10000.0;
    const left_cm_per_count =
      this.follow.odometry.left_cm_per_count || fallbackCpc;
    const right_cm_per_count =
      this.follow.odometry.right_cm_per_count || fallbackCpc;

    this.left_tick_accum += leftTravel / left_cm_per_count;
    this.right_tick_accum += rightTravel / right_cm_per_count;

    const dl_ticks =
      Math.trunc(this.left_tick_accum) *
      this.follow.odometry.calibration.left_sign;
    const dr_ticks =
      Math.trunc(this.right_tick_accum) *
      this.follow.odometry.calibration.right_sign;

    this.left_tick_accum -= Math.trunc(this.left_tick_accum);
    this.right_tick_accum -= Math.trunc(this.right_tick_accum);

    this.encoder_counts.left = (this.encoder_counts.left + dl_ticks) & 0xffff;
    this.encoder_counts.right = (this.encoder_counts.right + dr_ticks) & 0xffff;

    // 7. Chassis integration: exact rolling ('ideal' or friction STICK regime),
    //    rigid body + Coulomb friction once static grip is exceeded.
    let bumpRate = 0;
    if (this.bump_remaining_s > 0 && dt > 0) {
      const activeDt = Math.min(dt, this.bump_remaining_s);
      bumpRate = (this.bump_yaw_rate_rad_s * activeDt) / dt;
      this.bump_remaining_s = Math.max(0, this.bump_remaining_s - dt);
      if (this.bump_remaining_s === 0) {
        this.bump_yaw_rate_rad_s = 0;
      }
    }
    const downforce = this.environment.step(dt, escThrottle);
    if (this.physics.model === 'friction') {
      const yawRate = this.chassis.advance(
        this.pose,
        this.physics,
        this.environment,
        oldLeft,
        this.actual_left_speed,
        oldRight,
        this.actual_right_speed,
        dt,
        downforce,
        bumpRate
      );
      this.actual_yaw_rate_rad_s = dt > 0 ? yawRate + bumpRate : 0;
    } else {
      const travel = (leftTravel + rightTravel) * 0.5;
      const headingChange =
        (leftTravel - rightTravel) / WHEEL_TRACK_CM + bumpRate * dt;
      this.actual_yaw_rate_rad_s = dt > 0 ? headingChange / dt : 0;

      const half = headingChange * 0.5;
      const chord =
        travel * (Math.abs(half) < 1e-8 ? 1 : Math.sin(half) / half);
      const midHeading = this.pose.heading + half;
      this.pose.x += chord * Math.cos(midHeading);
      this.pose.y += chord * Math.sin(midHeading);
      this.pose.heading += headingChange;
    }

    // Record trajectory
    const lastP = this.trajectory[this.trajectory.length - 1];
    if (
      !lastP ||
      Math.hypot(this.pose.x - lastP.x, this.pose.y - lastP.y) >= 0.5
    ) {
      this.trajectory.push({ x: this.pose.x, y: this.pose.y });
      if (this.trajectory.length > this.max_trajectory_points) {
        this.trajectory.shift();
      }
    }
  }
}
