/**
 * Planar rigid-body chassis with Coulomb static/kinetic tyre friction,
 * suction-fan downforce and seeded physical-parameter fluctuation.
 *
 * Chassis: two driven rear wheels (track WHEEL_TRACK_CM) + front ball caster,
 * centre of mass `cg_ahead_cm` ahead of the rear axle.
 *
 * Contact model (hybrid, exact in the grip regime):
 *  - STICK: while the contact forces needed to follow the wheel surface speeds
 *    stay inside the static friction circle (|F_i| <= mu_s * N_i) the chassis
 *    obeys the ideal rolling constraint exactly (identical to the legacy
 *    kinematic integrator, so high-grip behaviour is unchanged).
 *  - SLIP: once any rear wheel would need more than mu_s * N_i, the chassis is
 *    integrated as a 3-DOF rigid body (U, V, r) in 0.25 ms sub-steps. Sliding
 *    wheels transmit mu_k * N_i opposite to their slip velocity; gripping
 *    wheels use a stiff regularised contact. The chassis snaps back to STICK
 *    when both wheels have re-gripped and the static check passes again.
 *
 * Normal loads include gravity, downforce (fan) and longitudinal / lateral
 * load transfer through the CoM height. Encoders read the wheel surface speed,
 * the gyro reads the true chassis yaw rate, so wheel-spin and side-slip show up
 * as real odometry errors exactly like on the physical car.
 */
import { WHEEL_TRACK_CM } from './config';

export type PhysicsModel = 'friction' | 'ideal';
export type DownforceSource = 'esc' | 'fixed';

export interface PhysicsParams {
  /** 'friction' = rigid body + Coulomb friction; 'ideal' = legacy pure rolling. */
  model: PhysicsModel;
  mass_kg: number;
  cg_ahead_cm: number;
  caster_ahead_cm: number;
  cg_height_cm: number;
  yaw_gyration_radius_cm: number;
  /** 'esc' = downforce follows the firmware ESC throttle; 'fixed' = constant fan level. */
  downforce_source: DownforceSource;
  downforce_min_n: number;
  downforce_max_n: number;
  downforce_fixed_n: number;
  /** First-order fan / plenum pressure lag (s). */
  downforce_tau_s: number;
  mu_static: number;
  mu_kinetic: number;
  caster_rolling_mu: number;
  /** Regularised grip stiffness per rear wheel, N/(m/s). */
  grip_stiffness_n_per_m_s: number;

  fluctuation_enabled: boolean;
  fluct_seed: number;
  /** Max relative friction deviation (per-run offset + spatial patches). */
  mu_fluct_ratio: number;
  mu_patch_size_cm: number;
  /** 1-sigma relative downforce fluctuation (Ornstein-Uhlenbeck in time). */
  downforce_fluct_ratio: number;
  downforce_fluct_tau_s: number;
  /** Max relative per-run mass deviation (battery / payload). */
  mass_fluct_ratio: number;
}

export const DEFAULT_PHYSICS_PARAMS: Readonly<PhysicsParams> = Object.freeze({
  model: 'friction',
  mass_kg: 0.2,
  cg_ahead_cm: 2.5,
  caster_ahead_cm: 11.0,
  cg_height_cm: 1.5,
  yaw_gyration_radius_cm: 5.5,
  downforce_source: 'esc',
  downforce_min_n: 1.0,
  downforce_max_n: 5.0,
  downforce_fixed_n: 3.0,
  downforce_tau_s: 0.06,
  mu_static: 0.75,
  mu_kinetic: 0.55,
  caster_rolling_mu: 0.03,
  grip_stiffness_n_per_m_s: 100.0,
  fluctuation_enabled: false,
  fluct_seed: 1,
  mu_fluct_ratio: 0.12,
  mu_patch_size_cm: 35.0,
  downforce_fluct_ratio: 0.2,
  downforce_fluct_tau_s: 0.12,
  mass_fluct_ratio: 0.05,
} as PhysicsParams);

const G_M_S2 = 9.81;

function finiteOr(v: unknown, fallback: number): number {
  return typeof v === 'number' && Number.isFinite(v) ? v : fallback;
}

/** Validate + normalise a (partial) parameter set; never throws, clamps to sane ranges. */
export function normalizePhysicsParams(p: Partial<PhysicsParams>): PhysicsParams {
  const d = DEFAULT_PHYSICS_PARAMS;
  const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
  const mu_s = clamp(finiteOr(p.mu_static, d.mu_static), 0.05, 3.0);
  const mu_k = clamp(finiteOr(p.mu_kinetic, d.mu_kinetic), 0.02, mu_s);
  const fmin = clamp(finiteOr(p.downforce_min_n, d.downforce_min_n), 0.0, 50.0);
  const fmax = clamp(finiteOr(p.downforce_max_n, d.downforce_max_n), fmin, 50.0);
  const caster = clamp(finiteOr(p.caster_ahead_cm, d.caster_ahead_cm), 2.0, 40.0);
  return {
    model: p.model === 'ideal' ? 'ideal' : 'friction',
    mass_kg: clamp(finiteOr(p.mass_kg, d.mass_kg), 0.03, 5.0),
    cg_ahead_cm: clamp(finiteOr(p.cg_ahead_cm, d.cg_ahead_cm), 0.0, caster - 0.5),
    caster_ahead_cm: caster,
    cg_height_cm: clamp(finiteOr(p.cg_height_cm, d.cg_height_cm), 0.0, 10.0),
    yaw_gyration_radius_cm: clamp(
      finiteOr(p.yaw_gyration_radius_cm, d.yaw_gyration_radius_cm),
      1.0,
      30.0
    ),
    downforce_source: p.downforce_source === 'fixed' ? 'fixed' : 'esc',
    downforce_min_n: fmin,
    downforce_max_n: fmax,
    downforce_fixed_n: clamp(finiteOr(p.downforce_fixed_n, d.downforce_fixed_n), 0.0, 50.0),
    downforce_tau_s: clamp(finiteOr(p.downforce_tau_s, d.downforce_tau_s), 0.0, 2.0),
    mu_static: mu_s,
    mu_kinetic: mu_k,
    caster_rolling_mu: clamp(finiteOr(p.caster_rolling_mu, d.caster_rolling_mu), 0.0, 0.5),
    grip_stiffness_n_per_m_s: clamp(
      finiteOr(p.grip_stiffness_n_per_m_s, d.grip_stiffness_n_per_m_s),
      10.0,
      400.0
    ),
    fluctuation_enabled: Boolean(p.fluctuation_enabled ?? d.fluctuation_enabled),
    fluct_seed: Math.trunc(finiteOr(p.fluct_seed, d.fluct_seed)) >>> 0,
    mu_fluct_ratio: clamp(finiteOr(p.mu_fluct_ratio, d.mu_fluct_ratio), 0.0, 0.6),
    mu_patch_size_cm: clamp(finiteOr(p.mu_patch_size_cm, d.mu_patch_size_cm), 2.0, 500.0),
    downforce_fluct_ratio: clamp(
      finiteOr(p.downforce_fluct_ratio, d.downforce_fluct_ratio),
      0.0,
      1.0
    ),
    downforce_fluct_tau_s: clamp(
      finiteOr(p.downforce_fluct_tau_s, d.downforce_fluct_tau_s),
      0.005,
      5.0
    ),
    mass_fluct_ratio: clamp(finiteOr(p.mass_fluct_ratio, d.mass_fluct_ratio), 0.0, 0.5),
  };
}

/** mulberry32: tiny deterministic PRNG so every fluctuation run is reproducible. */
export function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function hash2(ix: number, iy: number, seed: number): number {
  let h = (Math.imul(ix, 374761393) + Math.imul(iy, 668265263) + Math.imul(seed, 2246822519)) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h ^= h >>> 16;
  return ((h >>> 0) / 4294967295) * 2 - 1; // [-1, 1]
}

/**
 * Seeded environment: per-run mass / friction offsets, spatial friction
 * patches (dust, seams, mat texture) and time-varying fan downforce.
 */
export class PhysicsEnvironment {
  public params: PhysicsParams;
  private rng: () => number = mulberry32(1);
  private ou = 0;
  private mu_global = 0;
  private mass_offset = 0;
  private filtered_downforce_n = 0;
  public last_downforce_n = 0;
  public last_mu_scale = 1;

  constructor(params: PhysicsParams) {
    this.params = params;
    this.reset();
  }

  public reset(): void {
    const p = this.params;
    this.rng = mulberry32(p.fluct_seed ^ 0x9e3779b9);
    this.mu_global = this.rng() * 2 - 1;
    this.mass_offset = this.rng() * 2 - 1;
    // Start the OU process inside its stationary distribution.
    const u1 = Math.max(1e-12, this.rng());
    const u2 = this.rng();
    this.ou = Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
    this.filtered_downforce_n =
      p.downforce_source === 'fixed' ? p.downforce_fixed_n : 0.0;
    this.last_downforce_n = this.filtered_downforce_n;
    this.last_mu_scale = 1;
  }

  /** Update parameters in-place without dropping active fan downforce mid-run. */
  public updateParams(next: PhysicsParams): void {
    const prev = this.params;
    const reseed =
      prev.fluct_seed !== next.fluct_seed ||
      prev.fluctuation_enabled !== next.fluctuation_enabled;
    this.params = next;
    if (reseed) {
      this.rng = mulberry32(next.fluct_seed ^ 0x9e3779b9);
      this.mu_global = this.rng() * 2 - 1;
      this.mass_offset = this.rng() * 2 - 1;
      const u1 = Math.max(1e-12, this.rng());
      const u2 = this.rng();
      this.ou = Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
    }
    const cap = Math.max(next.downforce_max_n, next.downforce_fixed_n);
    if (next.downforce_source === 'fixed') {
      this.filtered_downforce_n = next.downforce_fixed_n;
    } else {
      this.filtered_downforce_n = Math.max(0, Math.min(cap, this.filtered_downforce_n));
    }
    this.last_downforce_n = Math.max(0, Math.min(cap, this.last_downforce_n));
  }

  public massKg(): number {
    const p = this.params;
    if (!p.fluctuation_enabled) return p.mass_kg;
    return p.mass_kg * (1 + p.mass_fluct_ratio * this.mass_offset);
  }

  private gaussian(): number {
    const u1 = Math.max(1e-12, this.rng());
    const u2 = this.rng();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }

  /** Advance temporal processes; returns the downforce (N) for this step. */
  public step(dt: number, escThrottle: number): number {
    const p = this.params;
    let nominal: number;
    if (p.downforce_source === 'fixed') {
      nominal = p.downforce_fixed_n;
    } else {
      const t = Number.isFinite(escThrottle) ? Math.min(1, Math.max(0, escThrottle)) : 0;
      nominal = t <= 0.005 ? 0 : p.downforce_min_n + (p.downforce_max_n - p.downforce_min_n) * t;
    }
    if (p.downforce_tau_s > 0 && dt > 0) {
      this.filtered_downforce_n +=
        (nominal - this.filtered_downforce_n) * (1 - Math.exp(-dt / p.downforce_tau_s));
    } else {
      this.filtered_downforce_n = nominal;
    }
    let f = this.filtered_downforce_n;
    if (p.fluctuation_enabled && dt > 0) {
      const tau = p.downforce_fluct_tau_s;
      this.ou += (-this.ou / tau) * dt + Math.sqrt((2 * dt) / tau) * this.gaussian();
      const x = Math.max(-2.5, Math.min(2.5, this.ou));
      f *= 1 + p.downforce_fluct_ratio * x;
    }
    const cap = Math.max(p.downforce_max_n, p.downforce_fixed_n);
    f = Math.max(0, Math.min(cap, f));
    this.last_downforce_n = f;
    return f;
  }

  /** Multiplicative friction scale at world point (cm). */
  public muScale(x: number, y: number): number {
    const p = this.params;
    if (!p.fluctuation_enabled || p.mu_fluct_ratio <= 0) {
      this.last_mu_scale = 1;
      return 1;
    }
    const s = p.mu_patch_size_cm;
    const gx = x / s;
    const gy = y / s;
    const ix = Math.floor(gx);
    const iy = Math.floor(gy);
    const fx = gx - ix;
    const fy = gy - iy;
    const sx = fx * fx * (3 - 2 * fx);
    const sy = fy * fy * (3 - 2 * fy);
    const seed = p.fluct_seed | 0;
    const n00 = hash2(ix, iy, seed);
    const n10 = hash2(ix + 1, iy, seed);
    const n01 = hash2(ix, iy + 1, seed);
    const n11 = hash2(ix + 1, iy + 1, seed);
    const nx0 = n00 + (n10 - n00) * sx;
    const nx1 = n01 + (n11 - n01) * sx;
    const spatial = nx0 + (nx1 - nx0) * sy;
    const scale = 1 + p.mu_fluct_ratio * (0.5 * this.mu_global + 0.5 * spatial);
    this.last_mu_scale = scale;
    return scale;
  }
}

export interface ChassisPose {
  x: number;
  y: number;
  heading: number;
}

export interface ChassisTelemetry {
  sliding: boolean;
  slip_steps: number;
  slip_entries: number;
  lateral_accel_cm_s2: number;
  longitudinal_accel_cm_s2: number;
  /** Lateral velocity of the rear axle (side-slip), cm/s. */
  axle_side_slip_cm_s: number;
  /** Ratio of the most loaded wheel's required force to its static limit (stick mode). */
  grip_usage: number;
  normal_left_n: number;
  normal_right_n: number;
  downforce_n: number;
  mu_scale: number;
  mass_kg: number;
}

const SUBSTEPS = 8;

/**
 * Rigid-body chassis integrator. Pose is the rear-axle midpoint, heading
 * clockwise-positive (screen coordinates, +y south) like the legacy model.
 */
export class ChassisDynamics {
  public sliding = false;
  /** CoM velocity in body axes (cm/s) and yaw rate (rad/s); valid in SLIP mode. */
  private U = 0;
  private V = 0;
  private r = 0;
  private wheel_slide: [boolean, boolean] = [false, false];
  private ax_prev = 0; // cm/s^2 (body x)
  private ay_prev = 0; // cm/s^2 (body y)
  public telemetry: ChassisTelemetry = {
    sliding: false,
    slip_steps: 0,
    slip_entries: 0,
    lateral_accel_cm_s2: 0,
    longitudinal_accel_cm_s2: 0,
    axle_side_slip_cm_s: 0,
    grip_usage: 0,
    normal_left_n: 0,
    normal_right_n: 0,
    downforce_n: 0,
    mu_scale: 1,
    mass_kg: 0,
  };

  public reset(): void {
    this.sliding = false;
    this.U = 0;
    this.V = 0;
    this.r = 0;
    this.wheel_slide = [false, false];
    this.ax_prev = 0;
    this.ay_prev = 0;
    this.telemetry = {
      sliding: false,
      slip_steps: 0,
      slip_entries: 0,
      lateral_accel_cm_s2: 0,
      longitudinal_accel_cm_s2: 0,
      axle_side_slip_cm_s: 0,
      grip_usage: 0,
      normal_left_n: 0,
      normal_right_n: 0,
      downforce_n: 0,
      mu_scale: 1,
      mass_kg: 0,
    };
  }

  /** Normal loads (N) for the given CoM accelerations (cm/s^2). */
  private loads(
    params: PhysicsParams,
    mass: number,
    downforce: number,
    ax: number,
    ay: number
  ): { nl: number; nr: number; nc: number } {
    const a = params.cg_ahead_cm / 100;
    const c = params.caster_ahead_cm / 100;
    const h = params.cg_height_cm / 100;
    const w = WHEEL_TRACK_CM / 100;
    const total = mass * G_M_S2 + downforce;
    let rear = (total * (c - a)) / c + (mass * (ax / 100) * h) / c;
    rear = Math.min(total * 0.98, Math.max(total * 0.05, rear));
    const nc = total - rear;
    const dlat = (mass * (ay / 100) * h) / w;
    // +ay (towards the right) loads the left (outer) wheel.
    let nl = rear * 0.5 + dlat;
    let nr = rear * 0.5 - dlat;
    nl = Math.max(0.02 * rear, nl);
    nr = Math.max(0.02 * rear, nr);
    const s = rear / (nl + nr);
    return { nl: nl * s, nr: nr * s, nc };
  }

  /**
   * Advance one control period.
   * @returns true chassis yaw rate (rad/s) averaged over the step (without bump).
   */
  public advance(
    pose: ChassisPose,
    params: PhysicsParams,
    env: PhysicsEnvironment,
    wl0: number,
    wl1: number,
    wr0: number,
    wr1: number,
    dt: number,
    downforce: number,
    bumpRate: number
  ): number {
    const mass = env.massKg();
    const W = WHEEL_TRACK_CM;
    const a_cm = params.cg_ahead_cm;
    const c_cm = params.caster_ahead_cm;
    const mu_scale = env.muScale(pose.x, pose.y);
    const mu_s = params.mu_static * mu_scale;
    const mu_k = params.mu_kinetic * mu_scale;
    const Iz = mass * Math.pow(params.yaw_gyration_radius_cm / 100, 2);
    this.telemetry.downforce_n = downforce;
    this.telemetry.mu_scale = mu_scale;
    this.telemetry.mass_kg = mass;

    if (!this.sliding && dt > 0) {
      // ---- STICK candidate: exact rolling kinematics, check static friction ----
      const u0 = 0.5 * (wl0 + wr0);
      const u1 = 0.5 * (wl1 + wr1);
      const r0 = (wl0 - wr0) / W;
      const r1 = (wl1 - wr1) / W;
      const du = (u1 - u0) / dt;
      const dr = (r1 - r0) / dt;
      const um = 0.5 * (u0 + u1);
      const rm = 0.5 * (r0 + r1);
      const ax = du - rm * rm * a_cm; // cm/s^2
      const ay = a_cm * dr + rm * um; // cm/s^2
      const { nl, nr, nc } = this.loads(params, mass, downforce, ax, ay);
      // Caster rolling resistance (body frame, opposing caster velocity).
      const vcx = um;
      const vcy = rm * c_cm;
      const vc = Math.hypot(vcx, vcy);
      const fc = vc > 0.05 ? params.caster_rolling_mu * nc : 0;
      const fcx = vc > 0.05 ? (-fc * vcx) / vc : 0;
      const fcy = vc > 0.05 ? (-fc * vcy) / vc : 0;
      const fxSum = (mass * ax) / 100 - fcx;
      const fyRear = (mass * ay) / 100 - fcy;
      const fxDiff =
        (2 / (W / 100)) * (Iz * dr + (a_cm / 100) * fyRear - ((c_cm - a_cm) / 100) * fcy);
      const fxl = 0.5 * (fxSum + fxDiff);
      const fxr = 0.5 * (fxSum - fxDiff);
      const fyl = (fyRear * nl) / (nl + nr);
      const fyr = (fyRear * nr) / (nl + nr);
      const usageL = Math.hypot(fxl, fyl) / Math.max(1e-6, mu_s * nl);
      const usageR = Math.hypot(fxr, fyr) / Math.max(1e-6, mu_s * nr);
      const usage = Math.max(usageL, usageR);
      this.telemetry.grip_usage = usage;
      if (usage <= 1.0) {
        const leftTravel = (wl0 + wl1) * 0.5 * dt;
        const rightTravel = (wr0 + wr1) * 0.5 * dt;
        const travel = (leftTravel + rightTravel) * 0.5;
        const headingChange = (leftTravel - rightTravel) / W + bumpRate * dt;
        const half = headingChange * 0.5;
        const chord = travel * (Math.abs(half) < 1e-8 ? 1 : Math.sin(half) / half);
        const midHeading = pose.heading + half;
        pose.x += chord * Math.cos(midHeading);
        pose.y += chord * Math.sin(midHeading);
        pose.heading += headingChange;
        this.U = u1;
        this.r = r1;
        this.V = r1 * a_cm;
        this.ax_prev = ax;
        this.ay_prev = ay;
        this.wheel_slide = [false, false];
        this.telemetry.sliding = false;
        this.telemetry.lateral_accel_cm_s2 = ay;
        this.telemetry.longitudinal_accel_cm_s2 = ax;
        this.telemetry.axle_side_slip_cm_s = 0;
        this.telemetry.normal_left_n = nl;
        this.telemetry.normal_right_n = nr;
        return (leftTravel - rightTravel) / W / dt;
      }
      // Static friction broken: integrate this step dynamically from the
      // start-of-step rolling state.
      this.sliding = true;
      this.telemetry.slip_entries++;
      this.U = u0;
      this.r = r0;
      this.V = r0 * a_cm;
      this.wheel_slide = [usageL > 1.0, usageR > 1.0];
    }

    // ---- SLIP: 3-DOF rigid body with Coulomb friction, sub-stepped ----
    const h = dt / SUBSTEPS;
    const k = params.grip_stiffness_n_per_m_s;
    let yawSum = 0;
    let nlLast = 0;
    let nrLast = 0;
    let slipL = 0;
    let slipR = 0;
    for (let i = 0; i < SUBSTEPS; i++) {
      const t = (i + 0.5) / SUBSTEPS;
      const wl = wl0 + (wl1 - wl0) * t;
      const wr = wr0 + (wr1 - wr0) * t;
      const { nl, nr, nc } = this.loads(params, mass, downforce, this.ax_prev, this.ay_prev);
      nlLast = nl;
      nrLast = nr;
      const U = this.U;
      const V = this.V;
      const r = this.r;
      // Contact point velocities (body frame, cm/s).
      const vxl = U + r * (W / 2);
      const vxr = U - r * (W / 2);
      const vyRear = V - r * a_cm;
      const fw = [0, 0, 0, 0]; // fxl, fyl, fxr, fyr
      const contact = (idx: 0 | 1, sx: number, sy: number, n: number) => {
        const sMag = Math.hypot(sx, sy);
        const trial = (k * sMag) / 100;
        let slide = this.wheel_slide[idx];
        if (slide) {
          if (trial <= mu_k * n) slide = false;
        } else if (trial > mu_s * n) {
          slide = true;
        }
        this.wheel_slide[idx] = slide;
        if (sMag < 1e-9) return [0, 0];
        if (slide) {
          const f = mu_k * n;
          return [(-f * sx) / sMag, (-f * sy) / sMag];
        }
        return [(-k * sx) / 100, (-k * sy) / 100];
      };
      slipL = Math.hypot(vxl - wl, vyRear);
      slipR = Math.hypot(vxr - wr, vyRear);
      const [fxl, fyl] = contact(0, vxl - wl, vyRear, nl);
      const [fxr, fyr] = contact(1, vxr - wr, vyRear, nr);
      fw[0] = fxl;
      fw[1] = fyl;
      fw[2] = fxr;
      fw[3] = fyr;
      // Ball caster: rolling resistance opposite to its velocity.
      const vcx = U;
      const vcy = V + r * (c_cm - a_cm);
      const vc = Math.hypot(vcx, vcy);
      const fcMag = vc > 0.05 ? params.caster_rolling_mu * nc : 0;
      const fcx = vc > 0.05 ? (-fcMag * vcx) / vc : 0;
      const fcy = vc > 0.05 ? (-fcMag * vcy) / vc : 0;
      const Fx = fw[0] + fw[2] + fcx;
      const Fy = fw[1] + fw[3] + fcy;
      const ax = (Fx / mass) * 100; // cm/s^2, inertial accel in body axes
      const ay = (Fy / mass) * 100;
      const tau =
        -(a_cm / 100) * (fw[1] + fw[3]) +
        (W / 200) * (fw[0] - fw[2]) +
        ((c_cm - a_cm) / 100) * fcy;
      const alpha = tau / Iz;
      this.U += (ax + r * V) * h;
      this.V += (ay - r * U) * h;
      this.r += alpha * h;
      this.ax_prev = ax;
      this.ay_prev = ay;
      // Pose: rear axle velocity (U, V - r*a) in world.
      const rMid = 0.5 * (r + this.r);
      const head = pose.heading + 0.5 * (rMid + bumpRate) * h;
      const vAx = this.U;
      const vAy = this.V - this.r * a_cm;
      const c = Math.cos(head);
      const s = Math.sin(head);
      pose.x += (vAx * c - vAy * s) * h;
      pose.y += (vAx * s + vAy * c) * h;
      pose.heading += (rMid + bumpRate) * h;
      yawSum += rMid * h;
    }
    this.telemetry.sliding = true;
    this.telemetry.slip_steps++;
    this.telemetry.lateral_accel_cm_s2 = this.ay_prev;
    this.telemetry.longitudinal_accel_cm_s2 = this.ax_prev;
    this.telemetry.axle_side_slip_cm_s = this.V - this.r * a_cm;
    this.telemetry.normal_left_n = nlLast;
    this.telemetry.normal_right_n = nrLast;
    const trialL = (k * slipL) / 100 / Math.max(1e-6, mu_s * nlLast);
    const trialR = (k * slipR) / 100 / Math.max(1e-6, mu_s * nrLast);
    this.telemetry.grip_usage = Math.max(
      this.wheel_slide[0] || this.wheel_slide[1] ? 1.0 : 0.0,
      trialL,
      trialR
    );
    // Re-grip: both wheels stuck and slip velocities tiny -> back to exact rolling.
    if (
      !this.wheel_slide[0] &&
      !this.wheel_slide[1] &&
      slipL < 1.0 &&
      slipR < 1.0
    ) {
      this.sliding = false;
    }
    return dt > 0 ? yawSum / dt : 0;
  }
}
