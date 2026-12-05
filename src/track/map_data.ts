/**
 * Data-Driven Blue-Mat White-Line Competition Track System
 *
 * Supports dynamic JSON-serializable `TrackMap` switching, custom JSON
 * import/export, runtime line-width overrides, and Image-2 interference tick
 * toggling. Zero hardcoded coordinates in runtime query/render paths:
 * `isWhiteAt()`, `getEffectiveLineWidthCm()`, and `TrackRenderer` read the
 * active `TrackMap` dynamically.
 *
 * Coordinate convention (2D world in cm, matching physics & car_renderer):
 *  - +x = East (0 rad), +y = South (+PI/2 rad), -y = North (-PI/2 rad)
 */

export interface Point2D {
  x: number;
  y: number;
}

export interface TrackSegment {
  id: string;
  p1: Point2D;
  p2: Point2D;
  dashed?: boolean;
  dashLength?: number;
  gapLength?: number;
  width?: number; // Optional override in cm; defaults to getEffectiveLineWidthCm()
}

export interface TrackArc {
  id: string;
  cx: number;
  cy: number;
  radius: number;
  startAngle: number;     // radians (canvas screen coords: 0 = +x, +PI/2 = +y)
  endAngle: number;       // radians
  anticlockwise: boolean; // true = CCW (heading decreases), false = CW (heading increases)
  width?: number;         // Optional override in cm; defaults to getEffectiveLineWidthCm()
}

export interface InterferenceTick {
  id: string;
  x: number;
  y: number;
  angle: number;  // radians along the strip's length axis
  length: number; // cm (3.6..4.5 cm)
  width: number;  // cm (1.6..1.8 cm)
  kind: 'near_edge' | 'roadside';
  side: 'left' | 'right';
}

export interface TrafficCone {
  id: string;
  x: number;
  y: number;
  radius?: number;   // cone base radius in cm (default 3.2)
  baseSize?: number; // square dark mat pad side in cm (default 7.4)
}

export interface TrackZoneLabel {
  id: string;
  x: number;
  y: number;
  title: string;
  subtitle?: string;
}

export interface GridCellLabel {
  x: number;
  y: number;
  text: string;
}

export interface TrackMap {
  id: string;
  name: string;
  description?: string;
  width_cm: number;
  height_cm: number;
  line_width_cm: number;
  start_point: Point2D;
  start_heading_rad: number;
  start_pad?: { width_cm: number; length_cm: number };
  segments: TrackSegment[];
  arcs: TrackArc[];
  interference_ticks: InterferenceTick[];
  cones: TrafficCone[];
  zone_labels?: TrackZoneLabel[];
  grid_cell_labels?: GridCellLabel[];
  default_scheme_id?: number;
  visible_scheme_ids?: number[];
  recommended_route_c?: string;
}

const D2R = Math.PI / 180;
const TWO_PI = Math.PI * 2;

interface BuiltLine extends TrackSegment {
  heading: number;
  length: number;
}
interface BuiltArc extends TrackArc {
  length: number;
  p1: Point2D;
  p2: Point2D;
  hStart: number;
  hEnd: number;
}

export class LoopBuilder {
  public lines: BuiltLine[] = [];
  public arcs: BuiltArc[] = [];
  public cur: Point2D;
  public h: number;

  constructor(start: Point2D, headingRad: number) {
    this.cur = { x: start.x, y: start.y };
    this.h = headingRad;
  }

  public addLine(
    id: string,
    len: number,
    opts?: { dashed?: boolean; dashLength?: number; gapLength?: number; width?: number }
  ): BuiltLine {
    const p2: Point2D = {
      x: this.cur.x + len * Math.cos(this.h),
      y: this.cur.y + len * Math.sin(this.h),
    };
    const seg: BuiltLine = {
      id,
      p1: { x: this.cur.x, y: this.cur.y },
      p2,
      heading: this.h,
      length: len,
      ...(opts?.dashed
        ? {
            dashed: true,
            dashLength: opts.dashLength ?? 6.0,
            gapLength: opts.gapLength ?? 4.5,
          }
        : {}),
      ...(opts?.width !== undefined ? { width: opts.width } : {}),
    };
    this.lines.push(seg);
    this.cur = p2;
    return seg;
  }

  public turnSharp(deltaDeg: number): void {
    this.h += deltaDeg * D2R;
  }

  public addArc(id: string, radius: number, sweepDeg: number, width?: number): BuiltArc {
    const dir = sweepDeg >= 0 ? 1 : -1;
    const sweepRad = sweepDeg * D2R;
    const nx = -dir * Math.sin(this.h);
    const ny = dir * Math.cos(this.h);
    const cx = this.cur.x + radius * nx;
    const cy = this.cur.y + radius * ny;
    const startAngle = Math.atan2(this.cur.y - cy, this.cur.x - cx);
    const endAngle = startAngle + sweepRad;
    const p2: Point2D = {
      x: cx + radius * Math.cos(endAngle),
      y: cy + radius * Math.sin(endAngle),
    };
    const hEnd = this.h + sweepRad;
    const arc: BuiltArc = {
      id,
      cx,
      cy,
      radius,
      startAngle,
      endAngle,
      anticlockwise: dir < 0,
      length: radius * Math.abs(sweepRad),
      p1: { x: this.cur.x, y: this.cur.y },
      p2,
      hStart: this.h,
      hEnd,
      ...(width !== undefined ? { width } : {}),
    };
    this.arcs.push(arc);
    this.cur = p2;
    this.h = hEnd;
    return arc;
  }

  public lineTick(
    id: string,
    segId: string,
    distAlongCm: number,
    lateralOffsetCm: number,
    side: 'left' | 'right',
    kind: 'near_edge' | 'roadside',
    length = 3.6,
    width = 1.7,
    tiltRad = 0.0
  ): InterferenceTick {
    const seg = this.lines.find((s) => s.id === segId);
    if (!seg) throw new Error(`Unknown segment ${segId}`);
    const dirX = Math.cos(seg.heading);
    const dirY = Math.sin(seg.heading);
    const sign = side === 'right' ? 1 : -1;
    const nx = -dirY * sign;
    const ny = dirX * sign;
    return {
      id,
      x: seg.p1.x + distAlongCm * dirX + lateralOffsetCm * nx,
      y: seg.p1.y + distAlongCm * dirY + lateralOffsetCm * ny,
      angle: seg.heading + Math.PI / 2 + tiltRad,
      length,
      width,
      kind,
      side,
    };
  }

  public arcTick(
    id: string,
    arcId: string,
    fraction: number,
    lateralOffsetCm: number,
    side: 'left' | 'right',
    length = 4.0,
    width = 1.7,
    tiltRad = 0.0
  ): InterferenceTick {
    const arc = this.arcs.find((a) => a.id === arcId);
    if (!arc) throw new Error(`Unknown arc ${arcId}`);
    const theta = arc.startAngle + fraction * (arc.endAngle - arc.startAngle);
    const px = arc.cx + arc.radius * Math.cos(theta);
    const py = arc.cy + arc.radius * Math.sin(theta);
    const heading = arc.anticlockwise ? theta - Math.PI / 2 : theta + Math.PI / 2;
    const sign = side === 'right' ? 1 : -1;
    const nx = -Math.sin(heading) * sign;
    const ny = Math.cos(heading) * sign;
    return {
      id,
      x: px + lateralOffsetCm * nx,
      y: py + lateralOffsetCm * ny,
      angle: heading + Math.PI / 2 + tiltRad,
      length,
      width,
      kind: 'roadside',
      side,
    };
  }

  public totalLength(): number {
    return (
      this.lines.reduce((acc, s) => acc + s.length, 0) +
      this.arcs.reduce((acc, a) => acc + a.length, 0)
    );
  }
}

function makeStartCrossbar(
  id: string,
  start: Point2D,
  headingRad: number,
  halfSpanCm = 4.2,
  widthCm = 2.0
): TrackSegment {
  const nx = -Math.sin(headingRad);
  const ny = Math.cos(headingRad);
  return {
    id,
    p1: { x: start.x - nx * halfSpanCm, y: start.y - ny * halfSpanCm },
    p2: { x: start.x + nx * halfSpanCm, y: start.y + ny * halfSpanCm },
    width: widthCm,
  };
}

function intersectRayWithLine(
  ox: number,
  oy: number,
  headingRad: number,
  line: BuiltLine
): number {
  const dx = Math.cos(headingRad);
  const dy = Math.sin(headingRad);
  const lx = Math.cos(line.heading);
  const ly = Math.sin(line.heading);
  const det = dx * -ly - dy * -lx;
  const rx = line.p1.x - ox;
  const ry = line.p1.y - oy;
  return (rx * -ly - ry * -lx) / det;
}

// ============================================================================
// Preset Map 1: blue_competition_v1 (420 x 280 cm, full competition track)
// ============================================================================
const V1_START_POINT: Point2D = { x: 125.0, y: 224.0 };
const V1_START_HEADING_RAD = 0.0;
const V1_HEX_CENTER: Point2D = { x: 228.0, y: 66.0 };
const V1_HEX_SIDE_CM = 34.0;
const V1_HEX_DY = (V1_HEX_SIDE_CM * Math.sqrt(3)) / 2;

const V1_HEX_VERTICES: Point2D[] = [
  { x: V1_HEX_CENTER.x + V1_HEX_SIDE_CM, y: V1_HEX_CENTER.y },
  { x: V1_HEX_CENTER.x + V1_HEX_SIDE_CM / 2, y: V1_HEX_CENTER.y - V1_HEX_DY },
  { x: V1_HEX_CENTER.x - V1_HEX_SIDE_CM / 2, y: V1_HEX_CENTER.y - V1_HEX_DY },
  { x: V1_HEX_CENTER.x - V1_HEX_SIDE_CM, y: V1_HEX_CENTER.y },
  { x: V1_HEX_CENTER.x - V1_HEX_SIDE_CM / 2, y: V1_HEX_CENTER.y + V1_HEX_DY },
  { x: V1_HEX_CENTER.x + V1_HEX_SIDE_CM / 2, y: V1_HEX_CENTER.y + V1_HEX_DY },
];

const V1_TOP_Y = 24.0;
const V1_FORK_ANGLE_RAD = 35.0 * D2R;
const V1_FORK_SPLIT: Point2D = {
  x: V1_HEX_VERTICES[4].x - (V1_HEX_VERTICES[4].y - V1_TOP_Y) / Math.tan(V1_FORK_ANGLE_RAD),
  y: V1_TOP_Y,
};
const V1_FORK_MERGE: Point2D = {
  x: V1_HEX_VERTICES[5].x + (V1_HEX_VERTICES[5].y - V1_TOP_Y) / Math.tan(V1_FORK_ANGLE_RAD),
  y: V1_TOP_Y,
};

const v1Builder = new LoopBuilder({ x: 80.0, y: 224.0 }, 0.0);
v1Builder.addLine('seg_start_straight', 95.0);
v1Builder.addArc('arc_start_to_nnw', 21.0, -120.0);
const v1NnwLen = (v1Builder.cur.y - 92.0) / (Math.sqrt(3) / 2);
const v1NnwSeg = v1Builder.addLine('seg_nnw_diagonal', v1NnwLen);
v1Builder.turnSharp(-60.0);
v1Builder.addLine('seg_poly_west', 42.0);
v1Builder.turnSharp(45.0);
const v1Diag45Len = (v1Builder.cur.y - 58.0) / Math.sin(45.0 * D2R);
v1Builder.addLine('seg_poly_nw', v1Diag45Len);
v1Builder.turnSharp(45.0);
v1Builder.addLine('seg_poly_north', v1Builder.cur.y - V1_TOP_Y);
v1Builder.turnSharp(90.0);
v1Builder.h = 0.0;
v1Builder.addLine('seg_top_straight', 374.0 - v1Builder.cur.x);
v1Builder.addArc('arc_top_right', 20.0, 90.0);
v1Builder.addArc('arc_s_curve_1', 18.0, 35.0);
v1Builder.addArc('arc_s_curve_2', 18.0, -70.0);
v1Builder.addArc('arc_s_curve_3', 18.5, 118.0);
const v1Cross1T = intersectRayWithLine(v1Builder.cur.x, v1Builder.cur.y, v1Builder.h, v1NnwSeg);
v1Builder.addLine('seg_wsw_cross_1', v1Cross1T + 38.0);
v1Builder.addArc('arc_u_hairpin_center', 20.0, -180.0);
const v1Cross2T = intersectRayWithLine(v1Builder.cur.x, v1Builder.cur.y, v1Builder.h, v1NnwSeg);
const v1EneTotal = (354.0 - v1Builder.cur.x) / Math.cos(v1Builder.h);
const v1DashLen = 48.0;
const v1EneLead = v1Cross2T + 34.0;
v1Builder.addLine('seg_ene_cross_2', v1EneLead);
v1Builder.addLine('seg_ene_dashed_2', v1DashLen, { dashed: true, dashLength: 6.0, gapLength: 4.5 });
v1Builder.addLine('seg_ene_leadout', v1EneTotal - v1EneLead - v1DashLen);
v1Builder.addArc('arc_east_down', 23.0, 97.0);
v1Builder.addLine('seg_east_drop', 264.0 - 23.0 - v1Builder.cur.y);
v1Builder.addArc('arc_bottom_right', 23.0, 90.0);
const v1BotTotal = v1Builder.cur.x - 80.0;
const v1BotLead = 65.0;
v1Builder.addLine('seg_bottom_solid_1', v1BotLead);
v1Builder.addLine('seg_bottom_dashed_1', v1DashLen, { dashed: true, dashLength: 6.0, gapLength: 4.5 });
v1Builder.addLine('seg_bottom_solid_2', v1BotTotal - v1BotLead - v1DashLen);
v1Builder.addArc('arc_u_hairpin_bottom_left', 20.0, 180.0);

const v1Segments: TrackSegment[] = [
  ...v1Builder.lines.map(({ id, p1, p2, dashed, dashLength, gapLength, width }) => ({
    id,
    p1,
    p2,
    ...(dashed ? { dashed, dashLength, gapLength } : {}),
    ...(width !== undefined ? { width } : {}),
  })),
  makeStartCrossbar('seg_start_crossbar', V1_START_POINT, V1_START_HEADING_RAD, 4.2, 2.0),
  { id: 'seg_fork_split', p1: V1_FORK_SPLIT, p2: V1_HEX_VERTICES[4] },
  { id: 'seg_fork_merge', p1: V1_HEX_VERTICES[5], p2: V1_FORK_MERGE },
  { id: 'hex_0_1', p1: V1_HEX_VERTICES[0], p2: V1_HEX_VERTICES[1] },
  { id: 'hex_1_2', p1: V1_HEX_VERTICES[1], p2: V1_HEX_VERTICES[2] },
  { id: 'hex_2_3', p1: V1_HEX_VERTICES[2], p2: V1_HEX_VERTICES[3] },
  { id: 'hex_3_4', p1: V1_HEX_VERTICES[3], p2: V1_HEX_VERTICES[4] },
  { id: 'hex_4_5', p1: V1_HEX_VERTICES[4], p2: V1_HEX_VERTICES[5] },
  { id: 'hex_5_0', p1: V1_HEX_VERTICES[5], p2: V1_HEX_VERTICES[0] },
];

const v1Arcs: TrackArc[] = v1Builder.arcs.map(
  ({ id, cx, cy, radius, startAngle, endAngle, anticlockwise }) => ({
    id,
    cx,
    cy,
    radius,
    startAngle,
    endAngle,
    anticlockwise,
  })
);

/**
 * 38 Image-2 roadside white interference ticks on blue_competition_v1:
 * - 14 near-edge ticks on straights (lateral = 4.20 cm, length = 3.6 cm, spacing >= 25 cm).
 * - 24 roadside ticks: straight-approach ticks at 4.9..5.2 cm; tight-curve ticks (R<=23)
 *   placed either on the inside OR outer margin >= 7.8 cm so the 17.0 cm forward sensor bar
 *   stays strictly GRAY_VALID during centered curve tracking (note: outer bar swing on R=18..20
 *   plus 6.0 cm 16-ch sensor half-span).
 */
const v1Ticks: InterferenceTick[] = [
  // 14 near-edge sensor-active ticks on straights
  v1Builder.lineTick('tick_ne_1', 'seg_wsw_cross_1', 34.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_2', 'seg_wsw_cross_1', 62.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_3', 'seg_wsw_cross_1', 90.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_4', 'seg_wsw_cross_1', 118.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_5', 'seg_wsw_cross_1', 146.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_6', 'seg_wsw_cross_1', 174.0, 4.2, 'left', 'near_edge', 3.6, 1.7),

  v1Builder.lineTick('tick_ne_7', 'seg_ene_leadout', 24.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_8', 'seg_ene_leadout', 52.0, 4.2, 'right', 'near_edge', 3.6, 1.7),

  v1Builder.lineTick('tick_ne_9', 'seg_bottom_solid_2', 22.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_10', 'seg_bottom_solid_2', 47.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_11', 'seg_bottom_solid_2', 72.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_12', 'seg_bottom_solid_2', 97.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_13', 'seg_bottom_solid_2', 122.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  v1Builder.lineTick('tick_ne_14', 'seg_bottom_solid_2', 147.0, 4.2, 'left', 'near_edge', 3.6, 1.7),

  // 24 roadside ticks (placed clear of centered 12.5 cm forward sensor bar on curves & transitions)
  v1Builder.lineTick('tick_rs_1', 'seg_start_straight', 16.0, 5.6, 'left', 'roadside', 4.0, 1.7, 0.08),
  v1Builder.lineTick('tick_rs_2', 'seg_start_straight', 74.0, 5.8, 'right', 'roadside', 4.1, 1.7, -0.08),

  v1Builder.lineTick('tick_rs_3', 'seg_nnw_diagonal', 16.0, 6.2, 'left', 'roadside', 4.0, 1.7),
  v1Builder.lineTick('tick_rs_4', 'seg_nnw_diagonal', 50.0, 5.8, 'right', 'roadside', 4.2, 1.7, 0.08),
  v1Builder.lineTick('tick_rs_5', 'seg_nnw_diagonal', 95.0, 5.8, 'left', 'roadside', 4.0, 1.7, -0.06),

  v1Builder.lineTick('tick_rs_6', 'seg_poly_west', 21.0, 5.8, 'right', 'roadside', 4.1, 1.7),
  v1Builder.lineTick('tick_rs_7', 'seg_poly_nw', 24.0, 5.8, 'left', 'roadside', 4.2, 1.7),
  v1Builder.lineTick('tick_rs_8', 'seg_poly_north', 17.0, 5.8, 'right', 'roadside', 4.0, 1.7),

  v1Builder.lineTick('tick_rs_9', 'seg_top_straight', 20.0, 5.8, 'left', 'roadside', 4.1, 1.7),
  v1Builder.lineTick('tick_rs_10', 'seg_top_straight', 300.0, 5.8, 'left', 'roadside', 4.1, 1.7),

  // Curves (R=18..23): outer side >= 9.8 cm (clear of 12.5 cm forward sensor swing), inner >= 6.4 cm
  v1Builder.arcTick('tick_rs_11', 'arc_top_right', 0.50, 9.8, 'left', 3.8, 1.7),
  v1Builder.arcTick('tick_rs_12', 'arc_s_curve_1', 0.55, 8.8, 'right', 3.8, 1.7),
  v1Builder.arcTick('tick_rs_13', 'arc_s_curve_2', 0.35, 8.8, 'left', 4.0, 1.8),
  v1Builder.arcTick('tick_rs_14', 'arc_s_curve_2', 0.72, 10.0, 'right', 3.8, 1.7),
  v1Builder.arcTick('tick_rs_15', 'arc_s_curve_3', 0.45, 10.0, 'left', 3.8, 1.7),
  v1Builder.arcTick('tick_rs_16', 'arc_s_curve_3', 0.80, 6.8, 'right', 3.8, 1.7),

  v1Builder.arcTick('tick_rs_17', 'arc_u_hairpin_center', 0.25, 10.0, 'right', 3.8, 1.7),
  v1Builder.arcTick('tick_rs_18', 'arc_u_hairpin_center', 0.55, 10.0, 'right', 4.0, 1.8),
  v1Builder.arcTick('tick_rs_19', 'arc_u_hairpin_center', 0.75, 6.8, 'left', 3.8, 1.7),

  v1Builder.lineTick('tick_rs_20', 'seg_ene_cross_2', 24.0, 5.8, 'right', 'roadside', 4.1, 1.7),
  v1Builder.lineTick('tick_rs_21', 'seg_east_drop', 28.0, 5.8, 'left', 'roadside', 4.2, 1.7),

  v1Builder.arcTick('tick_rs_22', 'arc_bottom_right', 0.50, 9.8, 'left', 3.8, 1.7),
  v1Builder.lineTick('tick_rs_23', 'seg_bottom_solid_1', 32.0, 5.8, 'left', 'roadside', 4.0, 1.7),
  v1Builder.arcTick('tick_rs_24', 'arc_u_hairpin_bottom_left', 0.50, 10.0, 'left', 3.8, 1.7),
];

const v1Cones: TrafficCone[] = [
  { id: 'cone_hex_center', x: V1_HEX_CENTER.x, y: V1_HEX_CENTER.y, radius: 3.5, baseSize: 8.2 },
  { id: 'cone_fork_w', x: 162.0, y: 54.0 },
  { id: 'cone_fork_e', x: 294.0, y: 54.0 },
  { id: 'cone_poly_1', x: 92.0, y: 58.0 },
  { id: 'cone_poly_2', x: 22.0, y: 42.0 },
  { id: 'cone_poly_3', x: 24.0, y: 120.0 },
  { id: 'cone_poly_4', x: 26.0, y: 200.0 },
  { id: 'cone_poly_5', x: 42.0, y: 260.0 },
  { id: 'cone_uhairpin_center', x: 138.0, y: 162.0 },
  { id: 'cone_center_mid', x: 240.0, y: 146.0 },
  { id: 'cone_cross_nw', x: 130.0, y: 118.0 },
  { id: 'cone_cross_se', x: 222.0, y: 204.0 },
  { id: 'cone_scurve_1', x: 404.0, y: 52.0 },
  { id: 'cone_scurve_2', x: 344.0, y: 92.0 },
  { id: 'cone_scurve_3', x: 404.0, y: 122.0 },
  { id: 'cone_east_drop', x: 402.0, y: 215.0 },
  { id: 'cone_bot_west', x: 105.0, y: 242.0 },
  { id: 'cone_bot_mid', x: 205.0, y: 240.0 },
  { id: 'cone_bot_east', x: 315.0, y: 235.0 },
  { id: 'cone_bot_outer', x: 382.0, y: 268.0 },
];

const v1ZoneLabels: TrackZoneLabel[] = [
  { id: 'zone_start', x: 125.0, y: 210.0, title: 'START / FINISH PAD', subtitle: '0° East · ±45cm 净空' },
  { id: 'zone_poly', x: 74.0, y: 44.0, title: '多边形锐角区', subtitle: '60° / 45° / 90°' },
  { id: 'zone_hex', x: 228.0, y: 48.0, title: '六边形环岛', subtitle: 'Y分叉±35° · R32.5cm' },
  { id: 'zone_scurve', x: 360.0, y: 76.0, title: '连续 S 弯', subtitle: 'R18~20cm' },
  { id: 'zone_cross', x: 175.0, y: 158.0, title: '双 8 字交叉 (67°)', subtitle: '20ms 陀螺保持穿越' },
  { id: 'zone_dash_1', x: 274.0, y: 273.0, title: '虚线区 #1', subtitle: '6.0cm / 4.5cm 间隙' },
  { id: 'zone_dash_2', x: 275.0, y: 161.0, title: '虚线区 #2', subtitle: '6.0cm / 4.5cm 间隙' },
];

const V1_ROUTE_C = `#include "route.h"

#ifndef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 0
#endif

#if (ROUTE_SCHEME_SELECT == 0)
#define PRESET_ROUTE_ENABLED 0
#define ESC_ENABLED 0
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    /* 方案 0：PRESET_ROUTE_ENABLED=0 纯高速巡线 */
};

#elif (ROUTE_SCHEME_SELECT == 1)
#define PRESET_ROUTE_ENABLED 1
#define ESC_ENABLED 0
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    { 210.03f, 0U, CUSTOM_TURN, 65, 50.0f, -60.0f,  false, 5.5f }, /* 0: START(125,224) -> NNW斜线过双交叉 -> 多边形 60° 左折西 */
    { 30.00f,  0U, CUSTOM_TURN, 65, 50.0f,  45.0f,  true,  0.0f }, /* 1: poly_west -> 45° 右折 NW */
    { 44.00f,  0U, CUSTOM_TURN, 65, 50.0f,  45.0f,  true,  0.0f }, /* 2: poly_nw -> 45° 右折北 */
    { 30.00f,  0U, RIGHT,       65, 50.0f,   0.0f,  true,  0.0f }, /* 3: poly_north -> 90° 右转上顶边 */
    ROUTE_FORK_RIGHT(45.00f, 75, 60.0f),                            /* 4: 顶边东行至 Y 型分叉口，选右支 +35° 进环岛引线 */
    { 114.00f, 0U, HEXAGON,     75, 50.0f, -430.0f, false, 21.0f }, /* 5: 分叉引线至 V4 -> 局部 INS 逆时针绕六边形环岛一圈 */
    { 124.00f, 0U, CUSTOM_TURN, 75, 55.0f,  35.0f,  true,  0.0f }, /* 6: 出环 V5 -> FORK_MERGE 右折 +35° 并回主环顶边 */
    ROUTE_STOP(1185.00f, 60, 50.0f),                                /* 7: 沿主环过 S 弯、双交叉、U 发卡、虚线与干扰区回到起点停车 */
};

#elif (ROUTE_SCHEME_SELECT == 2)
#define PRESET_ROUTE_ENABLED 0
#define ESC_ENABLED 1
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    /* 方案 2：负压风扇极速纯巡线 (ESC=1) */
};
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
`;

const BLUE_COMPETITION_V1: TrackMap = {
  id: 'blue_competition_v1',
  name: '全要素竞赛主图 (420×280 cm)',
  description:
    '融合图一与图二要素：多边形折角(60/45/90°)、连续S弯、双8字交叉(67°)、双虚线段、Y型分叉+六边形环岛、38条路侧干扰白条及20个锥桶。',
  width_cm: 420.0,
  height_cm: 280.0,
  line_width_cm: 2.6,
  start_point: { ...V1_START_POINT },
  start_heading_rad: V1_START_HEADING_RAD,
  start_pad: { width_cm: 14.0, length_cm: 19.0 },
  segments: v1Segments,
  arcs: v1Arcs,
  interference_ticks: v1Ticks,
  cones: v1Cones,
  zone_labels: v1ZoneLabels,
  recommended_route_c: V1_ROUTE_C,
};

// ============================================================================
// Preset Map 2: blue_figure8_interference (380 x 260 cm, Image-2 pure loop)
// ============================================================================
const F8_START_POINT: Point2D = { x: 125.0, y: 210.0 };
const F8_START_HEADING_RAD = 0.0;
const f8Builder = new LoopBuilder({ x: 80.0, y: 210.0 }, 0.0);
f8Builder.addLine('f8_start', 95.0);
f8Builder.addArc('f8_arc_start_nw', 22.0, -120.0);
const f8NwLen = (f8Builder.cur.y - 68.0) / Math.sin(60.0 * D2R);
const f8NwSeg = f8Builder.addLine('f8_nw_diag', f8NwLen);
const f8Rtl = (f8Builder.cur.y - 26.0) / (1.0 + Math.cos(60.0 * D2R));
f8Builder.addArc('f8_arc_tl', f8Rtl, 120.0);
f8Builder.h = 0.0;
f8Builder.addLine('f8_top', 330.0 - f8Builder.cur.x);
f8Builder.addArc('f8_arc_tr', 20.0, 90.0);
f8Builder.addArc('f8_s1', 18.0, 35.0);
f8Builder.addArc('f8_s2', 18.0, -70.0);
f8Builder.addArc('f8_s3', 18.0, 118.0); // -> +173 deg WSW
const f8Cross1T = intersectRayWithLine(f8Builder.cur.x, f8Builder.cur.y, f8Builder.h, f8NwSeg);
f8Builder.addLine('f8_wsw_cross1', f8Cross1T + 38.0);
f8Builder.addArc('f8_uhairpin_center', 20.0, -180.0); // -> -7 deg ENE
const f8Cross2T = intersectRayWithLine(f8Builder.cur.x, f8Builder.cur.y, f8Builder.h, f8NwSeg);
f8Builder.addLine('f8_ene_cross2', f8Cross2T + 100.0);
f8Builder.addArc('f8_arc_east_down', 22.0, 97.0);
f8Builder.addLine('f8_east_drop', 248.0 - 22.0 - f8Builder.cur.y);
f8Builder.addArc('f8_arc_br', 22.0, 90.0);
f8Builder.h = Math.PI;
const f8BotLen = f8Builder.cur.x - 80.0;
f8Builder.addLine('f8_bot1', 50.0);
f8Builder.addLine('f8_bot_dash', 48.0, { dashed: true, dashLength: 6.0, gapLength: 4.5 });
f8Builder.addLine('f8_bot2', f8BotLen - 98.0);
f8Builder.addArc('f8_uhairpin_bl', 19.0, 180.0);

const f8Ticks: InterferenceTick[] = [
  // 12 near-edge sensor-active ticks along straights
  f8Builder.lineTick('f8_ne_1', 'f8_top', 28.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_2', 'f8_top', 60.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_3', 'f8_top', 92.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_4', 'f8_top', 124.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_5', 'f8_top', 156.0, 4.2, 'left', 'near_edge', 3.6, 1.7),

  f8Builder.lineTick('f8_ne_6', 'f8_wsw_cross1', 35.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_7', 'f8_wsw_cross1', 68.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_8', 'f8_wsw_cross1', 102.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_9', 'f8_wsw_cross1', 135.0, 4.2, 'left', 'near_edge', 3.6, 1.7),

  f8Builder.lineTick('f8_ne_10', 'f8_bot2', 24.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_11', 'f8_bot2', 56.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  f8Builder.lineTick('f8_ne_12', 'f8_bot2', 88.0, 4.2, 'right', 'near_edge', 3.6, 1.7),

  // 20 dense roadside ticks around U-hairpins, wavy S-bends, and crossing approaches
  f8Builder.lineTick('f8_rs_1', 'f8_start', 18.0, 5.8, 'left', 'roadside', 4.0, 1.7),
  f8Builder.lineTick('f8_rs_2', 'f8_start', 76.0, 5.8, 'right', 'roadside', 4.0, 1.7),
  f8Builder.arcTick('f8_rs_3', 'f8_arc_tl', 0.35, 9.2, 'left', 3.8, 1.7),
  f8Builder.arcTick('f8_rs_4', 'f8_arc_tl', 0.70, 6.2, 'right', 3.8, 1.7),
  f8Builder.arcTick('f8_rs_5', 'f8_arc_tr', 0.50, 9.8, 'left', 3.8, 1.7),
  f8Builder.arcTick('f8_rs_6', 'f8_s1', 0.50, 8.8, 'right', 3.8, 1.7),
  f8Builder.arcTick('f8_rs_7', 'f8_s2', 0.40, 8.8, 'left', 4.0, 1.7),
  f8Builder.arcTick('f8_rs_8', 'f8_s2', 0.75, 10.0, 'right', 3.8, 1.7),
  f8Builder.arcTick('f8_rs_9', 'f8_s3', 0.45, 10.0, 'left', 3.8, 1.7),
  f8Builder.arcTick('f8_rs_10', 'f8_s3', 0.80, 6.8, 'right', 3.8, 1.7),
  f8Builder.lineTick('f8_rs_11', 'f8_nw_diag', 36.0, 5.8, 'left', 'roadside', 4.1, 1.7),
  f8Builder.lineTick('f8_rs_12', 'f8_nw_diag', 92.0, 5.8, 'right', 'roadside', 4.1, 1.7),
  f8Builder.arcTick('f8_rs_13', 'f8_uhairpin_center', 0.30, 10.0, 'right', 3.8, 1.7),
  f8Builder.arcTick('f8_rs_14', 'f8_uhairpin_center', 0.65, 10.0, 'right', 3.8, 1.7),
  f8Builder.lineTick('f8_rs_15', 'f8_ene_cross2', 24.0, 5.8, 'right', 'roadside', 4.0, 1.7),
  f8Builder.lineTick('f8_rs_16', 'f8_ene_cross2', 110.0, 5.8, 'left', 'roadside', 4.0, 1.7),
  f8Builder.lineTick('f8_rs_17', 'f8_east_drop', 26.0, 5.8, 'left', 'roadside', 4.1, 1.7),
  f8Builder.arcTick('f8_rs_18', 'f8_arc_br', 0.50, 9.8, 'left', 3.8, 1.7),
  f8Builder.lineTick('f8_rs_19', 'f8_bot1', 25.0, 5.8, 'left', 'roadside', 4.0, 1.7),
  f8Builder.arcTick('f8_rs_20', 'f8_uhairpin_bl', 0.50, 10.0, 'left', 3.8, 1.7),
];

const f8Cones: TrafficCone[] = [
  { id: 'f8_cone_1', x: 76.0, y: 58.0 },
  { id: 'f8_cone_2', x: 356.0, y: 60.0 },
  { id: 'f8_cone_3', x: 354.0, y: 120.0 },
  { id: 'f8_cone_4', x: 354.0, y: 205.0 },
  { id: 'f8_cone_5', x: 130.0, y: 150.0 },
  { id: 'f8_cone_6', x: 245.0, y: 74.0 },
  { id: 'f8_cone_7', x: 245.0, y: 192.0 },
  { id: 'f8_cone_8', x: 50.0, y: 228.0 },
  { id: 'f8_cone_9', x: 315.0, y: 215.0 },
  { id: 'f8_cone_10', x: 185.0, y: 228.0 },
];

const F8_ROUTE_C = `#include "route.h"

#ifndef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 0
#endif

#if (ROUTE_SCHEME_SELECT == 0)
#define PRESET_ROUTE_ENABLED 0
#define ESC_ENABLED 0
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    /* 图二连续双交叉闭环：纯巡线 + 20ms 陀螺航向保持 */
};

#elif (ROUTE_SCHEME_SELECT == 1)
#define PRESET_ROUTE_ENABLED 0
#define ESC_ENABLED 1
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    /* 图二高速负压模式 (ESC=1, 120 cm/s) */
};
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
`;

const BLUE_FIGURE8_INTERFERENCE: TrackMap = {
  id: 'blue_figure8_interference',
  name: '图二双交叉强干扰环路 (380×260 cm)',
  description:
    '仿图二连续光滑环路：U型发卡弯、波浪S弯、双斜向8字交叉、虚线穿越与32条密集路侧短白条干扰。',
  width_cm: 380.0,
  height_cm: 260.0,
  line_width_cm: 2.6,
  start_point: { ...F8_START_POINT },
  start_heading_rad: F8_START_HEADING_RAD,
  start_pad: { width_cm: 14.0, length_cm: 19.0 },
  segments: [
    ...f8Builder.lines.map(({ id, p1, p2, dashed, dashLength, gapLength }) => ({
      id,
      p1,
      p2,
      ...(dashed ? { dashed, dashLength, gapLength } : {}),
    })),
    makeStartCrossbar('f8_start_crossbar', F8_START_POINT, F8_START_HEADING_RAD, 4.2, 2.0),
  ],
  arcs: f8Builder.arcs.map(({ id, cx, cy, radius, startAngle, endAngle, anticlockwise }) => ({
    id,
    cx,
    cy,
    radius,
    startAngle,
    endAngle,
    anticlockwise,
  })),
  interference_ticks: f8Ticks,
  cones: f8Cones,
  zone_labels: [
    { id: 'f8_z_start', x: 125.0, y: 196.0, title: 'START / FINISH', subtitle: '0° East' },
    { id: 'f8_z_cross', x: 175.0, y: 140.0, title: '双 8 字交叉', subtitle: '67° 陀螺保持穿越' },
    { id: 'f8_z_scurve', x: 325.0, y: 74.0, title: '波浪 S 弯', subtitle: 'R18~20cm' },
    { id: 'f8_z_dash', x: 224.0, y: 249.0, title: '虚线穿越区', subtitle: '6.0cm / 4.5cm' },
  ],
  recommended_route_c: F8_ROUTE_C,
};

// ============================================================================
// Preset Map 3: blue_calibration_oval (300 x 190 cm, fast tuning loop)
// ============================================================================
const CAL_START_POINT: Point2D = { x: 105.0, y: 150.0 };
const CAL_START_HEADING_RAD = 0.0;
const calBuilder = new LoopBuilder({ x: 60.0, y: 150.0 }, 0.0);
calBuilder.addLine('cal_start', 90.0); // 60 -> 150
calBuilder.addLine('cal_dash', 48.0, { dashed: true, dashLength: 6.0, gapLength: 4.5 }); // 150 -> 198
calBuilder.addLine('cal_south_out', 42.0); // 198 -> 240
calBuilder.addArc('cal_arc_se', 26.0, -90.0);
calBuilder.addLine('cal_east', 58.0); // 124 -> 66
calBuilder.addArc('cal_arc_ne', 26.0, -90.0);
calBuilder.addLine('cal_north', 180.0); // 240 -> 60
calBuilder.addArc('cal_arc_nw', 26.0, -90.0);
calBuilder.addLine('cal_west', 58.0); // 66 -> 124
calBuilder.addArc('cal_arc_sw', 26.0, -90.0);

const calTicks: InterferenceTick[] = [
  calBuilder.lineTick('cal_ne_1', 'cal_north', 30.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  calBuilder.lineTick('cal_ne_2', 'cal_north', 58.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  calBuilder.lineTick('cal_ne_3', 'cal_north', 86.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  calBuilder.lineTick('cal_ne_4', 'cal_north', 114.0, 4.2, 'right', 'near_edge', 3.6, 1.7),
  calBuilder.lineTick('cal_ne_5', 'cal_north', 142.0, 4.2, 'left', 'near_edge', 3.6, 1.7),
  calBuilder.lineTick('cal_rs_1', 'cal_east', 29.0, 5.8, 'right', 'roadside', 4.0, 1.7),
  calBuilder.lineTick('cal_rs_2', 'cal_west', 29.0, 5.8, 'right', 'roadside', 4.0, 1.7),
  calBuilder.arcTick('cal_rs_3', 'cal_arc_ne', 0.5, 9.2, 'right', 3.8, 1.7),
  calBuilder.arcTick('cal_rs_4', 'cal_arc_nw', 0.5, 9.2, 'right', 3.8, 1.7),
];

const calCones: TrafficCone[] = [
  { id: 'cal_cone_1', x: 95.0, y: 95.0 },
  { id: 'cal_cone_2', x: 205.0, y: 95.0 },
  { id: 'cal_cone_3', x: 20.0, y: 20.0 },
  { id: 'cal_cone_4', x: 280.0, y: 20.0 },
  { id: 'cal_cone_5', x: 20.0, y: 170.0 },
  { id: 'cal_cone_6', x: 280.0, y: 170.0 },
];

const CAL_ROUTE_C = `#include "route.h"

#ifndef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 0
#endif

#if (ROUTE_SCHEME_SELECT == 0)
#define PRESET_ROUTE_ENABLED 0
#define ESC_ENABLED 0
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    /* 紧凑标定椭圆：纯巡线调参 */
};

#elif (ROUTE_SCHEME_SELECT == 1)
#define PRESET_ROUTE_ENABLED 0
#define ESC_ENABLED 1
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    /* 紧凑标定椭圆：负压风扇高速测试 (ESC=1) */
};
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
`;

const BLUE_CALIBRATION_OVAL: TrackMap = {
  id: 'blue_calibration_oval',
  name: '紧凑高速标定跑道 (300×190 cm)',
  description:
    '直道+虚线+R26cm标准圆弧+典型近边白条干扰，适合快速标定 500Hz LADRC / PID 与负压巡航速度。',
  width_cm: 300.0,
  height_cm: 190.0,
  line_width_cm: 2.6,
  start_point: { ...CAL_START_POINT },
  start_heading_rad: CAL_START_HEADING_RAD,
  start_pad: { width_cm: 14.0, length_cm: 19.0 },
  segments: [
    ...calBuilder.lines.map(({ id, p1, p2, dashed, dashLength, gapLength }) => ({
      id,
      p1,
      p2,
      ...(dashed ? { dashed, dashLength, gapLength } : {}),
    })),
    makeStartCrossbar('cal_start_crossbar', CAL_START_POINT, CAL_START_HEADING_RAD, 4.2, 2.0),
  ],
  arcs: calBuilder.arcs.map(({ id, cx, cy, radius, startAngle, endAngle, anticlockwise }) => ({
    id,
    cx,
    cy,
    radius,
    startAngle,
    endAngle,
    anticlockwise,
  })),
  interference_ticks: calTicks,
  cones: calCones,
  zone_labels: [
    { id: 'cal_z_start', x: 105.0, y: 136.0, title: 'START / FINISH', subtitle: '45cm 净空' },
    { id: 'cal_z_dash', x: 174.0, y: 162.0, title: '虚线测试段', subtitle: '6.0cm / 4.5cm' },
    { id: 'cal_z_ticks', x: 150.0, y: 54.0, title: '近边白条干扰排', subtitle: '±3.5cm / 28cm 间距' },
  ],
  recommended_route_c: CAL_ROUTE_C,
};

// ============================================================================
// Preset Map Registry & Dynamic State API
// ============================================================================
import { FINALS_2026_A, FINALS_2026_B } from './finals_2026';

export const PRESET_TRACK_MAPS: TrackMap[] = [
  FINALS_2026_A,
  FINALS_2026_B,
  BLUE_COMPETITION_V1,
  BLUE_FIGURE8_INTERFERENCE,
  BLUE_CALIBRATION_OVAL,
];

function cloneTrackMap(map: TrackMap): TrackMap {
  return JSON.parse(JSON.stringify(map)) as TrackMap;
}

const customTrackMaps = new Map<string, TrackMap>();
let activeTrackMap: TrackMap = FINALS_2026_A;
let lineWidthOverrideCm: number | null = null;
let interferenceEnabled = true;

export function getActiveTrackMap(): TrackMap {
  return activeTrackMap;
}

export function getAvailableTrackMaps(): TrackMap[] {
  return [...PRESET_TRACK_MAPS, ...customTrackMaps.values()];
}

export function setActiveTrackMap(mapOrId: TrackMap | string): TrackMap {
  if (typeof mapOrId === 'string') {
    const preset = PRESET_TRACK_MAPS.find((m) => m.id === mapOrId);
    const custom = customTrackMaps.get(mapOrId);
    const found = preset ?? custom;
    if (!found) {
      throw new Error(`Unknown TrackMap id: "${mapOrId}"`);
    }
    activeTrackMap = found;
    return activeTrackMap;
  }
  if (!mapOrId || typeof mapOrId !== 'object') {
    throw new Error('setActiveTrackMap: expected a TrackMap object or id string');
  }
  const cloned = cloneTrackMap(mapOrId);
  if (!PRESET_TRACK_MAPS.some((m) => m.id === cloned.id)) {
    customTrackMaps.set(cloned.id, cloned);
  }
  activeTrackMap = cloned;
  return activeTrackMap;
}

function assertFiniteNum(val: unknown, label: string): number {
  if (typeof val !== 'number' || !Number.isFinite(val)) {
    throw new Error(`Invalid TrackMap field "${label}": expected finite number`);
  }
  return val;
}

function assertPoint2D(val: unknown, label: string): Point2D {
  if (!val || typeof val !== 'object') {
    throw new Error(`Invalid TrackMap field "${label}": expected {x, y}`);
  }
  const obj = val as Record<string, unknown>;
  return {
    x: assertFiniteNum(obj.x, `${label}.x`),
    y: assertFiniteNum(obj.y, `${label}.y`),
  };
}

export function validateAndParseTrackMapJson(jsonText: string): TrackMap {
  if (typeof jsonText !== 'string' || !jsonText.trim()) {
    throw new Error('TrackMap JSON is empty');
  }
  let raw: unknown;
  try {
    raw = JSON.parse(jsonText);
  } catch (err) {
    throw new Error(`Invalid JSON syntax: ${err instanceof Error ? err.message : String(err)}`);
  }
  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) {
    throw new Error('TrackMap JSON root must be an object');
  }
  const obj = raw as Record<string, unknown>;

  if (typeof obj.id !== 'string' || !obj.id.trim()) {
    throw new Error('TrackMap.id must be a non-empty string');
  }
  if (typeof obj.name !== 'string' || !obj.name.trim()) {
    throw new Error('TrackMap.name must be a non-empty string');
  }
  const width_cm = assertFiniteNum(obj.width_cm, 'width_cm');
  const height_cm = assertFiniteNum(obj.height_cm, 'height_cm');
  const line_width_cm = assertFiniteNum(obj.line_width_cm, 'line_width_cm');
  if (width_cm <= 0 || height_cm <= 0 || line_width_cm <= 0) {
    throw new Error('width_cm, height_cm, and line_width_cm must be > 0');
  }

  const start_point = assertPoint2D(obj.start_point, 'start_point');
  const start_heading_rad = assertFiniteNum(obj.start_heading_rad, 'start_heading_rad');

  if (!Array.isArray(obj.segments)) {
    throw new Error('TrackMap.segments must be an array');
  }
  const segments: TrackSegment[] = obj.segments.map((s, idx) => {
    if (!s || typeof s !== 'object') throw new Error(`segments[${idx}] must be an object`);
    const item = s as Record<string, unknown>;
    const seg: TrackSegment = {
      id: typeof item.id === 'string' && item.id ? item.id : `seg_${idx}`,
      p1: assertPoint2D(item.p1, `segments[${idx}].p1`),
      p2: assertPoint2D(item.p2, `segments[${idx}].p2`),
    };
    if (item.dashed !== undefined) seg.dashed = Boolean(item.dashed);
    if (item.dashLength !== undefined) seg.dashLength = assertFiniteNum(item.dashLength, `segments[${idx}].dashLength`);
    if (item.gapLength !== undefined) seg.gapLength = assertFiniteNum(item.gapLength, `segments[${idx}].gapLength`);
    if (item.width !== undefined) {
      const w = assertFiniteNum(item.width, `segments[${idx}].width`);
      if (w <= 0) throw new Error(`segments[${idx}].width must be > 0`);
      seg.width = w;
    }
    return seg;
  });

  if (!Array.isArray(obj.arcs)) {
    throw new Error('TrackMap.arcs must be an array');
  }
  const arcs: TrackArc[] = obj.arcs.map((a, idx) => {
    if (!a || typeof a !== 'object') throw new Error(`arcs[${idx}] must be an object`);
    const item = a as Record<string, unknown>;
    const radius = assertFiniteNum(item.radius, `arcs[${idx}].radius`);
    if (radius <= 0) throw new Error(`arcs[${idx}].radius must be > 0`);
    const arc: TrackArc = {
      id: typeof item.id === 'string' && item.id ? item.id : `arc_${idx}`,
      cx: assertFiniteNum(item.cx, `arcs[${idx}].cx`),
      cy: assertFiniteNum(item.cy, `arcs[${idx}].cy`),
      radius,
      startAngle: assertFiniteNum(item.startAngle, `arcs[${idx}].startAngle`),
      endAngle: assertFiniteNum(item.endAngle, `arcs[${idx}].endAngle`),
      anticlockwise: Boolean(item.anticlockwise),
    };
    if (item.width !== undefined) {
      const w = assertFiniteNum(item.width, `arcs[${idx}].width`);
      if (w <= 0) throw new Error(`arcs[${idx}].width must be > 0`);
      arc.width = w;
    }
    return arc;
  });

  if (segments.length === 0 && arcs.length === 0) {
    throw new Error('TrackMap must define at least one segment or arc');
  }

  const rawTicks = obj.interference_ticks ?? [];
  if (!Array.isArray(rawTicks)) throw new Error('TrackMap.interference_ticks must be an array');
  const interference_ticks: InterferenceTick[] = rawTicks.map((t, idx) => {
    if (!t || typeof t !== 'object') throw new Error(`interference_ticks[${idx}] must be an object`);
    const item = t as Record<string, unknown>;
    return {
      id: typeof item.id === 'string' && item.id ? item.id : `tick_${idx}`,
      x: assertFiniteNum(item.x, `interference_ticks[${idx}].x`),
      y: assertFiniteNum(item.y, `interference_ticks[${idx}].y`),
      angle: assertFiniteNum(item.angle, `interference_ticks[${idx}].angle`),
      length: assertFiniteNum(item.length, `interference_ticks[${idx}].length`),
      width: assertFiniteNum(item.width, `interference_ticks[${idx}].width`),
      kind: item.kind === 'near_edge' ? 'near_edge' : 'roadside',
      side: item.side === 'left' ? 'left' : 'right',
    };
  });

  const rawCones = obj.cones ?? [];
  if (!Array.isArray(rawCones)) throw new Error('TrackMap.cones must be an array');
  const cones: TrafficCone[] = rawCones.map((c, idx) => {
    if (!c || typeof c !== 'object') throw new Error(`cones[${idx}] must be an object`);
    const item = c as Record<string, unknown>;
    const cone: TrafficCone = {
      id: typeof item.id === 'string' && item.id ? item.id : `cone_${idx}`,
      x: assertFiniteNum(item.x, `cones[${idx}].x`),
      y: assertFiniteNum(item.y, `cones[${idx}].y`),
    };
    if (item.radius !== undefined) cone.radius = assertFiniteNum(item.radius, `cones[${idx}].radius`);
    if (item.baseSize !== undefined) cone.baseSize = assertFiniteNum(item.baseSize, `cones[${idx}].baseSize`);
    return cone;
  });

  let start_pad: { width_cm: number; length_cm: number } | undefined;
  if (obj.start_pad !== undefined) {
    if (!obj.start_pad || typeof obj.start_pad !== 'object') {
      throw new Error('TrackMap.start_pad must be an object');
    }
    const sp = obj.start_pad as Record<string, unknown>;
    start_pad = {
      width_cm: assertFiniteNum(sp.width_cm, 'start_pad.width_cm'),
      length_cm: assertFiniteNum(sp.length_cm, 'start_pad.length_cm'),
    };
  }

  let zone_labels: TrackZoneLabel[] | undefined;
  if (obj.zone_labels !== undefined) {
    if (!Array.isArray(obj.zone_labels)) throw new Error('TrackMap.zone_labels must be an array');
    zone_labels = obj.zone_labels.map((z, idx) => {
      if (!z || typeof z !== 'object') throw new Error(`zone_labels[${idx}] must be an object`);
      const item = z as Record<string, unknown>;
      if (typeof item.title !== 'string') throw new Error(`zone_labels[${idx}].title must be a string`);
      return {
        id: typeof item.id === 'string' && item.id ? item.id : `zone_${idx}`,
        x: assertFiniteNum(item.x, `zone_labels[${idx}].x`),
        y: assertFiniteNum(item.y, `zone_labels[${idx}].y`),
        title: item.title,
        ...(typeof item.subtitle === 'string' ? { subtitle: item.subtitle } : {}),
      };
    });
  }

  return {
    id: obj.id.trim(),
    name: obj.name.trim(),
    ...(typeof obj.description === 'string' ? { description: obj.description } : {}),
    width_cm,
    height_cm,
    line_width_cm,
    start_point,
    start_heading_rad,
    ...(start_pad ? { start_pad } : {}),
    segments,
    arcs,
    interference_ticks,
    cones,
    ...(zone_labels ? { zone_labels } : {}),
    ...(typeof obj.recommended_route_c === 'string'
      ? { recommended_route_c: obj.recommended_route_c }
      : {}),
  };
}

export function exportTrackMapJson(map?: TrackMap): string {
  return JSON.stringify(map ?? getActiveTrackMap(), null, 2);
}

export function setLineWidthOverrideCm(widthCm: number | null): void {
  if (widthCm === null) {
    lineWidthOverrideCm = null;
    return;
  }
  if (typeof widthCm !== 'number' || !Number.isFinite(widthCm) || widthCm <= 0) {
    throw new Error(`Invalid line width override: ${widthCm}`);
  }
  lineWidthOverrideCm = widthCm;
}

export function getEffectiveLineWidthCm(): number {
  return lineWidthOverrideCm ?? activeTrackMap.line_width_cm;
}

export function setInterferenceEnabled(enabled: boolean): void {
  interferenceEnabled = Boolean(enabled);
}

export function isInterferenceEnabled(): boolean {
  return interferenceEnabled;
}

// ============================================================================
// Backwards-Compatible Default Exports (for legacy callers referencing v1)
// ============================================================================
export const TRACK_WIDTH_CM = BLUE_COMPETITION_V1.width_cm;
export const TRACK_HEIGHT_CM = BLUE_COMPETITION_V1.height_cm;
export const TRACK_LINE_WIDTH_CM = BLUE_COMPETITION_V1.line_width_cm;
export const START_POINT: Point2D = V1_START_POINT;
export const START_HEADING_RAD = V1_START_HEADING_RAD;
export const HEXAGON_CENTER: Point2D = V1_HEX_CENTER;
export const HEXAGON_SIDE_CM = V1_HEX_SIDE_CM;
export const HEXAGON_VERTICES: Point2D[] = V1_HEX_VERTICES;
export const FORK_SPLIT_POINT: Point2D = V1_FORK_SPLIT;
export const FORK_MERGE_POINT: Point2D = V1_FORK_MERGE;
export const TRACK_SEGMENTS: TrackSegment[] = v1Segments;
export const TRACK_ARCS: TrackArc[] = v1Arcs;
export const INTERFERENCE_TICKS: InterferenceTick[] = v1Ticks;
export const TRAFFIC_CONES: TrafficCone[] = v1Cones;
export const TRACK_ZONE_LABELS: TrackZoneLabel[] = v1ZoneLabels;

export const TRACK_LOOP_METRICS = {
  mainLoopLengthCm: v1Builder.totalLength(),
  startOffsetInSegmentCm: V1_START_POINT.x - 80.0,
  forkLegLengthCm: Math.hypot(
    V1_HEX_VERTICES[4].x - V1_FORK_SPLIT.x,
    V1_HEX_VERTICES[4].y - V1_FORK_SPLIT.y
  ),
  mergeLegLengthCm: Math.hypot(
    V1_FORK_MERGE.x - V1_HEX_VERTICES[5].x,
    V1_FORK_MERGE.y - V1_HEX_VERTICES[5].y
  ),
};

// ============================================================================
// Dynamic Geometry & White-Pixel Queries
// ============================================================================
export function pointToSegmentDistance(
  px: number,
  py: number,
  x1: number,
  y1: number,
  x2: number,
  y2: number
): { distance: number; t: number; projX: number; projY: number } {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq === 0) {
    const d = Math.hypot(px - x1, py - y1);
    return { distance: d, t: 0, projX: x1, projY: y1 };
  }
  let t = ((px - x1) * dx + (py - y1) * dy) / lenSq;
  t = Math.max(0, Math.min(1, t));
  const projX = x1 + t * dx;
  const projY = y1 + t * dy;
  const distance = Math.hypot(px - projX, py - projY);
  return { distance, t, projX, projY };
}

function wrapPosTwoPi(rad: number): number {
  const m = rad % TWO_PI;
  return m < 0 ? m + TWO_PI : m;
}

function isAngleOnArc(
  theta: number,
  startAngle: number,
  endAngle: number,
  anticlockwise: boolean
): boolean {
  if (Math.abs(endAngle - startAngle) >= TWO_PI - 1e-6) return true;
  if (!anticlockwise) {
    const span = wrapPosTwoPi(endAngle - startAngle);
    const delta = wrapPosTwoPi(theta - startAngle);
    return delta <= span + 1e-6;
  } else {
    const span = wrapPosTwoPi(startAngle - endAngle);
    const delta = wrapPosTwoPi(startAngle - theta);
    return delta <= span + 1e-6;
  }
}

function pointToArcDistance(px: number, py: number, arc: TrackArc): number {
  const dx = px - arc.cx;
  const dy = py - arc.cy;
  const r = Math.hypot(dx, dy);
  const theta = Math.atan2(dy, dx);
  if (isAngleOnArc(theta, arc.startAngle, arc.endAngle, arc.anticlockwise)) {
    return Math.abs(r - arc.radius);
  }
  const sx = arc.cx + arc.radius * Math.cos(arc.startAngle);
  const sy = arc.cy + arc.radius * Math.sin(arc.startAngle);
  const ex = arc.cx + arc.radius * Math.cos(arc.endAngle);
  const ey = arc.cy + arc.radius * Math.sin(arc.endAngle);
  return Math.min(Math.hypot(px - sx, py - sy), Math.hypot(px - ex, py - ey));
}

function isOnInterferenceTick(px: number, py: number, tick: InterferenceTick): boolean {
  const dx = px - tick.x;
  const dy = py - tick.y;
  const c = Math.cos(tick.angle);
  const s = Math.sin(tick.angle);
  const u = dx * c + dy * s;
  const v = -dx * s + dy * c;
  return Math.abs(u) <= tick.length / 2 && Math.abs(v) <= tick.width / 2;
}

/**
 * Full white-pixel test: reads getActiveTrackMap(), getEffectiveLineWidthCm(),
 * and isInterferenceEnabled() dynamically in real time.
 */
export function isWhiteAt(px: number, py: number): boolean {
  const map = getActiveTrackMap();
  const effectiveWidth = getEffectiveLineWidthCm();

  for (let i = 0; i < map.segments.length; ++i) {
    const seg = map.segments[i];
    const halfWidth = (seg.width ?? effectiveWidth) / 2;
    const { distance, t } = pointToSegmentDistance(px, py, seg.p1.x, seg.p1.y, seg.p2.x, seg.p2.y);
    if (distance <= halfWidth) {
      if (seg.dashed) {
        const segLen = Math.hypot(seg.p2.x - seg.p1.x, seg.p2.y - seg.p1.y);
        const distAlong = t * segLen;
        const dash = seg.dashLength ?? 6.0;
        const gap = seg.gapLength ?? 4.5;
        const period = dash + gap;
        const mod = distAlong % period;
        if (mod > dash) {
          continue;
        }
      }
      return true;
    }
  }

  for (let i = 0; i < map.arcs.length; ++i) {
    const arc = map.arcs[i];
    const halfWidth = (arc.width ?? effectiveWidth) / 2;
    if (pointToArcDistance(px, py, arc) <= halfWidth) {
      return true;
    }
  }

  if (isInterferenceEnabled()) {
    for (let i = 0; i < map.interference_ticks.length; ++i) {
      if (isOnInterferenceTick(px, py, map.interference_ticks[i])) {
        return true;
      }
    }
  }

  return false;
}

export function isSensorOnTrackLine(sx: number, sy: number, halfWidth?: number): boolean {
  void halfWidth;
  return isWhiteAt(sx, sy);
}
