/**
 * Procedural "curve gallery": generic open test courses, one curve type each
 * (large / medium / tight arcs, hairpins, S-bends, sharp polyline corners from
 * 30 deg to 135 deg, zig-zags, chicanes, decreasing-radius spirals, dashed
 * curves). They are deliberately NOT tuned to any concrete competition track:
 * the controller profiles are validated against the whole family so that the
 * settings stay portable to the (unpublished) official track.
 */
import { LoopBuilder, type Point2D, type TrackMap } from './map_data';

export type GalleryElement =
  | { kind: 'line'; len: number; dashed?: boolean }
  /** sweepDeg > 0 turns right (clockwise on screen), < 0 turns left. */
  | { kind: 'arc'; radius: number; sweepDeg: number }
  /** Sharp polyline corner, deg > 0 right, < 0 left. */
  | { kind: 'corner'; deg: number };

export interface GalleryCourse {
  map: TrackMap;
  /** Exit straight (finish check): car must travel along it past `finish_along_cm`. */
  exit: { p1: Point2D; p2: Point2D; heading: number };
  finish_along_cm: number;
  feature_length_cm: number;
}

export interface GalleryOptions {
  lead_cm?: number;
  exit_cm?: number;
  line_width_cm?: number;
}

export function buildGalleryCourse(
  id: string,
  name: string,
  feature: GalleryElement[],
  opts: GalleryOptions = {}
): GalleryCourse {
  const lead = opts.lead_cm ?? 110;
  const exitLen = opts.exit_cm ?? 90;
  const b = new LoopBuilder({ x: 0, y: 0 }, 0);
  b.addLine(`${id}_lead`, lead);
  let featureLen = 0;
  feature.forEach((el, i) => {
    if (el.kind === 'line') {
      b.addLine(`${id}_l${i}`, el.len, el.dashed ? { dashed: true, dashLength: 6.0, gapLength: 4.5 } : undefined);
      featureLen += el.len;
    } else if (el.kind === 'arc') {
      b.addArc(`${id}_a${i}`, el.radius, el.sweepDeg);
      featureLen += (el.radius * Math.abs(el.sweepDeg) * Math.PI) / 180;
    } else {
      b.turnSharp(el.deg);
    }
  });
  const exitSeg = b.addLine(`${id}_exit`, exitLen);

  // Bounding box (arcs sampled) -> translate into positive canvas space.
  const pts: Point2D[] = [];
  for (const s of b.lines) pts.push(s.p1, s.p2);
  for (const a of b.arcs) {
    for (let k = 0; k <= 24; k++) {
      const t = a.startAngle + ((a.endAngle - a.startAngle) * k) / 24;
      pts.push({ x: a.cx + a.radius * Math.cos(t), y: a.cy + a.radius * Math.sin(t) });
    }
  }
  const margin = 40;
  const minX = Math.min(...pts.map((p) => p.x));
  const minY = Math.min(...pts.map((p) => p.y));
  const maxX = Math.max(...pts.map((p) => p.x));
  const maxY = Math.max(...pts.map((p) => p.y));
  const ox = margin - minX;
  const oy = margin - minY;
  const tp = (p: Point2D): Point2D => ({ x: p.x + ox, y: p.y + oy });

  const map: TrackMap = {
    id,
    name,
    description: 'Procedural curve-gallery test course (generic, not tied to any official track).',
    width_cm: maxX - minX + 2 * margin,
    height_cm: maxY - minY + 2 * margin,
    line_width_cm: opts.line_width_cm ?? 2.6,
    start_point: tp({ x: 25, y: 0 }),
    start_heading_rad: 0,
    segments: b.lines.map(({ id: sid, p1, p2, dashed, dashLength, gapLength }) => ({
      id: sid,
      p1: tp(p1),
      p2: tp(p2),
      ...(dashed ? { dashed, dashLength, gapLength } : {}),
    })),
    arcs: b.arcs.map(({ id: aid, cx, cy, radius, startAngle, endAngle, anticlockwise }) => ({
      id: aid,
      cx: cx + ox,
      cy: cy + oy,
      radius,
      startAngle,
      endAngle,
      anticlockwise,
    })),
    interference_ticks: [],
    cones: [],
  };
  return {
    map,
    exit: { p1: tp(exitSeg.p1), p2: tp(exitSeg.p2), heading: exitSeg.heading },
    finish_along_cm: Math.min(55, exitLen - 20),
    feature_length_cm: featureLen,
  };
}

export interface GalleryCase {
  id: string;
  name: string;
  feature: GalleryElement[];
}

/** Generic curve family (both turning directions). */
export function curveGalleryCases(): GalleryCase[] {
  const cases: GalleryCase[] = [];
  for (const dir of [1, -1]) {
    const d = dir > 0 ? 'R' : 'L';
    for (const r of [50, 30, 20, 15, 12, 10]) {
      cases.push({
        id: `arc90_r${r}_${d}`,
        name: `${r} cm arc 90° ${d}`,
        feature: [{ kind: 'arc', radius: r, sweepDeg: 90 * dir }],
      });
    }
    for (const r of [20, 12]) {
      cases.push({
        id: `hairpin_r${r}_${d}`,
        name: `${r} cm hairpin 180° ${d}`,
        feature: [{ kind: 'arc', radius: r, sweepDeg: 180 * dir }],
      });
    }
    for (const deg of [30, 45, 60, 90, 120, 135]) {
      cases.push({
        id: `corner${deg}_${d}`,
        name: `sharp ${deg}° corner ${d}`,
        feature: [{ kind: 'corner', deg: deg * dir }],
      });
    }
    cases.push({
      id: `s_r18_${d}`,
      name: `S-bend R18 ${d}`,
      feature: [
        { kind: 'arc', radius: 18, sweepDeg: 70 * dir },
        { kind: 'arc', radius: 18, sweepDeg: -140 * dir },
        { kind: 'arc', radius: 18, sweepDeg: 70 * dir },
      ],
    });
    cases.push({
      id: `zigzag45_${d}`,
      name: `45° zig-zag ${d}`,
      feature: [
        { kind: 'corner', deg: 45 * dir },
        { kind: 'line', len: 25 },
        { kind: 'corner', deg: -90 * dir },
        { kind: 'line', len: 25 },
        { kind: 'corner', deg: 90 * dir },
        { kind: 'line', len: 25 },
        { kind: 'corner', deg: -45 * dir },
      ],
    });
    cases.push({
      id: `chicane90_${d}`,
      name: `90° chicane (30 cm) ${d}`,
      feature: [
        { kind: 'corner', deg: 90 * dir },
        { kind: 'line', len: 30 },
        { kind: 'corner', deg: -90 * dir },
      ],
    });
    cases.push({
      id: `spiral_${d}`,
      name: `decreasing-radius spiral ${d}`,
      feature: [
        { kind: 'arc', radius: 40, sweepDeg: 60 * dir },
        { kind: 'arc', radius: 22, sweepDeg: 60 * dir },
        { kind: 'arc', radius: 13, sweepDeg: 60 * dir },
      ],
    });
    cases.push({
      id: `dashed_corner60_${d}`,
      name: `dashed lead-in + 60° corner ${d}`,
      feature: [
        { kind: 'line', len: 33, dashed: true },
        { kind: 'line', len: 20 },
        { kind: 'corner', deg: 60 * dir },
      ],
    });
  }
  return cases;
}
