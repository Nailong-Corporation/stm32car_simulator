import {
  GrayKind,
  type GrayObservation,
} from './types';
import {
  GRAY_CHANNEL_COUNT,
  GRAY_MASK_ALL,
  GRAY_FORK_NARROW_MAX_WIDTH,
  SENSOR_FILTER_SAMPLES,
  SENSOR_MAX_REGION_WIDTH,
  SENSOR_CONTINUITY_DISTANCE,
  SENSOR_CONTINUITY_MARGIN,
  GRAY_INVERT_ENABLED,
  FLOOR_SEAM_FILTER_ENABLED,
} from './config';

const GRAY_MAX_REGIONS = GRAY_CHANNEL_COUNT >> 1;
const WEIGHTS = Array.from(
  { length: GRAY_CHANNEL_COUNT },
  (_, i) => ((2 * i - (GRAY_CHANNEL_COUNT - 1)) * 7.0) / (GRAY_CHANNEL_COUNT - 1)
);

export class GraySensorModel {
  public history: number[] = new Array(SENSOR_FILTER_SAMPLES).fill(0);
  public next = 0;
  public count = 0;

  public reset(): void {
    this.history.fill(0);
    this.next = 0;
    this.count = 0;
  }
}

/**
 * Exact 1:1 port of src/gray_sensor.c: gray_classify
 */
export function grayClassify(
  line_mask: number,
  have_previous: boolean,
  previous: number
): GrayObservation {
  const mask = line_mask & GRAY_MASK_ALL;
  const result: GrayObservation = {
    kind: GrayKind.GRAY_NONE,
    raw_mask: 0,
    line_mask: mask,
    selected_mask: 0,
    white_count: 0,
    region_count: 0,
    position: 0,
    prefilter_mask: mask,
    seam_mask: 0,
  };

  const masks: number[] = new Array(GRAY_MAX_REGIONS).fill(0);
  const widths: number[] = new Array(GRAY_MAX_REGIONS).fill(0);
  const positions: number[] = new Array(GRAY_MAX_REGIONS).fill(0);
  let in_region = false;
  let wide = false;

  for (let i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
    if ((mask & (1 << i)) === 0) {
      in_region = false;
      continue;
    }
    if (!in_region) {
      result.region_count++;
      in_region = true;
    }
    const region = result.region_count - 1;
    masks[region] |= 1 << i;
    widths[region]++;
    result.white_count++;
    positions[region] += WEIGHTS[i];
  }

  if (result.white_count === 0) return result;

  for (let i = 0; i < result.region_count; ++i) {
    positions[i] /= widths[i];
    if (widths[i] > SENSOR_MAX_REGION_WIDTH) wide = true;
  }

  result.kind = GrayKind.GRAY_AMBIGUOUS;
  if (wide || result.region_count > 2) return result;

  let selected = 0;
  if (result.region_count > 1) {
    if (!have_previous || !Number.isFinite(previous)) return result;
    let best = 100.0;
    let second = 100.0;
    for (let i = 0; i < result.region_count; ++i) {
      const distance = Math.abs(positions[i] - previous);
      if (distance < best) {
        second = best;
        best = distance;
        selected = i;
      } else if (distance < second) {
        second = distance;
      }
    }
    if (
      best > SENSOR_CONTINUITY_DISTANCE ||
      second - best < SENSOR_CONTINUITY_MARGIN
    ) {
      return result;
    }
  }

  result.kind = GrayKind.GRAY_VALID;
  result.selected_mask = masks[selected];
  result.position = positions[selected];
  return result;
}

/**
 * Exact 1:1 port of src/gray_sensor.c: gray_sensor_update
 */
export function graySensorUpdate(
  sensor: GraySensorModel,
  raw_mask: number,
  have_previous: boolean,
  previous: number
): GrayObservation {
  const raw = raw_mask & GRAY_MASK_ALL;
  const inverted = GRAY_INVERT_ENABLED ? (~raw & GRAY_MASK_ALL) : raw;
  sensor.history[sensor.next] = inverted;
  sensor.next = (sensor.next + 1) % SENSOR_FILTER_SAMPLES;
  if (sensor.count < SENSOR_FILTER_SAMPLES) sensor.count++;

  let filtered = 0;
  for (let bit = 0; bit < GRAY_CHANNEL_COUNT; ++bit) {
    let votes = 0;
    for (let j = 0; j < sensor.count; ++j) {
      if ((sensor.history[j] & (1 << bit)) !== 0) votes++;
    }
    if (votes > Math.floor(sensor.count / 2)) {
      filtered |= 1 << bit;
    }
  }

  const prefilter = filtered;
  if (FLOOR_SEAM_FILTER_ENABLED) {
    const neighbors = ((filtered << 1) | (filtered >> 1)) & GRAY_MASK_ALL;
    filtered &= neighbors;
  }

  const result = grayClassify(filtered, have_previous, previous);
  result.raw_mask = raw;
  result.prefilter_mask = prefilter;
  result.seam_mask = (prefilter & (~filtered & GRAY_MASK_ALL)) & GRAY_MASK_ALL;
  return result;
}

/**
 * Exact 1:1 port of src/gray_sensor.c: gray_select_fork_position
 * side < 0 selects leftmost branch / outer-left 2 channels;
 * side > 0 selects rightmost branch / outer-right 2 channels.
 */
export function graySelectForkPosition(
  lineMask: number,
  side: number
): { valid: boolean; position: number } {
  const mask = lineMask & GRAY_MASK_ALL;
  if (mask === 0 || side === 0) {
    return { valid: false, position: 0 };
  }

  const starts = new Array(GRAY_MAX_REGIONS).fill(0);
  const ends = new Array(GRAY_MAX_REGIONS).fill(0);
  const widths = new Array(GRAY_MAX_REGIONS).fill(0);
  const positions = new Array(GRAY_MAX_REGIONS).fill(0);
  let region_count = 0;
  let in_region = false;

  for (let i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
    if ((mask & (1 << i)) === 0) {
      in_region = false;
      continue;
    }
    if (!in_region) {
      starts[region_count] = i;
      region_count++;
      in_region = true;
    }
    const r = region_count - 1;
    ends[r] = i;
    widths[r]++;
    positions[r] += WEIGHTS[i];
  }

  if (region_count === 0) {
    return { valid: false, position: 0 };
  }
  for (let r = 0; r < region_count; ++r) {
    positions[r] /= widths[r];
  }

  if (region_count >= 2) {
    return {
      valid: true,
      position: side < 0 ? positions[0] : positions[region_count - 1],
    };
  }
  if (widths[0] <= GRAY_FORK_NARROW_MAX_WIDTH) {
    return { valid: true, position: positions[0] };
  }

  /* 单区域加宽（>=3 路，分叉交汇过渡区）：取目标侧最外 2 路质心，提前将车头导入分支 */
  if (side < 0) {
    const b = starts[0];
    return { valid: true, position: 0.5 * (WEIGHTS[b] + WEIGHTS[b + 1]) };
  }
  const b = ends[0];
  return { valid: true, position: 0.5 * (WEIGHTS[b - 1] + WEIGHTS[b]) };
}
