import { Action, type RouteStep } from './types';
import { CORNER_ARC_GRID_RADIUS_CM, CORNER_ARC_RADIUS_CM } from './config';

export interface ParsedScheme {
  id: number;
  name: string;
  steps: RouteStep[];
  presetRouteEnabled: boolean;
  defaultEscEnabled?: boolean;
  defaultRepeatCount?: number;
}

export interface ParseResult {
  activeSchemeId: number;
  schemes: ParsedScheme[];
  activeSteps: RouteStep[];
  activePresetRouteEnabled: boolean;
  activeEscEnabled: boolean;
  activeRepeatCount: number;
  error?: string;
}

function parseAction(actStr: string): Action {
  const clean = actStr.trim();
  switch (clean) {
    case 'LEFT':
      return Action.LEFT;
    case 'RIGHT':
      return Action.RIGHT;
    case 'STRAIGHT':
      return Action.STRAIGHT;
    case 'STOP':
      return Action.STOP;
    case 'CUSTOM_TURN':
      return Action.CUSTOM_TURN;
    case 'HEXAGON':
      return Action.HEXAGON;
    case 'FORK_LEFT':
      return Action.FORK_LEFT;
    case 'FORK_RIGHT':
      return Action.FORK_RIGHT;
    default:
      if (clean !== '' && !isNaN(Number(clean))) return Number(clean) as Action;
      return Action.STRAIGHT;
  }
}

function numericValue(value: string, defines: Map<string, number>): number {
  const token = value.trim();
  const direct = defines.get(token);
  if (direct !== undefined) return direct;
  const literal = Number(token.replace(/[fFuUlL]+$/, ''));
  if (Number.isFinite(literal)) return literal;
  const resolved = token
    .replace(/[A-Za-z_]\w*/g, (name) => {
      const macro = defines.get(name);
      return macro === undefined ? name : String(macro);
    })
    .replace(/(\d)[fFuUlL]+\b/g, '$1');
  if (!/^[\d\s.eE+\-*/().]+$/.test(resolved)) return NaN;
  return evaluateNumericExpression(resolved);
}

function evaluateNumericExpression(expr: string): number {
  const tokens = expr.match(
    /(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?|[()+\-*/]/g
  );
  if (!tokens || tokens.join('') !== expr.replace(/\s+/g, '')) return NaN;
  let at = 0;
  const peek = () => tokens[at];
  const parseFactor = (): number => {
    const token = peek();
    if (token === '+') {
      ++at;
      return parseFactor();
    }
    if (token === '-') {
      ++at;
      return -parseFactor();
    }
    if (token === '(') {
      ++at;
      const value = parseExpr();
      if (peek() !== ')') return NaN;
      ++at;
      return value;
    }
    ++at;
    return Number(token);
  };
  const parseTerm = (): number => {
    let value = parseFactor();
    while (peek() === '*' || peek() === '/') {
      const op = peek();
      ++at;
      const rhs = parseFactor();
      value = op === '*' ? value * rhs : value / rhs;
    }
    return value;
  };
  function parseExpr(): number {
    let value = parseTerm();
    while (peek() === '+' || peek() === '-') {
      const op = peek();
      ++at;
      const rhs = parseTerm();
      value = op === '+' ? value + rhs : value - rhs;
    }
    return value;
  }
  const result = parseExpr();
  return at === tokens.length ? result : NaN;
}

function extractComment(line: string): string {
  const commentMatch =
    line.match(/\/\*\s*(.*?)\s*\*\//) || line.match(/\/\/\s*(.*)/);
  return commentMatch ? commentMatch[1].trim() : '';
}

function splitArgs(raw: string): string[] {
  const args: string[] = [];
  let depth = 0;
  let start = 0;
  for (let i = 0; i < raw.length; ++i) {
    const ch = raw[i];
    if (ch === '(') depth++;
    else if (ch === ')') depth = Math.max(0, depth - 1);
    else if (ch === ',' && depth === 0) {
      args.push(raw.slice(start, i).trim());
      start = i + 1;
    }
  }
  const tail = raw.slice(start).trim();
  if (tail.length > 0) args.push(tail);
  return args;
}

function parseMacroStep(
  code: string,
  rawLine: string,
  defines: Map<string, number>
): RouteStep | null {
  const macroMatch = code.match(
    /\b(ROUTE_FORK_LEFT|ROUTE_FORK_RIGHT|ROUTE_ARC_LEFT_KEEP|ROUTE_ARC_RIGHT_KEEP|ROUTE_ARC_LEFT_R|ROUTE_ARC_RIGHT_R|ROUTE_ARC_LEFT|ROUTE_ARC_RIGHT|ROUTE_PIVOT_LEFT|ROUTE_PIVOT_RIGHT|ROUTE_STRAIGHT_GAP|ROUTE_STRAIGHT|ROUTE_STOP|ROUTE_CUSTOM_TURN_R|ROUTE_CUSTOM_TURN|ROUTE_HEXAGON_R|ROUTE_HEXAGON)\s*\(([^;]*)\)/
  );
  if (!macroMatch) return null;
  const macro = macroMatch[1];
  const args = splitArgs(macroMatch[2]);
  const num = (idx: number, def = 0) =>
    idx < args.length ? numericValue(args[idx], defines) : def;
  const boolVal = (idx: number, def = false) =>
    idx < args.length ? args[idx].trim().toLowerCase() === 'true' : def;

  let step: RouteStep | null = null;
  switch (macro) {
    case 'ROUTE_FORK_LEFT':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.FORK_LEFT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: false,
        turn_approach_cm: 0,
      };
      break;
    case 'ROUTE_FORK_RIGHT':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.FORK_RIGHT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: false,
        turn_approach_cm: 0,
      };
      break;
    case 'ROUTE_ARC_LEFT':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.LEFT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: true,
        turn_approach_cm: 0,
        arc_radius_cm: 0,
      };
      break;
    case 'ROUTE_ARC_RIGHT':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.RIGHT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: true,
        turn_approach_cm: 0,
        arc_radius_cm: 0,
      };
      break;
    case 'ROUTE_ARC_LEFT_KEEP':
    case 'ROUTE_ARC_RIGHT_KEEP':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: macro === 'ROUTE_ARC_LEFT_KEEP' ? Action.LEFT : Action.RIGHT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: num(3),
        corner_arc_enabled: true,
        turn_approach_cm: 0,
        arc_radius_cm: 0,
      };
      break;
    case 'ROUTE_ARC_LEFT_R':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.LEFT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: true,
        turn_approach_cm: 0,
        arc_radius_cm: num(3, 0),
      };
      break;
    case 'ROUTE_ARC_RIGHT_R':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.RIGHT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: true,
        turn_approach_cm: 0,
        arc_radius_cm: num(3, 0),
      };
      break;
    case 'ROUTE_PIVOT_LEFT':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.LEFT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: false,
        turn_approach_cm: num(3, 0),
      };
      break;
    case 'ROUTE_PIVOT_RIGHT':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.RIGHT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: false,
        turn_approach_cm: num(3, 0),
      };
      break;
    case 'ROUTE_STRAIGHT':
    case 'ROUTE_STRAIGHT_GAP':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.STRAIGHT,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: false,
        turn_approach_cm: macro === 'ROUTE_STRAIGHT_GAP' ? num(3, 0) : 0,
      };
      break;
    case 'ROUTE_STOP':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.STOP,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: 0,
        corner_arc_enabled: false,
        turn_approach_cm: 0,
      };
      break;
    case 'ROUTE_CUSTOM_TURN':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.CUSTOM_TURN,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: num(3),
        corner_arc_enabled: boolVal(4, true),
        turn_approach_cm: num(5, 0),
        arc_radius_cm: 0,
      };
      break;
    case 'ROUTE_CUSTOM_TURN_R':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.CUSTOM_TURN,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: num(3),
        corner_arc_enabled: boolVal(4, true),
        turn_approach_cm: num(5, 0),
        arc_radius_cm: num(6, 0),
      };
      break;
    case 'ROUTE_HEXAGON':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.HEXAGON,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: num(3),
        corner_arc_enabled: false,
        turn_approach_cm: num(4, 0),
        arc_radius_cm: 0,
      };
      break;
    case 'ROUTE_HEXAGON_R':
      step = {
        segment_length_cm: num(0),
        junction_count: 0,
        action: Action.HEXAGON,
        cruise_speed: num(1),
        turn_speed: num(2),
        angle_deg: num(3),
        corner_arc_enabled: false,
        turn_approach_cm: num(4, 0),
        arc_radius_cm: num(5, 0),
      };
      break;
  }

  if (step) {
    step.comment = extractComment(rawLine);
    step.rawLine = rawLine.trim();
  }
  return step;
}

function parseStepLine(
  code: string,
  rawLine: string,
  defines: Map<string, number>
): RouteStep | null {
  const macroStep = parseMacroStep(code, rawLine, defines);
  if (macroStep) return macroStep;

  const match = code.match(/\{([^}]*)\}/);
  if (!match) return null;
  const parts = splitArgs(match[1]);
  if (parts.length < 7) return null;

  const comment = extractComment(rawLine);
  const p5 = parts[5]?.trim().toLowerCase();
  const p6 = parts[6]?.trim().toLowerCase();

  // New stm32-car-lite 8/9-field RouteStep:
  // { segment_length_cm, junction_count, action, cruise_speed, turn_speed, angle_deg, corner_arc_enabled, turn_approach_cm, [arc_radius_cm] }
  if (p6 === 'true' || p6 === 'false') {
    return {
      segment_length_cm: numericValue(parts[0], defines),
      junction_count: numericValue(parts[1], defines),
      action: parseAction(parts[2]),
      cruise_speed: numericValue(parts[3], defines),
      turn_speed: numericValue(parts[4], defines),
      angle_deg: numericValue(parts[5], defines),
      corner_arc_enabled: p6 === 'true',
      turn_approach_cm: parts[7] ? numericValue(parts[7], defines) : 0,
      arc_radius_cm: parts[8] ? numericValue(parts[8], defines) : 0,
      comment,
      rawLine: rawLine.trim(),
    };
  }

  // Legacy 8/9-field RouteStep compatibility:
  // { junction_count, turn_speed, action, cruise_speed, angle_deg, corner_arc_enabled, segment_length_cm, [short_link_cm], [turn_approach_cm] }
  if (p5 === 'true' || p5 === 'false') {
    return {
      junction_count: numericValue(parts[0], defines),
      turn_speed: numericValue(parts[1], defines),
      action: parseAction(parts[2]),
      cruise_speed: numericValue(parts[3], defines),
      angle_deg: numericValue(parts[4], defines),
      corner_arc_enabled: p5 === 'true',
      segment_length_cm: numericValue(parts[6], defines),
      short_link_cm: parts[7] ? numericValue(parts[7], defines) : 0,
      turn_approach_cm: parts[8] ? numericValue(parts[8], defines) : 0,
      comment,
      rawLine: rawLine.trim(),
    };
  }

  return null;
}

export function parseRouteTableC(sourceCode: string): ParseResult {
  const lines = sourceCode.split(/\r?\n/);
  let activeSchemeId = 0;

  const schemeMacroMatch = sourceCode.match(
    /#define\s+ROUTE_SCHEME_SELECT\s+(\d+)/
  );
  if (schemeMacroMatch) {
    activeSchemeId = parseInt(schemeMacroMatch[1], 10);
  } else {
    const trackSideMatch = sourceCode.match(/#define\s+ROUTE_TRACK_SIDE\s+(\d+)/);
    const gridModeMatch = sourceCode.match(/#define\s+ROUTE_GRID_MODE\s+(\d+)/);
    if (trackSideMatch || gridModeMatch) {
      const side = trackSideMatch ? parseInt(trackSideMatch[1], 10) : 0;
      const grid = gridModeMatch ? parseInt(gridModeMatch[1], 10) : 138;
      const offset = grid === 349 ? 2 : grid === 248 ? 3 : 1;
      activeSchemeId = (side === 1 ? 3 : 0) + offset;
    }
  }

  let globalPresetRouteEnabled: boolean | undefined;
  let globalEscEnabled: boolean | undefined;
  let globalRepeatCount: number | undefined;

  const hasExplicitSchemeBlocks = /#(?:el)?if\s*\(?\s*ROUTE_SCHEME_SELECT\s*==\s*\d+\s*\)?/.test(
    sourceCode
  );
  const schemes: ParsedScheme[] = hasExplicitSchemeBlocks
    ? []
    : [
        {
          id: 0,
          name: '方案 0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0, LADRC + 20ms航向保持)',
          steps: [],
          presetRouteEnabled: false,
          defaultEscEnabled: false,
          defaultRepeatCount: 1,
        },
      ];

  let currentSchemeId: number | null = null;
  let inBlockComment = false;
  let ifDepth = 0;
  let schemeIfDepth: number | null = null;
  const customSteps: RouteStep[] = [];
  const defines = new Map<string, number>([
    ['CORNER_ARC_RADIUS_CM', CORNER_ARC_RADIUS_CM],
    ['CORNER_ARC_GRID_RADIUS_CM', CORNER_ARC_GRID_RADIUS_CM],
  ]);

  const defaultNameForScheme = (id: number, preset: boolean, esc: boolean): string => {
    if (!preset) {
      return esc ? `方案 ${id}: 负压风扇纯巡线 (ESC=1)` : `方案 ${id}: 纯高速巡线 (PRESET=0)`;
    }
    return `方案 ${id}`;
  };

  for (let i = 0; i < lines.length; ++i) {
    const line = lines[i];
    const schemeNameTag = line.match(/(?:\/\*|\/\/)\s*SCHEME_NAME\s*:\s*(.*?)(?:\*\/|$)/i);
    if (schemeNameTag && currentSchemeId !== null) {
      const sc = schemes.find((s) => s.id === currentSchemeId);
      const label = schemeNameTag[1].trim();
      if (sc && label) sc.name = label;
    }

    let code = '';
    let rest = line;
    while (rest.length > 0) {
      if (inBlockComment) {
        const end = rest.indexOf('*/');
        if (end < 0) {
          rest = '';
          break;
        }
        rest = rest.slice(end + 2);
        inBlockComment = false;
      } else {
        const block = rest.indexOf('/*');
        const lineComment = rest.indexOf('//');
        if (lineComment >= 0 && (block < 0 || lineComment < block)) {
          code += rest.slice(0, lineComment);
          rest = '';
          break;
        }
        if (block < 0) {
          code += rest;
          rest = '';
          break;
        }
        code += rest.slice(0, block);
        rest = rest.slice(block + 2);
        inBlockComment = true;
      }
    }

    const trimmed = code.trim();
    if (!trimmed) continue;

    const ifMatch =
      trimmed.match(/#if\s*\(?\s*ROUTE_SCHEME_SELECT\s*==\s*(\d+)\s*\)?/) ||
      trimmed.match(/#elif\s*\(?\s*ROUTE_SCHEME_SELECT\s*==\s*(\d+)\s*\)?/);
    if (ifMatch) {
      if (trimmed.startsWith('#if')) {
        ifDepth++;
        schemeIfDepth = ifDepth;
      }
      currentSchemeId = parseInt(ifMatch[1], 10);
      const inlineComment = extractComment(line).replace(/^SCHEME_NAME\s*:\s*/i, '').trim();
      if (!schemes.some((sc) => sc.id === currentSchemeId)) {
        schemes.push({
          id: currentSchemeId,
          name: inlineComment || `方案 ${currentSchemeId}`,
          steps: [],
          presetRouteEnabled: currentSchemeId !== 0,
          defaultEscEnabled: false,
          defaultRepeatCount: 1,
        });
      } else if (inlineComment) {
        const sc = schemes.find((s) => s.id === currentSchemeId);
        if (sc) sc.name = inlineComment;
      }
      continue;
    }

    if (/^#if\b|^#ifdef\b|^#ifndef\b/.test(trimmed)) {
      ifDepth++;
      continue;
    }

    if (trimmed.startsWith('#endif')) {
      if (schemeIfDepth !== null && ifDepth === schemeIfDepth) {
        currentSchemeId = null;
        schemeIfDepth = null;
      }
      ifDepth = Math.max(0, ifDepth - 1);
      continue;
    }

    const defineMatch = trimmed.match(/^#define\s+(\w+)\s+(.+?)\s*$/);
    if (defineMatch) {
      const name = defineMatch[1];
      const value = numericValue(defineMatch[2], defines);
      if (Number.isFinite(value)) {
        defines.set(name, value);
        if (name === 'PRESET_ROUTE_ENABLED') {
          if (currentSchemeId !== null) {
            const sc = schemes.find((s) => s.id === currentSchemeId);
            if (sc) sc.presetRouteEnabled = value !== 0;
          } else {
            globalPresetRouteEnabled = value !== 0;
          }
        } else if (name === 'ESC_ENABLED') {
          if (currentSchemeId !== null) {
            const sc = schemes.find((s) => s.id === currentSchemeId);
            if (sc) sc.defaultEscEnabled = value !== 0;
          } else {
            globalEscEnabled = value !== 0;
          }
        } else if (name === 'ROUTE_REPEAT_COUNT') {
          if (currentSchemeId !== null) {
            const sc = schemes.find((s) => s.id === currentSchemeId);
            if (sc) sc.defaultRepeatCount = value;
          } else {
            globalRepeatCount = value;
          }
        }
      }
      continue;
    }

    if (
      (trimmed.includes('{') && trimmed.includes('}')) ||
      /\bROUTE_(?:FORK_LEFT|FORK_RIGHT|ARC_LEFT_KEEP|ARC_RIGHT_KEEP|ARC_LEFT_R|ARC_RIGHT_R|ARC_LEFT|ARC_RIGHT|PIVOT_LEFT|PIVOT_RIGHT|STRAIGHT_GAP|STRAIGHT|STOP|CUSTOM_TURN_R|CUSTOM_TURN|HEXAGON_R|HEXAGON)\s*\(/.test(
        trimmed
      )
    ) {
      const step = parseStepLine(trimmed, line, defines);
      if (step) {
        if (currentSchemeId !== null) {
          const s = schemes.find((sc) => sc.id === currentSchemeId);
          if (s) {
            s.steps.push(step);
          }
        } else {
          customSteps.push(step);
        }
      }
    }
  }

  for (const s of schemes) {
    if (s.name === `方案 ${s.id}`) {
      s.name = defaultNameForScheme(s.id, s.presetRouteEnabled, Boolean(s.defaultEscEnabled));
    }
  }

  const validSchemes = schemes.filter(
    (s) => s.steps.length > 0 || !s.presetRouteEnabled
  );
  if (validSchemes.length === 0 && customSteps.length > 0) {
    validSchemes.push({
      id: 0,
      name: '自定义上传路径',
      steps: customSteps,
      presetRouteEnabled:
        globalPresetRouteEnabled !== undefined
          ? globalPresetRouteEnabled
          : customSteps.length > 0,
      defaultEscEnabled: globalEscEnabled ?? false,
      defaultRepeatCount: globalRepeatCount ?? 1,
    });
    activeSchemeId = 0;
  } else if (
    customSteps.length > 0 &&
    !schemeMacroMatch &&
    validSchemes.every((s) => s.steps.length === 0)
  ) {
    validSchemes.unshift({
      id: 99,
      name: '自定义上传路径',
      steps: customSteps,
      presetRouteEnabled:
        globalPresetRouteEnabled !== undefined ? globalPresetRouteEnabled : true,
      defaultEscEnabled: globalEscEnabled ?? false,
      defaultRepeatCount: globalRepeatCount ?? 1,
    });
    activeSchemeId = 99;
  }

  const selected =
    validSchemes.find((s) => s.id === activeSchemeId) || validSchemes[0];

  return {
    activeSchemeId: selected ? selected.id : 0,
    schemes: validSchemes,
    activeSteps: selected ? selected.steps : customSteps,
    activePresetRouteEnabled: selected ? selected.presetRouteEnabled : false,
    activeEscEnabled: selected ? Boolean(selected.defaultEscEnabled) : false,
    activeRepeatCount: selected ? selected.defaultRepeatCount ?? 1 : 1,
  };
}

export const DEFAULT_ROUTE_TABLE_C = `#include "route.h"

/* stm32-car-lite 蓝底白线竞赛赛道路径表（420 × 280 cm，500 Hz LADRC + 20 ms 航向保持）
 *
 * 字段顺序（8 列，与 include/route.h 完全一致）：
 *   { segment_length_cm, junction_count, action, cruise_speed, turn_speed,
 *     angle_deg, corner_arc_enabled, turn_approach_cm }
 *
 * 方案说明：
 *   - 方案 0 (默认)：PRESET_ROUTE_ENABLED=0 纯高速巡线，依靠二次非线性 PD + 500 Hz LADRC +
 *     20 ms 陀螺仪历史航向保持连续跑完含双交叉、双虚线与路侧白条干扰的完整闭环。
 *   - 方案 1：PRESET_ROUTE_ENABLED=1 全要素路径规划，走 Y 型分叉 + 局部 INS 六边形环岛 + 干扰穿越，
 *     最终回到起点区完成 ROUTE_STOP。
 *   - 方案 2：负压风扇极速纯巡线（ESC_ENABLED=1, 120 cm/s）。
 */

#ifndef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 0
#endif

#if (ROUTE_SCHEME_SELECT == 0)
#define PRESET_ROUTE_ENABLED 0
#define ESC_ENABLED 0
#define ROUTE_REPEAT_COUNT 1
const RouteStep route[] = {
    /* 纯巡线模式：不使用路径表，route.state = ROUTE_DISABLED */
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
    /* 负压风扇极速纯巡线模式：ESC=1, LINE_FOLLOW_SPEED=120 cm/s */
};
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
`;
