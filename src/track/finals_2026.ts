/**
 * 2026 Formal Finals Competition Track (Track A & Vertically Mirrored Track B)
 *
 * Exact analytical 2D geometry verified to < 1e-12 cm against SolidWorks CAD:
 *   - Mat canvas: 840.0 x 280.0 cm, nominal line width: 2.5 cm
 *   - Coordinate convention: +x = East (0 rad), +y = South (+pi/2 rad), -y = North (-pi/2 rad)
 *   - Vertical mirror (Track A -> Track B, 上下对称):
 *       y_B = 280.0 - y_A, heading_B = -heading_A, turn_B = -turn_A
 */

import type { Point2D, TrackMap, TrackSegment, TrackZoneLabel } from './map_data';

export const FINALS_WIDTH_CM = 840.0;
export const FINALS_HEIGHT_CM = 280.0;
export const FINALS_LINE_WIDTH_CM = 2.5;

const SQRT2 = Math.SQRT2;
const SQRT3 = Math.sqrt(3.0);
const D2R = Math.PI / 180.0;

export interface FinalsTrackGeometry {
  vertices: Record<string, Point2D>;
  grid: Record<string, Point2D>;
  segments: TrackSegment[];
  start_point: Point2D;
  start_heading_rad: number;
  finish_point: Point2D;
}

export const FINALS_2026_GRID_PATHS: Record<
  '138' | '349' | '248',
  {
    cells: number[];
    turns_track_a: string;
    path: Array<[number, number]>;
  }
> = {
  '138': {
    cells: [1, 3, 8],
    turns_track_a: 'RRRRRLLRRRLSRRRRL',
    path: [
      [0, 0], [0, 1], [1, 1], [1, 0], [0, 0], [0, 1], [1, 1],
      [1, 2], [0, 2], [0, 3], [1, 3], [1, 2], [2, 2], [3, 2],
      [3, 1], [2, 1], [2, 2], [3, 2], [3, 3],
    ],
  },
  '349': {
    cells: [4, 3, 9],
    turns_track_a: 'LRRRRSLRRRLLRRRRR',
    path: [
      [0, 0], [1, 0], [1, 1], [2, 1], [2, 0], [1, 0], [1, 1],
      [1, 2], [0, 2], [0, 3], [1, 3], [1, 2], [2, 2], [2, 3],
      [3, 3], [3, 2], [2, 2], [2, 3], [3, 3],
    ],
  },
  '248': {
    cells: [4, 2, 8],
    turns_track_a: 'LRRRRLRRRLLRRRRSR',
    path: [
      [0, 0], [1, 0], [1, 1], [2, 1], [2, 0], [1, 0], [1, 1],
      [0, 1], [0, 2], [1, 2], [1, 1], [2, 1], [2, 2], [3, 2],
      [3, 1], [2, 1], [2, 2], [2, 3], [3, 3],
    ],
  },
};

function pt(x: number, y: number): Point2D {
  return { x, y };
}

function mirrorPt(p: Point2D, heightCm = FINALS_HEIGHT_CM): Point2D {
  return { x: p.x, y: heightCm - p.y };
}

function buildFinalsTrackAGeometry(): FinalsTrackGeometry {
  const DL_X = 375.0;
  const DL_Y = 125.0;
  const diag = 120.0 * SQRT2;

  // 45-deg rotated 120 x 120 cm 3x3 diamond
  const D_L = pt(DL_X, DL_Y);
  const D_R = pt(DL_X + diag, DL_Y);
  const D_T = pt(DL_X + diag / 2.0, DL_Y - diag / 2.0);
  const D_B = pt(DL_X + diag / 2.0, DL_Y + diag / 2.0);

  // Left: 150 cm lead-in + equilateral triangle (50 cm, 60 deg) + U-step + bevel + start box
  const B = pt(D_L.x - 150.0, D_L.y);
  const TRI_DROP_Y = 27.40;
  const y_step_T = D_L.y - TRI_DROP_Y;
  const X = pt(B.x + TRI_DROP_Y / SQRT3, y_step_T);
  const R = pt(X.x + 50.0, y_step_T);
  const Apex = pt(X.x + 25.0, y_step_T - (50.0 * SQRT3) / 2.0);

  const step_R_top = pt(R.x - 138.40, y_step_T);
  const step_R_bot = pt(step_R_top.x, y_step_T + 60.0);
  const step_L_bot = pt(step_R_top.x - 60.0, y_step_T + 60.0);
  const step_L_top = pt(step_R_top.x - 60.0, y_step_T);
  const step_L_mid = pt(step_L_top.x, y_step_T + 30.0);
  const step_R_mid = pt(step_R_top.x, y_step_T + 30.0);

  const chamf_top = pt(step_L_top.x - 30.0, y_step_T);
  const chamf_bot = pt(chamf_top.x - 15.0 / SQRT2, y_step_T + 15.0 / SQRT2);
  const start_mid = pt(chamf_bot.x, chamf_bot.y + 50.0);

  const box_TL = pt(start_mid.x - 15.0, start_mid.y);
  const box_TR = pt(start_mid.x + 15.0, start_mid.y);
  const box_BR = pt(start_mid.x + 15.0, start_mid.y + 40.0);
  const box_BL = pt(start_mid.x - 15.0, start_mid.y + 40.0);

  // Right: 30 cm exit + 80 cm drop + 87.40 cm jog bottom + 140 cm tall rise
  const jog_L_top = pt(D_R.x + 30.0, D_R.y);
  const jog_L_bot = pt(jog_L_top.x, D_R.y + 80.0);
  const JOG_BOT_LEN = 87.40;
  const v140_bot = pt(jog_L_bot.x + JOG_BOT_LEN, jog_L_bot.y);
  const v140_top = pt(v140_bot.x, v140_bot.y - 140.0);

  // Right Figure-8: dual symmetric 6-sided composite polygons (40 cm hex left + 50 cm pent right)
  const U3_x = v140_top.x + 100.0;
  const H_poly = 50.0 * (Math.sin(36.0 * D2R) + Math.sin(72.0 * D2R));
  const U3 = pt(U3_x, v140_top.y + H_poly);
  const U4 = pt(U3_x + 50.0 * Math.cos(36.0 * D2R), U3.y - 50.0 * Math.sin(36.0 * D2R));
  const U5 = pt(U3_x + 25.0, v140_top.y);

  const U2 = pt(U3_x - 40.0 * Math.cos(30.0 * D2R), U3.y - 40.0 * Math.sin(30.0 * D2R));
  const U1 = pt(U2.x, U2.y - 40.0);
  const La = 2.0 * (H_poly - 60.0);
  const U0 = pt(U1.x + La * Math.cos(30.0 * D2R), v140_top.y);

  const mirrorAcrossU3 = (p: Point2D): Point2D => pt(p.x, 2.0 * U3.y - p.y);
  const L1 = mirrorAcrossU3(U2);
  const L2 = mirrorAcrossU3(U1);
  const L3 = mirrorAcrossU3(U0);
  const L4 = mirrorAcrossU3(U5);
  const L5 = mirrorAcrossU3(U4);

  // Bottom-right 15 cm drop + 720.29 cm return straight + 10 cm vertical finish T-bar
  const ret_R = pt(L4.x, L4.y + 15.0);
  const ret_L = pt(box_BR.x, ret_R.y);
  const fin_top = pt(ret_L.x, ret_L.y - 5.0);
  const fin_bot = pt(ret_L.x, ret_L.y + 5.0);

  const vertices: Record<string, Point2D> = {
    box_TL, box_TR, box_BR, box_BL,
    start_mid, chamf_bot, chamf_top,
    step_L_top, step_L_mid, step_L_bot, step_R_bot, step_R_mid, step_R_top,
    X, R, Apex, B,
    D_L, D_T, D_R, D_B,
    jog_L_top, jog_L_bot, v140_bot, v140_top,
    U0, U1, U2, U3, U4, U5,
    L1, L2, L3, L4, L5,
    ret_R, ret_L, fin_top, fin_bot,
  };

  const grid: Record<string, Point2D> = {};
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      grid[`${r},${c}`] = pt(
        D_L.x + (40.0 * (c + r)) / SQRT2,
        D_L.y + (40.0 * (r - c)) / SQRT2
      );
    }
  }

  const seg = (id: string, p1: Point2D, p2: Point2D): TrackSegment => ({
    id,
    p1: { ...p1 },
    p2: { ...p2 },
  });

  const segments: TrackSegment[] = [
    // Start box (30 x 40 cm)
    seg('box_top', box_TL, box_TR),
    seg('box_right', box_TR, box_BR),
    seg('box_bottom', box_BR, box_BL),
    seg('box_left', box_BL, box_TL),
    // Section 1: Start exit + 45-deg bevel + 60x60 U-step
    seg('start_vert_50', start_mid, chamf_bot),
    seg('start_bevel_15', chamf_bot, chamf_top),
    seg('top_30_before_step', chamf_top, step_L_top),
    seg('step_down_60', step_L_top, step_L_bot),
    seg('step_bottom_60', step_L_bot, step_R_bot),
    seg('step_up_60', step_R_bot, step_R_top),
    {
      id: 'step_mid_dashed_60',
      p1: { ...step_L_mid },
      p2: { ...step_R_mid },
      dashed: true,
      dashLength: 2.0,
      gapLength: 2.0,
    },
    // Section 2: Triangle crossing + 150 cm lead-in
    seg('tri_lead_and_base', step_R_top, R),
    seg('tri_right_50', R, Apex),
    seg('tri_left_and_ext', Apex, B),
    seg('lead_to_diamond_150', B, D_L),
    // Section 3: 3x3 Diamond Grid (8 full 120 cm lines)
    seg('grid_r0', grid['0,0'], grid['0,3']),
    seg('grid_r1', grid['1,0'], grid['1,3']),
    seg('grid_r2', grid['2,0'], grid['2,3']),
    seg('grid_r3', grid['3,0'], grid['3,3']),
    seg('grid_c0', grid['0,0'], grid['3,0']),
    seg('grid_c1', grid['0,1'], grid['3,1']),
    seg('grid_c2', grid['0,2'], grid['3,2']),
    seg('grid_c3', grid['0,3'], grid['3,3']),
    // Section 4: Diamond exit + mid U-jog + 140 cm tall vertical (+ parallel side dashes: A right, B left)
    seg('diamond_exit_30', D_R, jog_L_top),
    seg('jog_down_80', jog_L_top, jog_L_bot),
    {
      id: 'jog_down_80_side_dash',
      p1: pt(jog_L_top.x - 4.5, jog_L_top.y + 8.0),
      p2: pt(jog_L_bot.x - 4.5, jog_L_bot.y - 8.0),
      dashed: true,
      dashLength: 3.0,
      gapLength: 3.0,
    },
    seg('jog_bottom', jog_L_bot, v140_bot),
    {
      id: 'jog_bottom_side_dash',
      p1: pt(jog_L_bot.x + 8.0, jog_L_bot.y + 4.5),
      p2: pt(v140_bot.x - 8.0, v140_bot.y + 4.5),
      dashed: true,
      dashLength: 3.0,
      gapLength: 3.0,
    },
    seg('tall_up_140', v140_bot, v140_top),
    {
      id: 'tall_up_140_side_dash',
      p1: pt(v140_bot.x + 4.5, v140_bot.y - 8.0),
      p2: pt(v140_top.x + 4.5, v140_top.y + 8.0),
      dashed: true,
      dashLength: 3.0,
      gapLength: 3.0,
    },
    // Section 5: Top straight + Dual Symmetric Figure-8 Composite Polygons (all 12 edges)
    seg('top_to_fig8', v140_top, U5),
    seg('fig8_u_01', U0, U1),
    seg('fig8_u_12', U1, U2),
    seg('fig8_u_23', U2, U3),
    seg('fig8_u_34', U3, U4),
    seg('fig8_u_45', U4, U5),
    seg('fig8_l_01', U3, L1),
    seg('fig8_l_12', L1, L2),
    seg('fig8_l_23', L2, L3),
    seg('fig8_l_34', L3, L4),
    seg('fig8_l_45', L4, L5),
    seg('fig8_l_50', L5, U3),
    // Section 6: 15 cm drop + bottom return + 10 cm finish T-bar
    seg('fig8_exit_drop_15', L4, ret_R),
    seg('bottom_return', ret_R, ret_L),
    seg('finish_tbar_10', fin_top, fin_bot),
  ];

  return {
    vertices,
    grid,
    segments,
    start_point: { ...start_mid },
    start_heading_rad: -Math.PI / 2,
    finish_point: { ...ret_L },
  };
}

function mirrorFinalsGeometry(geomA: FinalsTrackGeometry): FinalsTrackGeometry {
  const vertices: Record<string, Point2D> = {};
  for (const [k, v] of Object.entries(geomA.vertices)) {
    vertices[k] = mirrorPt(v);
  }
  const grid: Record<string, Point2D> = {};
  for (const [k, v] of Object.entries(geomA.grid)) {
    grid[k] = mirrorPt(v);
  }
  const segments: TrackSegment[] = geomA.segments.map((s) => ({
    ...s,
    p1: mirrorPt(s.p1),
    p2: mirrorPt(s.p2),
  }));
  return {
    vertices,
    grid,
    segments,
    start_point: mirrorPt(geomA.start_point),
    start_heading_rad: -geomA.start_heading_rad,
    finish_point: mirrorPt(geomA.finish_point),
  };
}

export const FINALS_2026_A_GEOM = buildFinalsTrackAGeometry();
export const FINALS_2026_B_GEOM = mirrorFinalsGeometry(FINALS_2026_A_GEOM);

function buildGridCellLabels(grid: Record<string, Point2D>): Array<{ x: number; y: number; text: string }> {
  const labels: Array<{ x: number; y: number; text: string }> = [];
  for (let cell = 1; cell <= 9; cell++) {
    const r = Math.floor((cell - 1) / 3);
    const c = (cell - 1) % 3;
    const p00 = grid[`${r},${c}`];
    const p11 = grid[`${r + 1},${c + 1}`];
    labels.push({
      x: (p00.x + p11.x) * 0.5,
      y: (p00.y + p11.y) * 0.5,
      text: String(cell),
    });
  }
  return labels;
}

function buildFinalsZoneLabels(
  geom: FinalsTrackGeometry,
  isMirrored: boolean
): TrackZoneLabel[] {
  const v = geom.vertices;
  const sign = isMirrored ? -1 : 1;
  return [
    {
      id: 'fz_start',
      x: v.start_mid.x,
      y: v.start_mid.y + sign * 20.0,
      title: '发车区 30×40',
      subtitle: isMirrored ? '+90° South' : '-90° North',
    },
    {
      id: 'fz_step',
      x: (v.step_L_bot.x + v.step_R_bot.x) * 0.5,
      y: v.step_L_bot.y + sign * 14.0,
      title: 'U型阶梯 · 虚线抄近道',
      subtitle: '60×60×60 · 中间密集虚线 60 cm',
    },
    {
      id: 'fz_tri',
      x: v.Apex.x,
      y: v.Apex.y - sign * 16.0,
      title: '60° 等边三角交叉',
      subtitle: '50 cm 边长',
    },
    {
      id: 'fz_grid',
      x: v.D_T.x,
      y: v.D_T.y - sign * 17.0,
      title: '45° 菱形九宫格',
      subtitle: '120×120 (40cm/格)',
    },
    {
      id: 'fz_jog',
      x: (v.jog_L_bot.x + v.v140_bot.x) * 0.5,
      y: v.jog_L_bot.y + sign * 13.0,
      title: '中段凹槽 + 140cm 竖直',
      subtitle: '80 / 87.4 / 140 cm',
    },
    {
      id: 'fz_fig8',
      x: v.U3.x,
      y: v.U5.y - sign * 20.0,
      title: '对称 8 字复合多边形',
      subtitle: '108°/120°/114°',
    },
    {
      id: 'fz_finish',
      x: v.ret_L.x + 42.0,
      y: v.ret_L.y + sign * 15.0,
      title: '终点 T 型停机线',
      subtitle: '10 cm 宽 · STOP',
    },
  ];
}

/**
 * Formal 2026 finals route table synced verbatim from car_stm32/src/route_table.c.
 * Supports ROUTE_SCHEME_SELECT 0 (Pure), 1..3 (Track A 138/349/248), 4..6 (Track B 138/349/248).
 */
export const FINALS_2026_ROUTE_C = `#include "route.h"

/* 2026 决赛正式赛道预设路径表（840 × 280 cm 场地，上下对称 A/B 双赛道 × 138/349/248 三种 45° 九宫格走法）
 *
 * 字段顺序（9 列，与 include/route.h 完全一致）：
 *   { segment_length_cm, junction_count, action, cruise_speed, turn_speed,
 *     angle_deg, corner_arc_enabled, turn_approach_cm, arc_radius_cm }
 *
 * 编译期选择（include/motion_config.h 或 -D 编译参数覆盖）：
 *   ROUTE_TRACK_SIDE = ROUTE_TRACK_A (0, 默认) | ROUTE_TRACK_B (1, 上下对称镜像)
 *   ROUTE_GRID_MODE  = 138 (默认) | 349 | 248
 *   或直接指定 -DROUTE_SCHEME_SELECT=0..6：
 *     0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0 占位表)
 *     1: 赛道A · 九宫格138 (默认)
 *     2: 赛道A · 九宫格349
 *     3: 赛道A · 九宫格248
 *     4: 赛道B · 九宫格138 (上下对称)
 *     5: 赛道B · 九宫格349 (上下对称)
 *     6: 赛道B · 九宫格248 (上下对称)
 *
 * 几何与调参说明（已通过全赛道闭环仿真验证：A/B × 138/349/248 × 零负压弱摩擦 × 线宽 2.0/2.5/3.0 cm × 虚线密度/相位扰动）：
 *   - 起点倒角 50->15->30 cm：使用紧凑切点枢轴 +45°/+45°（赛道B -45°/-45°），段2取 20 cm 紧贴倒角转点；
 *   - U 型阶梯缺口直冲（60×60×60 cm U 型槽顶边 60 cm 无白线区，规则允许不转弯直接冲过）：
 *     第2步采用 ROUTE_STRAIGHT(22.00f, 240, 240.0f)，在 step_L_top（L 折角或直接进入 GRAY_NONE）即锁定 20 ms 历史航向与局部 2D 锚点，
 *     以 500 Hz 航向+横偏闭环高速直冲跨过 60 cm 无白线区（丢线不减速），越过 step_R_top 折角后连续 3 帧捕回窄线即归零重锚下一段；
 *   - 60° 等边三角形三处 120° 锐角折弯：使用紧凑切点枢轴（corner_arc_enabled=false, turn_approach_cm=8.0f）；
 *   - 45° 3×3 菱形九宫格（40 cm/格）：单处直穿交叉合并为 80 cm 直段（门禁 58 cm, c=185, t=50），
 *     格内 7~22 行统一采用局部 INS 小半径滚动圆弧（R=CORNER_ARC_GRID_RADIUS_CM=11.5 cm，单格 28 cm / c=50 / t=50，无负压全程内轮正转）；
 *   - 右侧 8 字双复合多边形（共 34 行，结合局部惯导）：采用“上环逆时针→下环顺时针”路径 B：
 *     v140_top -> U0(±150°紧凑枢轴 ap=10 入上环左侧) ->
 *     U0->U1->U2->U3(ROUTE_HEXAGON_R 局部 INS 圆弧 R=28.5 cm / 95 cm/s / ∓120° 直接高速绕过两处 60° 尖角直达 U2->U3) ->
 *     U3(八字中心 24 cm 门禁 1 cm, ±6° 紧凑枢轴 ap=5 对齐 U3->L5) ->
 *     L5(右下折角 50 cm 门禁 27 cm, ROUTE_CUSTOM_TURN_R R=14.0 cm 滚动圆弧 80 cm/s / ±72°) ->
 *     L4/ret_R(纯惯导直冲 25 cm 跨过底边横线至长直道再做 ±72° 枢轴) -> 10 cm 终点 T 杠停车。
 */

#if (ROUTE_SCHEME_SELECT == 0) /* 方案 0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0) */
const RouteStep route[] = {
    ROUTE_STOP(100.0f, 80, 50.0f),
};

#elif (ROUTE_SCHEME_SELECT == 1) /* 方案 1: 赛道A · 九宫格138 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,   45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,   45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f, -120.0f, false,  8.0f), /*  3: step_R_top -> R (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f, -120.0f, false,  8.0f), /*  7: R -> Apex (L120枢轴) */
    ROUTE_CUSTOM_TURN( 60.00f, 165, 60.0f, -120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,  -45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格138 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 1 -> 3 -> 8 (格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(0,1) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(1,0) -> G(0,0) 重访D_L (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(0,0) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(0,1) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(1,2) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(0,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(0,3) -> G(1,3) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,3) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(1,2) -> G(2,2)直穿 -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(3,2) -> G(3,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(2,1) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(3,2) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,   45.0f, true,   0.0f), /* 26: G(3,2) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(   24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (R90) */
    ROUTE_ARC_LEFT_KEEP( 48.00f, 205, 65.0f, -1),                  /* 25: jog_L_top -> jog_L_bot (L90, 右侧虚线靠左守实线) */
    ROUTE_ARC_LEFT_KEEP( 82.00f, 235, 65.0f, -1),                  /* 26: jog_L_bot -> v140_bot (L90, 右侧虚线靠左守实线) */
    ROUTE_ARC_RIGHT_KEEP(145.00f, 240, 65.0f, -1),                 /* 27: v140_bot -> v140_top (R90, 右侧虚线靠左守实线) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f,  150.0f, false, 10.0f), /* 31: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f, -120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,    6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN( 50.00f, 115,  55.0f,   72.0f, false,  5.0f), /* 34: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过72°尖角防无负压外抛) */
    ROUTE_CUSTOM_TURN( 48.00f, 110,  60.0f,   72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字底边横线, 见底边长直道即R72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 2) /* 方案 2: 赛道A · 九宫格349 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,   45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,   45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f, -120.0f, false,  8.0f), /*  3: step_R_top -> R (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f, -120.0f, false,  8.0f), /*  7: R -> Apex (L120枢轴) */
    ROUTE_CUSTOM_TURN( 60.00f, 165, 60.0f, -120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,   45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格349 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 3 -> 9 (格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1)直穿 -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,2) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,2) -> G(0,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,3) -> G(1,3) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,3) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,2) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,2) -> G(2,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,3) -> G(3,3) 首访D_R (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,3) -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,2) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(2,3) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,  -45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(   24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (R90) */
    ROUTE_ARC_LEFT_KEEP( 48.00f, 205, 65.0f, -1),                  /* 25: jog_L_top -> jog_L_bot (L90, 右侧虚线靠左守实线) */
    ROUTE_ARC_LEFT_KEEP( 82.00f, 235, 65.0f, -1),                  /* 26: jog_L_bot -> v140_bot (L90, 右侧虚线靠左守实线) */
    ROUTE_ARC_RIGHT_KEEP(145.00f, 240, 65.0f, -1),                 /* 27: v140_bot -> v140_top (R90, 右侧虚线靠左守实线) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f,  150.0f, false, 10.0f), /* 31: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f, -120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,    6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN( 50.00f, 115,  55.0f,   72.0f, false,  5.0f), /* 34: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过72°尖角防无负压外抛) */
    ROUTE_CUSTOM_TURN( 48.00f, 110,  60.0f,   72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字底边横线, 见底边长直道即R72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 3) /* 方案 3: 赛道A · 九宫格248 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,   45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,   45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f, -120.0f, false,  8.0f), /*  3: step_R_top -> R (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f, -120.0f, false,  8.0f), /*  7: R -> Apex (L120枢轴) */
    ROUTE_CUSTOM_TURN( 60.00f, 165, 60.0f, -120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,   45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格248 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 2 -> 8 (格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,1) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,2) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,2) -> G(3,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,1) -> G(2,2)直穿 -> G(2,3) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,  -45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(   24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (R90) */
    ROUTE_ARC_LEFT_KEEP( 48.00f, 205, 65.0f, -1),                  /* 25: jog_L_top -> jog_L_bot (L90, 右侧虚线靠左守实线) */
    ROUTE_ARC_LEFT_KEEP( 82.00f, 235, 65.0f, -1),                  /* 26: jog_L_bot -> v140_bot (L90, 右侧虚线靠左守实线) */
    ROUTE_ARC_RIGHT_KEEP(145.00f, 240, 65.0f, -1),                 /* 27: v140_bot -> v140_top (R90, 右侧虚线靠左守实线) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f,  150.0f, false, 10.0f), /* 31: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f, -120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,    6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN( 50.00f, 115,  55.0f,   72.0f, false,  5.0f), /* 34: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过72°尖角防无负压外抛) */
    ROUTE_CUSTOM_TURN( 48.00f, 110,  60.0f,   72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字底边横线, 见底边长直道即R72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 4) /* 方案 4: 赛道B · 九宫格138 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,  -45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,  -45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f,  120.0f, false,  8.0f), /*  3: step_R_top -> R (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f,  120.0f, false,  8.0f), /*  7: R -> Apex (R120枢轴) */
    ROUTE_CUSTOM_TURN( 60.00f, 165, 60.0f,  120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,   45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格138 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 1 -> 3 -> 8 (镜像, 格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(0,1) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(1,0) -> G(0,0) 重访D_L (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(0,0) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(0,1) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(1,2) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(0,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(0,3) -> G(1,3) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,3) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(1,2) -> G(2,2)直穿 -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(3,2) -> G(3,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(2,1) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(3,2) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,  -45.0f, true,   0.0f), /* 26: G(3,2) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(    24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (L90) */
    ROUTE_ARC_RIGHT_KEEP( 48.00f, 205, 65.0f,  1),                 /* 25: jog_L_top -> jog_L_bot (R90, 左侧虚线靠右守实线) */
    ROUTE_ARC_RIGHT_KEEP( 82.00f, 235, 65.0f,  1),                 /* 26: jog_L_bot -> v140_bot (R90, 左侧虚线靠右守实线) */
    ROUTE_ARC_LEFT_KEEP( 145.00f, 240, 65.0f,  1),                 /* 27: v140_bot -> v140_top (L90, 左侧虚线靠右守实线) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f, -150.0f, false, 10.0f), /* 31: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f,  120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,   -6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN( 50.00f, 115,  55.0f,  -72.0f, false,  5.0f), /* 34: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过-72°尖角防无负压外抛) */
    ROUTE_CUSTOM_TURN( 48.00f, 110,  60.0f,  -72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字顶边横线, 见顶边长直道即L72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 5) /* 方案 5: 赛道B · 九宫格349 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,  -45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,  -45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f,  120.0f, false,  8.0f), /*  3: step_R_top -> R (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f,  120.0f, false,  8.0f), /*  7: R -> Apex (R120枢轴) */
    ROUTE_CUSTOM_TURN( 60.00f, 165, 60.0f,  120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,  -45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格349 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 3 -> 9 (镜像, 格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1)直穿 -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,2) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,2) -> G(0,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,3) -> G(1,3) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,3) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,2) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,2) -> G(2,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,3) -> G(3,3) 首访D_R (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,3) -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,2) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(2,3) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,   45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(    24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (L90) */
    ROUTE_ARC_RIGHT_KEEP( 48.00f, 205, 65.0f,  1),                 /* 25: jog_L_top -> jog_L_bot (R90, 左侧虚线靠右守实线) */
    ROUTE_ARC_RIGHT_KEEP( 82.00f, 235, 65.0f,  1),                 /* 26: jog_L_bot -> v140_bot (R90, 左侧虚线靠右守实线) */
    ROUTE_ARC_LEFT_KEEP( 145.00f, 240, 65.0f,  1),                 /* 27: v140_bot -> v140_top (L90, 左侧虚线靠右守实线) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f, -150.0f, false, 10.0f), /* 31: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f,  120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,   -6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN( 50.00f, 115,  55.0f,  -72.0f, false,  5.0f), /* 34: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过-72°尖角防无负压外抛) */
    ROUTE_CUSTOM_TURN( 48.00f, 110,  60.0f,  -72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字顶边横线, 见顶边长直道即L72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 6) /* 方案 6: 赛道B · 九宫格248 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,  -45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,  -45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f,  120.0f, false,  8.0f), /*  3: step_R_top -> R (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f,  120.0f, false,  8.0f), /*  7: R -> Apex (R120枢轴) */
    ROUTE_CUSTOM_TURN( 60.00f, 165, 60.0f,  120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,  -45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格248 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 2 -> 8 (镜像, 格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,1) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,2) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,2) -> G(3,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,1) -> G(2,2)直穿 -> G(2,3) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,   45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(    24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (L90) */
    ROUTE_ARC_RIGHT_KEEP( 48.00f, 205, 65.0f,  1),                 /* 25: jog_L_top -> jog_L_bot (R90, 左侧虚线靠右守实线) */
    ROUTE_ARC_RIGHT_KEEP( 82.00f, 235, 65.0f,  1),                 /* 26: jog_L_bot -> v140_bot (R90, 左侧虚线靠右守实线) */
    ROUTE_ARC_LEFT_KEEP( 145.00f, 240, 65.0f,  1),                 /* 27: v140_bot -> v140_top (L90, 左侧虚线靠右守实线) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f, -150.0f, false, 10.0f), /* 31: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f,  120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,   -6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN( 50.00f, 115,  55.0f,  -72.0f, false,  5.0f), /* 34: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过-72°尖角防无负压外抛) */
    ROUTE_CUSTOM_TURN( 48.00f, 110,  60.0f,  -72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字顶边横线, 见顶边长直道即L72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};
#else
#error "Unsupported ROUTE_SCHEME_SELECT value"
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
`;

export const FINALS_2026_A: TrackMap = {
  id: 'finals_2026_a',
  name: '决赛正式赛道 A (上 · 840×280 cm)',
  description:
    '2026 正式决赛赛道 A（CAD 原图）：30×40 发车区、60×60 阶梯（含中间密集虚线抄近道）、60° 等边三角交叉、45° 菱形 3×3 九宫格（138/349/248）、140 cm 竖直段、对称 8 字复合多边形与 10 cm 终点 T 线。',
  width_cm: FINALS_WIDTH_CM,
  height_cm: FINALS_HEIGHT_CM,
  line_width_cm: FINALS_LINE_WIDTH_CM,
  start_point: { ...FINALS_2026_A_GEOM.start_point },
  start_heading_rad: FINALS_2026_A_GEOM.start_heading_rad,
  start_pad: { width_cm: 12.0, length_cm: 18.0 },
  segments: FINALS_2026_A_GEOM.segments,
  arcs: [],
  interference_ticks: [],
  cones: [],
  zone_labels: buildFinalsZoneLabels(FINALS_2026_A_GEOM, false),
  grid_cell_labels: buildGridCellLabels(FINALS_2026_A_GEOM.grid),
  default_scheme_id: 1,
  visible_scheme_ids: [1, 2, 3, 0],
  recommended_route_c: FINALS_2026_ROUTE_C,
};

export const FINALS_2026_B: TrackMap = {
  id: 'finals_2026_b',
  name: '决赛正式赛道 B (下·对称 · 840×280 cm)',
  description:
    '2026 正式决赛赛道 B（相对赛道 A 严格上下对称 y_B = 280 - y_A，所有左右转及 U 型阶梯中间密集虚线抄近道同步镜像翻转），支持九宫格 138/349/248 三种路径模式。',
  width_cm: FINALS_WIDTH_CM,
  height_cm: FINALS_HEIGHT_CM,
  line_width_cm: FINALS_LINE_WIDTH_CM,
  start_point: { ...FINALS_2026_B_GEOM.start_point },
  start_heading_rad: FINALS_2026_B_GEOM.start_heading_rad,
  start_pad: { width_cm: 12.0, length_cm: 18.0 },
  segments: FINALS_2026_B_GEOM.segments,
  arcs: [],
  interference_ticks: [],
  cones: [],
  zone_labels: buildFinalsZoneLabels(FINALS_2026_B_GEOM, true),
  grid_cell_labels: buildGridCellLabels(FINALS_2026_B_GEOM.grid),
  default_scheme_id: 4,
  visible_scheme_ids: [4, 5, 6, 0],
  recommended_route_c: FINALS_2026_ROUTE_C,
};
