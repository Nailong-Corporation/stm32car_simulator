# STM32 智能循迹小车 Web 仿真器 (STM32 Car Simulator)

基于 **STM32F103C8T6 (`stm32-car-lite`) 500 Hz 固件算法与物理参数** 构建的数据驱动 Web 仿真器。控制器使用独立 TypeScript 1:1 移植，支持多张蓝底白线竞赛赛道切换、自定义 `TrackMap` JSON 导入/导出、`route_table.c` 热加载、500 Hz LADRC/PID 串级转向与负压电调仿真，并通过 `npm run parity` 将相同传感器与里程输入喂给实机 C 源码进行逐帧一致性校验。

---

## 🌟 核心特性

### 1. 500 Hz 串级转向与轻量化车体（`<200 g`）

| 模块 | 固件对齐参数 | 说明 |
| :--- | :--- | :--- |
| **控制周期** | `2 ms`（`500 Hz`） | 外环非线性 PD、内环陀螺角速度闭环与速度 PID 同步运行 |
| **底盘与轮系** | 轮径 `2.5 cm`（25 mm）、轮距 `12.0 cm` | 1000 线 1:10 编码器（`10000` 计数/圈），`ODOMETRY_HEADING_SCALE = 0.748` |
| **前置 16 路灰度杆** | 前伸 `17.0 cm`、总宽 `12.0 cm`（间距 `0.8 cm`，半跨 `6.0 cm`） | 3 帧 2-of-3 多数表决滤波，`ROUTE_GATE_LOOKAHEAD_CM = 23.0 cm` |
| **外环巡线核心** | 二次项非线性 PD（`I = 0`） | `kp1 = 0.040`、`kp2 = 0.032`（`\|e\| > 3` 平滑 `C¹` 接入 `0.270`）、`kd = 0.0014` |
| **内环抗扰核心** | `LADRC`（默认）/ `PID` 运行时可切换 | 二阶离散 LESO 实时估计总扰动 `z2` 并前馈抵消侧向冲击与滑移 |
| **抗干扰航向保持** | `HEADING_HOLD_LOOKBACK_MS = 20 ms` | 全白 `0x0000`、全黑 `0xFFFF`、多区域 `region_count >= 2` 切入 `LINE_GAP_HOLD`，回溯 `20 ms` 干净陀螺航向直穿干扰区；纯巡线模式支持有界锐角搜线（`R = 9.5 → 6.0 cm`） |
| **1103 无刷负压风扇** | `ESC_ENABLED` 运行时可切换 | `1000–2000 µs`、`0.25 s` 预增压至 `45%`、直道/弯道与制动动态升压至 `85%`，提高贴地制动与过弯抓地 |
| **路径规划 FSM** | 8 列 `RouteStep` + 局部 INS | 支持 `FORK_LEFT` / `FORK_RIGHT` Y 型分叉、`HEXAGON` 环岛、`CUSTOM_TURN` 滚动圆弧（`R = 11.5 cm`）与弯前 `a_safe = 350 cm/s²` 减速包络 |

---

### 2. 蓝底白线竞赛赛道与图二路侧干扰

仿真器采用纯数据驱动的 `TrackMap` 架构，内置 3 张预设蓝底白线 PVC 竞赛场地（含蓝色围栏、赛道锥桶与虚实线特征）：

1. **`blue_competition_v1`（蓝底全要素竞赛赛道，420 × 280 cm）**：
   - 包含 `60°/45°/90°` 折角多边形、波浪 S 弯、2 处斜向 8 字十字交叉（`67°`）、2 段虚线（`6.0 cm` 实线 / `4.5 cm` 间隔）、Y 型分叉（`±35°`）+ 六边形环岛（边长 `34.0 cm`）、`38` 条图二路侧白条干扰与 `20` 个橙色锥桶。
   - **Scheme 0**（`PRESET_ROUTE_ENABLED=0`）：纯巡线依靠 20 ms 航向保持直穿十字/虚线/白条干扰完成闭环跑圈。
   - **Scheme 1**（`PRESET_ROUTE_ENABLED=1`）：经 `FORK_RIGHT` 驶入六边形环岛绕行一圈后并回主环，最终在起点横线处执行 `ROUTE_STOP` 停机。
   - **Scheme 2**（`ESC=1`）：开启负压电调高速模式（`120 cm/s`）。
2. **`blue_figure8_interference`（图二风格双交叉波浪干扰环，380 × 260 cm）**：
   - 大 U 形发卡弯、S 形波浪弯、2 处 8 字交叉与 `32` 条密集路侧/近边短白条干扰。
3. **`blue_calibration_oval`（紧凑型标定椭圆跑道，300 × 190 cm）**：
   - 直道 + 虚线 + 圆弧 + 近边白条干扰排，适合快速调参、测试侧向冲击与总线故障保护。

#### 路侧白条干扰（图二）说明
- **近边白条 (`near_edge`)**：距中心线横向偏移约 `4.2 cm`，触发外侧通道并形成 `region_count == 2` 掩码（如 `0xf0c0` / `0x038f` 等），控制器自动识别干扰并激活 `20ms 航向保持` 稳定穿越。
- **路侧白条 (`roadside`)**：位于车道外侧，在弯道漂移或大偏差时提供真实路侧杂散白块模拟。
- 可通过底部工具栏 **`路侧白条干扰 (图二)`** 复选框实时开启或关闭。

---

### 3. 自定义 `TrackMap` JSON 格式与导入 / 导出

点击顶部导航栏 **📤 导出JSON** 可将当前激活赛道导出为标准 JSON 模板；点击 **🗺️ 导入JSON**（或直接将 `.json` 文件拖入浏览器窗口）即可热加载自定义赛道，无需改动任何源码。

`TrackMap` JSON 核心结构如下：

```json
{
  "id": "my_custom_track",
  "name": "自定义蓝底赛道",
  "description": "可选描述",
  "width_cm": 360,
  "height_cm": 240,
  "line_width_cm": 2.6,
  "start_point": { "x": 100, "y": 200 },
  "start_heading_rad": 0,
  "start_pad": { "width_cm": 16, "length_cm": 8 },
  "segments": [
    {
      "id": "seg_0",
      "p1": { "x": 60, "y": 200 },
      "p2": { "x": 280, "y": 200 },
      "dashed": false,
      "dashLength": 6.0,
      "gapLength": 4.5
    }
  ],
  "arcs": [
    {
      "id": "arc_0",
      "cx": 280,
      "cy": 175,
      "radius": 25,
      "startAngle": 1.5707963,
      "endAngle": 0,
      "anticlockwise": true
    }
  ],
  "interference_ticks": [
    {
      "id": "tick_0",
      "x": 180,
      "y": 196.5,
      "angle": 1.5707963,
      "length": 3.6,
      "width": 1.7,
      "kind": "near_edge",
      "side": "left"
    }
  ],
  "cones": [
    { "id": "cone_0", "x": 150, "y": 140, "radius": 3.2, "baseSize": 7.4 }
  ],
  "zone_labels": [
    { "id": "zone_0", "x": 160, "y": 212, "title": "直道加速区", "subtitle": "2.6 cm" }
  ],
  "recommended_route_c": "/* 可选内嵌默认 route_table.c 文本 */"
}
```

- 导入后，仿真器自动调用 `validateAndParseTrackMapJson()` 校验几何与数值字段，自适应缩放画布（`fitViewport`），并将小车复位到新赛道的 `start_point` 与 `start_heading_rad`。
- 若此前未手动锁定自定义 `route_table.c`，切换或导入赛道会自动载入该赛道的 `recommended_route_c`（若有）。

---

### 4. 上传 `route_table.c` 与规则调试控件

1. **上传 `route_table.c`**：
   - 点击顶部 **📁 route_table.c** 按钮，或直接将 `.c` / `.h` 文件拖入窗口。
   - 解析器支持 `#if (ROUTE_SCHEME_SELECT == N)` 多方案提取、`PRESET_ROUTE_ENABLED` / `ESC_ENABLED` / `ROUTE_REPEAT_COUNT` 宏、8 列 `RouteStep` 结构体以及 `ROUTE_FORK_LEFT` / `ROUTE_FORK_RIGHT` / `ROUTE_ARC_*` / `ROUTE_PIVOT_*` / `ROUTE_STRAIGHT` / `ROUTE_STOP` / `ROUTE_CUSTOM_TURN` / `ROUTE_HEXAGON` 宏。
   - 上传自定义 `route_table.c` 后会自动锁定当前路径表（可在 **📋 路径详情** 弹窗中点击 **恢复地图推荐路径** 解锁）。
2. **实时仿真规则与交互控制**：
   - **控制模式**：在左侧 HUD 一键切换 `纯巡线 (PRESET=0)` 与 `路径规划 (PRESET=1)`。
   - **重复圈数 (`Repeat Count`)**：支持 `1 圈`、`2 圈`、`3 圈` 或 `无限循环 (0)`。
   - **赛道线宽 (`Line Width`)**：`1.6 ~ 4.5 cm` 滑动实时调节，或点击 **默认** 恢复地图标称线宽。
   - **内环控制器**：底部一键切换 `内环: LADRC` / `内环: PID`。
   - **负压风扇 (ESC)**：运行时勾选启用/关闭，车体中央 1103 转子实时旋转并显示电调油门百分比与脉宽（`µs`）。
   - **💥 侧向冲击测试**：点击即可向车体注入 `4.5 rad/s · 24 ms` 横向角速度冲击，用于直观对比 LADRC 扰动估计 `z2` 抗扰能力与普通 PID 的差异。
   - **圈数统计 (Lap Counter)**：连续巡线每次绕行返回起点附近（累计行驶 `> 250 cm`）自动递增圈数并弹出单圈计时提示。

---

## 🚀 快速启动与验证

### 1. 安装依赖与本地开发
```bash
npm install
npm run dev
```

### 2. 构建生产版本
```bash
npm run build
npm run preview
```

### 3. 运行单元测试与 C/TS 逐帧一致性校验
```bash
# 运行全部 TypeScript 仿真器 / 赛道 / 固件同步测试
npm test

# 使用指定固件目录运行 C vs TS 逐帧一致性校验（若上级目录存在 stm32-car-lite 也可自动探测）
FW_DIR=<path-to-stm32-car-lite> npm run parity
```
