import './style.css';
import { LineFollowModel } from './sim/line_follow';
import { VehicleSimulator } from './sim/physics';
import { DEFAULT_PHYSICS_PARAMS, type PhysicsModel } from './sim/vehicle_dynamics';
import { TrackRenderer, type ViewportInsets } from './track/track_renderer';
import { CarRenderer } from './car/car_renderer';
import {
  getActiveTrackMap,
  getAvailableTrackMaps,
  setActiveTrackMap,
  validateAndParseTrackMapJson,
  exportTrackMapJson,
  setLineWidthOverrideCm,
  getEffectiveLineWidthCm,
  setInterferenceEnabled,
  isInterferenceEnabled,
  type TrackMap,
} from './track/map_data';
import {
  parseRouteTableC,
  DEFAULT_ROUTE_TABLE_C,
  type ParseResult,
} from './sim/route_parser';
import {
  Action,
  GrayKind,
  RouteState,
  HexagonState,
  LineState,
  LineStopReason,
  SteerInnerMode,
} from './sim/types';
import { CONTROL_PERIOD_S, GRAY_CHANNEL_COUNT } from './sim/config';

class App {
  private canvas: HTMLCanvasElement;
  private ctx: CanvasRenderingContext2D;

  private trackRenderer: TrackRenderer;
  private carRenderer: CarRenderer;
  private lineFollow: LineFollowModel;
  private vehicleSim: VehicleSimulator;

  private parseResult: ParseResult;
  private rawSourceCode: string;
  private customRouteLocked = false;

  private currentInnerMode: SteerInnerMode = SteerInnerMode.STEER_INNER_LADRC;
  private configuredRepeatCount = 1;

  private isRunning = false;
  private simSpeed = 1.0;
  private followCar = false;
  private timeAccumulator = 0;
  private lastRafTime = 0;

  // Dynamic lap tracking relative to active TrackMap.start_point
  private lapCount = 0;
  private lapStartDistanceCm = 0;
  private lapStartTimeS = 0;
  private leftStartZone = false;
  private toastTimer: number | null = null;

  // Pan and Zoom Interaction
  private isDragging = false;
  private dragStartX = 0;
  private dragStartY = 0;

  constructor() {
    const canvas = document.getElementById('simCanvas') as HTMLCanvasElement;
    if (!canvas) throw new Error('Canvas not found');
    this.canvas = canvas;
    const context = canvas.getContext('2d');
    if (!context) throw new Error('Cannot get 2D context');
    this.ctx = context;

    const initialMap = getActiveTrackMap();
    this.rawSourceCode = initialMap.recommended_route_c ?? DEFAULT_ROUTE_TABLE_C;
    this.parseResult = parseRouteTableC(this.rawSourceCode);
    if (
      initialMap.default_scheme_id !== undefined &&
      this.parseResult.schemes.some((s) => s.id === initialMap.default_scheme_id)
    ) {
      const defSc = this.parseResult.schemes.find((s) => s.id === initialMap.default_scheme_id)!;
      this.parseResult.activeSchemeId = defSc.id;
      this.parseResult.activeSteps = defSc.steps;
      this.parseResult.activePresetRouteEnabled = defSc.presetRouteEnabled;
      this.parseResult.activeEscEnabled = Boolean(defSc.defaultEscEnabled);
      this.parseResult.activeRepeatCount = defSc.defaultRepeatCount ?? 1;
    }
    this.configuredRepeatCount = this.parseResult.activeRepeatCount ?? 1;

    this.trackRenderer = new TrackRenderer(this.canvas);
    this.carRenderer = new CarRenderer(this.trackRenderer);
    this.lineFollow = new LineFollowModel(
      this.parseResult.activeSteps,
      this.parseResult.activePresetRouteEnabled
    );
    this.lineFollow.route.start_x_cm = initialMap.start_point.x;
    this.lineFollow.route.start_y_cm = initialMap.start_point.y;
    this.lineFollow.route.start_heading_rad = initialMap.start_heading_rad;
    this.lineFollow.setEscEnabled(this.parseResult.activeEscEnabled);
    this.lineFollow.setRepeatCount(this.configuredRepeatCount);
    this.lineFollow.setInnerMode(this.currentInnerMode);

    this.vehicleSim = new VehicleSimulator(this.lineFollow);

    this.initCanvasSize();
    this.initUI();
    this.initEventListeners();
    requestAnimationFrame(() => this.fitTrackToViewport());

    this.lastRafTime = performance.now();
    requestAnimationFrame(this.loop.bind(this));
  }

  private getViewportInsets(): ViewportInsets {
    const dpr = window.devicePixelRatio || 1;
    const topNav = document.querySelector('.top-nav') as HTMLElement | null;
    const leftHud = document.getElementById('leftHud');
    const floatingBar = document.getElementById('floatingBar');

    const topNavBottom = topNav ? topNav.getBoundingClientRect().bottom : 58;
    const leftHudCollapsed = leftHud ? leftHud.classList.contains('collapsed') : false;
    const leftHudRight =
      leftHud && !leftHudCollapsed ? leftHud.getBoundingClientRect().right : 12;
    const barTop = floatingBar
      ? floatingBar.getBoundingClientRect().top
      : window.innerHeight - 80;

    return {
      top: Math.round((topNavBottom + 38) * dpr),
      left: Math.round((leftHudRight + 72) * dpr),
      right: Math.round(28 * dpr),
      bottom: Math.round((window.innerHeight - barTop + 26) * dpr),
    };
  }

  private fitTrackToViewport(): void {
    this.trackRenderer.fitViewport(this.getViewportInsets());
  }

  private initCanvasSize(): void {
    const dpr = window.devicePixelRatio || 1;
    this.canvas.width = Math.round(window.innerWidth * dpr);
    this.canvas.height = Math.round(window.innerHeight * dpr);
    this.fitTrackToViewport();
  }

  private initUI(): void {
    this.buildSensorArrayUI();
    this.updateTrackMapSelectUI();
    this.updateSchemeSelectUI();
    this.syncRuleControlsUI();
    this.renderRouteTableModal();
    this.updateStatusPill();
    this.updateHUD();
  }

  private buildSensorArrayUI(): void {
    const container = document.getElementById('sensorArray');
    if (!container) return;
    container.innerHTML = '';

    for (let i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
      const node = document.createElement('div');
      node.className = 'sensor-node';
      node.id = `sensorNode_${i}`;
      node.innerHTML = `
        <div class="sensor-dot" id="sensorDot_${i}"></div>
        <span>${i}</span>
      `;
      container.appendChild(node);
    }
  }

  private updateTrackMapSelectUI(): void {
    const select = document.getElementById('trackMapSelect') as HTMLSelectElement | null;
    if (!select) return;

    const activeId = getActiveTrackMap().id;
    select.innerHTML = '';
    getAvailableTrackMaps().forEach((map) => {
      const opt = document.createElement('option');
      opt.value = map.id;
      opt.textContent = map.name;
      if (map.id === activeId) {
        opt.selected = true;
      }
      select.appendChild(opt);
    });
  }

  private getVisibleSchemes() {
    const activeMap = getActiveTrackMap();
    if (!this.customRouteLocked && activeMap.visible_scheme_ids && activeMap.visible_scheme_ids.length > 0) {
      const ordered = activeMap.visible_scheme_ids
        .map((id) => this.parseResult.schemes.find((s) => s.id === id))
        .filter((s): s is NonNullable<typeof s> => Boolean(s));
      if (ordered.length > 0) return ordered;
    }
    return this.parseResult.schemes;
  }

  private updateSchemeSelectUI(): void {
    const select = document.getElementById('schemeSelect') as HTMLSelectElement | null;
    if (!select) return;

    select.innerHTML = '';
    this.getVisibleSchemes().forEach((sc) => {
      const opt = document.createElement('option');
      opt.value = sc.id.toString();
      const suffix = sc.presetRouteEnabled && sc.steps.length > 0 ? `${sc.steps.length}步` : '纯巡线';
      opt.textContent = `${sc.name} (${suffix})`;
      if (sc.id === this.parseResult.activeSchemeId) {
        opt.selected = true;
      }
      select.appendChild(opt);
    });
  }

  private syncRuleControlsUI(): void {
    const selectMode = document.getElementById('selectControlMode') as HTMLSelectElement | null;
    if (selectMode) {
      selectMode.value = this.lineFollow.preset_route_enabled ? '1' : '0';
    }

    const selectSpeedProfile = document.getElementById('selectSpeedProfile') as HTMLSelectElement | null;
    if (selectSpeedProfile) {
      selectSpeedProfile.value = String(this.lineFollow.speed_profile_id);
    }

    const p = this.vehicleSim.physics;
    const selectPhysicsModel = document.getElementById('selectPhysicsModel') as HTMLSelectElement | null;
    if (selectPhysicsModel) selectPhysicsModel.value = p.model;

    const setRange = (id: string, valId: string, num: number, fmt: string) => {
      const r = document.getElementById(id) as HTMLInputElement | null;
      const v = document.getElementById(valId);
      if (r) r.value = String(num);
      if (v) v.textContent = fmt;
    };
    const massG = Math.round(p.mass_kg * 1000);
    setRange('rangeMassG', 'valMassG', massG, `${massG} g`);
    setRange('rangeDownforceMin', 'valDownforceMin', p.downforce_min_n, `${p.downforce_min_n.toFixed(1)} N`);
    setRange('rangeDownforceMax', 'valDownforceMax', p.downforce_max_n, `${p.downforce_max_n.toFixed(1)} N`);
    setRange('rangeMuStatic', 'valMuStatic', p.mu_static, p.mu_static.toFixed(2));
    setRange('rangeMuKinetic', 'valMuKinetic', p.mu_kinetic, p.mu_kinetic.toFixed(2));

    const chkFluct = document.getElementById('chkFluctuation') as HTMLInputElement | null;
    if (chkFluct) chkFluct.checked = p.fluctuation_enabled;
    const inputSeed = document.getElementById('inputFluctSeed') as HTMLInputElement | null;
    if (inputSeed) inputSeed.value = String(p.fluct_seed);

    const selectRepeat = document.getElementById('selectRepeatCount') as HTMLSelectElement | null;
    if (selectRepeat) {
      const rc = String(this.configuredRepeatCount);
      if ([...selectRepeat.options].some((o) => o.value === rc)) {
        selectRepeat.value = rc;
      } else {
        const opt = document.createElement('option');
        opt.value = rc;
        opt.textContent = `${rc} 圈`;
        selectRepeat.appendChild(opt);
        selectRepeat.value = rc;
      }
    }

    const rangeWidth = document.getElementById('rangeLineWidth') as HTMLInputElement | null;
    const valWidth = document.getElementById('valLineWidth');
    const effWidth = getEffectiveLineWidthCm();
    if (rangeWidth) rangeWidth.value = effWidth.toFixed(1);
    if (valWidth) valWidth.textContent = `${effWidth.toFixed(1)} cm`;

    const chkEsc = document.getElementById('chkEsc') as HTMLInputElement | null;
    if (chkEsc) chkEsc.checked = this.lineFollow.esc_enabled;

    const chkInterf = document.getElementById('chkInterference') as HTMLInputElement | null;
    if (chkInterf) {
      const enabled = isInterferenceEnabled();
      chkInterf.checked = enabled;
      this.trackRenderer.options.showInterference = enabled;
    }

    const chkCones = document.getElementById('chkCones') as HTMLInputElement | null;
    if (chkCones) chkCones.checked = this.trackRenderer.options.showCones;

    const chkDims = document.getElementById('chkDimensions') as HTMLInputElement | null;
    if (chkDims) chkDims.checked = this.trackRenderer.options.showDimensions;

    const btnInner = document.getElementById('btnInnerMode');
    if (btnInner) {
      const isLadrc = this.lineFollow.inner_mode === SteerInnerMode.STEER_INNER_LADRC;
      btnInner.textContent = isLadrc ? '内环: LADRC' : '内环: PID';
      btnInner.className = `ctrl-btn btn-inner-mode ${isLadrc ? 'active-ladrc' : 'active-pid'}`;
    }

    const customBadge = document.getElementById('customRouteBadge');
    const btnUnlock = document.getElementById('btnUnlockRoute');
    if (customBadge) customBadge.style.display = this.customRouteLocked ? 'inline-block' : 'none';
    if (btnUnlock) btnUnlock.style.display = this.customRouteLocked ? 'inline-flex' : 'none';
  }

  private showToast(message: string, variant: 'info' | 'success' | 'error' = 'info', durationMs = 2600): void {
    const el = document.getElementById('toastBanner');
    if (!el) return;
    el.textContent = message;
    el.className = `toast-banner ${variant === 'info' ? '' : variant}`.trim();
    el.style.display = 'block';

    if (this.toastTimer !== null) {
      window.clearTimeout(this.toastTimer);
    }
    this.toastTimer = window.setTimeout(() => {
      el.style.display = 'none';
      this.toastTimer = null;
    }, durationMs);
  }

  private resetLapTracker(): void {
    this.lapCount = 0;
    this.lapStartDistanceCm = 0;
    this.lapStartTimeS = 0;
    this.leftStartZone = false;
  }

  private updateLapTracker(): void {
    const activeMap = getActiveTrackMap();
    const startPt = activeMap.start_point;
    const dist = this.lineFollow.odometry.distance_cm;
    const distSinceLap = dist - this.lapStartDistanceCm;
    const distToStart = Math.hypot(
      this.vehicleSim.pose.x - startPt.x,
      this.vehicleSim.pose.y - startPt.y
    );

    if (!this.leftStartZone && distSinceLap > 250 && distToStart > 25) {
      this.leftStartZone = true;
    } else if (this.leftStartZone && distSinceLap > 250 && distToStart <= 18.0) {
      this.lapCount += 1;
      const lapDuration = this.vehicleSim.sim_time_s - this.lapStartTimeS;
      this.lapStartDistanceCm = dist;
      this.lapStartTimeS = this.vehicleSim.sim_time_s;
      this.leftStartZone = false;
      this.showToast(
        `🏁 完成第 ${this.lapCount} 圈！用时 ${lapDuration.toFixed(2)} s · 里程 ${distSinceLap.toFixed(0)} cm`,
        'success',
        3200
      );
    }
  }

  private actionToString(action: Action): string {
    switch (action) {
      case Action.LEFT:
        return 'LEFT (左转90°)';
      case Action.RIGHT:
        return 'RIGHT (右转90°)';
      case Action.STRAIGHT:
        return 'STRAIGHT (直行)';
      case Action.STOP:
        return 'STOP (终点停车)';
      case Action.CUSTOM_TURN:
        return 'CUSTOM_TURN (任意角)';
      case Action.HEXAGON:
        return 'HEXAGON (六边形环岛)';
      case Action.FORK_LEFT:
        return 'FORK_LEFT (Y型左分叉)';
      case Action.FORK_RIGHT:
        return 'FORK_RIGHT (Y型右分叉)';
      default:
        return 'UNKNOWN';
    }
  }

  private routeStateToString(state: RouteState): string {
    switch (state) {
      case RouteState.ROUTE_FOLLOW:
        return 'ROUTE_FOLLOW (巡线)';
      case RouteState.ROUTE_CANDIDATE:
        return 'ROUTE_CANDIDATE (候选识别)';
      case RouteState.ROUTE_EXECUTING:
        return 'ROUTE_EXECUTING (动作执行)';
      case RouteState.ROUTE_CLEARING:
        return 'ROUTE_CLEARING (离口去重)';
      case RouteState.ROUTE_FINISHED:
        return 'ROUTE_FINISHED (路径完成)';
      case RouteState.ROUTE_FAILED:
        return 'ROUTE_FAILED (导航故障)';
      case RouteState.ROUTE_BRAKING:
        return 'ROUTE_BRAKING (入口减速)';
      case RouteState.ROUTE_RECOVERING:
        return 'ROUTE_RECOVERING (找线恢复)';
      case RouteState.ROUTE_DISABLED:
      default:
        return 'ROUTE_DISABLED (纯巡线)';
    }
  }

  private hexStateToString(state: HexagonState): string {
    switch (state) {
      case HexagonState.HEXAGON_OFF:
        return 'HEXAGON_OFF';
      case HexagonState.HEXAGON_ENTERING:
        return 'HEXAGON_ENTERING (入环)';
      case HexagonState.HEXAGON_FOLLOWING:
        return 'HEXAGON_FOLLOWING (环内)';
      case HexagonState.HEXAGON_EXIT_CANDIDATE:
        return 'EXIT_CANDIDATE (出口候选)';
      case HexagonState.HEXAGON_EXITING:
        return 'HEXAGON_EXITING (出环)';
      case HexagonState.HEXAGON_DONE:
        return 'HEXAGON_DONE (完成)';
      default:
        return 'OFF';
    }
  }

  private renderRouteTableModal(): void {
    const tbody = document.getElementById('routeTableBody');
    const schemeNameElem = document.getElementById('modalSchemeName');
    const stepCountElem = document.getElementById('modalStepCount');
    const codeViewer = document.getElementById('sourceCodeViewer');

    const activeScheme = this.parseResult.schemes.find(
      (s) => s.id === this.parseResult.activeSchemeId
    );

    if (schemeNameElem && activeScheme) {
      schemeNameElem.textContent = `${getActiveTrackMap().name} · ${activeScheme.name}`;
    }
    if (stepCountElem && activeScheme) {
      stepCountElem.textContent =
        activeScheme.steps.length > 0 ? `共 ${activeScheme.steps.length} 步` : '纯巡线 (0 步)';
    }
    if (codeViewer) {
      codeViewer.textContent = this.rawSourceCode;
    }

    this.syncRuleControlsUI();

    if (!tbody || !activeScheme) return;
    tbody.innerHTML = '';

    if (activeScheme.steps.length === 0) {
      const tr = document.createElement('tr');
      tr.innerHTML = `<td colspan="10" style="text-align:center;color:#94a3b8;padding:18px;">当前方案为纯巡线模式（PRESET_ROUTE_ENABLED = 0），不使用预设路径表。</td>`;
      tbody.appendChild(tr);
      return;
    }

    activeScheme.steps.forEach((step, idx) => {
      const tr = document.createElement('tr');
      tr.id = `routeRow_${idx}`;
      if (this.lineFollow.preset_route_enabled && idx === this.lineFollow.route.index) {
        tr.className = 'active-step';
      }

      tr.innerHTML = `
        <td><strong>#${idx}</strong></td>
        <td>${step.segment_length_cm.toFixed(1)} cm</td>
        <td>${step.junction_count}</td>
        <td><code>${Action[step.action] || step.action}</code></td>
        <td>${step.cruise_speed} cm/s</td>
        <td>${step.turn_speed.toFixed(0)} cm/s</td>
        <td>${step.angle_deg > 0 ? '+' : ''}${step.angle_deg}°</td>
        <td>${step.corner_arc_enabled ? '✓' : '—'}</td>
        <td>${step.turn_approach_cm.toFixed(1)} cm</td>
        <td><small>${step.comment || '—'}</small></td>
      `;
      tbody.appendChild(tr);
    });
  }

  private loadScheme(schemeId: number, applySchemeDefaults = true): void {
    const sc =
      this.parseResult.schemes.find((s) => s.id === schemeId) ||
      this.parseResult.schemes[0];
    if (!sc) return;

    this.parseResult.activeSchemeId = sc.id;
    this.parseResult.activeSteps = sc.steps;

    const presetEnabled = applySchemeDefaults
      ? sc.presetRouteEnabled
      : this.lineFollow.preset_route_enabled;
    const escEnabled = applySchemeDefaults
      ? Boolean(sc.defaultEscEnabled)
      : this.lineFollow.esc_enabled;
    const repeatCount = applySchemeDefaults
      ? (sc.defaultRepeatCount ?? this.parseResult.activeRepeatCount ?? 1)
      : this.configuredRepeatCount;

    this.configuredRepeatCount = repeatCount;
    this.lineFollow.init(
      sc.steps,
      (completedStep) => {
        console.log(`Route finished step: ${completedStep}`);
      },
      presetEnabled,
      repeatCount
    );
    const curMap = getActiveTrackMap();
    this.lineFollow.route.start_x_cm = curMap.start_point.x;
    this.lineFollow.route.start_y_cm = curMap.start_point.y;
    this.lineFollow.route.start_heading_rad = curMap.start_heading_rad;
    this.lineFollow.setEscEnabled(escEnabled);
    this.lineFollow.setInnerMode(this.currentInnerMode);

    this.vehicleSim.reset();
    this.timeAccumulator = 0;
    this.isRunning = false;
    this.resetLapTracker();
    this.updateSchemeSelectUI();
    this.syncRuleControlsUI();
    this.updateStatusPill();
    this.renderRouteTableModal();
    this.updateHUD();
  }

  private switchTrackMap(mapOrId: TrackMap | string): void {
    const prevMapId = getActiveTrackMap().id;
    const prevSchemeId = this.parseResult.activeSchemeId;
    const activeMap = setActiveTrackMap(mapOrId);
    setLineWidthOverrideCm(null);
    this.updateTrackMapSelectUI();
    this.fitTrackToViewport();

    if (!this.customRouteLocked) {
      this.rawSourceCode = activeMap.recommended_route_c ?? DEFAULT_ROUTE_TABLE_C;
      this.parseResult = parseRouteTableC(this.rawSourceCode);

      let nextSchemeId = activeMap.default_scheme_id ?? this.parseResult.activeSchemeId;
      // Preserve chosen 3x3 grid mode (138/349/248) or pure mode when toggling Track A <-> Track B
      if (
        (prevMapId === 'finals_2026_a' && activeMap.id === 'finals_2026_b') ||
        (prevMapId === 'finals_2026_b' && activeMap.id === 'finals_2026_a')
      ) {
        if (prevSchemeId === 0) {
          nextSchemeId = 0;
        } else if (prevSchemeId >= 1 && prevSchemeId <= 3 && activeMap.id === 'finals_2026_b') {
          nextSchemeId = prevSchemeId + 3;
        } else if (prevSchemeId >= 4 && prevSchemeId <= 6 && activeMap.id === 'finals_2026_a') {
          nextSchemeId = prevSchemeId - 3;
        }
      }
      this.updateSchemeSelectUI();
      this.loadScheme(nextSchemeId, true);
    } else {
      this.loadScheme(this.parseResult.activeSchemeId, false);
    }
  }

  private handleRouteFileUpload(file: File): void {
    const reader = new FileReader();
    reader.onload = (e) => {
      const content = e.target?.result as string;
      if (!content) return;

      this.customRouteLocked = true;
      this.rawSourceCode = content;
      this.parseResult = parseRouteTableC(content);

      this.updateSchemeSelectUI();
      this.loadScheme(this.parseResult.activeSchemeId, true);
      this.showToast(`📁 已加载路径表: ${file.name}（已锁定自定义路径）`, 'success');
    };
    reader.readAsText(file);
  }

  private handleMapJsonUpload(file: File): void {
    const reader = new FileReader();
    reader.onload = (e) => {
      const content = e.target?.result as string;
      if (!content) return;
      try {
        const parsedMap = validateAndParseTrackMapJson(content);
        this.switchTrackMap(parsedMap);
        this.showToast(`🗺️ 已导入赛道 JSON: ${parsedMap.name}`, 'success');
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        this.showToast(`❌ 赛道 JSON 校验失败: ${msg}`, 'error', 4200);
      }
    };
    reader.readAsText(file);
  }

  private exportCurrentTrackMap(): void {
    const activeMap = getActiveTrackMap();
    const jsonText = exportTrackMapJson(activeMap);
    const blob = new Blob([jsonText], { type: 'application/json;charset=utf-8' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `${activeMap.id}.json`;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
    this.showToast(`📤 已导出当前赛道模板: ${activeMap.id}.json`, 'success');
  }

  private updateStatusPill(): void {
    const pill = document.getElementById('simStatusPill');
    const playIcon = document.getElementById('playIcon');
    if (!pill || !playIcon) return;

    if (this.isRunning) {
      pill.className = 'status-pill running';
      pill.innerHTML = `
        <span class="status-dot"></span>
        <span class="status-text">仿真运行中 (500Hz)</span>
      `;
      playIcon.textContent = '⏸';
    } else if (
      this.lineFollow.preset_route_enabled &&
      this.lineFollow.route.state === RouteState.ROUTE_FINISHED
    ) {
      pill.className = 'status-pill';
      pill.innerHTML = `
        <span class="status-dot"></span>
        <span class="status-text">已完成 (FINISHED)</span>
      `;
      playIcon.textContent = '▶';
    } else if (
      this.lineFollow.state === LineState.LINE_STOPPED ||
      (this.lineFollow.preset_route_enabled &&
        this.lineFollow.route.state === RouteState.ROUTE_FAILED)
    ) {
      pill.className = 'status-pill stopped';
      pill.innerHTML = `
        <span class="status-dot"></span>
        <span class="status-text">停止: ${LineStopReason[this.lineFollow.stop_reason]}</span>
      `;
      playIcon.textContent = '▶';
    } else {
      pill.className = 'status-pill';
      pill.innerHTML = `
        <span class="status-dot"></span>
        <span class="status-text">就绪 / 暂停 (PAUSED)</span>
      `;
      playIcon.textContent = '▶';
    }
  }

  private canvasCoordsFromEvent(clientX: number, clientY: number): { x: number; y: number } {
    const rect = this.canvas.getBoundingClientRect();
    const scaleX = rect.width > 0 ? this.canvas.width / rect.width : 1;
    const scaleY = rect.height > 0 ? this.canvas.height / rect.height : 1;
    return {
      x: (clientX - rect.left) * scaleX,
      y: (clientY - rect.top) * scaleY,
    };
  }

  private initEventListeners(): void {
    window.addEventListener('resize', () => {
      this.initCanvasSize();
    });

    // Fit Viewport Button
    const btnFit = document.getElementById('btnFitViewport');
    btnFit?.addEventListener('click', () => {
      this.fitTrackToViewport();
    });

    // Play / Pause Button
    const btnPlay = document.getElementById('btnPlayPause');
    btnPlay?.addEventListener('click', () => {
      this.isRunning = !this.isRunning;
      if (this.isRunning) {
        this.vehicleSim.requestStart();
      }
      this.updateStatusPill();
    });

    // Step Button (2ms / 500Hz)
    const btnStep = document.getElementById('btnStep');
    btnStep?.addEventListener('click', () => {
      this.isRunning = false;
      this.vehicleSim.requestStart();
      this.vehicleSim.step(CONTROL_PERIOD_S);
      this.updateLapTracker();
      this.updateStatusPill();
      this.updateHUD();
    });

    // Reset Button (preserves user runtime toggles)
    const btnReset = document.getElementById('btnReset');
    btnReset?.addEventListener('click', () => {
      this.isRunning = false;
      this.loadScheme(this.parseResult.activeSchemeId, false);
    });

    // Speed multiplier buttons
    const speedButtons = document.querySelectorAll('.speed-btn');
    speedButtons.forEach((btn) => {
      btn.addEventListener('click', () => {
        speedButtons.forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        this.simSpeed = parseFloat(btn.getAttribute('data-speed') || '1.0');
      });
    });

    // Track Map selector
    const trackMapSelect = document.getElementById('trackMapSelect') as HTMLSelectElement | null;
    trackMapSelect?.addEventListener('change', () => {
      this.switchTrackMap(trackMapSelect.value);
    });

    // Scheme selector
    const schemeSelect = document.getElementById('schemeSelect') as HTMLSelectElement | null;
    schemeSelect?.addEventListener('change', () => {
      this.loadScheme(parseInt(schemeSelect.value, 10), true);
    });

    // Control Mode selector (PRESET=0 vs PRESET=1)
    const selectControlMode = document.getElementById('selectControlMode') as HTMLSelectElement | null;
    selectControlMode?.addEventListener('change', () => {
      const wantRoute = selectControlMode.value === '1';
      if (!wantRoute) {
        this.lineFollow.setPresetRouteEnabled(false);
        this.updateStatusPill();
        this.updateHUD();
        return;
      }

      if (this.parseResult.activeSteps.length > 0) {
        this.lineFollow.setPresetRouteEnabled(true);
        this.updateStatusPill();
        this.updateHUD();
        return;
      }

      // Current scheme is 0-step pure follow; switch to first scheme with steps if available
      const routeScheme = this.parseResult.schemes.find(
        (sc) => sc.steps.length > 0 && sc.presetRouteEnabled
      ) || this.parseResult.schemes.find((sc) => sc.steps.length > 0);
      if (routeScheme) {
        const keepEsc = this.lineFollow.esc_enabled;
        this.loadScheme(routeScheme.id, true);
        this.lineFollow.setEscEnabled(keepEsc);
        this.syncRuleControlsUI();
        this.showToast(`已切换至「${routeScheme.name}」以启用路径规划`, 'info', 2200);
      } else {
        selectControlMode.value = '0';
        this.showToast('当前路径表无有效步骤，请先上传 route_table.c', 'error', 2800);
      }
    });

    // Repeat Count selector
    const selectRepeatCount = document.getElementById('selectRepeatCount') as HTMLSelectElement | null;
    selectRepeatCount?.addEventListener('change', () => {
      const count = parseInt(selectRepeatCount.value, 10);
      this.configuredRepeatCount = Number.isFinite(count) ? count : 1;
      this.lineFollow.setRepeatCount(this.configuredRepeatCount);
      this.updateHUD();
    });

    // Speed Profile selector (1=STABLE, 2=FAST, 3=EXTREME)
    const selectSpeedProfile = document.getElementById('selectSpeedProfile') as HTMLSelectElement | null;
    selectSpeedProfile?.addEventListener('change', () => {
      const id = parseInt(selectSpeedProfile.value, 10);
      this.lineFollow.setSpeedProfile(id);
      this.syncRuleControlsUI();
      this.updateHUD();
      this.showToast(`速度档位已切换：${this.lineFollow.profile.name}`, 'info', 2000);
    });

    // Vehicle Physics & Parameter Fluctuation Controls
    const selectPhysicsModel = document.getElementById('selectPhysicsModel') as HTMLSelectElement | null;
    selectPhysicsModel?.addEventListener('change', () => {
      this.vehicleSim.setPhysicsParams({ model: selectPhysicsModel.value as PhysicsModel });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const rangeMassG = document.getElementById('rangeMassG') as HTMLInputElement | null;
    rangeMassG?.addEventListener('input', () => {
      this.vehicleSim.setPhysicsParams({ mass_kg: parseFloat(rangeMassG.value) / 1000.0 });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const rangeDfMin = document.getElementById('rangeDownforceMin') as HTMLInputElement | null;
    rangeDfMin?.addEventListener('input', () => {
      const fmin = parseFloat(rangeDfMin.value);
      const fmax = Math.max(fmin, this.vehicleSim.physics.downforce_max_n);
      this.vehicleSim.setPhysicsParams({ downforce_min_n: fmin, downforce_max_n: fmax });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const rangeDfMax = document.getElementById('rangeDownforceMax') as HTMLInputElement | null;
    rangeDfMax?.addEventListener('input', () => {
      const fmax = parseFloat(rangeDfMax.value);
      const fmin = Math.min(fmax, this.vehicleSim.physics.downforce_min_n);
      this.vehicleSim.setPhysicsParams({ downforce_min_n: fmin, downforce_max_n: fmax });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const rangeMuS = document.getElementById('rangeMuStatic') as HTMLInputElement | null;
    rangeMuS?.addEventListener('input', () => {
      const mus = parseFloat(rangeMuS.value);
      const muk = Math.min(mus, this.vehicleSim.physics.mu_kinetic);
      this.vehicleSim.setPhysicsParams({ mu_static: mus, mu_kinetic: muk });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const rangeMuK = document.getElementById('rangeMuKinetic') as HTMLInputElement | null;
    rangeMuK?.addEventListener('input', () => {
      const muk = parseFloat(rangeMuK.value);
      const mus = Math.max(muk, this.vehicleSim.physics.mu_static);
      this.vehicleSim.setPhysicsParams({ mu_static: mus, mu_kinetic: muk });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const chkFluct = document.getElementById('chkFluctuation') as HTMLInputElement | null;
    chkFluct?.addEventListener('change', () => {
      this.vehicleSim.setPhysicsParams({ fluctuation_enabled: chkFluct.checked });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const inputSeed = document.getElementById('inputFluctSeed') as HTMLInputElement | null;
    inputSeed?.addEventListener('change', () => {
      const seed = parseInt(inputSeed.value, 10);
      this.vehicleSim.setPhysicsParams({ fluct_seed: Number.isFinite(seed) ? seed : 1 });
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    const btnResetPhysics = document.getElementById('btnResetPhysics');
    btnResetPhysics?.addEventListener('click', () => {
      this.vehicleSim.setPhysicsParams({ ...DEFAULT_PHYSICS_PARAMS });
      this.syncRuleControlsUI();
      this.updateHUD();
      this.showToast('物理参数已恢复默认 (200g / 1~5N / μs=0.75 / μk=0.55)', 'info', 2000);
    });

    // Line Width slider & reset
    const rangeLineWidth = document.getElementById('rangeLineWidth') as HTMLInputElement | null;
    const valLineWidth = document.getElementById('valLineWidth');
    const btnResetLineWidth = document.getElementById('btnResetLineWidth');
    rangeLineWidth?.addEventListener('input', () => {
      const w = parseFloat(rangeLineWidth.value);
      if (Number.isFinite(w) && w > 0) {
        setLineWidthOverrideCm(w);
        if (valLineWidth) valLineWidth.textContent = `${w.toFixed(1)} cm`;
      }
    });
    btnResetLineWidth?.addEventListener('click', () => {
      setLineWidthOverrideCm(null);
      const defW = getEffectiveLineWidthCm();
      if (rangeLineWidth) rangeLineWidth.value = defW.toFixed(1);
      if (valLineWidth) valLineWidth.textContent = `${defW.toFixed(1)} cm`;
    });

    // Route File Upload
    const btnUpload = document.getElementById('btnUploadRoute');
    const fileInput = document.getElementById('fileInput') as HTMLInputElement | null;
    if (btnUpload && fileInput) {
      btnUpload.addEventListener('click', () => fileInput.click());
      fileInput.addEventListener('change', () => {
        if (fileInput.files && fileInput.files[0]) {
          this.handleRouteFileUpload(fileInput.files[0]);
          fileInput.value = '';
        }
      });
    }

    // TrackMap JSON Import & Export
    const btnImportMap = document.getElementById('btnImportMap');
    const mapFileInput = document.getElementById('mapFileInput') as HTMLInputElement | null;
    if (btnImportMap && mapFileInput) {
      btnImportMap.addEventListener('click', () => mapFileInput.click());
      mapFileInput.addEventListener('change', () => {
        if (mapFileInput.files && mapFileInput.files[0]) {
          this.handleMapJsonUpload(mapFileInput.files[0]);
          mapFileInput.value = '';
        }
      });
    }

    const btnExportMap = document.getElementById('btnExportMap');
    btnExportMap?.addEventListener('click', () => {
      this.exportCurrentTrackMap();
    });

    // Global Drag and Drop (.c/.h/.txt route_table OR .json TrackMap)
    const overlay = document.getElementById('dragOverlay');
    window.addEventListener('dragover', (e) => {
      e.preventDefault();
      if (overlay) overlay.style.display = 'flex';
    });
    window.addEventListener('dragleave', (e) => {
      if (e.relatedTarget === null && overlay) {
        overlay.style.display = 'none';
      }
    });
    window.addEventListener('drop', (e) => {
      e.preventDefault();
      if (overlay) overlay.style.display = 'none';
      if (e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0]) {
        const f = e.dataTransfer.files[0];
        if (f.name.toLowerCase().endsWith('.json')) {
          this.handleMapJsonUpload(f);
        } else {
          this.handleRouteFileUpload(f);
        }
      }
    });

    // Route Table Modal
    const btnViewRoute = document.getElementById('btnViewRouteTable');
    const modalBackdrop = document.getElementById('modalBackdrop');
    const btnCloseModal = document.getElementById('btnCloseModal');
    const btnReplaceFile = document.getElementById('btnReplaceFile');
    const btnUnlockRoute = document.getElementById('btnUnlockRoute');

    btnViewRoute?.addEventListener('click', () => {
      this.renderRouteTableModal();
      if (modalBackdrop) modalBackdrop.style.display = 'flex';
    });
    btnCloseModal?.addEventListener('click', () => {
      if (modalBackdrop) modalBackdrop.style.display = 'none';
    });
    modalBackdrop?.addEventListener('click', (e) => {
      if (e.target === modalBackdrop) modalBackdrop.style.display = 'none';
    });
    btnReplaceFile?.addEventListener('click', () => fileInput?.click());
    btnUnlockRoute?.addEventListener('click', () => {
      this.customRouteLocked = false;
      this.switchTrackMap(getActiveTrackMap().id);
      this.showToast('已恢复当前赛道默认推荐路径表', 'info');
    });

    // Checkbox toggles
    const chkFollow = document.getElementById('chkFollowCar') as HTMLInputElement | null;
    chkFollow?.addEventListener('change', () => {
      this.followCar = chkFollow.checked;
    });

    const chkInterference = document.getElementById('chkInterference') as HTMLInputElement | null;
    chkInterference?.addEventListener('change', () => {
      setInterferenceEnabled(chkInterference.checked);
      this.trackRenderer.options.showInterference = chkInterference.checked;
    });

    const chkCones = document.getElementById('chkCones') as HTMLInputElement | null;
    chkCones?.addEventListener('change', () => {
      this.trackRenderer.options.showCones = chkCones.checked;
    });

    const chkDims = document.getElementById('chkDimensions') as HTMLInputElement | null;
    chkDims?.addEventListener('change', () => {
      this.trackRenderer.options.showDimensions = chkDims.checked;
    });

    const chkEsc = document.getElementById('chkEsc') as HTMLInputElement | null;
    chkEsc?.addEventListener('change', () => {
      this.lineFollow.setEscEnabled(chkEsc.checked);
      this.updateHUD();
    });

    // Inner Loop Mode Toggle (LADRC / PID)
    const btnInnerMode = document.getElementById('btnInnerMode');
    btnInnerMode?.addEventListener('click', () => {
      this.currentInnerMode =
        this.currentInnerMode === SteerInnerMode.STEER_INNER_LADRC
          ? SteerInnerMode.STEER_INNER_PID
          : SteerInnerMode.STEER_INNER_LADRC;
      this.lineFollow.setInnerMode(this.currentInnerMode);
      this.syncRuleControlsUI();
      this.updateHUD();
    });

    // Lateral Bump Impulse Test Button
    const btnBumpTest = document.getElementById('btnBumpTest');
    btnBumpTest?.addEventListener('click', () => {
      this.vehicleSim.injectBumpImpulse(4.5, 24);
      this.showToast('💥 已注入侧向冲击扰动 (4.5 rad/s · 24 ms)', 'info', 1800);
    });

    // HUD Collapse toggle
    const btnToggleHud = document.getElementById('btnToggleHud');
    const leftHud = document.getElementById('leftHud');
    if (btnToggleHud && leftHud) {
      btnToggleHud.addEventListener('click', () => {
        leftHud.classList.toggle('collapsed');
        btnToggleHud.textContent = leftHud.classList.contains('collapsed') ? '+' : '−';
        requestAnimationFrame(() => this.fitTrackToViewport());
      });
    }

    // Pan and Zoom with Mouse (DPR-aware)
    this.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const zoomFactor = e.deltaY < 0 ? 1.15 : 0.87;
      const pt = this.canvasCoordsFromEvent(e.clientX, e.clientY);
      const mouseWorldBefore = this.trackRenderer.toWorld(pt.x, pt.y);

      this.trackRenderer.transform.scale = Math.max(
        0.5,
        Math.min(30.0, this.trackRenderer.transform.scale * zoomFactor)
      );

      const mouseWorldAfter = this.trackRenderer.toWorld(pt.x, pt.y);
      this.trackRenderer.transform.offsetX +=
        (mouseWorldAfter.x - mouseWorldBefore.x) * this.trackRenderer.transform.scale;
      this.trackRenderer.transform.offsetY +=
        (mouseWorldAfter.y - mouseWorldBefore.y) * this.trackRenderer.transform.scale;
    });

    this.canvas.addEventListener('mousedown', (e) => {
      this.isDragging = true;
      const pt = this.canvasCoordsFromEvent(e.clientX, e.clientY);
      this.dragStartX = pt.x;
      this.dragStartY = pt.y;
    });

    window.addEventListener('mousemove', (e) => {
      if (!this.isDragging) return;
      const pt = this.canvasCoordsFromEvent(e.clientX, e.clientY);
      const dx = pt.x - this.dragStartX;
      const dy = pt.y - this.dragStartY;
      this.dragStartX = pt.x;
      this.dragStartY = pt.y;
      this.trackRenderer.transform.offsetX += dx;
      this.trackRenderer.transform.offsetY += dy;
    });

    window.addEventListener('mouseup', () => {
      this.isDragging = false;
    });

    // Spacebar to Play/Pause
    window.addEventListener('keydown', (e) => {
      if (e.code === 'Space' && e.target === document.body) {
        e.preventDefault();
        btnPlay?.click();
      }
    });
  }

  private updateHUD(): void {
    const rawMask = this.vehicleSim.raw_sensor_mask;
    const obs = this.vehicleSim.follow.observation;

    // 16-Sensor array dots
    for (let i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
      const dot = document.getElementById(`sensorDot_${i}`);
      if (dot) {
        dot.className = (rawMask & (1 << i)) !== 0 ? 'sensor-dot active' : 'sensor-dot';
      }
    }

    const valSensorPos = document.getElementById('valSensorPos');
    if (valSensorPos) valSensorPos.textContent = obs.position.toFixed(2);

    const valSensorKind = document.getElementById('valSensorKind');
    if (valSensorKind) {
      valSensorKind.textContent =
        obs.kind === GrayKind.GRAY_VALID
          ? 'VALID (有效)'
          : obs.kind === GrayKind.GRAY_NONE
          ? 'NONE (丢线)'
          : 'AMBIGUOUS (歧义)';
    }

    const valLineMask = document.getElementById('valLineMask');
    if (valLineMask) {
      valLineMask.textContent = `0x${rawMask.toString(16).padStart(4, '0')} (${rawMask
        .toString(2)
        .padStart(GRAY_CHANNEL_COUNT, '0')})`;
    }

    // Interference Hold Status
    const valHoldStatus = document.getElementById('valHoldStatus');
    if (valHoldStatus) {
      if (
        !this.lineFollow.gray_bus_healthy ||
        this.lineFollow.stop_reason === LineStopReason.LINE_STOP_FAULT
      ) {
        valHoldStatus.textContent = '总线故障';
        valHoldStatus.className = 'val badge badge-fault';
      } else if (this.lineFollow.pure_corner_searching) {
        valHoldStatus.textContent = '锐角搜线';
        valHoldStatus.className = 'val badge badge-search';
      } else if (
        this.lineFollow.heading_hold_active ||
        this.lineFollow.state === LineState.LINE_GAP_HOLD
      ) {
        valHoldStatus.textContent = '20ms航向保持';
        valHoldStatus.className = 'val badge badge-hold';
      } else {
        valHoldStatus.textContent = '正常PD';
        valHoldStatus.className = 'val badge badge-ok';
      }
    }

    // Control Mode & 500Hz Cascade Telemetry
    const valControlMode = document.getElementById('valControlMode');
    if (valControlMode) {
      valControlMode.textContent = this.lineFollow.preset_route_enabled
        ? '路径规划 (PRESET=1)'
        : '纯巡线 (PRESET=0)';
    }

    const valOuterOmegaRef = document.getElementById('valOuterOmegaRef');
    if (valOuterOmegaRef) {
      valOuterOmegaRef.innerHTML = `${this.lineFollow.outer_omega_ref_rad_s.toFixed(
        2
      )} <small>rad/s</small>`;
    }

    const valGyroYawRate = document.getElementById('valGyroYawRate');
    if (valGyroYawRate) {
      valGyroYawRate.innerHTML = `${this.lineFollow.yaw_rate_rad_s.toFixed(
        2
      )} <small>rad/s</small>`;
    }

    const valLesoZ2 = document.getElementById('valLesoZ2');
    if (valLesoZ2) {
      if (this.lineFollow.inner_mode === SteerInnerMode.STEER_INNER_LADRC) {
        valLesoZ2.innerHTML = `${this.lineFollow.steer_ladrc.z2.toFixed(1)} <small>LADRC</small>`;
      } else {
        valLesoZ2.innerHTML = `${this.lineFollow.steer_ladrc.z2.toFixed(1)} <small>PID</small>`;
      }
    }

    const valEscTelemetry = document.getElementById('valEscTelemetry');
    if (valEscTelemetry) {
      if (this.lineFollow.esc_enabled) {
        const pct = Math.round(this.lineFollow.esc.throttle * 100);
        valEscTelemetry.innerHTML = `${pct}% <small>${this.lineFollow.esc.pulse_us}µs</small>`;
      } else {
        valEscTelemetry.innerHTML = `关闭 <small>1000µs</small>`;
      }
    }

    const valPhysicsLive = document.getElementById('valPhysicsLive');
    if (valPhysicsLive) {
      const t = this.vehicleSim.chassis.telemetry;
      const gripPct = Math.round(t.grip_usage * 100);
      const stateStr = t.sliding ? 'SLIP!' : `抓地${gripPct}%`;
      valPhysicsLive.textContent = `F=${t.downforce_n.toFixed(2)}N · μ×${t.mu_scale.toFixed(2)} · ${stateStr}`;
    }

    // Vehicle Motion Telemetry
    const valSpeedLinear = document.getElementById('valSpeedLinear');
    if (valSpeedLinear) {
      const vLinear =
        (this.vehicleSim.actual_left_speed + this.vehicleSim.actual_right_speed) * 0.5;
      valSpeedLinear.innerHTML = `${vLinear.toFixed(1)} <small>cm/s</small>`;
    }

    const valSpeedTarget = document.getElementById('valSpeedTarget');
    if (valSpeedTarget) {
      valSpeedTarget.innerHTML = `${this.lineFollow.base.toFixed(1)} <small>cm/s</small>`;
    }

    const valSpeedLeft = document.getElementById('valSpeedLeft');
    if (valSpeedLeft) {
      valSpeedLeft.innerHTML = `${this.vehicleSim.actual_left_speed.toFixed(
        1
      )} <small>cm/s</small>`;
    }

    const valSpeedRight = document.getElementById('valSpeedRight');
    if (valSpeedRight) {
      valSpeedRight.innerHTML = `${this.vehicleSim.actual_right_speed.toFixed(
        1
      )} <small>cm/s</small>`;
    }

    const valPwmLeft = document.getElementById('valPwmLeft');
    if (valPwmLeft) {
      valPwmLeft.innerHTML = `${Math.round(this.lineFollow.command.left_pwm)} <small>/ 255</small>`;
    }

    const valPwmRight = document.getElementById('valPwmRight');
    if (valPwmRight) {
      valPwmRight.innerHTML = `${Math.round(this.lineFollow.command.right_pwm)} <small>/ 255</small>`;
    }

    const valCarCoords = document.getElementById('valCarCoords');
    if (valCarCoords) {
      valCarCoords.textContent = `(${this.vehicleSim.pose.x.toFixed(
        1
      )}, ${this.vehicleSim.pose.y.toFixed(1)}) cm`;
    }

    const valCarHeading = document.getElementById('valCarHeading');
    if (valCarHeading) {
      const deg = (this.vehicleSim.pose.heading * 180) / Math.PI;
      valCarHeading.textContent = `${deg.toFixed(1)}° (${this.vehicleSim.pose.heading.toFixed(
        2
      )} rad)`;
    }

    const valCarDistance = document.getElementById('valCarDistance');
    if (valCarDistance) {
      valCarDistance.textContent = `${this.lineFollow.odometry.distance_cm.toFixed(1)} cm`;
    }

    const valSimTime = document.getElementById('valSimTime');
    if (valSimTime) {
      valSimTime.textContent = `${this.vehicleSim.sim_time_s.toFixed(3)} s`;
    }

    const valLapCount = document.getElementById('valLapCount');
    if (valLapCount) {
      valLapCount.textContent = `${this.lapCount} 圈`;
    }

    // Route Status
    const r = this.lineFollow.route;
    const curStep = r.steps[r.index];

    const valCurStepIdx = document.getElementById('valCurrentStepIndex');
    const valCurAction = document.getElementById('valCurrentAction');
    const valRouteState = document.getElementById('valRouteState');
    const valHexState = document.getElementById('valHexState');
    const valJunctionsSeen = document.getElementById('valJunctionsSeen');
    const valStepComment = document.getElementById('valStepComment');

    if (!this.lineFollow.preset_route_enabled) {
      if (valCurStepIdx) valCurStepIdx.textContent = '纯巡线模式 (无路径表)';
      if (valCurAction) valCurAction.textContent = '连续闭环巡线';
      if (valRouteState) valRouteState.textContent = this.routeStateToString(r.state);
      if (valHexState) valHexState.textContent = 'HEXAGON_OFF';
      if (valJunctionsSeen) valJunctionsSeen.textContent = '—';
      if (valStepComment) valStepComment.textContent = '二次PD + 500Hz内环 + 20ms保持';
    } else {
      if (valCurStepIdx) valCurStepIdx.textContent = `第 ${r.index} / ${r.count} 步`;
      if (valCurAction) {
        valCurAction.textContent = curStep
          ? this.actionToString(curStep.action)
          : r.state === RouteState.ROUTE_FINISHED
          ? '已完成 (DONE)'
          : '—';
      }
      if (valRouteState) valRouteState.textContent = this.routeStateToString(r.state);
      if (valHexState) valHexState.textContent = this.hexStateToString(r.hexagon.state);
      if (valJunctionsSeen) {
        valJunctionsSeen.textContent = curStep
          ? `${r.junctions_seen} / ${curStep.junction_count || '∞'}`
          : `${r.junctions_seen}`;
      }
      if (valStepComment) {
        valStepComment.textContent = curStep?.comment || '—';
      }
    }
  }

  private loop(now: number): void {
    const elapsedS = Math.min(0.1, (now - this.lastRafTime) / 1000.0);
    this.lastRafTime = now;

    if (this.isRunning) {
      this.timeAccumulator += elapsedS * this.simSpeed;
      const dt = CONTROL_PERIOD_S;

      while (this.timeAccumulator >= dt) {
        this.vehicleSim.step(dt, false);
        this.updateLapTracker();
        this.timeAccumulator -= dt;

        const controllerStopped =
          this.lineFollow.state === LineState.LINE_STOPPED ||
          (this.lineFollow.preset_route_enabled &&
            (this.lineFollow.route.state === RouteState.ROUTE_FINISHED ||
              this.lineFollow.route.state === RouteState.ROUTE_FAILED));
        if (
          controllerStopped &&
          Math.max(
            Math.abs(this.vehicleSim.actual_left_speed),
            Math.abs(this.vehicleSim.actual_right_speed)
          ) < 0.05
        ) {
          this.isRunning = false;
          this.updateStatusPill();
          break;
        }
      }
    }

    // Follow Car Camera Mode (centered in unobstructed viewport area)
    if (this.followCar) {
      const screenCar = this.trackRenderer.toScreen(
        this.vehicleSim.pose.x,
        this.vehicleSim.pose.y
      );
      const insets = this.getViewportInsets();
      const left = insets.left ?? 0;
      const right = insets.right ?? 0;
      const top = insets.top ?? 0;
      const bottom = insets.bottom ?? 0;
      const targetScreenCenterX = left + (this.canvas.width - left - right) / 2;
      const targetScreenCenterY = top + (this.canvas.height - top - bottom) / 2;
      this.trackRenderer.transform.offsetX += (targetScreenCenterX - screenCar.x) * 0.1;
      this.trackRenderer.transform.offsetY += (targetScreenCenterY - screenCar.y) * 0.1;
    }

    // Render Canvas
    this.trackRenderer.render();
    this.carRenderer.render(this.vehicleSim, this.ctx);

    // Update HUD
    this.updateHUD();

    requestAnimationFrame(this.loop.bind(this));
  }
}

window.addEventListener('DOMContentLoaded', () => {
  new App();
});
