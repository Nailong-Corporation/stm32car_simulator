import {
  getActiveTrackMap,
  getEffectiveLineWidthCm,
  isInterferenceEnabled,
  type TrackMap,
  type InterferenceTick,
  type TrafficCone,
} from './map_data';

export interface ViewportTransform {
  scale: number;
  offsetX: number;
  offsetY: number;
  width: number;
  height: number;
}

export interface ViewportInsets {
  top?: number;
  right?: number;
  bottom?: number;
  left?: number;
}

export interface RenderOptions {
  showDimensions: boolean;
  showCones: boolean;
  showInterference: boolean;
  showGrid: boolean;
  highContrast: boolean;
}

export class TrackRenderer {
  private canvas: HTMLCanvasElement;
  private ctx: CanvasRenderingContext2D;

  public options: RenderOptions = {
    showDimensions: true,
    showCones: true,
    showInterference: true,
    showGrid: true,
    highContrast: false,
  };

  public transform: ViewportTransform = {
    scale: 1,
    offsetX: 0,
    offsetY: 0,
    width: 800,
    height: 600,
  };

  constructor(canvas: HTMLCanvasElement) {
    this.canvas = canvas;
    const context = canvas.getContext('2d');
    if (!context) throw new Error('Cannot get 2D canvas context');
    this.ctx = context;
  }

  /**
   * Dynamically reads getActiveTrackMap() and computes scale/offset to fill
   * the unobstructed viewport (supports symmetric padding or asymmetric insets).
   */
  public fitViewport(paddingOrInsets: number | ViewportInsets = 44): void {
    const map = getActiveTrackMap();
    const w = this.canvas.width;
    const h = this.canvas.height;
    this.transform.width = w;
    this.transform.height = h;

    const top = typeof paddingOrInsets === 'number' ? paddingOrInsets : (paddingOrInsets.top ?? 44);
    const right = typeof paddingOrInsets === 'number' ? paddingOrInsets : (paddingOrInsets.right ?? 44);
    const bottom = typeof paddingOrInsets === 'number' ? paddingOrInsets : (paddingOrInsets.bottom ?? 44);
    const left = typeof paddingOrInsets === 'number' ? paddingOrInsets : (paddingOrInsets.left ?? 44);

    const availW = Math.max(100, w - left - right);
    const availH = Math.max(100, h - top - bottom);

    const scaleX = availW / map.width_cm;
    const scaleY = availH / map.height_cm;
    const scale = Math.min(scaleX, scaleY);

    this.transform.scale = scale;
    this.transform.offsetX = left + (availW - map.width_cm * scale) / 2;
    this.transform.offsetY = top + (availH - map.height_cm * scale) / 2;
  }

  public toScreen(xCm: number, yCm: number): { x: number; y: number } {
    return {
      x: this.transform.offsetX + xCm * this.transform.scale,
      y: this.transform.offsetY + yCm * this.transform.scale,
    };
  }

  public toWorld(screenX: number, screenY: number): { x: number; y: number } {
    return {
      x: (screenX - this.transform.offsetX) / this.transform.scale,
      y: (screenY - this.transform.offsetY) / this.transform.scale,
    };
  }

  /**
   * Dynamically reads getActiveTrackMap() and getEffectiveLineWidthCm() every frame.
   */
  public render(): void {
    const map = getActiveTrackMap();
    const effectiveLineWidthCm = getEffectiveLineWidthCm();
    const ctx = this.ctx;
    const { width, height } = this.canvas;
    const s = this.transform.scale;

    ctx.save();
    ctx.clearRect(0, 0, width, height);

    // 1. Arena Outer Floor Backdrop
    const floorGrad = ctx.createLinearGradient(0, 0, width, height);
    floorGrad.addColorStop(0, '#071433');
    floorGrad.addColorStop(1, '#040b1f');
    ctx.fillStyle = floorGrad;
    ctx.fillRect(0, 0, width, height);

    const p0 = this.toScreen(0, 0);
    const pEnd = this.toScreen(map.width_cm, map.height_cm);
    const trackW = pEnd.x - p0.x;
    const trackH = pEnd.y - p0.y;

    // 2. Royal Blue Perimeter Barrier Wall (Image 1 arena fence)
    const wallCm = 7.0;
    const wallPx = Math.max(6, wallCm * s);
    ctx.save();
    ctx.shadowColor = 'rgba(0, 0, 0, 0.55)';
    ctx.shadowBlur = Math.max(10, 4.5 * s);
    ctx.fillStyle = '#072263';
    ctx.fillRect(p0.x - wallPx, p0.y - wallPx, trackW + wallPx * 2, trackH + wallPx * 2);
    ctx.restore();

    ctx.save();
    const wallRimGrad = ctx.createLinearGradient(p0.x, p0.y - wallPx, pEnd.x, pEnd.y + wallPx);
    wallRimGrad.addColorStop(0, '#1a5ee0');
    wallRimGrad.addColorStop(0.5, '#0e42ad');
    wallRimGrad.addColorStop(1, '#082c7d');
    ctx.strokeStyle = wallRimGrad;
    ctx.lineWidth = Math.max(3, wallPx * 0.55);
    ctx.strokeRect(
      p0.x - wallPx * 0.5,
      p0.y - wallPx * 0.5,
      trackW + wallPx,
      trackH + wallPx
    );
    ctx.restore();

    // 3. Royal Blue Competition PVC Mat (#1350c4 -> #0c3b99)
    const matGrad = ctx.createLinearGradient(p0.x, p0.y, pEnd.x, pEnd.y);
    if (this.options.highContrast) {
      matGrad.addColorStop(0, '#0a338a');
      matGrad.addColorStop(1, '#062163');
    } else {
      matGrad.addColorStop(0, '#1350c4');
      matGrad.addColorStop(0.52, '#1046b0');
      matGrad.addColorStop(1, '#0c3b99');
    }
    ctx.fillStyle = matGrad;
    ctx.fillRect(p0.x, p0.y, trackW, trackH);

    // Subtle interior wall drop shadow along mat border
    ctx.save();
    ctx.strokeStyle = 'rgba(3, 12, 42, 0.45)';
    ctx.lineWidth = Math.max(2, 2.2 * s);
    ctx.strokeRect(p0.x + 1, p0.y + 1, trackW - 2, trackH - 2);
    ctx.restore();

    // Subtle PVC mat roll seam lines (scaled to map dimensions)
    ctx.save();
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.045)';
    ctx.lineWidth = 1;
    for (const fracX of [1 / 3, 2 / 3]) {
      const seamX = map.width_cm * fracX;
      const top = this.toScreen(seamX, 0);
      const bot = this.toScreen(seamX, map.height_cm);
      ctx.beginPath();
      ctx.moveTo(top.x, top.y);
      ctx.lineTo(bot.x, bot.y);
      ctx.stroke();
    }
    {
      const seamY = map.height_cm * 0.5;
      const left = this.toScreen(0, seamY);
      const right = this.toScreen(map.width_cm, seamY);
      ctx.beginPath();
      ctx.moveTo(left.x, left.y);
      ctx.lineTo(right.x, right.y);
      ctx.stroke();
    }
    ctx.restore();

    // 4. Optional 20 cm Calibration Grid
    if (this.options.showGrid) {
      ctx.save();
      ctx.strokeStyle = this.options.highContrast
        ? 'rgba(255, 255, 255, 0.08)'
        : 'rgba(255, 255, 255, 0.05)';
      ctx.lineWidth = 1;
      for (let x = 20; x < map.width_cm; x += 20) {
        const top = this.toScreen(x, 0);
        const bot = this.toScreen(x, map.height_cm);
        ctx.beginPath();
        ctx.moveTo(top.x, top.y);
        ctx.lineTo(bot.x, bot.y);
        ctx.stroke();
      }
      for (let y = 20; y < map.height_cm; y += 20) {
        const left = this.toScreen(0, y);
        const right = this.toScreen(map.width_cm, y);
        ctx.beginPath();
        ctx.moveTo(left.x, left.y);
        ctx.lineTo(right.x, right.y);
        ctx.stroke();
      }
      ctx.restore();
    }

    // 5. Start/Finish Matte Tape Pad
    this.renderStartPad(map);

    // 6. Crisp White Track Segments & Circular Arcs
    this.renderTrackLines(map, effectiveLineWidthCm);

    // 7. Image-2 White Interference Ticks
    if (this.options.showInterference && isInterferenceEnabled()) {
      for (let i = 0; i < map.interference_ticks.length; ++i) {
        this.renderInterferenceTick(map.interference_ticks[i]);
      }
    }

    // 8. 3D-Shaded Orange Traffic Cones on Dark Square Bases
    if (this.options.showCones) {
      for (let i = 0; i < map.cones.length; ++i) {
        this.renderTrafficCone(map.cones[i]);
      }
    }

    // 9. Zone Labels & Dimensions
    if (this.options.showDimensions) {
      this.renderDimensions(map, effectiveLineWidthCm);
    }

    ctx.restore();
  }

  private renderStartPad(map: TrackMap): void {
    const ctx = this.ctx;
    const s = this.transform.scale;
    const pos = this.toScreen(map.start_point.x, map.start_point.y);
    const padWidthCm = map.start_pad?.width_cm ?? 14.0;
    const padLenCm = map.start_pad?.length_cm ?? 19.0;

    ctx.save();
    ctx.translate(pos.x, pos.y);
    ctx.rotate(map.start_heading_rad);

    const padLen = padWidthCm * s;
    const padHalfSpan = (padLenCm / 2) * s;
    const stripW = 3.2 * s;
    ctx.fillStyle = 'rgba(18, 22, 30, 0.88)';
    ctx.fillRect(-padLen / 2, -padHalfSpan, padLen, stripW);
    ctx.fillRect(-padLen / 2, padHalfSpan - stripW, padLen, stripW);

    // Direction chevron behind start line
    ctx.strokeStyle = 'rgba(0, 229, 255, 0.75)';
    ctx.lineWidth = Math.max(1.5, 0.7 * s);
    ctx.beginPath();
    ctx.moveTo(-11.0 * s, -3.5 * s);
    ctx.lineTo(-7.5 * s, 0);
    ctx.lineTo(-11.0 * s, 3.5 * s);
    ctx.stroke();

    ctx.restore();
  }

  private renderTrackLines(map: TrackMap, effectiveLineWidthCm: number): void {
    const ctx = this.ctx;
    const s = this.transform.scale;
    const defaultLineWidthPx = Math.max(2, effectiveLineWidthCm * s);

    ctx.save();
    ctx.strokeStyle = '#ffffff';
    ctx.lineJoin = 'round';
    ctx.shadowColor = 'rgba(255, 255, 255, 0.16)';
    ctx.shadowBlur = Math.max(1, 0.6 * s);

    for (let i = 0; i < map.segments.length; ++i) {
      const seg = map.segments[i];
      const pt1 = this.toScreen(seg.p1.x, seg.p1.y);
      const pt2 = this.toScreen(seg.p2.x, seg.p2.y);

      ctx.beginPath();
      ctx.moveTo(pt1.x, pt1.y);
      ctx.lineTo(pt2.x, pt2.y);

      if (seg.dashed) {
        const dashPx = (seg.dashLength ?? 6.0) * s;
        const gapPx = (seg.gapLength ?? 4.5) * s;
        ctx.setLineDash([dashPx, gapPx]);
        ctx.lineCap = 'butt';
      } else {
        ctx.setLineDash([]);
        ctx.lineCap = 'round';
      }

      ctx.lineWidth = seg.width ? Math.max(2, seg.width * s) : defaultLineWidthPx;
      ctx.stroke();
    }

    ctx.setLineDash([]);
    ctx.lineCap = 'round';
    for (let i = 0; i < map.arcs.length; ++i) {
      const arc = map.arcs[i];
      const c = this.toScreen(arc.cx, arc.cy);
      ctx.beginPath();
      ctx.arc(c.x, c.y, arc.radius * s, arc.startAngle, arc.endAngle, arc.anticlockwise);
      ctx.lineWidth = arc.width ? Math.max(2, arc.width * s) : defaultLineWidthPx;
      ctx.stroke();
    }

    ctx.restore();
  }

  private renderInterferenceTick(tick: InterferenceTick): void {
    const ctx = this.ctx;
    const s = this.transform.scale;
    const pos = this.toScreen(tick.x, tick.y);
    const lenPx = tick.length * s;
    const widPx = tick.width * s;

    ctx.save();
    ctx.translate(pos.x, pos.y);
    ctx.rotate(tick.angle);
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(-lenPx / 2, -widPx / 2, lenPx, widPx);
    ctx.restore();
  }

  private renderTrafficCone(cone: TrafficCone): void {
    const ctx = this.ctx;
    const s = this.transform.scale;
    const pos = this.toScreen(cone.x, cone.y);
    const basePx = (cone.baseSize ?? 7.4) * s;
    const radPx = (cone.radius ?? 3.2) * s;

    ctx.save();
    ctx.translate(pos.x, pos.y);

    ctx.fillStyle = 'rgba(2, 8, 28, 0.42)';
    ctx.fillRect(-basePx * 0.45 + 1.2 * s, -basePx * 0.45 + 1.4 * s, basePx, basePx);

    ctx.fillStyle = '#1b1f29';
    ctx.strokeStyle = '#0d1017';
    ctx.lineWidth = Math.max(1, 0.35 * s);
    ctx.fillRect(-basePx / 2, -basePx / 2, basePx, basePx);
    ctx.strokeRect(-basePx / 2, -basePx / 2, basePx, basePx);

    const coneGrad = ctx.createRadialGradient(
      -radPx * 0.28,
      -radPx * 0.28,
      radPx * 0.12,
      0,
      0,
      radPx
    );
    coneGrad.addColorStop(0, '#ff9838');
    coneGrad.addColorStop(0.55, '#ff590a');
    coneGrad.addColorStop(1, '#b82e00');

    ctx.fillStyle = coneGrad;
    ctx.beginPath();
    ctx.arc(0, 0, radPx, 0, Math.PI * 2);
    ctx.fill();

    ctx.strokeStyle = 'rgba(255, 232, 204, 0.55)';
    ctx.lineWidth = Math.max(1, 0.45 * s);
    ctx.beginPath();
    ctx.arc(-radPx * 0.08, -radPx * 0.08, radPx * 0.58, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = '#ffab4c';
    ctx.beginPath();
    ctx.arc(-radPx * 0.14, -radPx * 0.14, radPx * 0.30, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = '#3a1204';
    ctx.beginPath();
    ctx.arc(-radPx * 0.14, -radPx * 0.14, radPx * 0.11, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();
  }

  private renderDimensions(map: TrackMap, effectiveLineWidthCm: number): void {
    const ctx = this.ctx;
    const s = this.transform.scale;
    const fontSize = Math.max(9, Math.min(12, 2.5 * s));

    ctx.save();
    ctx.font = `600 ${fontSize}px "JetBrains Mono", monospace`;
    ctx.fillStyle = '#9be7ff';
    ctx.strokeStyle = 'rgba(155, 231, 255, 0.38)';
    ctx.lineWidth = 1;

    const drawHorizDim = (x1: number, x2: number, y: number, text: string, textAbove = true) => {
      const p1 = this.toScreen(x1, y);
      const p2 = this.toScreen(x2, y);
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
      const a = 3;
      ctx.beginPath();
      ctx.moveTo(p1.x + a, p1.y - a);
      ctx.lineTo(p1.x, p1.y);
      ctx.lineTo(p1.x + a, p1.y + a);
      ctx.moveTo(p2.x - a, p2.y - a);
      ctx.lineTo(p2.x, p2.y);
      ctx.lineTo(p2.x - a, p2.y + a);
      ctx.stroke();
      ctx.textAlign = 'center';
      ctx.textBaseline = textAbove ? 'bottom' : 'top';
      ctx.fillText(text, (p1.x + p2.x) / 2, p1.y + (textAbove ? -3 : 3));
    };

    const drawVertDim = (x: number, y1: number, y2: number, text: string, textLeft = true) => {
      const p1 = this.toScreen(x, y1);
      const p2 = this.toScreen(x, y2);
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
      const a = 3;
      ctx.beginPath();
      ctx.moveTo(p1.x - a, p1.y + a);
      ctx.lineTo(p1.x, p1.y);
      ctx.lineTo(p1.x + a, p1.y + a);
      ctx.moveTo(p2.x - a, p2.y - a);
      ctx.lineTo(p2.x, p2.y);
      ctx.lineTo(p2.x + a, p2.y - a);
      ctx.stroke();
      ctx.textAlign = textLeft ? 'right' : 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText(text, p1.x + (textLeft ? -5 : 5), (p1.y + p2.y) / 2);
    };

    // Dynamic arena dimensions
    drawHorizDim(
      0,
      map.width_cm,
      -11,
      `${map.name} · ${map.width_cm.toFixed(1)} cm (线宽 ${effectiveLineWidthCm.toFixed(1)} cm)`
    );
    drawVertDim(-11, 0, map.height_cm, `${map.height_cm.toFixed(1)} cm`, true);

    // Optional 3x3 diamond grid cell labels (1..9)
    const cellLabels = map.grid_cell_labels ?? [];
    if (cellLabels.length > 0) {
      const cellFontSize = Math.max(10, Math.min(20, 9.0 * s));
      ctx.save();
      ctx.font = `700 ${cellFontSize}px "JetBrains Mono", monospace`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillStyle = 'rgba(155, 231, 255, 0.55)';
      for (let i = 0; i < cellLabels.length; ++i) {
        const c = cellLabels[i];
        const pt = this.toScreen(c.x, c.y);
        ctx.fillText(c.text, pt.x, pt.y);
      }
      ctx.restore();
    }

    // Dynamic zone callout badges
    const labels = map.zone_labels ?? [];
    const titleSize = Math.max(9, Math.min(12, 2.6 * s));
    const subSize = Math.max(8, Math.min(10, 2.1 * s));
    for (let i = 0; i < labels.length; ++i) {
      const z = labels[i];
      const pt = this.toScreen(z.x, z.y);
      ctx.font = `600 ${titleSize}px sans-serif`;
      const tw = ctx.measureText(z.title).width;
      ctx.font = `${subSize}px monospace`;
      const sw = z.subtitle ? ctx.measureText(z.subtitle).width : 0;
      const boxW = Math.max(tw, sw) + 12;
      const boxH = z.subtitle ? titleSize + subSize + 10 : titleSize + 8;

      ctx.fillStyle = 'rgba(6, 18, 52, 0.72)';
      ctx.strokeStyle = 'rgba(0, 229, 255, 0.35)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(pt.x - boxW / 2, pt.y - boxH / 2, boxW, boxH, 4);
      ctx.fill();
      ctx.stroke();

      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      ctx.fillStyle = '#e2f4ff';
      ctx.font = `600 ${titleSize}px sans-serif`;
      ctx.fillText(z.title, pt.x, pt.y - boxH / 2 + 4);

      if (z.subtitle) {
        ctx.fillStyle = '#7dd3fc';
        ctx.font = `${subSize}px monospace`;
        ctx.fillText(z.subtitle, pt.x, pt.y - boxH / 2 + 6 + titleSize);
      }
    }

    ctx.restore();
  }
}
