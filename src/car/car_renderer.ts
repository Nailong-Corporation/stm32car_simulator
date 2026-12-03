import {
  WHEEL_TRACK_CM,
  GRAY_CHANNEL_COUNT,
  GRAY_FORWARD_OFFSET_CM,
  LEFT_WHEEL_DIAMETER_CM,
} from '../sim/config';
import { LineState, LineStopReason } from '../sim/types';
import type { VehicleSimulator } from '../sim/physics';
import type { TrackRenderer } from '../track/track_renderer';

export class CarRenderer {
  private trackRenderer: TrackRenderer;
  private fanAngleRad = 0;
  private lastRenderMs = 0;

  constructor(trackRenderer: TrackRenderer) {
    this.trackRenderer = trackRenderer;
    this.lastRenderMs = typeof performance !== 'undefined' ? performance.now() : 0;
  }

  public render(sim: VehicleSimulator, ctx: CanvasRenderingContext2D): void {
    const nowMs = typeof performance !== 'undefined' ? performance.now() : 0;
    const dtRenderS =
      this.lastRenderMs > 0 ? Math.min(0.05, Math.max(0, (nowMs - this.lastRenderMs) / 1000)) : 0.016;
    this.lastRenderMs = nowMs;

    const escActive = sim.follow.esc_enabled && sim.follow.esc.active;
    const escThrottle = escActive ? sim.follow.esc.throttle : 0;
    if (escThrottle > 0.01) {
      this.fanAngleRad = (this.fanAngleRad + dtRenderS * (18 + 75 * escThrottle)) % (Math.PI * 2);
    }

    const scale = this.trackRenderer.transform.scale;
    const { x, y } = this.trackRenderer.toScreen(sim.pose.x, sim.pose.y);
    const heading = sim.pose.heading;

    // 1. Render Trajectory Trail
    this.renderTrail(sim, ctx, escActive && escThrottle > 0.1);

    // 2. Render Car Body in Local Coordinate System
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(heading);

    const s = scale; // 1 cm = s pixels

    // Physical dimensions in pixels (lightweight <200g chassis)
    const trackWidthPx = WHEEL_TRACK_CM * s;
    const wheelDiaPx = LEFT_WHEEL_DIAMETER_CM * s; // 25 mm
    const wheelWidthPx = 1.45 * s;
    const sensorOffsetPx = GRAY_FORWARD_OFFSET_CM * s; // 17.0 cm

    const chassisWidthPx = (WHEEL_TRACK_CM + 0.6) * s; // 12.6 cm for 12 cm track
    const chassisFrontPx = Math.max(8.0 * s, (GRAY_FORWARD_OFFSET_CM - 1.3) * s); // 15.7 cm
    const chassisRearPx = 5.4 * s;

    // --- Visual State Halo (GAP_HOLD / Pure Corner Search / Bus Fault) ---
    const isBusFault =
      !sim.follow.gray_bus_healthy || sim.follow.stop_reason === LineStopReason.LINE_STOP_FAULT;
    const isGapHold =
      sim.follow.heading_hold_active || sim.follow.state === LineState.LINE_GAP_HOLD;
    const isCornerSearch = sim.follow.pure_corner_searching;

    if (isBusFault || isGapHold || isCornerSearch) {
      ctx.save();
      const ringColor = isBusFault
        ? 'rgba(239, 68, 68, 0.85)'
        : isCornerSearch
        ? 'rgba(244, 114, 182, 0.85)'
        : 'rgba(250, 204, 21, 0.85)';
      ctx.strokeStyle = ringColor;
      ctx.lineWidth = Math.max(1.5, 1.8 * (s / 4.0));
      ctx.setLineDash([Math.max(3, 1.2 * s), Math.max(2, 0.8 * s)]);
      ctx.shadowColor = ringColor;
      ctx.shadowBlur = 10;

      // Halo around chassis & forward sensor bar
      ctx.beginPath();
      ctx.ellipse(
        (sensorOffsetPx - chassisRearPx) * 0.5 + 0.5 * s,
        0,
        (sensorOffsetPx + chassisRearPx) * 0.58 + 1.8 * s,
        chassisWidthPx * 0.58 + 1.4 * s,
        0,
        0,
        Math.PI * 2
      );
      ctx.stroke();

      // Directional search arc at front sensor bar for pure_corner_searching
      if (isCornerSearch && sim.follow.pure_corner_dir !== 0) {
        const dir = sim.follow.pure_corner_dir > 0 ? 1 : -1;
        ctx.setLineDash([]);
        ctx.lineWidth = Math.max(2, 2.2 * (s / 4.0));
        ctx.beginPath();
        ctx.arc(
          sensorOffsetPx,
          dir * 3.8 * s,
          3.0 * s,
          dir > 0 ? -0.3 : Math.PI - 1.1,
          dir > 0 ? 1.1 : Math.PI + 0.3
        );
        ctx.stroke();
      }
      ctx.restore();
    }

    // --- A. Forward Carbon Struts to 17.0 cm Sensor Bar ---
    ctx.save();
    ctx.strokeStyle = '#38bdf8';
    ctx.fillStyle = '#0f172a';
    ctx.lineWidth = Math.max(1.2, 0.7 * s);
    ctx.beginPath();
    ctx.moveTo(chassisFrontPx * 0.75, -3.4 * s);
    ctx.lineTo(sensorOffsetPx, -3.2 * s);
    ctx.moveTo(chassisFrontPx * 0.75, 3.4 * s);
    ctx.lineTo(sensorOffsetPx, 3.2 * s);
    ctx.stroke();
    ctx.restore();

    // --- B. Lightweight <200g Carbon-Fiber Chassis Plate ---
    ctx.save();
    ctx.fillStyle = 'rgba(13, 25, 48, 0.90)';
    ctx.strokeStyle = isGapHold ? '#facc15' : '#00e5ff';
    ctx.lineWidth = Math.max(1, 1.4 * (s / 4.0));
    ctx.shadowColor = isGapHold ? 'rgba(250, 204, 21, 0.38)' : 'rgba(0, 229, 255, 0.35)';
    ctx.shadowBlur = 7;

    ctx.beginPath();
    ctx.moveTo(-chassisRearPx, -chassisWidthPx * 0.44);
    ctx.lineTo(chassisFrontPx * 0.65, -chassisWidthPx * 0.44);
    ctx.lineTo(chassisFrontPx, -chassisWidthPx * 0.25);
    ctx.lineTo(chassisFrontPx, chassisWidthPx * 0.25);
    ctx.lineTo(chassisFrontPx * 0.65, chassisWidthPx * 0.44);
    ctx.lineTo(-chassisRearPx, chassisWidthPx * 0.44);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // --- C. STM32 + MPU6050 + TB6612 Electronics ---
    ctx.save();
    // Rear TB6612 Driver
    ctx.fillStyle = '#0b3b75';
    ctx.strokeStyle = '#60a5fa';
    ctx.lineWidth = 0.8;
    ctx.fillRect(-4.4 * s, -3.2 * s, 3.2 * s, 6.4 * s);
    ctx.strokeRect(-4.4 * s, -3.2 * s, 3.2 * s, 6.4 * s);

    // Front STM32 Core + MPU6050 PCB (ahead of central suction fan)
    const pcbX = 6.2 * s;
    const pcbW = 3.6 * s;
    const pcbH = 6.6 * s;
    ctx.fillStyle = '#073b24';
    ctx.strokeStyle = '#34d399';
    ctx.fillRect(pcbX, -pcbH / 2, pcbW, pcbH);
    ctx.strokeRect(pcbX, -pcbH / 2, pcbW, pcbH);

    // MCU chip
    const mcuSize = 2.1 * s;
    ctx.fillStyle = '#111827';
    ctx.fillRect(pcbX + pcbW / 2 - mcuSize / 2, -mcuSize / 2, mcuSize, mcuSize);

    if (s >= 2.2) {
      ctx.fillStyle = '#e2e8f0';
      ctx.font = `600 ${Math.max(5, 1.45 * s)}px sans-serif`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('STM32', pcbX + pcbW / 2, -2.2 * s);
      ctx.fillStyle = '#93c5fd';
      ctx.fillText('DRV', -2.8 * s, 0);
    }
    ctx.restore();

    // --- D. Center 1103 Brushless Suction Fan (ESC) ---
    ctx.save();
    const fanX = 2.4 * s;
    const fanR = 3.0 * s;
    ctx.translate(fanX, 0);

    // Outer duct ring
    ctx.fillStyle = '#091124';
    ctx.strokeStyle = escThrottle > 0.01 ? '#38bdf8' : 'rgba(148, 163, 184, 0.55)';
    ctx.lineWidth = Math.max(1, 0.55 * s);
    if (escThrottle > 0.01) {
      ctx.shadowColor = '#00e5ff';
      ctx.shadowBlur = 8 + 14 * escThrottle;
    }
    ctx.beginPath();
    ctx.arc(0, 0, fanR, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    // Suction airflow glow when enabled & throttled
    if (escThrottle > 0.01) {
      const fanGlow = ctx.createRadialGradient(0, 0, fanR * 0.15, 0, 0, fanR * 0.95);
      fanGlow.addColorStop(0, `rgba(56, 189, 248, ${(0.25 + 0.5 * escThrottle).toFixed(2)})`);
      fanGlow.addColorStop(0.65, `rgba(0, 229, 255, ${(0.12 + 0.25 * escThrottle).toFixed(2)})`);
      fanGlow.addColorStop(1, 'rgba(0, 229, 255, 0)');
      ctx.fillStyle = fanGlow;
      ctx.beginPath();
      ctx.arc(0, 0, fanR * 0.95, 0, Math.PI * 2);
      ctx.fill();
    }

    // 5-blade 1103 rotor
    ctx.save();
    ctx.rotate(this.fanAngleRad);
    const bladeCount = 5;
    for (let b = 0; b < bladeCount; ++b) {
      const ang = (b * Math.PI * 2) / bladeCount;
      ctx.save();
      ctx.rotate(ang);
      ctx.fillStyle =
        escThrottle > 0.01 ? 'rgba(186, 230, 253, 0.9)' : 'rgba(100, 116, 139, 0.75)';
      ctx.beginPath();
      ctx.moveTo(0.45 * s, -0.25 * s);
      ctx.quadraticCurveTo(fanR * 0.55, -0.65 * s, fanR * 0.84, -0.1 * s);
      ctx.lineTo(fanR * 0.78, 0.38 * s);
      ctx.quadraticCurveTo(fanR * 0.45, 0.1 * s, 0.45 * s, 0.22 * s);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }
    ctx.restore();

    // Motor bell center hub
    ctx.fillStyle = escThrottle > 0.01 ? '#e0f2fe' : '#64748b';
    ctx.beginPath();
    ctx.arc(0, 0, 0.72 * s, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    // --- E. Drive Wheels (25 mm Diameter, Left & Right) ---
    ctx.save();
    const halfTrackPx = trackWidthPx / 2;

    const drawWheel = (wheelY: number, speed: number) => {
      ctx.save();
      ctx.translate(0, wheelY);

      ctx.fillStyle = '#141821';
      ctx.strokeStyle = '#64748b';
      ctx.lineWidth = 1;
      ctx.fillRect(-wheelDiaPx / 2, -wheelWidthPx / 2, wheelDiaPx, wheelWidthPx);
      ctx.strokeRect(-wheelDiaPx / 2, -wheelWidthPx / 2, wheelDiaPx, wheelWidthPx);

      // Alloy hub
      ctx.fillStyle = '#cbd5e1';
      ctx.beginPath();
      ctx.ellipse(0, 0, wheelDiaPx * 0.34, wheelWidthPx * 0.36, 0, 0, Math.PI * 2);
      ctx.fill();

      // Rotation direction indicator
      ctx.strokeStyle = speed >= -0.05 ? '#00e5ff' : '#fb7185';
      ctx.lineWidth = Math.max(1.2, 1.5 * (s / 4.0));
      ctx.beginPath();
      ctx.moveTo(-wheelDiaPx * 0.28, 0);
      ctx.lineTo(wheelDiaPx * 0.28, 0);
      ctx.stroke();

      ctx.restore();
    };

    drawWheel(-halfTrackPx, sim.actual_left_speed);
    drawWheel(halfTrackPx, sim.actual_right_speed);
    ctx.restore();

    // --- F. Front Support Caster / Skid ---
    ctx.save();
    ctx.fillStyle = '#cbd5e1';
    ctx.beginPath();
    ctx.arc(chassisFrontPx * 0.9, 0, 1.0 * s, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    // --- G. Front 16-Channel Gray Sensor Array Bar (at GRAY_FORWARD_OFFSET_CM = 17.0 cm, 12 cm span) ---
    ctx.save();
    const barWPx = Math.max(
      12.8 * s,
      ((GRAY_CHANNEL_COUNT - 1) * sim.sensor_pitch_cm + 1.4) * s
    );
    const barHPx = 1.2 * s;

    ctx.fillStyle = '#0f172a';
    ctx.strokeStyle = isBusFault ? '#ef4444' : isGapHold ? '#facc15' : '#38bdf8';
    ctx.lineWidth = 1.1;
    ctx.fillRect(sensorOffsetPx - barHPx / 2, -barWPx / 2, barHPx, barWPx);
    ctx.strokeRect(sensorOffsetPx - barHPx / 2, -barWPx / 2, barHPx, barWPx);

    const halfIdx = 0.5 * (GRAY_CHANNEL_COUNT - 1);
    for (let i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
      const offsetCm = (i - halfIdx) * sim.sensor_pitch_cm;
      const sensorY = offsetCm * s;
      const active = (sim.raw_sensor_mask & (1 << i)) !== 0;

      ctx.save();
      ctx.translate(sensorOffsetPx, sensorY);

      if (active) {
        ctx.fillStyle = '#22c55e';
        ctx.shadowColor = '#22c55e';
        ctx.shadowBlur = 9;
        ctx.beginPath();
        ctx.arc(0, 0, Math.max(1.5, 0.34 * s), 0, Math.PI * 2);
        ctx.fill();

        ctx.fillStyle = '#ffffff';
        ctx.beginPath();
        ctx.arc(0, 0, Math.max(0.8, 0.17 * s), 0, Math.PI * 2);
        ctx.fill();
      } else {
        ctx.fillStyle = 'rgba(100, 116, 139, 0.4)';
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.55)';
        ctx.lineWidth = 0.6;
        ctx.beginPath();
        ctx.arc(0, 0, Math.max(1.2, 0.28 * s), 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }
    ctx.restore();

    // --- H. Forward Heading Pointer Vector ---
    ctx.save();
    ctx.strokeStyle = isGapHold ? 'rgba(250, 204, 21, 0.92)' : 'rgba(255, 235, 59, 0.85)';
    ctx.lineWidth = Math.max(1.4, 1.8 * (s / 4.0));
    ctx.beginPath();
    ctx.moveTo(sensorOffsetPx + 1.8 * s, 0);
    ctx.lineTo(sensorOffsetPx + 6.4 * s, 0);
    ctx.lineTo(sensorOffsetPx + 4.8 * s, -1.4 * s);
    ctx.moveTo(sensorOffsetPx + 6.4 * s, 0);
    ctx.lineTo(sensorOffsetPx + 4.8 * s, 1.4 * s);
    ctx.stroke();
    ctx.restore();

    ctx.restore();
  }

  private renderTrail(
    sim: VehicleSimulator,
    ctx: CanvasRenderingContext2D,
    escBoosted: boolean
  ): void {
    if (sim.trajectory.length < 2) return;

    ctx.save();
    ctx.beginPath();
    const p0 = this.trackRenderer.toScreen(sim.trajectory[0].x, sim.trajectory[0].y);
    ctx.moveTo(p0.x, p0.y);

    for (let i = 1; i < sim.trajectory.length; ++i) {
      const pt = this.trackRenderer.toScreen(sim.trajectory[i].x, sim.trajectory[i].y);
      ctx.lineTo(pt.x, pt.y);
    }

    ctx.strokeStyle = escBoosted ? 'rgba(56, 189, 248, 0.72)' : 'rgba(0, 229, 255, 0.55)';
    ctx.lineWidth = Math.max(2, 2.8 * (this.trackRenderer.transform.scale / 4.0));
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.stroke();
    ctx.restore();
  }
}
