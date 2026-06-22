/**
 * IMU Graph Visualizer - Real-time scrolling graphs for Roll, Pitch, Yaw
 * 
 * Displays three simultaneous signals with Canvas2D rendering.
 */

export class IMUGraphVisualizer {
  constructor(canvas, options = {}) {
    this.canvas = canvas;
    this.ctx = null;
    this.ready = false;
    this.disposed = false;

    // Controls / state
    this.paused = false;
    this.show = { roll: true, pitch: true, yaw: true };

    // Data storage - rolling ring buffer (prevents shifts / GC churn)
    this.capacity = 3000; // hard cap; actual visible window is time-based
    this.t = new Float64Array(this.capacity);
    this.roll = new Float32Array(this.capacity);
    this.pitch = new Float32Array(this.capacity);
    this.yaw = new Float32Array(this.capacity);
    this.head = 0; // points to oldest
    this.size = 0;
    this.lastSampleTime = 0;

    // Display settings
    this.timeWindowMs = clampNumber(options.timeWindowMs ?? 20000, 5000, 60000);
    this.fixedAngleRange = { min: -180, max: 180 };
    this.autoScale = true;
    this.lastRenderMs = 0;
    this.targetFps = 30;
    this.minRenderIntervalMs = 1000 / this.targetFps;

    // Layout
    this.margins = { left: 64, right: 140, top: 18, bottom: 44 };

    // Colors
    this.colors = {
      roll: "#ff4d4d",
      pitch: "#4dff7a",
      yaw: "#4da3ff",
      grid: "rgba(255,255,255,0.07)",
      axis: "rgba(255,255,255,0.25)",
      text: "rgba(255,255,255,0.85)",
      mutedText: "rgba(255,255,255,0.55)",
      background: "#111827",
      panel: "rgba(0,0,0,0.20)",
    };

    this.initialize();
  }

  initialize() {
    this.ctx = this.canvas.getContext('2d');
    if (!this.ctx) {
      console.error('Failed to get canvas context');
      return;
    }
    this.ready = true;
    this.animate();
  }

  updateData(roll_deg, pitch_deg, yaw_deg) {
    if (!this.ready || this.disposed) return;
    if (this.paused) return;

    // Guard against corrupted packets / NaN / Infinity
    const r = Number(roll_deg);
    const p = Number(pitch_deg);
    const y = Number(yaw_deg);
    if (!Number.isFinite(r) || !Number.isFinite(p) || !Number.isFinite(y)) {
      return;
    }

    const now = performance.now();
    this.lastSampleTime = now;

    const idx = (this.head + this.size) % this.capacity;
    this.t[idx] = now;
    this.roll[idx] = r;
    this.pitch[idx] = p;
    this.yaw[idx] = y;

    if (this.size < this.capacity) {
      this.size += 1;
    } else {
      // overwrite oldest
      this.head = (this.head + 1) % this.capacity;
    }

    this.pruneByTime(now);
  }

  animate = () => {
    if (this.disposed) return;
    requestAnimationFrame(this.animate);

    const now = performance.now();
    if (now - this.lastRenderMs < this.minRenderIntervalMs) return;
    this.lastRenderMs = now;

    this.render(now);
  };

  setPaused(paused) {
    this.paused = Boolean(paused);
  }

  togglePaused() {
    this.paused = !this.paused;
    return this.paused;
  }

  clear() {
    this.head = 0;
    this.size = 0;
  }

  setTimeWindowSeconds(seconds) {
    this.timeWindowMs = clampNumber((Number(seconds) || 20) * 1000, 5000, 60000);
  }

  setVisibility({ roll, pitch, yaw } = {}) {
    if (typeof roll === "boolean") this.show.roll = roll;
    if (typeof pitch === "boolean") this.show.pitch = pitch;
    if (typeof yaw === "boolean") this.show.yaw = yaw;
  }

  setTheme(colors = {}) {
    this.colors = {
      ...this.colors,
      grid: colors.grid || this.colors.grid,
      axis: colors.axis || this.colors.axis,
      text: colors.text || this.colors.text,
      mutedText: colors.mutedText || this.colors.mutedText,
      background: colors.background || this.colors.background,
      panel: colors.panel || this.colors.panel,
    };
  }

  pruneByTime(now) {
    const oldestAllowed = now - this.timeWindowMs - 2000; // small slack to avoid jitter
    while (this.size > 0) {
      const t0 = this.t[this.head];
      if (t0 >= oldestAllowed) break;
      this.head = (this.head + 1) % this.capacity;
      this.size -= 1;
    }
  }

  render(now) {
    if (!this.ctx) return;

    const cssW = Math.max(1, Math.floor(this.canvas.clientWidth || this.canvas.width || 600));
    const cssH = Math.max(1, Math.floor(this.canvas.clientHeight || this.canvas.height || 400));
    const dpr = Math.max(1, Math.min(2, window.devicePixelRatio || 1));
    const pxW = Math.max(1, Math.floor(cssW * dpr));
    const pxH = Math.max(1, Math.floor(cssH * dpr));

    if (this.canvas.width !== pxW || this.canvas.height !== pxH) {
      this.canvas.width = pxW;
      this.canvas.height = pxH;
    }
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Clear canvas
    this.ctx.fillStyle = this.colors.background;
    this.ctx.fillRect(0, 0, cssW, cssH);

    this.pruneByTime(now);

    if (this.size === 0) {
      this.drawWaitingMessage(cssW, cssH);
      return;
    }

    // Layout
    const graphLeft = this.margins.left;
    const graphRight = cssW - this.margins.right;
    const graphTop = this.margins.top;
    const graphBottom = cssH - this.margins.bottom;
    const graphWidth = graphRight - graphLeft;
    const graphHeight = graphBottom - graphTop;
    if (graphWidth <= 30 || graphHeight <= 30) {
      this.drawWaitingMessage(cssW, cssH);
      return;
    }

    const { minY, maxY } = this.computeYRange(now);

    // Draw graph elements
    this.drawGrid(graphLeft, graphTop, graphWidth, graphHeight, minY, maxY);
    this.drawAxes(graphLeft, graphTop, graphWidth, graphHeight, minY, maxY);
    this.drawData(graphLeft, graphTop, graphWidth, graphHeight, minY, maxY, now);
    this.drawLegend(graphRight + 12, graphTop + 6);
    this.drawCurrentValues(graphRight + 12, graphTop + 86);
    this.drawHeader(cssW, graphTop);
  }

  drawWaitingMessage(w, h) {
    this.ctx.fillStyle = this.colors.text;
    this.ctx.font = "600 16px 'Space Grotesk', sans-serif";
    this.ctx.textAlign = 'center';
    this.ctx.fillText("Waiting for IMU data...", w / 2, h / 2);
  }

  computeYRange(now) {
    if (!this.autoScale) {
      return { minY: this.fixedAngleRange.min, maxY: this.fixedAngleRange.max };
    }

    // Find min/max across visible samples and enabled series
    const oldest = now - this.timeWindowMs;
    let min = Infinity;
    let max = -Infinity;

    for (let i = 0; i < this.size; i++) {
      const idx = (this.head + i) % this.capacity;
      const ts = this.t[idx];
      if (ts < oldest) continue;

      if (this.show.roll) {
        const v = this.roll[idx];
        if (v < min) min = v;
        if (v > max) max = v;
      }
      if (this.show.pitch) {
        const v = this.pitch[idx];
        if (v < min) min = v;
        if (v > max) max = v;
      }
      if (this.show.yaw) {
        const v = this.yaw[idx];
        if (v < min) min = v;
        if (v > max) max = v;
      }
    }

    if (!Number.isFinite(min) || !Number.isFinite(max)) {
      return { minY: this.fixedAngleRange.min, maxY: this.fixedAngleRange.max };
    }

    // Add padding + clamp to sane angle range
    const span = Math.max(5, max - min);
    const pad = span * 0.15;
    let minY = clampNumber(min - pad, -360, 360);
    let maxY = clampNumber(max + pad, -360, 360);
    if (maxY - minY < 10) {
      const mid = (minY + maxY) / 2;
      minY = mid - 5;
      maxY = mid + 5;
    }
    return { minY, maxY };
  }

  drawHeader(w, topY) {
    // Subtle header band for readability (dark-theme friendly)
    this.ctx.save();
    this.ctx.fillStyle = this.colors.panel;
    this.ctx.fillRect(8, 8, w - 16, Math.max(0, topY - 6));
    this.ctx.restore();
  }

  drawGrid(x, y, w, h, minY, maxY) {
    this.ctx.strokeStyle = this.colors.grid;
    this.ctx.lineWidth = 0.5;

    // Vertical grid lines (time)
    const gridStepsX = 10;
    for (let i = 0; i <= gridStepsX; i++) {
      const px = x + (w / gridStepsX) * i;
      this.ctx.beginPath();
      this.ctx.moveTo(px, y);
      this.ctx.lineTo(px, y + h);
      this.ctx.stroke();
    }

    // Horizontal grid lines (angle)
    const gridStepsY = 6;
    for (let i = 0; i <= gridStepsY; i++) {
      const py = y + (h / gridStepsY) * i;
      this.ctx.beginPath();
      this.ctx.moveTo(x, py);
      this.ctx.lineTo(x + w, py);
      this.ctx.stroke();
    }
  }

  drawAxes(x, y, w, h, minY, maxY) {
    this.ctx.strokeStyle = this.colors.axis;
    this.ctx.lineWidth = 2;
    this.ctx.fillStyle = this.colors.text;
    this.ctx.font = "12px 'IBM Plex Mono', monospace";

    // Y-axis labels (angles)
    const stepsY = 4;
    for (let i = 0; i <= stepsY; i++) {
      const t = i / stepsY;
      const label = lerp(maxY, minY, t);
      const py = y + h * t;
      this.ctx.textAlign = "right";
      this.ctx.fillStyle = this.colors.mutedText;
      this.ctx.fillText(`${label.toFixed(0)}°`, x - 10, py + 4);
      this.ctx.beginPath();
      this.ctx.moveTo(x - 5, py);
      this.ctx.lineTo(x, py);
      this.ctx.stroke();
    }

    // X-axis labels (time)
    this.ctx.textAlign = "center";
    this.ctx.fillStyle = this.colors.mutedText;
    const stepsX = 4;
    for (let i = 0; i <= stepsX; i++) {
      const t = i / stepsX;
      const secondsAgo = (this.timeWindowMs / 1000) * (1 - t);
      const px = x + w * t;
      this.ctx.fillText(`${secondsAgo.toFixed(secondsAgo >= 10 ? 0 : 1)}s`, px, y + h + 22);
    }

    // Axis lines
    this.ctx.strokeStyle = this.colors.axis;
    this.ctx.beginPath();
    this.ctx.moveTo(x, y);
    this.ctx.lineTo(x, y + h);
    this.ctx.lineTo(x + w, y + h);
    this.ctx.stroke();

    // Axis titles
    this.ctx.save();
    this.ctx.fillStyle = this.colors.mutedText;
    this.ctx.font = "11px 'Space Grotesk', sans-serif";
    this.ctx.textAlign = "left";
    this.ctx.fillText("Angle (deg)", 10, y + 4);
    this.ctx.textAlign = "right";
    this.ctx.fillText("Time (s ago)", x + w, y + h + 38);
    this.ctx.restore();
  }

  drawData(graphX, graphY, graphW, graphH, minY, maxY, now) {
    if (this.size < 2) return;

    const angleSpan = maxY - minY;
    const oldest = now - this.timeWindowMs;

    if (this.show.roll) {
      this.drawLine(
        oldest,
        now,
        (idx) => this.roll[idx],
        this.colors.roll,
        graphX, graphY, graphW, graphH,
        minY,
        angleSpan
      );
    }
    if (this.show.pitch) {
      this.drawLine(
        oldest,
        now,
        (idx) => this.pitch[idx],
        this.colors.pitch,
        graphX, graphY, graphW, graphH,
        minY,
        angleSpan
      );
    }
    if (this.show.yaw) {
      this.drawLine(
        oldest,
        now,
        (idx) => this.yaw[idx],
        this.colors.yaw,
        graphX, graphY, graphW, graphH,
        minY,
        angleSpan
      );
    }
  }

  drawLine(oldest, now, accessor, color, gx, gy, gw, gh, minY, angleSpan) {
    this.ctx.strokeStyle = color;
    this.ctx.lineWidth = 2;
    this.ctx.beginPath();

    let firstPoint = true;
    for (let i = 0; i < this.size; i++) {
      const idx = (this.head + i) % this.capacity;
      const ts = this.t[idx];
      if (ts < oldest) continue;

      const relTime = now - ts;
      const normalized = relTime / this.timeWindowMs;
      const px = gx + gw * (1 - normalized);

      const value = accessor(idx);
      const normalizedY = (value - minY) / angleSpan;
      const py = gy + gh * (1 - normalizedY);

      if (firstPoint) {
        this.ctx.moveTo(px, py);
        firstPoint = false;
      } else {
        this.ctx.lineTo(px, py);
      }
    }
    this.ctx.stroke();
  }

  drawLegend(x, y) {
    const items = [
      { key: "roll", label: "Roll", color: this.colors.roll },
      { key: "pitch", label: "Pitch", color: this.colors.pitch },
      { key: "yaw", label: "Yaw", color: this.colors.yaw },
    ].filter((it) => this.show[it.key]);

    this.ctx.font = "12px 'Space Grotesk', sans-serif";
    this.ctx.textAlign = "left";

    items.forEach((item, i) => {
      const itemY = y + i * 20;

      // Color box
      this.ctx.fillStyle = item.color;
      this.ctx.fillRect(x, itemY - 8, 12, 12);

      // Label
      this.ctx.fillStyle = this.colors.text;
      this.ctx.fillText(item.label, x + 18, itemY + 4);
    });
  }

  drawCurrentValues(x, y) {
    if (this.size === 0) return;

    const latestIdx = (this.head + this.size - 1) % this.capacity;

    this.ctx.font = "600 12px 'IBM Plex Mono', monospace";
    this.ctx.textAlign = "left";

    let row = 0;
    if (this.show.roll) {
      this.ctx.fillStyle = this.colors.roll;
      this.ctx.fillText(`Roll:  ${this.roll[latestIdx].toFixed(1)}°`, x, y + row * 18);
      row += 1;
    }
    if (this.show.pitch) {
      this.ctx.fillStyle = this.colors.pitch;
      this.ctx.fillText(`Pitch: ${this.pitch[latestIdx].toFixed(1)}°`, x, y + row * 18);
      row += 1;
    }
    if (this.show.yaw) {
      this.ctx.fillStyle = this.colors.yaw;
      this.ctx.fillText(`Yaw:   ${this.yaw[latestIdx].toFixed(1)}°`, x, y + row * 18);
      row += 1;
    }

    this.ctx.fillStyle = this.colors.mutedText;
    const statusText = this.paused ? "PAUSED" : "LIVE";
    this.ctx.fillText(statusText, x, y + row * 18 + 10);
  }

  dispose() {
    this.disposed = true;
    this.clear();
  }
}

function clampNumber(value, min, max) {
  const v = Number(value);
  if (!Number.isFinite(v)) return min;
  return Math.min(max, Math.max(min, v));
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}
