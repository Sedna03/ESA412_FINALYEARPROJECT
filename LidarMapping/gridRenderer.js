/**
 * GridRenderer.js
 *
 * Optimized renderer for occupancy grids.
 * Uses cached offscreen layers so grid updates do not redraw every cell on
 * every animation frame.
 */

function createCanvasLike(referenceCanvas) {
  const canvas = document.createElement("canvas");
  canvas.width = referenceCanvas.width;
  canvas.height = referenceCanvas.height;
  return canvas;
}

function colorToRgbaBytes(hex) {
  const value = hex.replace("#", "");
  const r = Number.parseInt(value.slice(0, 2), 16);
  const g = Number.parseInt(value.slice(2, 4), 16);
  const b = Number.parseInt(value.slice(4, 6), 16);
  return [r, g, b, 255];
}

function withAlpha(color, alpha) {
  if (color.startsWith("#")) {
    const value = color.slice(1);
    const fullHex = value.length === 3
      ? value.split("").map((char) => char + char).join("")
      : value.padEnd(6, "0").slice(0, 6);
    const r = Number.parseInt(fullHex.slice(0, 2), 16);
    const g = Number.parseInt(fullHex.slice(2, 4), 16);
    const b = Number.parseInt(fullHex.slice(4, 6), 16);
    return `rgba(${r}, ${g}, ${b}, ${alpha})`;
  }

  return color;
}

function normalizeAngleDeg(angleDeg) {
  if (!Number.isFinite(angleDeg)) {
    return 0;
  }
  return ((angleDeg % 360) + 360) % 360;
}

function degToRad(deg) {
  return (normalizeAngleDeg(deg) * Math.PI) / 180;
}

function lidarPolarToLocal(distanceM, correctedPacketAngleDeg) {
  const angleRad = degToRad(correctedPacketAngleDeg);
  return {
    x: distanceM * Math.cos(angleRad),
    y: distanceM * Math.sin(angleRad),
    angleDeg: normalizeAngleDeg(correctedPacketAngleDeg),
  };
}

function localToGlobal(localX, localY, robotX, robotY, robotYawDeg) {
  const yawRad = degToRad(robotYawDeg);
  return {
    x: robotX + localX * Math.cos(yawRad) - localY * Math.sin(yawRad),
    y: robotY + localX * Math.sin(yawRad) + localY * Math.cos(yawRad),
  };
}

function worldToGrid(worldX, worldY, grid) {
  return {
    x: Math.floor((worldX - grid.originX) / grid.resolution),
    y: Math.floor((worldY - grid.originY) / grid.resolution),
  };
}

export class GridRenderer {
  static COLORS = {
    unknown: "#707070",
    free: "#f8f8f8",
    occupied: "#111111",
    background: "#f5f5f5",
    gridLine: "#dddddd",
    axis: "#cccccc",
    labelBackground: "rgba(255, 255, 255, 0.85)",
    labelText: "#333333",
    cellBorder: "#999999",
    lidarPoint: "#ef5b2a",
  };

  static ROBOT_MARKER_RADIUS = 6;
  static ROBOT_ARROW_LENGTH = 20;
  static ROBOT_COLOR = "#2563eb";

  static TRAJECTORY_COLOR = "#7c3aed";
  static TRAJECTORY_WIDTH = 2;

  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.ctx.imageSmoothingEnabled = false;

    this.staticCanvas = createCanvasLike(canvas);
    this.staticCtx = this.staticCanvas.getContext("2d");
    this.staticCtx.imageSmoothingEnabled = false;

    this.occupancyCanvas = document.createElement("canvas");
    this.occupancyCtx = this.occupancyCanvas.getContext("2d", { willReadFrequently: false });
    this.occupancyCtx.imageSmoothingEnabled = false;

    this.viewScale = 1.0;
    this.viewOffsetX = 0;
    this.viewOffsetY = 0;

    this.staticDirty = true;
    this.occupancyDirty = true;
    this.lastLayoutKey = "";
    this.lastGrid = null;
    this.lastGridWidth = 0;
    this.lastGridHeight = 0;
    this.lastGridResolution = 0;
    this.lastGridOriginX = 0;
    this.lastGridOriginY = 0;
    this.lastCellData = null;
    this.occupancyImageData = null;
    this.lastFrameDebugMs = 0;
    this.lastOverlayDebugMs = 0;
    this.lastRobotDebugMs = 0;
    this.lastCorrectionFrameDebugMs = 0;
    this.lastFrameAuditMs = 0;
    this.frameAuditSeq = 0;
    this.colors = {
      ...GridRenderer.COLORS,
      robot: GridRenderer.ROBOT_COLOR,
      trajectory: GridRenderer.TRAJECTORY_COLOR,
      robotHalo: "rgba(37, 99, 235, 0.5)",
      placeholderText: "#999999",
      placeholderMutedText: "#666666",
    };

    this.colorBytes = {
      unknown: colorToRgbaBytes(this.colors.unknown),
      free: colorToRgbaBytes(this.colors.free),
      occupied: colorToRgbaBytes(this.colors.occupied),
    };

    this.ensureCanvasSize();
  }

  setTheme(colors = {}) {
    this.colors = {
      ...this.colors,
      ...colors,
      robotHalo: colors.robot ? withAlpha(colors.robot, 0.5) : this.colors.robotHalo,
      placeholderText: colors.labelText || this.colors.placeholderText,
      placeholderMutedText: colors.labelText || this.colors.placeholderMutedText,
    };
    this.colorBytes = {
      unknown: colorToRgbaBytes(this.colors.unknown),
      free: colorToRgbaBytes(this.colors.free),
      occupied: colorToRgbaBytes(this.colors.occupied),
    };
    this.staticDirty = true;
    this.occupancyDirty = true;
  }

  isValidRobotState(robotState) {
    return Boolean(
      robotState &&
      Number.isFinite(robotState.x) &&
      Number.isFinite(robotState.y) &&
      Number.isFinite(robotState.headingDeg)
    );
  }

  getViewportAnchor(grid, robotState) {
    if (grid && this.isValidRobotState(robotState)) {
      return {
        worldX: robotState.x,
        worldY: robotState.y,
        gridX: (robotState.x - grid.originX) / grid.resolution,
        gridY: (robotState.y - grid.originY) / grid.resolution,
        valid: true,
      };
    }

    if (grid) {
      return {
        worldX: grid.originX + (grid.width * grid.resolution) / 2,
        worldY: grid.originY + (grid.height * grid.resolution) / 2,
        gridX: grid.width / 2,
        gridY: grid.height / 2,
        valid: false,
      };
    }

    return null;
  }

  worldToScreen(worldX, worldY, layout, anchor) {
    return {
      x: layout.cx + (worldX - anchor.worldX) * layout.scalePxPerMeter,
      y: layout.cy - (worldY - anchor.worldY) * layout.scalePxPerMeter,
    };
  }

  worldToRobotCenteredScreen(worldX, worldY, layout, robotState) {
    return this.worldToScreen(worldX, worldY, layout, {
      worldX: robotState.x,
      worldY: robotState.y,
    });
  }

  gridCellToWorld(grid, cellX, cellY) {
    return {
      worldX: grid.originX + (cellX + 0.5) * grid.resolution,
      worldY: grid.originY + (cellY + 0.5) * grid.resolution,
    };
  }

  ensureCanvasSize() {
    if (this.staticCanvas.width !== this.canvas.width || this.staticCanvas.height !== this.canvas.height) {
      this.staticCanvas.width = this.canvas.width;
      this.staticCanvas.height = this.canvas.height;
      this.staticDirty = true;
    }
  }

  ensureOccupancyLayer(grid) {
    if (this.occupancyCanvas.width !== grid.width || this.occupancyCanvas.height !== grid.height) {
      this.occupancyCanvas.width = grid.width;
      this.occupancyCanvas.height = grid.height;
      this.occupancyImageData = this.occupancyCtx.createImageData(grid.width, grid.height);
      this.lastCellData = new Uint8Array(grid.cellData.length);
      this.occupancyDirty = true;
    } else if (!this.occupancyImageData) {
      this.occupancyImageData = this.occupancyCtx.createImageData(grid.width, grid.height);
      this.lastCellData = new Uint8Array(grid.cellData.length);
      this.occupancyDirty = true;
    }
  }

  getLayout(grid) {
    const w = this.canvas.width;
    const h = this.canvas.height;
    const gridWidthMeters = grid.width * grid.resolution;
    const gridHeightMeters = grid.height * grid.resolution;
    const gridCenterX = grid.originX + gridWidthMeters / 2;
    const gridCenterY = grid.originY + gridHeightMeters / 2;
    const cx = w / 2 + this.viewOffsetX;
    const cy = h / 2 + this.viewOffsetY;
    const maxRadiusPx = Math.min(w, h) * 0.45;
    const scalePxPerMeter = ((maxRadiusPx * 2) / Math.max(gridWidthMeters, gridHeightMeters)) * this.viewScale;
    const cellPixelSize = grid.resolution * scalePxPerMeter;

    return {
      key: `${w}x${h}|${grid.width}x${grid.height}|${grid.resolution}|${grid.originX}|${grid.originY}|${this.viewScale.toFixed(5)}|${this.viewOffsetX.toFixed(2)}|${this.viewOffsetY.toFixed(2)}`,
      grid,
      w,
      h,
      cx,
      cy,
      gridWidthMeters,
      gridHeightMeters,
      gridCenterX,
      gridCenterY,
      scalePxPerMeter,
      cellPixelSize,
    };
  }

  markDirty() {
    this.staticDirty = true;
  }

  resetView() {
    this.viewScale = 1.0;
    this.viewOffsetX = 0;
    this.viewOffsetY = 0;
    this.markDirty();
  }

  zoom(scaleFactor, centerX = this.canvas.width / 2, centerY = this.canvas.height / 2) {
    const oldScale = this.viewScale;
    const newScale = Math.max(0.1, Math.min(10, oldScale * scaleFactor));
    const scaleChange = newScale / oldScale;

    const w = this.canvas.width;
    const h = this.canvas.height;
    const offsetFromCenterX = centerX - w / 2;
    const offsetFromCenterY = centerY - h / 2;

    this.viewOffsetX = (this.viewOffsetX - offsetFromCenterX) * scaleChange + offsetFromCenterX;
    this.viewOffsetY = (this.viewOffsetY - offsetFromCenterY) * scaleChange + offsetFromCenterY;
    this.viewScale = newScale;
    this.markDirty();
  }

  pan(deltaX, deltaY) {
    this.viewOffsetX += deltaX;
    this.viewOffsetY += deltaY;
    this.markDirty();
  }

  paintFullOccupancy(grid) {
    const imageData = this.occupancyImageData;
    const data = imageData.data;
    const cellCount = grid.width * grid.height;
    const unknown = this.colorBytes.unknown;

    for (let i = 0; i < cellCount; i++) {
      const base = i * 4;
      data[base] = unknown[0];
      data[base + 1] = unknown[1];
      data[base + 2] = unknown[2];
      data[base + 3] = unknown[3];
    }

    for (let i = 0; i < grid.cellData.length; i++) {
      const value = grid.cellData[i];
      if (value === 0) {
        continue;
      }

      const color = value === 1 ? this.colorBytes.free : this.colorBytes.occupied;
      const base = i * 4;
      data[base] = color[0];
      data[base + 1] = color[1];
      data[base + 2] = color[2];
      data[base + 3] = color[3];
    }

    this.occupancyCtx.putImageData(imageData, 0, 0);
  }

  updateOccupancyDiff(grid) {
    const imageData = this.occupancyImageData;
    const data = imageData.data;
    const previous = this.lastCellData;
    const cellCount = grid.width * grid.height;
    let changed = 0;

    for (let i = 0; i < cellCount; i++) {
      const nextValue = grid.cellData[i];
      if (previous[i] === nextValue) {
        continue;
      }

      previous[i] = nextValue;
      changed += 1;

      const color = nextValue === 0
        ? this.colorBytes.unknown
        : nextValue === 1
          ? this.colorBytes.free
            : this.colorBytes.occupied;

      const base = i * 4;
      data[base] = color[0];
      data[base + 1] = color[1];
      data[base + 2] = color[2];
      data[base + 3] = color[3];
    }

    if (changed > 0) {
      this.occupancyCtx.putImageData(imageData, 0, 0);
    }

    return changed > 0;
  }

  updateOccupancyLayer(grid) {
    this.ensureOccupancyLayer(grid);

    const metadataChanged =
      this.lastGridWidth !== grid.width ||
      this.lastGridHeight !== grid.height ||
      this.lastGridResolution !== grid.resolution ||
      this.lastGridOriginX !== grid.originX ||
      this.lastGridOriginY !== grid.originY;

    if (this.occupancyDirty || metadataChanged || !this.lastGrid || !this.lastCellData) {
      this.paintFullOccupancy(grid);
      this.lastCellData.set(grid.cellData);
      this.lastGridWidth = grid.width;
      this.lastGridHeight = grid.height;
      this.lastGridResolution = grid.resolution;
      this.lastGridOriginX = grid.originX;
      this.lastGridOriginY = grid.originY;
      this.lastGrid = grid;
      this.occupancyDirty = false;
      return true;
    }

    const updated = this.updateOccupancyDiff(grid);
    this.lastGrid = grid;
    return updated;
  }

  drawStaticLayer(grid, layout) {
    const ctx = this.staticCtx;
    const w = layout.w;
    const h = layout.h;

    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = this.colors.background;
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = this.colors.axis;
    ctx.lineWidth = 0.5;
    ctx.beginPath();
    ctx.moveTo(layout.cx - 20, layout.cy);
    ctx.lineTo(layout.cx + 20, layout.cy);
    ctx.moveTo(layout.cx, layout.cy - 20);
    ctx.lineTo(layout.cx, layout.cy + 20);
    ctx.stroke();

    ctx.font = "12px 'Segoe UI', sans-serif";
    ctx.fillStyle = this.colors.labelText;
    ctx.fillText(`${(grid.resolution * 100).toFixed(0)}cm/cell`, 10, 20);

    const scaleMeters = 100 / layout.scalePxPerMeter;
    const scaleLabel = scaleMeters >= 1 ? `${scaleMeters.toFixed(1)}m` : `${(scaleMeters * 100).toFixed(0)}cm`;
    ctx.fillText(scaleLabel, 10, 35);
    ctx.fillText(`${grid.width}x${grid.height} cells`, 10, 50);

    this.drawLegend(ctx, w - 140, h - 100);
    this.staticDirty = false;
    this.lastLayoutKey = layout.key;
  }

  drawMapBounds(grid, layout, anchor) {
    const min = this.worldToScreen(grid.originX, grid.originY, layout, anchor);
    const max = this.worldToScreen(
      grid.originX + grid.width * grid.resolution,
      grid.originY + grid.height * grid.resolution,
      layout,
      anchor
    );
    const x = Math.min(min.x, max.x);
    const y = Math.min(min.y, max.y);
    const width = Math.abs(max.x - min.x);
    const height = Math.abs(max.y - min.y);

    this.ctx.strokeStyle = this.colors.gridLine;
    this.ctx.lineWidth = 1;
    this.ctx.strokeRect(x, y, width, height);
  }

  drawOccupancyCells(grid, layout, anchor) {
    const cellPixels = Math.max(1, layout.cellPixelSize);
    const halfCell = cellPixels / 2;

    for (let cellY = 0; cellY < grid.height; cellY += 1) {
      for (let cellX = 0; cellX < grid.width; cellX += 1) {
        const value = grid.getCellAt(cellX, cellY);
        this.ctx.fillStyle = value === 1
          ? this.colors.free
          : value === 2
            ? this.colors.occupied
            : this.colors.unknown;

        const world = this.gridCellToWorld(grid, cellX, cellY);
        const screen = this.worldToScreen(world.worldX, world.worldY, layout, anchor);
        this.ctx.fillRect(
          screen.x - halfCell,
          screen.y - halfCell,
          cellPixels,
          cellPixels
        );
      }
    }
  }

  drawLegend(ctx, x, y) {
    const boxSize = 15;
    const lineHeight = 20;
    const labels = [
      { color: this.colors.free, label: "Free" },
      { color: this.colors.occupied, label: "Occupied" },
      { color: this.colors.unknown, label: "Unknown" },
      { color: this.colors.robot, label: "Robot" },
      { color: this.colors.trajectory, label: "Trajectory" },
    ];

    ctx.fillStyle = this.colors.labelBackground;
    ctx.fillRect(x - 5, y - 5, 140, lineHeight * labels.length + 10);
    ctx.strokeStyle = this.colors.axis;
    ctx.lineWidth = 1;
    ctx.strokeRect(x - 5, y - 5, 140, lineHeight * labels.length + 10);
    ctx.font = "12px 'Segoe UI', sans-serif";

    for (let i = 0; i < labels.length; i++) {
      const itemY = y + i * lineHeight;
      ctx.fillStyle = labels[i].color;
      ctx.fillRect(x, itemY, boxSize, boxSize);
      ctx.strokeStyle = this.colors.cellBorder;
      ctx.lineWidth = 0.5;
      ctx.strokeRect(x, itemY, boxSize, boxSize);
      ctx.fillStyle = this.colors.labelText;
      ctx.fillText(labels[i].label, x + boxSize + 8, itemY + 12);
    }
  }

  drawRobotPose(robotState, layout) {
    const screenX = layout.cx;
    const screenY = layout.cy;

    this.ctx.fillStyle = this.colors.robot;
    this.ctx.beginPath();
    this.ctx.arc(screenX, screenY, GridRenderer.ROBOT_MARKER_RADIUS, 0, Math.PI * 2);
    this.ctx.fill();

    this.ctx.strokeStyle = this.colors.robotHalo;
    this.ctx.lineWidth = 2;
    this.ctx.stroke();

    const headingRad = (robotState.headingDeg * Math.PI) / 180;
    const arrowX = screenX + Math.cos(headingRad) * GridRenderer.ROBOT_ARROW_LENGTH;
    const arrowY = screenY - Math.sin(headingRad) * GridRenderer.ROBOT_ARROW_LENGTH;

    this.ctx.strokeStyle = this.colors.robot;
    this.ctx.lineWidth = 2;
    this.ctx.beginPath();
    this.ctx.moveTo(screenX, screenY);
    this.ctx.lineTo(arrowX, arrowY);
    this.ctx.stroke();

    const arrowHeadSize = 8;
    const angle1 = headingRad + (Math.PI * 5) / 6;
    const angle2 = headingRad - (Math.PI * 5) / 6;
    this.ctx.fillStyle = this.colors.robot;
    this.ctx.beginPath();
    this.ctx.moveTo(arrowX, arrowY);
    this.ctx.lineTo(arrowX + Math.cos(angle1) * arrowHeadSize, arrowY - Math.sin(angle1) * arrowHeadSize);
    this.ctx.lineTo(arrowX + Math.cos(angle2) * arrowHeadSize, arrowY - Math.sin(angle2) * arrowHeadSize);
    this.ctx.closePath();
    this.ctx.fill();

    const now = performance.now();
    if (now - this.lastRobotDebugMs >= 1000) {
      console.debug("ROBOT_DRAW_DEBUG", {
        screen_x: screenX,
        screen_y: screenY,
        yaw_deg: robotState.headingDeg,
      });
      this.lastRobotDebugMs = now;
    }
  }

  drawTrajectory(robotState, layout) {
    if (!robotState.trajectory || robotState.trajectory.length < 2) {
      return;
    }

    const anchor = this.getViewportAnchor(layout.grid, robotState);
    if (!anchor) {
      return;
    }

    this.ctx.strokeStyle = this.colors.trajectory;
    this.ctx.lineWidth = GridRenderer.TRAJECTORY_WIDTH;
    this.ctx.lineCap = "round";
    this.ctx.lineJoin = "round";
    this.ctx.beginPath();

    for (let i = 0; i < robotState.trajectory.length; i++) {
      const point = robotState.trajectory[i];
      const screenPoint = this.worldToScreen(point.x, point.y, layout, anchor);
      const screenX = screenPoint.x;
      const screenY = screenPoint.y;
      if (i === 0) {
        this.ctx.moveTo(screenX, screenY);
      } else {
        this.ctx.lineTo(screenX, screenY);
      }
    }

    this.ctx.stroke();
    this.ctx.fillStyle = this.colors.trajectory;
    for (const point of robotState.trajectory) {
      const screenPoint = this.worldToScreen(point.x, point.y, layout, anchor);
      const screenX = screenPoint.x;
      const screenY = screenPoint.y;
      this.ctx.beginPath();
      this.ctx.arc(screenX, screenY, 2, 0, Math.PI * 2);
      this.ctx.fill();
    }
  }

  getPointPose(point, robotState) {
    if (
      point &&
      Number.isFinite(point.poseX) &&
      Number.isFinite(point.poseY) &&
      Number.isFinite(point.poseYawDeg)
    ) {
      return {
        x: point.poseX,
        y: point.poseY,
        yawDeg: point.poseYawDeg,
        source: point.poseSource || "POINT_SNAPSHOT",
      };
    }

    if (this.isValidRobotState(robotState)) {
      return {
        x: robotState.x,
        y: robotState.y,
        yawDeg: Number.isFinite(robotState.mapHeadingDeg) ? robotState.mapHeadingDeg : robotState.headingDeg,
        source: robotState.yawSource || "CURRENT_ROBOT",
      };
    }

    return null;
  }

  drawGlobalLidarOverlay(lidarPoints, layout, robotState = null) {
    if (!Array.isArray(lidarPoints) || lidarPoints.length === 0) {
      return;
    }

    const anchor = this.getViewportAnchor(layout.grid, robotState);
    if (!anchor) {
      return;
    }

    this.ctx.fillStyle = withAlpha(this.colors.lidarPoint, 0.95);
    let firstAudit = null;
    for (let i = 0; i < lidarPoints.length; i++) {
      const point = lidarPoints[i];
      let localX = null;
      let localY = null;
      let screenX = null;
      let screenY = null;
      let globalX = null;
      let globalY = null;
      let globalScreenX = null;
      let globalScreenY = null;

      if (point && typeof point.x === "number" && typeof point.y === "number") {
        globalX = point.x;
        globalY = point.y;
        const screenPoint = this.worldToScreen(globalX, globalY, layout, anchor);
        screenX = screenPoint.x;
        screenY = screenPoint.y;
        if (!firstAudit && this.isValidRobotState(robotState)) {
          const cell = worldToGrid(globalX, globalY, layout.grid);
          const robotCell = worldToGrid(robotState.x, robotState.y, layout.grid);
          firstAudit = {
            point,
            pointPose: this.getPointPose(point, robotState),
            localAngleDeg: null,
            localX: null,
            localY: null,
            globalX,
            globalY,
            cellX: cell.x,
            cellY: cell.y,
            robotCellX: robotCell.x,
            robotCellY: robotCell.y,
            screenX,
            screenY,
          };
        }
      } else if (point && typeof point.angleDeg === "number" && typeof point.distanceMm === "number") {
        const distanceM = point.distanceMm / 1000;
        const local = lidarPolarToLocal(distanceM, point.angleDeg);
        localX = local.x;
        localY = local.y;

        const pointPose = this.getPointPose(point, robotState);
        if (!pointPose) {
          continue;
        }

        const global = localToGlobal(localX, localY, pointPose.x, pointPose.y, pointPose.yawDeg);
        globalX = global.x;
        globalY = global.y;
        const globalScreenPoint = this.worldToScreen(globalX, globalY, layout, anchor);
        globalScreenX = globalScreenPoint.x;
        globalScreenY = globalScreenPoint.y;
        screenX = globalScreenX;
        screenY = globalScreenY;

        if (!firstAudit && this.isValidRobotState(robotState)) {
          const cell = worldToGrid(globalX, globalY, layout.grid);
          const robotCell = worldToGrid(robotState.x, robotState.y, layout.grid);
          firstAudit = {
            point,
            pointPose,
            localAngleDeg: local.angleDeg,
            localX,
            localY,
            globalX,
            globalY,
            cellX: cell.x,
            cellY: cell.y,
            robotCellX: robotCell.x,
            robotCellY: robotCell.y,
            screenX,
            screenY,
          };
        }
      }

      if (screenX == null || screenY == null) {
        continue;
      }

      this.ctx.fillRect(screenX - 1.5, screenY - 1.5, 3, 3);

      const now = performance.now();
      if (i === 0 && now - this.lastOverlayDebugMs >= 1000) {
        console.debug("OVERLAY_POINT_DEBUG", {
          local_x: localX,
          local_y: localY,
          global_x: globalX,
          global_y: globalY,
          screen_x: screenX,
          screen_y: screenY,
        });
        this.lastOverlayDebugMs = now;
      }

      if (i === 0 && robotState && point && typeof point.angleDeg === "number" && now - this.lastCorrectionFrameDebugMs >= 1000) {
        const rawAngle = Number.isFinite(point.rawAngleDeg) ? point.rawAngleDeg : point.angleDeg;
        const lidarOffset = Number.isFinite(point.lidarOffsetDeg) ? point.lidarOffsetDeg : 0;
        const rawYaw = Number.isFinite(robotState.rawHeadingDeg) ? robotState.rawHeadingDeg : robotState.mapHeadingDeg;
        const imuOffset = Number.isFinite(robotState.imuYawOffsetDeg) ? robotState.imuYawOffsetDeg : 0;
        const robotYaw = Number.isFinite(robotState.mapHeadingDeg) ? robotState.mapHeadingDeg : robotState.headingDeg;
        console.debug("DRAW_FRAME_DEBUG", {
          rawAngle,
          lidarOffset,
          localAngle: point.angleDeg,
          robotYaw,
          rawYaw,
          imuOffset,
          localScreenX: screenX,
          localScreenY: screenY,
          globalX,
          globalY,
          globalScreenX,
          globalScreenY,
        });
        this.lastCorrectionFrameDebugMs = now;
      }
    }

    if (firstAudit) {
      this.drawDiagnosticOverlay(layout, robotState, firstAudit);
      const now = performance.now();
      if (now - this.lastFrameAuditMs >= 1000) {
        const rawAngleDeg = Number.isFinite(firstAudit.point.rawAngleDeg)
          ? firstAudit.point.rawAngleDeg
          : firstAudit.point.angleDeg;
        const lidarMountOffsetDeg = Number.isFinite(firstAudit.point.lidarOffsetDeg)
          ? firstAudit.point.lidarOffsetDeg
          : 0;
        const rawImuYawDeg = Number.isFinite(robotState.rawHeadingDeg)
          ? robotState.rawHeadingDeg
          : robotState.mapHeadingDeg;
        const imuYawOffsetDeg = Number.isFinite(robotState.imuYawOffsetDeg)
          ? robotState.imuYawOffsetDeg
          : 0;
        const correctedRobotYawDeg = firstAudit.pointPose.yawDeg;
        console.debug(
          "FRAME_AUDIT",
          this.frameAuditSeq++,
          rawAngleDeg,
          lidarMountOffsetDeg,
          firstAudit.localAngleDeg,
          rawImuYawDeg,
          imuYawOffsetDeg,
          correctedRobotYawDeg,
          firstAudit.localX,
          firstAudit.localY,
          firstAudit.globalX,
          firstAudit.globalY,
          layout.grid.originX,
          layout.grid.originY,
          firstAudit.cellX,
          firstAudit.cellY,
          firstAudit.screenX,
          firstAudit.screenY
        );
        this.lastFrameAuditMs = now;
      }
    }
  }

  drawLidarPoints(lidarPoints, layout, robotState = null) {
    this.drawGlobalLidarOverlay(lidarPoints, layout, robotState);
  }

  drawDiagnosticOverlay(layout, robotState, firstAudit) {
    if (!this.isValidRobotState(robotState)) {
      return;
    }

    const ctx = this.ctx;
    const cx = layout.cx;
    const cy = layout.cy;
    const axisLen = 35;
    const headingRad = degToRad(Number.isFinite(robotState.mapHeadingDeg) ? robotState.mapHeadingDeg : robotState.headingDeg);

    ctx.save();
    ctx.lineWidth = 2;

    ctx.strokeStyle = "rgba(220, 38, 38, 0.9)";
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + axisLen, cy);
    ctx.stroke();

    ctx.strokeStyle = "rgba(22, 163, 74, 0.9)";
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx, cy - axisLen);
    ctx.stroke();

    ctx.strokeStyle = "rgba(37, 99, 235, 0.9)";
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(headingRad) * axisLen, cy - Math.sin(headingRad) * axisLen);
    ctx.stroke();

    ctx.fillStyle = "rgba(239, 91, 42, 0.95)";
    ctx.beginPath();
    ctx.arc(firstAudit.screenX, firstAudit.screenY, 4, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();
  }

  drawPoseUnavailable(layout) {
    this.ctx.save();
    this.ctx.fillStyle = this.colors.labelBackground;
    this.ctx.strokeStyle = this.colors.axis;
    this.ctx.lineWidth = 1;

    const text = "Robot pose unavailable";
    this.ctx.font = "13px 'Segoe UI', sans-serif";
    const textWidth = this.ctx.measureText(text).width;
    const boxWidth = textWidth + 20;
    const boxHeight = 30;
    const x = layout.cx - boxWidth / 2;
    const y = layout.cy - boxHeight / 2;
    this.ctx.fillRect(x, y, boxWidth, boxHeight);
    this.ctx.strokeRect(x, y, boxWidth, boxHeight);
    this.ctx.fillStyle = this.colors.labelText;
    this.ctx.textAlign = "center";
    this.ctx.textBaseline = "middle";
    this.ctx.fillText(text, layout.cx, layout.cy);
    this.ctx.restore();
  }

  drawPlaceholder() {
    const w = this.canvas.width;
    const h = this.canvas.height;
    this.ctx.setTransform(1, 0, 0, 1, 0, 0);
    this.ctx.clearRect(0, 0, w, h);
    this.ctx.fillStyle = this.colors.background;
    this.ctx.fillRect(0, 0, w, h);
    this.ctx.fillStyle = this.colors.placeholderText;
    this.ctx.font = "16px sans-serif";
    this.ctx.textAlign = "center";
    this.ctx.fillText("Waiting for binary grid packets (enable with 'g1')", w / 2, h / 2);
    this.ctx.font = "12px sans-serif";
    this.ctx.fillStyle = this.colors.placeholderMutedText;
    this.ctx.fillText("Grid mode is idle", w / 2, h / 2 + 30);
    this.ctx.textAlign = "start";
  }

  render(grid, robotState = null, lidarPoints = null) {
    this.ensureCanvasSize();

    if (!grid) {
      this.drawPlaceholder();
      return false;
    }

    const layout = this.getLayout(grid);
    if (layout.key !== this.lastLayoutKey) {
      this.staticDirty = true;
    }

    this.ensureOccupancyLayer(grid);
    const occupancyUpdated = this.updateOccupancyLayer(grid);
    const anchor = this.getViewportAnchor(grid, robotState);

    if (this.staticDirty) {
      this.drawStaticLayer(grid, layout);
    }

    const ctx = this.ctx;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, layout.w, layout.h);
    ctx.drawImage(this.staticCanvas, 0, 0);

    if (anchor) {
      this.drawMapBounds(grid, layout, anchor);
      this.drawOccupancyCells(grid, layout, anchor);
    } else {
      const fallbackAnchor = this.getViewportAnchor(grid, null);
      this.drawMapBounds(grid, layout, fallbackAnchor);
      this.drawOccupancyCells(grid, layout, fallbackAnchor);
    }

    const now = performance.now();
    if (anchor && now - this.lastFrameDebugMs >= 1000) {
      console.debug("GRID_FRAME_DEBUG", {
        width: grid.width,
        height: grid.height,
        resolution: grid.resolution,
        origin_x: grid.originX,
        origin_y: grid.originY,
        robot_x: anchor.worldX,
        robot_y: anchor.worldY,
        robot_yaw: this.isValidRobotState(robotState) ? robotState.headingDeg : null,
      });
      this.lastFrameDebugMs = now;
    }

    const poseHealthy = this.isValidRobotState(robotState) && robotState.poseValid !== false;

    if (this.isValidRobotState(robotState)) {
      this.drawTrajectory(robotState, layout);
      if (lidarPoints) {
        this.drawGlobalLidarOverlay(lidarPoints, layout, robotState);
      }
      this.drawRobotPose(robotState, layout);
    }

    if (!poseHealthy) {
      if (lidarPoints && anchor) {
        this.drawGlobalLidarOverlay(lidarPoints, layout, null);
      }
      this.drawPoseUnavailable(layout);
    }

    return occupancyUpdated || this.staticDirty;
  }
}
