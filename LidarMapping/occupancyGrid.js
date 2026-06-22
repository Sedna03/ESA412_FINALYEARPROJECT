/**
 * OccupancyGrid.js
 * 
 * Represents a 2D occupancy grid map for robotics navigation.
 * Stores grid metadata and cell occupancy values.
 * Provides parsing, storage, and query methods.
 */

export const CHECKSUM_DEBUG = false;

export class OccupancyGrid {
  // Cell occupancy values
  static CELL_UNKNOWN = 0;
  static CELL_FREE = 1;
  static CELL_OCCUPIED = 2;

  /**
   * Create an occupancy grid.
   * @param {number} width - Grid width in cells
   * @param {number} height - Grid height in cells
   * @param {number} resolution - Resolution in meters per cell
   * @param {number} originX - Origin X in meters
   * @param {number} originY - Origin Y in meters
   * @param {Uint8Array} cellData - Cell occupancy data (width * height bytes)
   */
  constructor(width, height, resolution, originX, originY, cellData = null) {
    this.width = width;
    this.height = height;
    this.resolution = resolution;
    this.originX = originX;
    this.originY = originY;
    this.cellData = cellData || new Uint8Array(width * height);
    this.timestamp = Date.now();
  }

  /**
   * Get cell occupancy value at grid coordinates.
   * @param {number} gridX - Grid X coordinate (0 to width-1)
   * @param {number} gridY - Grid Y coordinate (0 to height-1)
   * @returns {number} Cell value (UNKNOWN, FREE, OCCUPIED)
   */
  getCellAt(gridX, gridY) {
    if (gridX < 0 || gridX >= this.width || gridY < 0 || gridY >= this.height) {
      return OccupancyGrid.CELL_UNKNOWN;
    }
    const index = gridY * this.width + gridX;
    return this.cellData[index] || OccupancyGrid.CELL_UNKNOWN;
  }

  /**
   * Set cell occupancy value at grid coordinates.
   * @param {number} gridX - Grid X coordinate
   * @param {number} gridY - Grid Y coordinate
   * @param {number} value - Cell value (UNKNOWN, FREE, OCCUPIED)
   */
  setCellAt(gridX, gridY, value) {
    if (gridX < 0 || gridX >= this.width || gridY < 0 || gridY >= this.height) {
      return;
    }
    const index = gridY * this.width + gridX;
    this.cellData[index] = value;
  }

  /**
   * Convert world coordinates (meters) to grid coordinates (cells).
   * @param {number} worldX - World X coordinate in meters
   * @param {number} worldY - World Y coordinate in meters
   * @returns {Object} {gridX, gridY} grid coordinates
   */
  worldToGrid(worldX, worldY) {
    const gridX = Math.floor((worldX - this.originX) / this.resolution);
    const gridY = Math.floor((worldY - this.originY) / this.resolution);
    return { gridX, gridY };
  }

  /**
   * Convert grid coordinates (cells) to world coordinates (meters).
   * @param {number} gridX - Grid X coordinate
   * @param {number} gridY - Grid Y coordinate
   * @returns {Object} {worldX, worldY} world coordinates in meters
   */
  gridToWorld(gridX, gridY) {
    const worldX = this.originX + (gridX + 0.5) * this.resolution;
    const worldY = this.originY + (gridY + 0.5) * this.resolution;
    return { worldX, worldY };
  }

  /**
   * Get grid bounds in world coordinates.
   * @returns {Object} {minX, maxX, minY, maxY} in meters
   */
  getGridBounds() {
    return {
      minX: this.originX,
      maxX: this.originX + this.width * this.resolution,
      minY: this.originY,
      maxY: this.originY + this.height * this.resolution,
    };
  }

  /**
   * Parse occupancy grid from binary packet (0xAC 0x5D format).
   * @param {Uint8Array} buf - Packet buffer
   * @param {number} length - Packet length
   * @returns {OccupancyGrid|null} Parsed grid or null if invalid
   */
  static parseFromPacket(buf, length) {
    if (length < 18) {
      return null;
    }

    // Verify marker (support legacy 0x5D and new compact 0x5E)
    if (buf[0] !== 0xAC) {
      return null;
    }
    const marker = buf[1];
    if (marker !== 0x5D && marker !== 0x5E) {
      return null;
    }

    // Parse header (both formats share layout: w/h + resolution + originX + originY)
    const width = OccupancyGrid.littleEndian16(buf, 2);
    const height = OccupancyGrid.littleEndian16(buf, 4);
    const resolution = OccupancyGrid.littleEndianFloat32(buf, 6);
    const originX = OccupancyGrid.littleEndianFloat32(buf, 10);
    const originY = OccupancyGrid.littleEndianFloat32(buf, 14);

    const expectedDataSize = width * height;
    const expectedLength = 18 + expectedDataSize;

    if (width === 0 || height === 0) {
      return null;
    }

    if (length !== expectedLength + 1) {
      return null;
    }

    // Verify checksum (XOR of all bytes)
    let checksum = 0;
    for (let i = 0; i < length - 1; i++) {
      checksum ^= buf[i];
    }
    const expectedChecksum = buf[length - 1];
    if (checksum !== expectedChecksum) {
      if (CHECKSUM_DEBUG) {
        const hexFirst = Array.from(buf.slice(0, Math.min(16, length))).map(b => b.toString(16).padStart(2, '0')).join(' ');
        const hexLast = Array.from(buf.slice(Math.max(0, length - 16), length)).map(b => b.toString(16).padStart(2, '0')).join(' ');
        console.warn(`Grid packet checksum mismatch (debug): exp 0x${expectedChecksum.toString(16)}, act 0x${checksum.toString(16)} len=${length}. f16=${hexFirst} l16=${hexLast}`);
      } else {
        console.warn(`Grid packet checksum mismatch (dropped).`);
        return null;
      }
    }

    const cellData = new Uint8Array(expectedDataSize);

    if (marker === 0x5D) {
      // legacy: values already 0..3
      for (let i = 0; i < expectedDataSize; i++) cellData[i] = buf[18 + i];
    } else {
      // compact static grid (0..255): map to categories
      // Grid uses 127=unknown, 0=fully-free, 255=fully-occupied.
      // Firmware uses 127=unknown, <=90=free, and >=135=occupied.
      for (let i = 0; i < expectedDataSize; i++) {
        const v = buf[18 + i];
        if (v >= 135) cellData[i] = 2;       // occupied
        else if (v <= 90) cellData[i] = 1;    // confidently free
        else cellData[i] = 0;                 // unknown / weakly occupied
      }
    }

    return new OccupancyGrid(width, height, resolution, originX, originY, cellData);
  }

  /**
   * Encode occupancy grid to binary packet (0xAC 0x5D format).
   * @returns {Uint8Array} Encoded packet
   */
  toPacket() {
    const size = 18 + this.cellData.length;
    const buf = new Uint8Array(size + 1); // +1 for checksum

    buf[0] = 0xAC;
    buf[1] = 0x5D;
    OccupancyGrid.writeLE16(buf, 2, this.width);
    OccupancyGrid.writeLE16(buf, 4, this.height);
    OccupancyGrid.writeLE32Float(buf, 6, this.resolution);
    OccupancyGrid.writeLE32Float(buf, 10, this.originX);
    OccupancyGrid.writeLE32Float(buf, 14, this.originY);

    // Copy cell data
    for (let i = 0; i < this.cellData.length; i++) {
      buf[18 + i] = this.cellData[i];
    }

    // Calculate and append checksum
    let checksum = 0;
    for (let i = 0; i < size; i++) {
      checksum ^= buf[i];
    }
    buf[size] = checksum;

    return buf;
  }

  /**
   * Parse delta grid packet (0xAC 0x5F format - changed cells only).
   * Returns object with sequence, cellCount, and changes array.
   * Format: marker(2) | sequence(4) | cellCount(2) | cells(3 each) | checksum(1)
   * @param {Uint8Array} buf - Packet buffer
   * @param {number} length - Packet length
   * @returns {Object|null} {sequence, cellCount, changes: [{x, y, value}, ...]} or null if invalid
   */
  static parseDeltaFromPacket(buf, length) {
    // Minimum: marker(2) + sequence(4) + cellCount(2) + checksum(1) = 9 bytes
    if (length < 9) {
      return null;
    }

    // Verify marker
    if (buf[0] !== 0xAC || buf[1] !== 0x5F) {
      return null;
    }

    // Parse header
    const sequence = OccupancyGrid.littleEndian32(buf, 2);
    const cellCount = OccupancyGrid.littleEndian16(buf, 6);

    // Verify length matches expected size
    const expectedLength = 2 + 4 + 2 + (cellCount * 3) + 1;
    if (length !== expectedLength) {
      return null;
    }

    // Verify checksum (XOR of all bytes)
    let checksum = 0;
    for (let i = 0; i < length - 1; i++) {
      checksum ^= buf[i];
    }
    const expectedChecksum = buf[length - 1];
    if (checksum !== expectedChecksum) {
      if (CHECKSUM_DEBUG) {
        const hexFirst = Array.from(buf.slice(0, Math.min(16, length))).map(b => b.toString(16).padStart(2, '0')).join(' ');
        const hexLast = Array.from(buf.slice(Math.max(0, length - 16), length)).map(b => b.toString(16).padStart(2, '0')).join(' ');
        console.warn(`Delta grid packet checksum mismatch (debug): exp 0x${expectedChecksum.toString(16)}, act 0x${checksum.toString(16)} len=${length}. f16=${hexFirst} l16=${hexLast}`);
      } else {
        console.warn(`Delta grid packet checksum mismatch (dropped).`);
        return null;
      }
    }

    // Parse changed cells
    const changes = [];
    for (let i = 0; i < cellCount; i++) {
      const offset = 8 + (i * 3);
      const x = buf[offset];
      const y = buf[offset + 1];
      const value = buf[offset + 2];
      changes.push({ x, y, value });
    }

    return {
      sequence: sequence,
      cellCount: cellCount,
      changes: changes
    };
  }

  /**
   * Parse a dynamic tile packet (0xAC 0x54 format).
   * Format: marker(2) | tileX(i16) | tileY(i16) | width(u8) | height(u8) |
   * resolution(f32) | signed log-odds cells | checksum(1)
   */
  static parseTileFromPacket(buf, length) {
    if (length < 13 || buf[0] !== 0xAC || buf[1] !== 0x54) {
      return null;
    }

    const tileX = OccupancyGrid.littleEndianSigned16(buf, 2);
    const tileY = OccupancyGrid.littleEndianSigned16(buf, 4);
    const width = buf[6];
    const height = buf[7];
    const resolution = OccupancyGrid.littleEndianFloat32(buf, 8);
    const cellCount = width * height;
    const expectedLength = 12 + cellCount + 1;
    if (width === 0 || height === 0 || resolution <= 0 || length !== expectedLength) {
      return null;
    }

    let checksum = 0;
    for (let i = 0; i < length - 1; i++) {
      checksum ^= buf[i];
    }
    if (checksum !== buf[length - 1]) {
      if (!CHECKSUM_DEBUG) {
        return null;
      }
      console.warn(`Tile packet checksum mismatch: exp 0x${buf[length - 1].toString(16)}, act 0x${checksum.toString(16)}`);
    }

    const cellData = new Uint8Array(cellCount);
    for (let i = 0; i < cellCount; i++) {
      const raw = buf[12 + i];
      const signed = raw > 127 ? raw - 256 : raw;
      if (signed >= 2) cellData[i] = OccupancyGrid.CELL_OCCUPIED;
      else if (signed <= -5) cellData[i] = OccupancyGrid.CELL_FREE;
      else cellData[i] = OccupancyGrid.CELL_UNKNOWN;
    }

    return {
      tileX,
      tileY,
      width,
      height,
      resolution,
      cellData,
      timestamp: Date.now(),
    };
  }

  // Helper functions for binary parsing/encoding
  static littleEndian16(buf, offset) {
    return buf[offset] | (buf[offset + 1] << 8);
  }

  static littleEndianSigned16(buf, offset) {
    const value = OccupancyGrid.littleEndian16(buf, offset);
    return value & 0x8000 ? value - 0x10000 : value;
  }

  static littleEndian32(buf, offset) {
    return buf[offset] | (buf[offset + 1] << 8) | (buf[offset + 2] << 16) | (buf[offset + 3] << 24);
  }

  static littleEndianFloat32(buf, offset) {
    const view = new DataView(buf.buffer, buf.byteOffset + offset, 4);
    return view.getFloat32(0, true); // true = littleEndian
  }

  static writeLE16(buf, offset, value) {
    buf[offset] = value & 0xFF;
    buf[offset + 1] = (value >> 8) & 0xFF;
  }

  static writeLE32Float(buf, offset, value) {
    const view = new DataView(buf.buffer, buf.byteOffset + offset, 4);
    view.setFloat32(0, value, true); // true = littleEndian
  }
}
