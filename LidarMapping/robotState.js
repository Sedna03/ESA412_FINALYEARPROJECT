/**
 * RobotState.js
 * 
 * Represents the robot's state including position, heading, and trajectory.
 * Provides parsing and storage methods for robot telemetry data.
 */

export const CHECKSUM_DEBUG = false;

export class RobotState {
  /**
   * Create a robot state.
   * @param {number} x - Position X in meters
   * @param {number} y - Position Y in meters
   * @param {number} headingDeg - Map heading in degrees (0-360)
   * @param {number|null} displayHeadingDeg - Arrow-only display heading in degrees
   * @param {Array} trajectory - Array of trajectory points [{x, y}, ...]
   */
  constructor(x = 0, y = 0, headingDeg = 0, trajectory = [], displayHeadingDeg = null) {
    this.x = x;
    this.y = y;
    this.headingDeg = headingDeg;
    this.displayHeadingDeg = Number.isFinite(displayHeadingDeg) ? displayHeadingDeg : headingDeg;
    this.trajectory = trajectory; // Array of {x, y} points
    this.timestamp = Date.now();
  }

  /**
   * Parse robot state from binary packet (0xAC 0x52 format).
   * @param {Uint8Array} buf - Packet buffer
   * @param {number} length - Packet length
   * @returns {RobotState|null} Parsed robot state or null if invalid
   */
  static parseFromPacket(buf, length) {
    if (length < 16) {
      return null;
    }

    // Verify packet marker
    if (buf[0] !== 0xAC || buf[1] !== 0x52) {
      return null;
    }

    // Parse position, map heading, and arrow-only display heading
    const x = RobotState.littleEndianFloat32(buf, 2);
    const y = RobotState.littleEndianFloat32(buf, 6);
    const headingDeg = RobotState.littleEndianFloat32(buf, 10);
    const displayHeadingDeg = RobotState.littleEndianFloat32(buf, 14);

    // Parse trajectory point count
    const trajPointCount = RobotState.littleEndian16(buf, 18);

    // Verify packet length
    const expectedLength = 20 + trajPointCount * 8 + 1; // +1 for checksum
    if (length < expectedLength) {
      return null;
    }

    // Parse trajectory points
    const trajectory = [];
    for (let i = 0; i < trajPointCount; i++) {
      const offset = 20 + i * 8;
      const px = RobotState.littleEndianFloat32(buf, offset);
      const py = RobotState.littleEndianFloat32(buf, offset + 4);
      trajectory.push({ x: px, y: py });
    }

    // Verify checksum
    let checksum = 0;
    for (let i = 0; i < length - 1; i++) {
      checksum ^= buf[i];
    }
    const expectedChecksum = buf[length - 1];
    if (checksum !== expectedChecksum) {
      if (CHECKSUM_DEBUG) {
        const hexFirst = Array.from(buf.slice(0, Math.min(16, length))).map(b => b.toString(16).padStart(2, '0')).join(' ');
        const hexLast = Array.from(buf.slice(Math.max(0, length - 16), length)).map(b => b.toString(16).padStart(2, '0')).join(' ');
        console.warn(`Robot state checksum mismatch (debug): exp 0x${expectedChecksum.toString(16)}, act 0x${checksum.toString(16)} len=${length}. f16=${hexFirst} l16=${hexLast}`);
      } else {
        console.warn(`Robot state checksum mismatch (dropped).`);
        return null;
      }
    }

    return new RobotState(x, y, headingDeg, trajectory, displayHeadingDeg);
  }

  /**
   * Encode robot state to binary packet (0xAC 0x52 format).
   * @returns {Uint8Array} Encoded packet
   */
  toPacket() {
    const dataSize = 20 + this.trajectory.length * 8;
    const buf = new Uint8Array(dataSize + 1); // +1 for checksum

    buf[0] = 0xAC;
    buf[1] = 0x52;
    RobotState.writeLE32Float(buf, 2, this.x);
    RobotState.writeLE32Float(buf, 6, this.y);
    RobotState.writeLE32Float(buf, 10, this.headingDeg);
    RobotState.writeLE32Float(buf, 14, this.displayHeadingDeg);
    RobotState.writeLE16(buf, 18, this.trajectory.length);

    // Write trajectory points
    for (let i = 0; i < this.trajectory.length; i++) {
      const offset = 20 + i * 8;
      RobotState.writeLE32Float(buf, offset, this.trajectory[i].x);
      RobotState.writeLE32Float(buf, offset + 4, this.trajectory[i].y);
    }

    // Calculate and append checksum
    let checksum = 0;
    for (let i = 0; i < dataSize; i++) {
      checksum ^= buf[i];
    }
    buf[dataSize] = checksum;

    return buf;
  }

  /**
   * Add a point to the trajectory.
   * @param {number} x - Point X in meters
   * @param {number} y - Point Y in meters
   */
  addTrajectoryPoint(x, y) {
    this.trajectory.push({ x, y });
  }

  /**
   * Clear the trajectory.
   */
  clearTrajectory() {
    this.trajectory = [];
  }

  /**
   * Update position and heading.
   * @param {number} x - Position X in meters
   * @param {number} y - Position Y in meters
   * @param {number} headingDeg - Heading in degrees
   */
  setPosition(x, y, headingDeg) {
    this.x = x;
    this.y = y;
    this.headingDeg = headingDeg;
    this.timestamp = Date.now();
  }

  // Helper functions for binary parsing/encoding
  static littleEndian16(buf, offset) {
    return buf[offset] | (buf[offset + 1] << 8);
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
