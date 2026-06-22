/**
 * GridConfig.js
 * 
 * Manages occupancy grid configuration parameters.
 * Handles UI controls, validation, and localStorage persistence.
 */

export class GridConfig {
  /**
   * Create a grid configuration manager.
   * @param {Object} defaultConfig - Default configuration object
   */
  constructor(defaultConfig = {}) {
    this.config = {
      gridWidth: defaultConfig.gridWidth || 10, // meters
      gridHeight: defaultConfig.gridHeight || 10, // meters
      cellResolution: defaultConfig.cellResolution || 0.05, // meters (5cm)
      originX: defaultConfig.originX || 0, // meters
      originY: defaultConfig.originY || 0, // meters
      autoZoom: defaultConfig.autoZoom !== undefined ? defaultConfig.autoZoom : true,
    };

    this.loadFromLocalStorage();
  }

  /**
   * Get current configuration.
   * @returns {Object} Current config object
   */
  getConfig() {
    return { ...this.config };
  }

  /**
   * Set configuration value.
   * @param {string} key - Config key
   * @param {any} value - Config value
   * @returns {boolean} True if set successfully
   */
  setConfig(key, value) {
    if (!this.config.hasOwnProperty(key)) {
      console.warn(`Unknown config key: ${key}`);
      return false;
    }

    // Validate and clamp values
    if (key === "gridWidth" || key === "gridHeight") {
      const clamped = Math.max(1, Math.min(50, Number(value) || 10));
      this.config[key] = clamped;
    } else if (key === "cellResolution") {
      const clamped = Math.max(0.01, Math.min(1, Number(value) || 0.05));
      this.config[key] = clamped;
    } else if (key === "originX" || key === "originY") {
      this.config[key] = Number(value) || 0;
    } else if (key === "autoZoom") {
      this.config[key] = Boolean(value);
    } else {
      this.config[key] = value;
    }

    this.saveToLocalStorage();
    return true;
  }

  /**
   * Update multiple config values at once.
   * @param {Object} updates - Object with key-value pairs to update
   */
  updateConfig(updates) {
    for (const [key, value] of Object.entries(updates)) {
      this.setConfig(key, value);
    }
  }

  /**
   * Save configuration to browser localStorage.
   */
  saveToLocalStorage() {
    try {
      localStorage.setItem("occupancyGridConfig", JSON.stringify(this.config));
    } catch (e) {
      console.warn("Failed to save config to localStorage:", e);
    }
  }

  /**
   * Load configuration from browser localStorage.
   */
  loadFromLocalStorage() {
    try {
      const saved = localStorage.getItem("occupancyGridConfig");
      if (saved) {
        const parsed = JSON.parse(saved);
        // Only restore valid keys
        for (const [key, value] of Object.entries(parsed)) {
          if (this.config.hasOwnProperty(key)) {
            this.config[key] = value;
          }
        }
      }
    } catch (e) {
      console.warn("Failed to load config from localStorage:", e);
    }
  }

}
