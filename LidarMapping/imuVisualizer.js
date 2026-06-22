/**
 * IMU Visualizer - Real-time 3D visualization of sensor orientation.
 * 
 * Loads Three.js lazily so the app does not fail if the CDN is unavailable.
 */

export class IMUVisualizer {
  constructor(canvas) {
    this.canvas = canvas;
    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.cube = null;
    this.axes = null;
    this.bodyAxes = null;
    this.THREE = null;
    this.ready = false;
    this.disposed = false;

    this.roll_deg = 0;
    this.pitch_deg = 0;
    this.yaw_deg = 0;
    this.targetRoll = 0;
    this.targetPitch = 0;
    this.targetYaw = 0;
    this.smoothFactor = 0.1;

    this.initPromise = this.initialize();
  }

  async loadThreeModule() {
    const attempts = [
      async () => import("three"),
      async () => import("https://cdn.jsdelivr.net/npm/three@0.128.0/build/three.module.js"),
      async () => import("https://unpkg.com/three@0.128.0/build/three.module.js"),
    ];

    let lastError = null;
    for (const attempt of attempts) {
      try {
        return await attempt();
      } catch (error) {
        lastError = error;
      }
    }

    throw lastError || new Error("Three.js could not be loaded.");
  }

  async initialize() {
    try {
      const threeModule = await this.loadThreeModule();
      this.THREE = threeModule;
      this.initScene();
      this.createObjects();
      this.ready = true;
      this.animate();
    } catch (error) {
      this.showFallback(error);
    }
  }

  initScene() {
    const THREE = this.THREE;
    const width = Math.max(1, this.canvas.clientWidth || this.canvas.width || 1);
    const height = Math.max(1, this.canvas.clientHeight || this.canvas.height || 1);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x1a1a2e);

    // Camera positioned further back for better view of all elements
    this.camera = new THREE.PerspectiveCamera(60, width / height, 0.1, 1000);
    this.camera.position.set(5.0, 5.0, 6.5);
    this.camera.lookAt(0, 0, 0);

    this.renderer = new THREE.WebGLRenderer({ canvas: this.canvas, antialias: true, alpha: true });
    this.renderer.setSize(width, height);
    this.renderer.setPixelRatio(window.devicePixelRatio || 1);
    this.renderer.shadowMap.enabled = true;

    // Enhanced lighting for better shape perception
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
    this.scene.add(ambientLight);

    const directionalLight1 = new THREE.DirectionalLight(0xffffff, 0.7);
    directionalLight1.position.set(6, 6, 6);
    directionalLight1.castShadow = true;
    this.scene.add(directionalLight1);

    const directionalLight2 = new THREE.DirectionalLight(0x6699ff, 0.4);
    directionalLight2.position.set(-4, 3, -6);
    this.scene.add(directionalLight2);

    window.addEventListener("resize", () => this.onWindowResize());
  }

  createObjects() {
    const THREE = this.THREE;

    // Further reduced IMU body (reduced by ~30% from previous size)
    const geometry = new THREE.BoxGeometry(0.63, 0.35, 0.77);
    const materials = [
      new THREE.MeshPhongMaterial({ color: 0xff5555, emissive: 0x220000 }), // Right (red)
      new THREE.MeshPhongMaterial({ color: 0xff3333, emissive: 0x110000 }), // Left (dark red)
      new THREE.MeshPhongMaterial({ color: 0x55ff55, emissive: 0x002200 }), // Top (green)
      new THREE.MeshPhongMaterial({ color: 0x33ff33, emissive: 0x001100 }), // Bottom (dark green)
      new THREE.MeshPhongMaterial({ color: 0x5555ff, emissive: 0x000022 }), // Front (blue)
      new THREE.MeshPhongMaterial({ color: 0x3333ff, emissive: 0x000011 }), // Back (dark blue)
    ];

    this.cube = new THREE.Mesh(geometry, materials);
    this.cube.castShadow = true;
    this.cube.receiveShadow = true;
    this.scene.add(this.cube);

    // Enhanced wireframe for edge definition
    const wireframeGeometry = new THREE.BoxGeometry(0.63, 0.35, 0.77);
    const wireframe = new THREE.LineSegments(
      new THREE.EdgesGeometry(wireframeGeometry),
      new THREE.LineBasicMaterial({ color: 0xffffff, linewidth: 3, transparent: true, opacity: 0.8 })
    );
    this.cube.add(wireframe);

    // Smaller front arrow marker
    const arrowGeometry = new THREE.ConeGeometry(0.08, 0.2, 8);
    const arrowMaterial = new THREE.MeshPhongMaterial({ color: 0xffff00, emissive: 0x444400 });
    const arrow = new THREE.Mesh(arrowGeometry, arrowMaterial);
    arrow.position.set(0, 0, 0.5);
    arrow.rotation.x = Math.PI / 2;
    this.cube.add(arrow);

    // Create body-fixed axes attached to the cube
    // These will rotate with the cube to show the body attitude
    this.bodyAxes = new THREE.Group();
    
    // Body X axis (red)
    const xArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),  // direction
      new THREE.Vector3(-0.15, -0.08, 0),  // origin (slightly offset to avoid overlap)
      0.8,  // length
      0xff0000,  // color (bright red)
      0.25,  // head length
      0.15   // head width
    );
    this.bodyAxes.add(xArrow);

    // Body Y axis (green)
    const yArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 1, 0),
      new THREE.Vector3(0.15, -0.08, 0),
      0.8,
      0x00ff00,  // bright green
      0.25,
      0.15
    );
    this.bodyAxes.add(yArrow);

    // Body Z axis (blue)
    const zArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 0, 1),
      new THREE.Vector3(0, 0.15, 0),
      0.8,
      0x0099ff,  // bright blue
      0.25,
      0.15
    );
    this.bodyAxes.add(zArrow);

    // Attach body axes to cube so they rotate together
    this.cube.add(this.bodyAxes);

    // World/grid axis helper (separate, does not rotate with cube)
    this.axes = new THREE.AxesHelper(2.5);
    this.axes.position.set(-2.0, -1.5, -2.0);
    this.scene.add(this.axes);

    // Larger, more visible grid on ground plane
    const gridHelper = new THREE.GridHelper(8, 16, 0x555555, 0x333333);
    gridHelper.position.y = -2.2;
    this.scene.add(gridHelper);
  }

  updateOrientation(roll_deg, pitch_deg, yaw_deg) {
    this.targetRoll = roll_deg;
    this.targetPitch = pitch_deg;
    this.targetYaw = yaw_deg;
  }

  animate = () => {
    if (this.disposed || !this.ready) {
      return;
    }

    requestAnimationFrame(this.animate);

    this.roll_deg += (this.targetRoll - this.roll_deg) * this.smoothFactor;
    this.pitch_deg += (this.targetPitch - this.pitch_deg) * this.smoothFactor;
    this.yaw_deg += (this.targetYaw - this.yaw_deg) * this.smoothFactor;

    this.cube.rotation.order = "ZYX";
    this.cube.rotation.z = (this.yaw_deg * Math.PI) / 180;
    this.cube.rotation.y = (this.pitch_deg * Math.PI) / 180;
    this.cube.rotation.x = (this.roll_deg * Math.PI) / 180;

    this.renderer.render(this.scene, this.camera);
  };

  onWindowResize() {
    if (!this.ready || !this.renderer || !this.camera) {
      return;
    }

    const width = Math.max(1, this.canvas.clientWidth || this.canvas.width || 1);
    const height = Math.max(1, this.canvas.clientHeight || this.canvas.height || 1);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
  }

  showFallback(error) {
    const ctx = this.canvas.getContext("2d");
    if (!ctx) {
      return;
    }

    const width = this.canvas.clientWidth || this.canvas.width || 1;
    const height = this.canvas.clientHeight || this.canvas.height || 1;
    this.canvas.width = width;
    this.canvas.height = height;

    ctx.fillStyle = "#2a2a2a";
    ctx.fillRect(0, 0, width, height);
    ctx.fillStyle = "#ffffff";
    ctx.font = "16px IBM Plex Mono, monospace";
    ctx.fillText("IMU view unavailable", 24, 32);
    ctx.font = "12px IBM Plex Mono, monospace";
    ctx.fillText("Three.js could not be loaded.", 24, 54);
    if (error) {
      ctx.fillText(String(error.message || error), 24, 76);
    }
  }

  dispose() {
    this.disposed = true;
    if (this.renderer) {
      this.renderer.dispose();
    }
    // Clean up body axes to prevent memory leaks
    if (this.bodyAxes) {
      this.bodyAxes.traverse((child) => {
        if (child.geometry) child.geometry.dispose();
        if (child.material) child.material.dispose();
      });
    }
  }
}
