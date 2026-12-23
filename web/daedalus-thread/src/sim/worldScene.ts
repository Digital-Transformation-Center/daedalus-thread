/**
 * 3D RC flying field environment, lighting, wingtip vortex trails, and camera rig.
 */

import * as THREE from 'three';
import {
  DEFAULT_LOS_OPTICS_CONFIG,
  dampLosOpticsState,
  evaluateLosOptics,
  type LosOpticsState,
} from './losOptics';

export type CameraMode = 'chase' | 'fpv' | 'los' | 'orbit';

/**
 * Generates a subtle mowing-stripe grass texture on an offscreen canvas.
 */
function createGrassTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#2d5a27';
  ctx.fillRect(0, 0, 512, 512);

  // Alternating mowing stripes for strong ground-speed perception.
  ctx.fillStyle = '#33662c';
  for (let i = 0; i < 512; i += 64) {
    ctx.fillRect(i, 0, 32, 512);
  }

  // Subtle organic turf variation.
  for (let i = 0; i < 2500; i += 1) {
    const x = Math.random() * 512;
    const y = Math.random() * 512;
    ctx.fillStyle = Math.random() > 0.5 ? 'rgba(255,255,255,0.04)' : 'rgba(0,0,0,0.05)';
    ctx.fillRect(x, y, 2, 2);
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(90, 90);
  tex.anisotropy = 4;
  return tex;
}

/**
 * Generates an asphalt RC runway texture with dashed centerline and thresholds.
 */
function createRunwayTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 1024;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#262b33';
  ctx.fillRect(0, 0, 256, 1024);

  // Edge stripes.
  ctx.fillStyle = '#cbd5e1';
  ctx.fillRect(10, 0, 4, 1024);
  ctx.fillRect(242, 0, 4, 1024);

  // Threshold bars.
  for (let x = 28; x < 228; x += 26) {
    ctx.fillRect(x, 24, 14, 48);
    ctx.fillRect(x, 952, 14, 48);
  }

  // Dashed centerline.
  ctx.fillStyle = '#f8fafc';
  for (let y = 100; y < 920; y += 56) {
    ctx.fillRect(124, y, 8, 30);
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.anisotropy = 4;
  return tex;
}

/**
 * Manages the Three.js scene, lighting, flying field, trails, and 4 cameras.
 */
export class WorldSceneManager {
  public readonly scene: THREE.Scene;
  public readonly camera: THREE.PerspectiveCamera;
  public readonly renderer: THREE.WebGLRenderer;

  private sunLight: THREE.DirectionalLight;
  private cameraMode: CameraMode = 'chase';
  private chaseCamPos = new THREE.Vector3(0, 36.5, 113.5);
  private orbitYaw = 0.65;
  private orbitPitch = 0.25;
  private orbitDist = 2.0;
  private isDraggingOrbit = false;

  private readonly maxTrailPts = 90;
  private leftTrailPts: THREE.Vector3[] = [];
  private rightTrailPts: THREE.Vector3[] = [];
  private leftTrailLine: THREE.Line;
  private rightTrailLine: THREE.Line;
  private trailsEnabled = true;

  private readonly pilotPos = new THREE.Vector3(-18, 1.7, 25);
  private readonly baseFovDeg = DEFAULT_LOS_OPTICS_CONFIG.baseFovDeg;
  private losOpticsEnabled = true;
  private losZoomBias = 1.0;
  private losOpticsState: LosOpticsState = {
    fovDeg: DEFAULT_LOS_OPTICS_CONFIG.baseFovDeg,
    visualScale: 1.0,
    opticalZoom: 1.0,
  };

  constructor(container: HTMLElement) {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x7dd3fc);
    this.scene.fog = new THREE.FogExp2(0xbbe6fd, 0.0011);

    const aspect = container.clientWidth / (container.clientHeight || 1);
    this.camera = new THREE.PerspectiveCamera(this.baseFovDeg, aspect, 0.05, 2200);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setSize(container.clientWidth, container.clientHeight);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    container.appendChild(this.renderer.domElement);

    // Lighting.
    const hemi = new THREE.HemisphereLight(0xe0f2fe, 0x365314, 0.85);
    this.scene.add(hemi);

    this.sunLight = new THREE.DirectionalLight(0xfffbeb, 1.5);
    this.sunLight.position.set(120, 220, 90);
    this.sunLight.castShadow = true;
    this.sunLight.shadow.mapSize.set(1024, 1024);
    this.sunLight.shadow.camera.near = 10;
    this.sunLight.shadow.camera.far = 450;
    const d = 18;
    this.sunLight.shadow.camera.left = -d;
    this.sunLight.shadow.camera.right = d;
    this.sunLight.shadow.camera.top = d;
    this.sunLight.shadow.camera.bottom = -d;
    this.scene.add(this.sunLight);
    this.scene.add(this.sunLight.target);

    this.buildEnvironment();

    // Wingtip vortex ribbon trails.
    const trailMat = new THREE.LineBasicMaterial({
      color: 0xe0f2fe,
      transparent: true,
      opacity: 0.55,
    });
    this.leftTrailLine = new THREE.Line(new THREE.BufferGeometry(), trailMat);
    this.rightTrailLine = new THREE.Line(new THREE.BufferGeometry(), trailMat);
    this.leftTrailLine.frustumCulled = false;
    this.rightTrailLine.frustumCulled = false;
    this.scene.add(this.leftTrailLine, this.rightTrailLine);

    this.bindOrbitMouse(container);
    window.addEventListener('resize', () => this.onResize(container));
  }

  private buildEnvironment(): void {
    // Grass field.
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(2400, 2400),
      new THREE.MeshStandardMaterial({ map: createGrassTexture(), roughness: 0.92 })
    );
    ground.rotation.x = -Math.PI * 0.5;
    ground.receiveShadow = true;
    this.scene.add(ground);

    // Asphalt RC runway (140 m x 12 m).
    const runway = new THREE.Mesh(
      new THREE.PlaneGeometry(12, 140),
      new THREE.MeshStandardMaterial({ map: createRunwayTexture(), roughness: 0.85 })
    );
    runway.rotation.x = -Math.PI * 0.5;
    runway.position.set(0, 0.02, 0);
    runway.receiveShadow = true;
    this.scene.add(runway);

    // Pilot flight-line station & windsock pole.
    const pilotStand = new THREE.Mesh(
      new THREE.BoxGeometry(4, 0.15, 8),
      new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.8 })
    );
    pilotStand.position.set(this.pilotPos.x, 0.075, this.pilotPos.z);
    this.scene.add(pilotStand);

    const pole = new THREE.Mesh(
      new THREE.CylinderGeometry(0.08, 0.08, 5, 8),
      new THREE.MeshStandardMaterial({ color: 0xe2e8f0 })
    );
    pole.position.set(-14, 2.5, -10);
    const sock = new THREE.Mesh(
      new THREE.ConeGeometry(0.35, 1.8, 10),
      new THREE.MeshStandardMaterial({ color: 0xf97316 })
    );
    sock.rotation.z = Math.PI * 0.5;
    sock.position.set(-13.1, 4.7, -10);
    this.scene.add(pole, sock);

    // Perimeter low-poly tree line for depth and altitude cues.
    const trunkMat = new THREE.MeshStandardMaterial({ color: 0x78350f, roughness: 0.9 });
    const leafMat = new THREE.MeshStandardMaterial({ color: 0x166534, roughness: 0.85 });
    const treePositions = [
      [-85, -120], [-110, -40], [-95, 60], [-120, 150],
      [90, -140], [105, -20], [85, 80], [115, 160],
      [-40, -210], [45, -220], [-55, 220], [50, 210],
    ];
    for (const [tx, tz] of treePositions) {
      const trunk = new THREE.Mesh(new THREE.CylinderGeometry(0.7, 1.0, 5, 7), trunkMat);
      trunk.position.set(tx, 2.5, tz);
      const canopy = new THREE.Mesh(new THREE.ConeGeometry(5.5, 14, 8), leafMat);
      canopy.position.set(tx, 10.5, tz);
      this.scene.add(trunk, canopy);
    }

    // Six sky-gate rings arranged in a gentle oval pattern around the runway.
    const gateMat = new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      emissive: 0x0284c7,
      emissiveIntensity: 0.35,
      roughness: 0.3,
    });
    const gates: Array<[number, number, number, number]> = [
      [0, 35, 30, 0],
      [0, 38, -70, 0],
      [60, 42, -130, Math.PI * 0.45],
      [110, 40, -30, Math.PI * 0.95],
      [75, 36, 95, Math.PI * 1.35],
      [0, 32, 130, 0],
    ];
    for (const [gx, gy, gz, rotY] of gates) {
      const ring = new THREE.Mesh(new THREE.TorusGeometry(6.5, 0.28, 10, 32), gateMat);
      ring.position.set(gx, gy, gz);
      ring.rotation.y = rotY;
      this.scene.add(ring);
    }
  }

  private bindOrbitMouse(container: HTMLElement): void {
    container.addEventListener('mousedown', (e) => {
      if (this.cameraMode === 'orbit' && e.button === 0) {
        this.isDraggingOrbit = true;
      }
    });
    window.addEventListener('mouseup', () => {
      this.isDraggingOrbit = false;
    });
    window.addEventListener('mousemove', (e) => {
      if (this.isDraggingOrbit && this.cameraMode === 'orbit') {
        this.orbitYaw -= e.movementX * 0.008;
        this.orbitPitch = Math.max(-0.6, Math.min(1.1, this.orbitPitch + e.movementY * 0.008));
      }
    });
    container.addEventListener(
      'wheel',
      (e) => {
        if (this.cameraMode === 'orbit') {
          this.orbitDist = Math.max(0.8, Math.min(6.0, this.orbitDist + e.deltaY * 0.002));
        } else if (this.cameraMode === 'los' && this.losOpticsEnabled) {
          // Allow subtle pilot zoom trim in LOS mode via scroll wheel.
          this.losZoomBias = Math.max(0.65, Math.min(1.8, this.losZoomBias - e.deltaY * 0.0008));
        }
      },
      { passive: true }
    );
  }

  public setCameraMode(mode: CameraMode): void {
    this.cameraMode = mode;
    if (mode !== 'los') {
      this.resetLosOptics();
    }
  }

  public getCameraMode(): CameraMode {
    return this.cameraMode;
  }

  /**
   * Enables or disables non-linear LOS auto-zoom and visual acuity scaling.
   */
  public setLosOpticsEnabled(enabled: boolean): void {
    this.losOpticsEnabled = enabled;
  }

  /**
   * Updates LOS camera FOV and returns the current visual acuity scale multiplier
   * for the aircraft mesh. Returns 1.0 in all non-LOS camera modes.
   */
  public stepLosOptics(aircraftPos: THREE.Vector3, dt: number): number {
    if (this.cameraMode !== 'los') {
      if (Math.abs(this.camera.fov - this.baseFovDeg) > 0.01) {
        this.resetLosOptics();
      }
      return 1.0;
    }

    const distM = this.pilotPos.distanceTo(aircraftPos);
    const target = this.losOpticsEnabled
      ? evaluateLosOptics(distM, this.losZoomBias)
      : { fovDeg: this.baseFovDeg, visualScale: 1.0, opticalZoom: 1.0 };

    dampLosOpticsState(this.losOpticsState, target, dt);

    if (Math.abs(this.camera.fov - this.losOpticsState.fovDeg) > 0.01) {
      this.camera.fov = this.losOpticsState.fovDeg;
      this.camera.updateProjectionMatrix();
    }
    return this.losOpticsState.visualScale;
  }

  private resetLosOptics(): void {
    this.losOpticsState.fovDeg = this.baseFovDeg;
    this.losOpticsState.visualScale = 1.0;
    this.losOpticsState.opticalZoom = 1.0;
    if (Math.abs(this.camera.fov - this.baseFovDeg) > 0.01) {
      this.camera.fov = this.baseFovDeg;
      this.camera.updateProjectionMatrix();
    }
  }

  public setTrailsEnabled(enabled: boolean): void {
    this.trailsEnabled = enabled;
    this.leftTrailLine.visible = enabled;
    this.rightTrailLine.visible = enabled;
  }

  public clearTrails(): void {
    this.leftTrailPts = [];
    this.rightTrailPts = [];
    this.leftTrailLine.geometry.setFromPoints([]);
    this.rightTrailLine.geometry.setFromPoints([]);
  }

  public update(
    aircraftPos: THREE.Vector3,
    aircraftQuat: THREE.Quaternion,
    leftTipWorld: THREE.Vector3,
    rightTipWorld: THREE.Vector3,
    dt: number
  ): void {
    // Keep shadow camera centered around the aircraft.
    this.sunLight.position.set(aircraftPos.x + 60, aircraftPos.y + 110, aircraftPos.z + 45);
    this.sunLight.target.position.copy(aircraftPos);
    this.sunLight.target.updateMatrixWorld();

    // Update wingtip trails.
    if (this.trailsEnabled) {
      this.leftTrailPts.push(leftTipWorld.clone());
      this.rightTrailPts.push(rightTipWorld.clone());
      if (this.leftTrailPts.length > this.maxTrailPts) this.leftTrailPts.shift();
      if (this.rightTrailPts.length > this.maxTrailPts) this.rightTrailPts.shift();
      this.leftTrailLine.geometry.setFromPoints(this.leftTrailPts);
      this.rightTrailLine.geometry.setFromPoints(this.rightTrailPts);
    }

    // Update active camera rig.
    if (this.cameraMode === 'chase') {
      const idealOffset = new THREE.Vector3(0, 0.72, 2.35).applyQuaternion(aircraftQuat);
      const targetPos = aircraftPos.clone().add(idealOffset);
      targetPos.y = Math.max(0.4, targetPos.y);
      this.chaseCamPos.lerp(targetPos, Math.min(1, dt * 8.5));
      this.camera.position.copy(this.chaseCamPos);
      const lookAhead = new THREE.Vector3(0, 0.1, -2.5).applyQuaternion(aircraftQuat).add(aircraftPos);
      this.camera.lookAt(lookAhead);
    } else if (this.cameraMode === 'fpv') {
      const camWorld = new THREE.Vector3(0, 0.03, -0.22).applyQuaternion(aircraftQuat).add(aircraftPos);
      const lookWorld = new THREE.Vector3(0, 0.0, -12.0).applyQuaternion(aircraftQuat).add(aircraftPos);
      const upWorld = new THREE.Vector3(0, 1, 0).applyQuaternion(aircraftQuat);
      this.camera.position.copy(camWorld);
      this.camera.up.copy(upWorld);
      this.camera.lookAt(lookWorld);
    } else if (this.cameraMode === 'los') {
      this.camera.up.set(0, 1, 0);
      this.camera.position.copy(this.pilotPos);
      this.camera.lookAt(aircraftPos);
    } else {
      this.camera.up.set(0, 1, 0);
      const ox = this.orbitDist * Math.cos(this.orbitPitch) * Math.sin(this.orbitYaw);
      const oy = this.orbitDist * Math.sin(this.orbitPitch);
      const oz = this.orbitDist * Math.cos(this.orbitPitch) * Math.cos(this.orbitYaw);
      this.camera.position.set(aircraftPos.x + ox, Math.max(0.25, aircraftPos.y + oy), aircraftPos.z + oz);
      this.camera.lookAt(aircraftPos);
    }

    if (this.cameraMode !== 'fpv') {
      this.camera.up.set(0, 1, 0);
    }
    this.renderer.render(this.scene, this.camera);
  }

  public renderFrame(): void {
    this.renderer.render(this.scene, this.camera);
  }

  public onResize(container: HTMLElement): void {
    const w = container.clientWidth;
    const h = container.clientHeight || 1;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }
}
