/**
 * Three.js product turntable viewport for Step 1 (Wing Design).
 * Renders the live HeeWing T1-S + parametric Daedalus Thread wing with
 * Apple-style studio lighting and Light/Dark monochrome backdrop sync.
 */

import * as THREE from 'three';
import { AircraftMeshBuilder } from '../sim/aircraftMesh';
import type { AeroModel, WingConfig } from '../sim/t1sSpecs';

/**
 * Interactive 3D studio turntable for inspecting the designed wing.
 */
export class DesignTurntable {
  private container: HTMLElement;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private renderer: THREE.WebGLRenderer;
  private aircraft: AircraftMeshBuilder;
  private floorDisc: THREE.Mesh;
  private floorRing: THREE.LineLoop;

  private yaw = 2.45;
  private pitch = 0.32;
  private distance = 1.28;
  private isDragging = false;
  private active = false;
  private rafId: number | null = null;

  constructor(container: HTMLElement) {
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xf5f5f7);

    const w = Math.max(1, container.clientWidth);
    const h = Math.max(1, container.clientHeight);
    this.camera = new THREE.PerspectiveCamera(40, w / h, 0.05, 50);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    container.appendChild(this.renderer.domElement);

    // Studio 3-point lighting.
    const hemi = new THREE.HemisphereLight(0xffffff, 0xd4d4d8, 0.95);
    this.scene.add(hemi);

    const key = new THREE.DirectionalLight(0xffffff, 1.4);
    key.position.set(1.8, 2.8, 1.6);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    key.shadow.camera.near = 0.2;
    key.shadow.camera.far = 10;
    const d = 1.1;
    key.shadow.camera.left = -d;
    key.shadow.camera.right = d;
    key.shadow.camera.top = d;
    key.shadow.camera.bottom = -d;
    this.scene.add(key);

    const rim = new THREE.DirectionalLight(0xffffff, 0.5);
    rim.position.set(-2.0, 1.2, -1.8);
    this.scene.add(rim);

    // Subtle circular studio pedestal disc.
    this.floorDisc = new THREE.Mesh(
      new THREE.CircleGeometry(0.75, 64),
      new THREE.MeshStandardMaterial({ color: 0xebebf0, roughness: 0.95, metalness: 0.0 })
    );
    this.floorDisc.rotation.x = -Math.PI * 0.5;
    this.floorDisc.position.y = -0.14;
    this.floorDisc.receiveShadow = true;
    this.scene.add(this.floorDisc);

    const ringPts: THREE.Vector3[] = [];
    for (let i = 0; i < 64; i += 1) {
      const a = (i / 64) * Math.PI * 2;
      ringPts.push(new THREE.Vector3(Math.cos(a) * 0.75, -0.139, Math.sin(a) * 0.75));
    }
    this.floorRing = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(ringPts),
      new THREE.LineBasicMaterial({ color: 0x86868b, transparent: true, opacity: 0.35 })
    );
    this.scene.add(this.floorRing);

    this.aircraft = new AircraftMeshBuilder();
    this.scene.add(this.aircraft.rootGroup);

    this.bindEvents();
  }

  private bindEvents(): void {
    this.container.style.touchAction = 'none';
    this.container.addEventListener('mousedown', (e) => {
      if (e.button === 0) this.isDragging = true;
    });
    window.addEventListener('mouseup', () => {
      this.isDragging = false;
    });
    window.addEventListener('mousemove', (e) => {
      if (!this.isDragging || !this.active) return;
      this.yaw -= e.movementX * 0.008;
      this.pitch = Math.max(-0.2, Math.min(1.35, this.pitch + e.movementY * 0.007));
    });

    let lastTouch: { x: number; y: number } | null = null;
    this.container.addEventListener(
      'touchstart',
      (e) => {
        if (e.touches.length === 1) {
          lastTouch = { x: e.touches[0].clientX, y: e.touches[0].clientY };
        }
      },
      { passive: true }
    );
    this.container.addEventListener(
      'touchmove',
      (e) => {
        if (!this.active || !lastTouch || e.touches.length !== 1) return;
        e.preventDefault();
        const tx = e.touches[0].clientX;
        const ty = e.touches[0].clientY;
        this.yaw -= (tx - lastTouch.x) * 0.01;
        this.pitch = Math.max(-0.2, Math.min(1.35, this.pitch + (ty - lastTouch.y) * 0.009));
        lastTouch = { x: tx, y: ty };
      },
      { passive: false }
    );
    this.container.addEventListener('touchend', () => {
      lastTouch = null;
    });
    this.container.addEventListener(
      'wheel',
      (e) => {
        if (!this.active) return;
        this.distance = Math.max(0.42, Math.min(2.6, this.distance + e.deltaY * 0.001));
      },
      { passive: true }
    );
    window.addEventListener('resize', () => this.onResize());
  }

  public updateWing(wingConfig: WingConfig, aeroModel: AeroModel): void {
    this.aircraft.rebuild(wingConfig, aeroModel);
    if (this.active) {
      this.renderOnce();
    }
  }

  public setTheme(isDark: boolean): void {
    this.scene.background = new THREE.Color(isDark ? 0x0a0a0c : 0xf5f5f7);
    const discMat = this.floorDisc.material as THREE.MeshStandardMaterial;
    discMat.color.setHex(isDark ? 0x161618 : 0xebebf0);
    if (this.active) {
      this.renderOnce();
    }
  }

  public setActive(active: boolean): void {
    this.active = active;
    if (active) {
      this.onResize();
      if (this.rafId === null) {
        this.loop();
      }
    } else if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
  }

  public onResize(): void {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    if (w <= 0 || h <= 0) return;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  private renderOnce(): void {
    if (!this.isDragging) {
      this.yaw += 0.0022;
    }
    const cx = this.distance * Math.cos(this.pitch) * Math.sin(this.yaw);
    const cy = this.distance * Math.sin(this.pitch);
    const cz = this.distance * Math.cos(this.pitch) * Math.cos(this.yaw);
    this.camera.position.set(cx, cy, cz);
    this.camera.lookAt(0, 0, 0.05);
    this.renderer.render(this.scene, this.camera);
  }

  private loop(): void {
    if (!this.active) {
      this.rafId = null;
      return;
    }
    this.renderOnce();
    this.rafId = requestAnimationFrame(() => this.loop());
  }
}
