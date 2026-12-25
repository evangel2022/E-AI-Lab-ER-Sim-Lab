import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { GLTFLoader, type GLTF } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { RGBELoader } from 'three/examples/jsm/loaders/RGBELoader.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import type {
  AuxiliarySpec,
  CameraSpec,
  EnvItemSpec,
  GeomSpec,
  LoadProgress,
  PropSpec,
  RobotSpec,
  ScenarioManifest,
  SceneEventHandlers,
  SimState,
  Vec3,
} from '../types';
import { resolveCameras } from '../lib/cameras';
import { clamp, easeInOutCubic, lerp } from '../lib/format';
import { resolveAuxiliary } from '../lib/manifest';
import {
  applyEnvShadows,
  buildFittedBoxInstance,
  buildGroundedInstance,
} from './normalize';
import { createContactShadow, createStage, type Stage } from './stage';

interface RobotRig {
  id: string;
  root: THREE.Group;
  bodies: Map<string, THREE.Group>;
  rootBodyName: string | null;
  shadow: THREE.Mesh | null;
}

interface PropRig {
  id: string;
  group: THREE.Group;
  kind: 'sphere' | 'box' | 'gltf-box' | 'gltf-model';
}

interface CameraTween {
  start: number;
  duration: number;
  fromPos: THREE.Vector3;
  toPos: THREE.Vector3;
  fromTarget: THREE.Vector3;
  toTarget: THREE.Vector3;
  fromFov: number;
  toFov: number;
}

const ACCENT = '#ff7a1a';
const DEFAULT_BG = '#0b0e13';
const DEFAULT_FLOOR = '#252a31';
const DEFAULT_GRID = '#3b4450';

function isFiniteNumber(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

function isPose(value: unknown): value is number[] {
  if (!Array.isArray(value) || value.length < 7) return false;
  for (let i = 0; i < 7; i += 1) {
    if (!isFiniteNumber(value[i])) return false;
  }
  return true;
}

function errorText(error: unknown): string {
  if (error instanceof Error) return error.message;
  if (typeof error === 'string') return error;
  if (error && typeof error === 'object') {
    const record = error as { message?: unknown; type?: unknown; target?: unknown };
    if (typeof record.message === 'string' && record.message) return record.message;
    if (record.type) return `load error (${String(record.type)})`;
  }
  return 'unknown error';
}

function shortUrl(url: string | undefined): string {
  if (!url) return 'mesh';
  const parts = url.split('/');
  return parts.slice(-2).join('/');
}

function normalizeVec3(value: unknown, fallback: Vec3): Vec3 {
  if (Array.isArray(value) && value.length >= 3) {
    const x = value[0];
    const y = value[1];
    const z = value[2];
    if (isFiniteNumber(x) && isFiniteNumber(y) && isFiniteNumber(z)) return [x, y, z];
  }
  return fallback;
}

function resolveBoxSize(prop: PropSpec): Vec3 {
  const record = prop as Record<string, unknown>;
  const candidate =
    record.size ?? record.dimensions ?? record.extents ?? record.box_size ?? record.half_size;
  const parsed = normalizeVec3(candidate, [0, 0, 0]);
  if (parsed[0] > 0 && parsed[1] > 0 && parsed[2] > 0) return parsed;
  const half = normalizeVec3(record.half_extents, [0, 0, 0]);
  if (half[0] > 0 && half[1] > 0 && half[2] > 0) return [half[0] * 2, half[1] * 2, half[2] * 2];
  const w = record.width;
  const h = record.height;
  const d = record.depth;
  if (isFiniteNumber(w) && isFiniteNumber(h) && isFiniteNumber(d) && w > 0 && h > 0 && d > 0) {
    return [w, h, d];
  }
  return [0.42, 0.34, 0.48];
}

function pickRootBody(robot: RobotSpec): string | null {
  const names = (robot.visual?.bodies ?? []).map((body) => body.name).filter(Boolean);
  const suffixes = ['pelvis', 'base_link', 'floating_base_link', 'base', 'root', 'torso', 'trunk'];
  for (const suffix of suffixes) {
    const hit = names.find((name) => name.toLowerCase().endsWith(suffix));
    if (hit) return hit;
  }
  return names[0] ?? null;
}

/** Robot STL vertices are MuJoCo z-up; the manifest flags the required rotation. */
function shouldRotateStl(robot: RobotSpec): boolean {
  const axes = robot.visual?.mesh_axes;
  const transform = robot.visual?.mesh_transform ?? '';
  if (axes === 'y_up') return false;
  if (/none/i.test(transform)) return false;
  if (axes === 'mujoco_z_up') return true;
  return /rotatex/i.test(transform) || axes === undefined;
}

function tuneGltfMaterials(root: THREE.Object3D): void {
  root.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (!mesh.isMesh) return;
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    for (const material of materials) {
      if (!material) continue;
      const standard = material as THREE.MeshStandardMaterial;
      if ('envMapIntensity' in standard) standard.envMapIntensity = 0.92;
      const record = standard as unknown as Record<string, unknown>;
      for (const key of ['map', 'emissiveMap', 'normalMap', 'roughnessMap', 'metalnessMap', 'aoMap']) {
        const candidate = record[key];
        if (candidate && (candidate as THREE.Texture).isTexture) {
          const texture = candidate as THREE.Texture;
          if ((key === 'map' || key === 'emissiveMap') && texture.colorSpace !== THREE.SRGBColorSpace) {
            texture.colorSpace = THREE.SRGBColorSpace;
          }
          texture.anisotropy = Math.max(texture.anisotropy, 8);
        }
      }
    }
  });
}

function disposeObjectResources(root: THREE.Object3D): void {
  const geometries = new Set<THREE.BufferGeometry>();
  const materials = new Set<THREE.Material>();
  const textures = new Set<THREE.Texture>();

  root.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (mesh.geometry) geometries.add(mesh.geometry);
    const raw = (mesh as unknown as { material?: THREE.Material | THREE.Material[] }).material;
    if (!raw) return;
    const list = Array.isArray(raw) ? raw : [raw];
    for (const material of list) {
      if (!material) continue;
      materials.add(material);
      const record = material as unknown as Record<string, unknown>;
      for (const key of Object.keys(record)) {
        const candidate = record[key];
        if (candidate && (candidate as THREE.Texture).isTexture) {
          textures.add(candidate as THREE.Texture);
        }
      }
    }
  });

  for (const texture of textures) texture.dispose();
  for (const material of materials) material.dispose();
  for (const geometry of geometries) geometry.dispose();
}

function makeInitialProgress(manifest: ScenarioManifest): LoadProgress {
  const robotTotal = (manifest.robots ?? []).reduce(
    (sum, robot) =>
      sum + (robot.visual?.bodies ?? []).reduce((inner, body) => inner + (body.geoms?.length ?? 0), 0),
    0,
  );
  const envTotal = manifest.environment?.items?.length ?? 0;
  const propsTotal = manifest.props?.length ?? 0;
  return {
    scenario: manifest.id,
    hdri: manifest.environment?.hdri_url ? 'loading' : 'ready',
    robotsDone: 0,
    robotTotal,
    robotFailed: 0,
    envDone: 0,
    envTotal,
    envFailed: 0,
    propsReady: 0,
    propsTotal,
    propsDone: 0,
    auxiliaryBuilt: 0,
    robotGroups: 0,
    robotGeoms: 0,
    envObjects: 0,
    propObjects: 0,
    meshCount: 0,
    finalized: false,
  };
}

/**
 * Imperative Three.js world for one ER-Sim Lab canvas.
 *
 * Lifecycle: one renderer/camera/controls for the canvas lifetime; each scenario
 * load disposes the previous scene graph + GPU resources, rebuilds the stage, lights,
 * HDRI, robot STL rigs, environment glTF instances, props and auxiliary geometry.
 * Robot and prop transforms are only ever written from the latest WebSocket state.
 */
export class SceneManager {
  private readonly container: HTMLElement;
  private readonly events: SceneEventHandlers;
  private readonly getLatestState: () => SimState | null;
  private readonly getReducedMotion: () => boolean;

  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly camera: THREE.PerspectiveCamera;
  private readonly controls: OrbitControls;
  private readonly resizeObserver: ResizeObserver;

  private world: THREE.Group | null = null;
  private stage: Stage | null = null;
  private manifestId = '';
  private cameras: CameraSpec[] = [];
  private robotRigs: RobotRig[] = [];
  private propRigs: PropRig[] = [];
  private dynamicTargetRig: THREE.Group | null = null;
  private lastAppliedState: SimState | null = null;

  private loadEpoch = 0;
  private disposed = false;
  private raf = 0;
  private tween: CameraTween | null = null;
  private scratchTarget = new THREE.Vector3();
  private contextLost = false;

  private geometryCache = new Map<string, Promise<THREE.BufferGeometry>>();
  private gltfCache = new Map<string, Promise<GLTF>>();
  private robotMaterials = new Map<string, THREE.MeshStandardMaterial>();
  private envSources: THREE.Object3D[] = [];
  private envTarget: THREE.WebGLRenderTarget | null = null;

  constructor(
    container: HTMLElement,
    events: SceneEventHandlers,
    getLatestState: () => SimState | null,
    getReducedMotion: () => boolean,
  ) {
    this.container = container;
    this.events = events;
    this.getLatestState = getLatestState;
    this.getReducedMotion = getReducedMotion;

    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      alpha: false,
      powerPreference: 'high-performance',
      stencil: false,
    });
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.04;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.setClearColor(new THREE.Color(DEFAULT_BG), 1);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));

    const canvas = this.renderer.domElement;
    canvas.classList.add('ersim-canvas');
    canvas.setAttribute('role', 'img');
    canvas.setAttribute('aria-label', 'Live 3D view of the ER-Sim Lab physics scene');
    canvas.style.display = 'block';
    canvas.style.width = '100%';
    canvas.style.height = '100%';
    canvas.style.touchAction = 'none';
    this.container.appendChild(canvas);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(DEFAULT_BG);
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 160);
    this.camera.position.set(4.4, 2.5, 5.2);

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.075;
    this.controls.rotateSpeed = 0.62;
    this.controls.zoomSpeed = 0.85;
    this.controls.panSpeed = 0.72;
    this.controls.screenSpacePanning = true;
    this.controls.minDistance = 1.1;
    this.controls.maxDistance = 14.5;
    this.controls.minPolarAngle = 0.1;
    this.controls.maxPolarAngle = Math.PI * 0.492;
    this.controls.target.set(0.4, 0.9, 0);
    this.controls.update();

    // Grabbing the view during a preset tween hands control straight back to the user.
    this.controls.addEventListener('start', () => {
      this.tween = null;
    });

    canvas.addEventListener('webglcontextlost', this.handleContextLost, false);
    canvas.addEventListener('webglcontextrestored', this.handleContextRestored, false);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(this.container);
    window.addEventListener('resize', this.resize);
    this.resize();

    this.raf = requestAnimationFrame(this.frame);
  }

  // ---------------------------------------------------------------- lifecycle

  /**
   * Tear down the old world and build the new scenario. Safe to call repeatedly;
   * late async loads from a previous epoch are discarded and disposed.
   */
  loadScenario(manifest: ScenarioManifest, initialCameraId?: string): void {
    if (this.disposed) return;
    this.loadEpoch += 1;
    const epoch = this.loadEpoch;
    console.info(`[SceneManager] loadScenario epoch=${epoch} id=${manifest.id}`);

    this.disposeWorld();

    this.manifestId = manifest.id;
    this.cameras = resolveCameras(manifest);

    const background = manifest.environment?.background || DEFAULT_BG;
    this.scene.background = new THREE.Color(background);
    this.scene.fog = new THREE.Fog(background, 13, 44);
    this.scene.environment = null;
    this.scene.environmentIntensity = 1;

    const world = new THREE.Group();
    world.name = `world:${manifest.id}`;
    this.world = world;
    this.scene.add(world);

    const progress = makeInitialProgress(manifest);
    this.emitProgress(progress);

    this.buildStageAndLights(manifest);

    const cameraId = initialCameraId ?? this.cameras[0]?.id ?? 'overview';
    this.setCameraPreset(cameraId, true);

    void this.populateWorld(manifest, epoch, progress);
  }

  /** Drop the current scenario world immediately (used when switching or refetching). */
  clearScenario(): void {
    if (this.disposed) return;
    this.loadEpoch += 1;
    console.info(`[SceneManager] clearScenario -> epoch=${this.loadEpoch}`);
    this.disposeWorld();
    this.manifestId = '';
    this.cameras = [];
    this.scene.fog = null;
    this.scene.background = new THREE.Color(DEFAULT_BG);
    this.scene.environment = null;
  }

  setCameraPreset(id: string, immediate = false): void {
    const preset = this.cameras.find((camera) => camera.id === id) ?? this.cameras[0];
    if (!preset) return;
    const targetArray = preset.target ?? [0.4, 0.9, 0];
    const toPos = new THREE.Vector3(preset.position[0], preset.position[1], preset.position[2]);
    const toTarget = new THREE.Vector3(targetArray[0], targetArray[1], targetArray[2]);
    const toFov = preset.fov ?? 40;

    if (immediate || this.getReducedMotion()) {
      this.tween = null;
      this.camera.position.copy(toPos);
      this.controls.target.copy(toTarget);
      this.camera.fov = toFov;
      this.camera.updateProjectionMatrix();
      this.camera.lookAt(toTarget);
      this.controls.update();
      return;
    }

    this.tween = {
      start: performance.now(),
      duration: 900,
      fromPos: this.camera.position.clone(),
      toPos,
      fromTarget: this.controls.target.clone(),
      toTarget,
      fromFov: this.camera.fov,
      toFov,
    };
  }

  // Arrow field: used as window resize listener, so `this` must stay bound.
  resize = (): void => {
    if (this.disposed) return;
    const width = Math.max(1, this.container.clientWidth || window.innerWidth);
    const height = Math.max(1, this.container.clientHeight || window.innerHeight);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  };

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    console.info(`[SceneManager] dispose epoch=${this.loadEpoch}`);
    cancelAnimationFrame(this.raf);
    this.resizeObserver.disconnect();
    window.removeEventListener('resize', this.resize);
    const canvas = this.renderer.domElement;
    canvas.removeEventListener('webglcontextlost', this.handleContextLost, false);
    canvas.removeEventListener('webglcontextrestored', this.handleContextRestored, false);
    this.controls.dispose();
    this.disposeWorld();
    this.renderer.dispose();
    try {
      this.renderer.forceContextLoss();
    } catch {
      /* context may already be gone */
    }
    canvas.remove();
  }

  // ------------------------------------------------------------- world build

  private emitProgress(progress: LoadProgress): void {
    this.events.onProgress({ ...progress });
  }

  private isCurrent(epoch: number): boolean {
    return !this.disposed && epoch === this.loadEpoch;
  }

  private disposeWorld(): void {
    this.tween = null;
    this.lastAppliedState = null;

    if (this.world) {
      disposeObjectResources(this.world);
      this.world.removeFromParent();
      this.world.clear();
      this.world = null;
    }
    for (const source of this.envSources) disposeObjectResources(source);
    this.envSources = [];

    if (this.envTarget) {
      this.envTarget.dispose();
      this.envTarget = null;
    }
    this.scene.environment = null;

    this.stage = null;
    this.robotRigs = [];
    this.propRigs = [];
    this.dynamicTargetRig = null;
    this.geometryCache.clear();
    this.gltfCache.clear();
    this.robotMaterials.clear();
  }

  private buildStageAndLights(manifest: ScenarioManifest): void {
    const world = this.world;
    if (!world) return;
    const environment = manifest.environment;
    const floorSize: [number, number] = environment?.floor?.size?.length
      ? [environment.floor.size[0] ?? 18, environment.floor.size[1] ?? 18]
      : [18, 18];

    const stage = createStage({
      floorColor: environment?.floor?.color || DEFAULT_FLOOR,
      gridColor: environment?.floor?.grid_color || DEFAULT_GRID,
      background: environment?.background || DEFAULT_BG,
      floorSize,
      stageIndex: manifest.index ?? '01',
      gridOpacity:
        typeof environment?.floor?.grid_opacity === 'number' && Number.isFinite(environment.floor.grid_opacity)
          ? clamp(0.35 + environment.floor.grid_opacity * 2.8, 0.3, 0.95)
          : 0.8,
    });
    this.stage = stage;
    world.add(stage.group);

    // Analytic lighting always exists so a missing HDRI never leaves the lab black.
    const hemi = new THREE.HemisphereLight('#dfe9ff', '#2c241c', 0.42);
    hemi.name = 'lab-hemi';
    world.add(hemi);

    const key = new THREE.DirectionalLight('#fff1de', 2.55);
    key.name = 'lab-key';
    key.position.set(4.6, 8.6, 5.2);
    key.target.position.set(0.2, 0.65, 0);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.left = -7.4;
    key.shadow.camera.right = 7.4;
    key.shadow.camera.top = 7.4;
    key.shadow.camera.bottom = -7.4;
    key.shadow.camera.near = 0.5;
    key.shadow.camera.far = 32;
    key.shadow.bias = -0.00035;
    key.shadow.normalBias = 0.035;
    key.shadow.radius = 3;
    world.add(key);
    world.add(key.target);

    const fill = new THREE.DirectionalLight('#a9c8ff', 0.62);
    fill.name = 'lab-fill';
    fill.position.set(-6.4, 4.8, 3.1);
    fill.target.position.set(0.2, 0.8, 0);
    world.add(fill);
    world.add(fill.target);

    const rim = new THREE.DirectionalLight('#ffb279', 0.85);
    rim.name = 'lab-rim';
    rim.position.set(-3.2, 3.4, -6.4);
    rim.target.position.set(0.2, 0.9, 0);
    world.add(rim);
    world.add(rim.target);
  }

  private async populateWorld(
    manifest: ScenarioManifest,
    epoch: number,
    progress: LoadProgress,
  ): Promise<void> {
    const tasks: Promise<void>[] = [];
    const hdriUrl = manifest.environment?.hdri_url;
    if (hdriUrl) {
      tasks.push(
        this.loadHdri(hdriUrl, epoch, progress, manifest.environment?.environment_intensity),
      );
    }
    tasks.push(this.loadRobots(manifest, epoch, progress));
    tasks.push(this.loadEnvironment(manifest, epoch, progress));
    tasks.push(this.loadProps(manifest, epoch, progress));
    tasks.push(this.loadAuxiliary(manifest, epoch, progress));

    const results = await Promise.allSettled(tasks);
    console.info(`[SceneManager] populateWorld allSettled epoch=${epoch} now=${this.loadEpoch} disposed=${this.disposed} statuses=${results.map((r) => r.status).join(',')}`);
    if (!this.isCurrent(epoch)) return;
    progress.finalized = true;
    progress.meshCount = progress.robotGroups + progress.envObjects;
    this.emitProgress(progress);
    console.info(`[SceneManager] populated finalized epoch=${epoch}`);
  }

  private async loadHdri(
    url: string,
    epoch: number,
    progress: LoadProgress,
    environmentIntensity?: number,
  ): Promise<void> {
    try {
      const hdrTexture = await new RGBELoader().loadAsync(url);
      if (!this.isCurrent(epoch)) {
        hdrTexture.dispose();
        return;
      }
      const pmrem = new PMREMGeneratorSafe(this.renderer);
      const target = pmrem.fromEquirectangular(hdrTexture);
      hdrTexture.dispose();
      pmrem.dispose();
      if (!this.isCurrent(epoch)) {
        target.dispose();
        return;
      }
      this.envTarget = target;
      this.scene.environment = target.texture;
      this.scene.environmentIntensity =
        typeof environmentIntensity === 'number' && Number.isFinite(environmentIntensity)
          ? clamp(environmentIntensity, 0.2, 2)
          : 0.8;
      progress.hdri = 'ready';
    } catch (error) {
      if (!this.isCurrent(epoch)) return;
      progress.hdri = 'error';
      this.events.onError(
        `HDRI unavailable (${shortUrl(url)}) — analytic lab lights in use · ${errorText(error)}`,
      );
    } finally {
      if (this.isCurrent(epoch)) this.emitProgress(progress);
    }
  }

  private shouldRotateStl(robot: RobotSpec): boolean {
    return shouldRotateStl(robot);
  }

  private async loadStlGeometry(url: string, rotate: boolean, epoch: number): Promise<THREE.BufferGeometry> {
    const key = `${rotate ? 'zup' : 'yup'}::${url}`;
    const cached = this.geometryCache.get(key);
    if (cached) return cached;

    const promise = (async () => {
      const geometry = await new STLLoader().loadAsync(url);
      // MuJoCo z-up STL → Three.js y-up, applied exactly once before caching/reuse.
      if (rotate) geometry.rotateX(-Math.PI / 2);
      geometry.computeBoundingBox();
      geometry.computeBoundingSphere();
      if (epoch !== this.loadEpoch) geometry.dispose();
      return geometry;
    })();
    this.geometryCache.set(key, promise);
    return promise;
  }

  private getRobotMaterial(rgba: unknown): THREE.MeshStandardMaterial {
    const safe: [number, number, number, number] =
      Array.isArray(rgba) && rgba.length >= 4
        ? [
            clamp(Number(rgba[0]) || 0, 0, 1),
            clamp(Number(rgba[1]) || 0, 0, 1),
            clamp(Number(rgba[2]) || 0, 0, 1),
            clamp(Number(rgba[3]) || 0, 0, 1),
          ]
        : [0.82, 0.84, 0.87, 1];
    const key = safe.map((channel) => channel.toFixed(3)).join(',');
    const existing = this.robotMaterials.get(key);
    if (existing) return existing;

    const alpha = safe[3];
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color().setRGB(safe[0], safe[1], safe[2], THREE.SRGBColorSpace),
      roughness: 0.46,
      metalness: 0.32,
      side: THREE.DoubleSide, // negative visual scales flip winding; keep both faces lit
      transparent: alpha < 0.999,
      opacity: alpha,
      depthWrite: alpha >= 0.999,
      envMapIntensity: 1.05,
    });
    material.name = `robot-rgba(${key})`;
    this.robotMaterials.set(key, material);
    return material;
  }

  private async loadRobots(manifest: ScenarioManifest, epoch: number, progress: LoadProgress): Promise<void> {
    const world = this.world;
    if (!world) return;
    const tasks: Promise<void>[] = [];

    for (const robot of manifest.robots ?? []) {
      const root = new THREE.Group();
      root.name = `robot:${robot.id}`;
      root.visible = false;
      world.add(root);

      const rig: RobotRig = {
        id: robot.id,
        root,
        bodies: new Map(),
        rootBodyName: pickRootBody(robot),
        shadow: null,
      };
      const rotate = this.shouldRotateStl(robot);

      for (const body of robot.visual?.bodies ?? []) {
        if (!body || typeof body.name !== 'string') continue;
        const group = new THREE.Group();
        group.name = body.name;
        group.visible = false;
        root.add(group);
        rig.bodies.set(body.name, group);

        for (const geom of body.geoms ?? []) {
          if (!geom?.mesh_url) continue;
          tasks.push(
            (async () => {
              try {
                const geometry = await this.loadStlGeometry(geom.mesh_url, rotate, epoch);
                if (!this.isCurrent(epoch)) return;
                const material = this.getRobotMaterial(geom.rgba);
                const mesh = new THREE.Mesh(geometry, material);
                mesh.name = `${body.name}::geom`;
                mesh.castShadow = true;
                mesh.receiveShadow = true;
                applyGeomTransform(mesh, geom);
                if (group.children.length === 0) progress.robotGroups += 1;
                group.add(mesh);
                progress.robotGeoms += 1;
                this.lastAppliedState = null;
              } catch (error) {
                if (!this.isCurrent(epoch)) return;
                progress.robotFailed += 1;
                this.events.onError(
                  `Robot mesh failed · ${robot.id} · ${shortUrl(geom.mesh_url)} · ${errorText(error)}`,
                );
              } finally {
                if (!this.isCurrent(epoch)) return;
                progress.robotsDone += 1;
                progress.meshCount = progress.robotGroups + progress.envObjects;
                this.emitProgress(progress);
              }
            })(),
          );
        }
      }

      if (this.stage) {
        const shadow = createContactShadow(this.stage.contactShadowTexture);
        shadow.visible = false;
        world.add(shadow);
        rig.shadow = shadow;
      }
      this.robotRigs.push(rig);
    }

    await Promise.all(tasks);
  }

  private async loadGltf(url: string, epoch: number): Promise<GLTF> {
    const cached = this.gltfCache.get(url);
    if (cached) return cached;
    const promise = (async () => {
      const gltf = await new GLTFLoader().loadAsync(url);
      if (epoch === this.loadEpoch) {
        this.envSources.push(gltf.scene);
      } else {
        disposeObjectResources(gltf.scene);
      }
      return gltf;
    })();
    this.gltfCache.set(url, promise);
    return promise;
  }

  private async loadEnvironment(manifest: ScenarioManifest, epoch: number, progress: LoadProgress): Promise<void> {
    const items = manifest.environment?.items ?? [];
    await Promise.all(
      items.map(async (item: EnvItemSpec) => {
        try {
          if (!item?.gltf_url) throw new Error('missing gltf_url');
          const gltf = await this.loadGltf(item.gltf_url, epoch);
          if (!this.isCurrent(epoch)) return;
          tuneGltfMaterials(gltf.scene);
          const grounded = buildGroundedInstance(gltf.scene, {
            position: normalizeVec3(item.position, [0, 0, 0]),
            rotationYDeg: isFiniteNumber(item.rotation_y) ? item.rotation_y : 0,
            scale: item.scale ?? 1,
            name: `env:${item.instance_id}`,
          });
          applyEnvShadows(grounded.group, item.cast_shadow !== false);
          this.world?.add(grounded.group);
          progress.envObjects += 1;
        } catch (error) {
          if (!this.isCurrent(epoch)) return;
          progress.envFailed += 1;
          this.events.onError(
            `Environment asset "${item?.label ?? item?.instance_id ?? 'item'}" failed — ${errorText(error)}`,
          );
        } finally {
          if (!this.isCurrent(epoch)) return;
          progress.envDone += 1;
          progress.meshCount = progress.robotGroups + progress.envObjects;
          this.emitProgress(progress);
        }
      }),
    );
  }

  private buildSphereProp(prop: PropSpec): PropRig {
    const radius =
      isFiniteNumber(prop.radius) && prop.radius > 0 ? prop.radius : 0.055;
    const radiusSegments = radius < 0.09 ? 36 : 48;
    const geometry = new THREE.SphereGeometry(radius, radiusSegments, Math.round(radiusSegments * 0.7));
    const emissiveHex = typeof prop.emissive === 'string' ? prop.emissive : undefined;
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color(prop.color || ACCENT),
      roughness: isFiniteNumber(prop.roughness) ? prop.roughness : 0.28,
      metalness: isFiniteNumber(prop.metalness) ? prop.metalness : 0.32,
      emissive: emissiveHex ? new THREE.Color(emissiveHex) : new THREE.Color('#000000'),
      emissiveIntensity: isFiniteNumber(prop.emissive_intensity)
        ? prop.emissive_intensity
        : emissiveHex
          ? 0.62
          : 0,
      envMapIntensity: 1.25,
    });
    material.name = `prop:${prop.id}:material`;
    const mesh = new THREE.Mesh(geometry, material);
    mesh.name = `prop:${prop.id}:sphere`;
    mesh.castShadow = true;
    mesh.receiveShadow = true;

    const group = new THREE.Group();
    group.name = `prop:${prop.id}`;
    group.visible = false;
    group.add(mesh);
    return { id: prop.id, group, kind: 'sphere' };
  }

  private buildPlainBoxProp(prop: PropSpec, size: Vec3): PropRig {
    const geometry = new THREE.BoxGeometry(size[0], size[1], size[2]);
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color(prop.color || '#c49a6c'),
      roughness: isFiniteNumber(prop.roughness) ? prop.roughness : 0.8,
      metalness: isFiniteNumber(prop.metalness) ? prop.metalness : 0.04,
      envMapIntensity: 0.62,
    });
    material.name = `prop:${prop.id}:material`;
    const mesh = new THREE.Mesh(geometry, material);
    mesh.name = `prop:${prop.id}:box`;
    mesh.castShadow = true;
    mesh.receiveShadow = true;

    // A quiet edge line gives untextured fallback cartons readable volume.
    const edgeColor = new THREE.Color(prop.color || '#c49a6c').multiplyScalar(0.32);
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(geometry),
      new THREE.LineBasicMaterial({ color: edgeColor, transparent: true, opacity: 0.55, toneMapped: false }),
    );
    edges.name = `prop:${prop.id}:edges`;
    mesh.add(edges);

    const group = new THREE.Group();
    group.name = `prop:${prop.id}`;
    group.visible = false;
    group.add(mesh);
    return { id: prop.id, group, kind: 'box' };
  }

  private async buildGltfBoxProp(prop: PropSpec, size: Vec3, epoch: number): Promise<PropRig | null> {
    if (!prop.gltf_url) return null;
    const gltf = await this.loadGltf(prop.gltf_url, epoch);
    if (!this.isCurrent(epoch)) return null;
    tuneGltfMaterials(gltf.scene);
    const fitted = buildFittedBoxInstance(gltf.scene, size, `prop:${prop.id}`);
    applyEnvShadows(fitted.group, true);
    fitted.group.visible = false;
    return { id: prop.id, group: fitted.group, kind: 'gltf-box' };
  }

  private async buildGltfModelProp(prop: PropSpec, epoch: number): Promise<PropRig | null> {
    if (!prop.gltf_url) return null;
    const gltf = await this.loadGltf(prop.gltf_url, epoch);
    if (!this.isCurrent(epoch)) return null;
    const root = gltf.scene.clone(true);
    tuneGltfMaterials(root);
    applyEnvShadows(root, true);
    const offset = normalizeVec3(prop.origin_offset, [0, 0, 0]);
    // The glTF origin is the cup bottom centre; the physics body pose is its geometric centre.
    root.position.set(offset[0], offset[1], offset[2]);
    const group = new THREE.Group();
    group.name = `prop:${prop.id}`;
    group.visible = false;
    group.add(root);
    return { id: prop.id, group, kind: 'gltf-model' };
  }

  private async loadProps(manifest: ScenarioManifest, epoch: number, progress: LoadProgress): Promise<void> {
    const props = manifest.props ?? [];
    await Promise.all(
      props.map(async (prop) => {
        try {
          let rig: PropRig | null = null;
          const kind = String(prop.kind ?? '').toLowerCase();
          const isModel = kind === 'cup' || kind === 'model';
          const isBox =
            kind === 'box' || kind === 'carton' || kind === 'crate' || kind === 'cube' || !!prop.size;
          const isSphere = kind === 'sphere' || kind === 'ball' || kind === 'probe' || (!isBox && isFiniteNumber(prop.radius));

          if (isModel) {
            rig = await this.buildGltfModelProp(prop, epoch);
          } else if (isBox) {
            const size = resolveBoxSize(prop);
            if (prop.gltf_url) {
              try {
                rig = await this.buildGltfBoxProp(prop, size, epoch);
              } catch (error) {
                if (!this.isCurrent(epoch)) return;
                this.events.onError(
                  `Prop glTF "${prop.label ?? prop.id}" unavailable — using box geometry · ${errorText(error)}`,
                );
              }
            }
            if (!rig) rig = this.buildPlainBoxProp(prop, size);
          } else if (isSphere) {
            rig = this.buildSphereProp(prop);
          } else if (prop.gltf_url && prop.size) {
            rig = await this.buildGltfBoxProp(prop, resolveBoxSize(prop), epoch);
          } else if (isFiniteNumber(prop.radius)) {
            rig = this.buildSphereProp(prop);
          } else {
            rig = this.buildPlainBoxProp(prop, resolveBoxSize(prop));
          }

          if (!rig || !this.isCurrent(epoch)) return;
          this.world?.add(rig.group);
          this.propRigs.push(rig);
          progress.propObjects += 1;
          progress.propsReady = progress.propObjects;
          this.lastAppliedState = null;
        } catch (error) {
          if (!this.isCurrent(epoch)) return;
          this.events.onError(`Prop "${prop.label ?? prop.id}" failed — ${errorText(error)}`);
        } finally {
          if (!this.isCurrent(epoch)) return;
          progress.propsDone += 1;
          this.emitProgress(progress);
        }
      }),
    );
  }

  private buildPallet(entry: AuxiliarySpec): THREE.Group {
    const rawSize = normalizeVec3(entry.size, [0, 0, 0]);
    const size: Vec3 =
      rawSize[0] > 0 && rawSize[1] > 0 && rawSize[2] > 0 ? rawSize : [1.15, 0.14, 1.0];
    const [width, height, depth] = size;
    const color = entry.color || '#9b7344';
    const base = new THREE.Color(color);
    const group = new THREE.Group();
    group.name = `aux:${entry.instance_id ?? 'pallet'}`;

    const deckT = Math.min(0.022, height * 0.18);
    const runnerH = Math.max(0.02, height - deckT * 2);
    const gap = Math.min(0.03, depth * 0.035);

    const addBoard = (
      w: number,
      h: number,
      d: number,
      x: number,
      y: number,
      z: number,
      shade: number,
    ): void => {
      const geometry = new THREE.BoxGeometry(w, h, d);
      const material = new THREE.MeshStandardMaterial({
        color: base.clone().multiplyScalar(shade),
        roughness: 0.84,
        metalness: 0.02,
        envMapIntensity: 0.48,
      });
      const mesh = new THREE.Mesh(geometry, material);
      mesh.position.set(x, y, z);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      group.add(mesh);
    };

    // Top deck: five slats along X, spread across Z.
    const topCount = 5;
    const topDepth = (depth - gap * (topCount - 1)) / topCount;
    for (let i = 0; i < topCount; i += 1) {
      const z = -depth / 2 + topDepth / 2 + i * (topDepth + gap);
      addBoard(width, deckT, topDepth, 0, height - deckT / 2, z, 0.94 + (i % 3) * 0.05);
    }

    // Bottom deck: three slats along X.
    const bottomCount = 3;
    const bottomDepth = (depth - gap * 2) / bottomCount;
    for (let i = 0; i < bottomCount; i += 1) {
      const z = -depth / 2 + bottomDepth / 2 + i * (bottomDepth + gap);
      addBoard(width, deckT, bottomDepth, 0, deckT / 2, z, 0.8 + (i % 2) * 0.04);
    }

    // Three stringers running along Z between the decks.
    const runnerW = Math.min(0.095, width * 0.09);
    for (let i = 0; i < 3; i += 1) {
      const x = -width / 2 + runnerW / 2 + 0.055 + i * ((width - runnerW - 0.11) / 2);
      addBoard(runnerW, runnerH, depth - 0.03, x, deckT + runnerH / 2, 0, i === 1 ? 0.82 : 0.74);
    }

    const position = normalizeVec3(entry.position, [0, 0, 0]);
    group.position.set(position[0], position[1], position[2]);
    group.rotation.y = THREE.MathUtils.degToRad(isFiniteNumber(entry.rotation_y) ? entry.rotation_y : 0);
    return group;
  }

  private async loadAuxiliary(manifest: ScenarioManifest, epoch: number, progress: LoadProgress): Promise<void> {
    const world = this.world;
    if (!world) return;
    for (const entry of resolveAuxiliary(manifest)) {
      if (!this.isCurrent(epoch)) return;
      try {
        const kind = String(entry.kind ?? '').toLowerCase();
        let group: THREE.Group;
        if (kind === 'pallet') {
          group = this.buildPallet(entry);
        } else if (kind === 'target' || kind === 'coaster') {
          group = this.buildDiscMarker(entry, kind === 'target');
        } else {
          const size = resolveBoxSize(entry as unknown as PropSpec);
          const geometry = new THREE.BoxGeometry(size[0], size[1], size[2]);
          const material = new THREE.MeshStandardMaterial({
            color: new THREE.Color(entry.color || '#8a7a66'),
            roughness: 0.82,
            metalness: 0.04,
            envMapIntensity: 0.5,
          });
          const mesh = new THREE.Mesh(geometry, material);
          mesh.position.y = size[1] / 2;
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          group = new THREE.Group();
          group.add(mesh);
          const position = normalizeVec3(entry.position, [0, 0, 0]);
          group.position.set(position[0], position[1], position[2]);
          group.rotation.y = THREE.MathUtils.degToRad(isFiniteNumber(entry.rotation_y) ? entry.rotation_y : 0);
          group.name = `aux:${entry.instance_id ?? 'helper'}`;
        }
        world.add(group);
        if ((entry as { dynamic?: boolean }).dynamic && (kind === 'target' || kind === 'coaster')) {
          this.dynamicTargetRig = group;
        }
        progress.auxiliaryBuilt += 1;
      } catch (error) {
        if (!this.isCurrent(epoch)) return;
        this.events.onError(`Auxiliary geometry "${entry.instance_id ?? 'helper'}" failed — ${errorText(error)}`);
      }
    }
  }

  private buildDiscMarker(entry: AuxiliarySpec, isTarget: boolean): THREE.Group {
    const pos = normalizeVec3(entry.position, [0, 0, 0]);
    const raw = normalizeVec3(entry.size, [0.11, 0.004, 0.11]);
    const radius = Math.max(0.02, Math.max(raw[0], raw[2]) / 2);
    const height = Math.max(0.001, raw[1]);
    const color = new THREE.Color(entry.color || (isTarget ? '#0f8a7e' : '#3a2c1e'));
    const group = new THREE.Group();
    group.name = `aux:${entry.instance_id ?? (isTarget ? 'target' : 'coaster')}`;
    const disc = new THREE.Mesh(
      new THREE.CylinderGeometry(radius, radius, height, 64),
      new THREE.MeshStandardMaterial({
        color, roughness: 0.55, metalness: 0.08,
        emissive: isTarget ? color : new THREE.Color('#000000'),
        emissiveIntensity: isTarget ? 0.35 : 0,
      }),
    );
    disc.position.set(pos[0], pos[1] + height / 2, pos[2]);
    disc.castShadow = false;
    disc.receiveShadow = true;
    disc.name = `aux:${entry.instance_id ?? 'disc'}`;
    group.add(disc);
    if (isTarget) {
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(radius - 0.009, radius - 0.003, 64),
        new THREE.MeshBasicMaterial({ color: '#9ff5e8', transparent: true, opacity: 0.95, side: THREE.DoubleSide, toneMapped: false }),
      );
      ring.rotation.x = -Math.PI / 2;
      ring.position.set(pos[0], pos[1] + height + 0.0012, pos[2]);
      group.add(ring);
      const inner = new THREE.Mesh(
        new THREE.RingGeometry(0.012, 0.016, 48),
        new THREE.MeshBasicMaterial({ color: '#c7fff7', transparent: true, opacity: 0.8, side: THREE.DoubleSide, toneMapped: false }),
      );
      inner.rotation.x = -Math.PI / 2;
      inner.position.set(pos[0], pos[1] + height + 0.0012, pos[2]);
      group.add(inner);
    }
    return group;
  }

  // ------------------------------------------------------------- frame loop

  private applyPoseState(): void {
    const state = this.getLatestState();
    if (!state || state.type !== 'state') return;
    if (state.scenario && this.manifestId && state.scenario !== this.manifestId) return;
    if (state === this.lastAppliedState) return;
    this.lastAppliedState = state;

    for (const rig of this.robotRigs) {
      const bodies = state.robots?.[rig.id]?.bodies;
      if (!bodies) continue;
      let anyPose = false;
      for (const [bodyName, group] of rig.bodies) {
        const pose = bodies[bodyName];
        if (!isPose(pose)) continue;
        group.position.set(pose[0], pose[1], pose[2]);
        group.quaternion.set(pose[4], pose[5], pose[6], pose[3]).normalize();
        group.visible = true;
        anyPose = true;
      }
      if (anyPose) {
        rig.root.visible = true;
        const rootPose = rig.rootBodyName ? bodies[rig.rootBodyName] : undefined;
        if (rig.shadow && isPose(rootPose)) {
          rig.shadow.visible = true;
          rig.shadow.position.x = rootPose[0];
          rig.shadow.position.z = rootPose[2];
          const shadowMaterial = rig.shadow.material as THREE.MeshBasicMaterial;
          shadowMaterial.opacity = clamp(0.72 - Math.max(0, rootPose[1] - 0.6) * 0.4, 0.16, 0.72);
        }
      }
    }

    for (const rig of this.propRigs) {
      const pose = state.props?.[rig.id];
      if (!isPose(pose)) {
        // No authoritative pose yet: keep the prop hidden rather than inventing one.
        rig.group.visible = false;
        continue;
      }
      rig.group.position.set(pose[0], pose[1], pose[2]);
      rig.group.quaternion.set(pose[4], pose[5], pose[6], pose[3]).normalize();
      rig.group.visible = true;
    }

    // P2: the perceived target marker is repositioned from authoritative backend state
    // (target_pose_browser = [x, y, z, qw, qx, qy, qz]); never predicted on the client.
    const tp = state.target_pose;
    if (this.dynamicTargetRig && Array.isArray(tp) && tp.length >= 3 && tp.every((v) => Number.isFinite(v))) {
      this.dynamicTargetRig.position.set(tp[0], tp[1], tp[2]);
      this.dynamicTargetRig.visible = true;
    }
  }

  private updateCamera(now: number): void {
    const tween = this.tween;
    if (!tween) return;
    const raw = clamp((now - tween.start) / tween.duration, 0, 1);
    const eased = easeInOutCubic(raw);
    this.camera.position.lerpVectors(tween.fromPos, tween.toPos, eased);
    this.scratchTarget.lerpVectors(tween.fromTarget, tween.toTarget, eased);
    this.camera.fov = lerp(tween.fromFov, tween.toFov, eased);
    this.camera.updateProjectionMatrix();
    this.controls.target.copy(this.scratchTarget);
    this.camera.lookAt(this.scratchTarget);
    if (raw >= 1) {
      this.tween = null;
      this.camera.position.copy(tween.toPos);
      this.controls.target.copy(tween.toTarget);
      this.camera.fov = tween.toFov;
      this.camera.updateProjectionMatrix();
      this.controls.update();
    }
  }

  private frame = (time: number): void => {
    if (this.disposed) return;
    this.raf = requestAnimationFrame(this.frame);
    if (this.contextLost) return;

    this.updateCamera(time);
    this.applyPoseState();
    if (!this.tween) this.controls.update();
    this.renderer.render(this.scene, this.camera);
  };

  private handleContextLost = (event: Event): void => {
    event.preventDefault();
    this.contextLost = true;
    this.events.onContextLost(true);
  };

  private handleContextRestored = (): void => {
    this.contextLost = false;
    this.events.onContextLost(false);
  };
}

/** Thin wrapper so the PMREM generator is always disposed even if compilation throws. */
class PMREMGeneratorSafe {
  private readonly generator: THREE.PMREMGenerator;

  constructor(renderer: THREE.WebGLRenderer) {
    this.generator = new THREE.PMREMGenerator(renderer);
    this.generator.compileEquirectangularShader();
  }

  fromEquirectangular(texture: THREE.Texture): THREE.WebGLRenderTarget {
    return this.generator.fromEquirectangular(texture);
  }

  dispose(): void {
    this.generator.dispose();
  }
}

function applyGeomTransform(mesh: THREE.Mesh, geom: GeomSpec): void {
  const position = geom.pos;
  if (Array.isArray(position) && position.length >= 3) {
    mesh.position.set(
      isFiniteNumber(position[0]) ? position[0] : 0,
      isFiniteNumber(position[1]) ? position[1] : 0,
      isFiniteNumber(position[2]) ? position[2] : 0,
    );
  }
  const quat = geom.quat;
  if (Array.isArray(quat) && quat.length >= 4) {
    mesh.quaternion
      .set(
        isFiniteNumber(quat[1]) ? quat[1] : 0,
        isFiniteNumber(quat[2]) ? quat[2] : 0,
        isFiniteNumber(quat[3]) ? quat[3] : 0,
        isFiniteNumber(quat[0]) ? quat[0] : 1,
      )
      .normalize();
  }
  const scale = geom.scale;
  if (Array.isArray(scale) && scale.length >= 3) {
    mesh.scale.set(
      isFiniteNumber(scale[0]) ? scale[0] : 1,
      isFiniteNumber(scale[1]) ? scale[1] : 1,
      isFiniteNumber(scale[2]) ? scale[2] : 1,
    );
  }
}
