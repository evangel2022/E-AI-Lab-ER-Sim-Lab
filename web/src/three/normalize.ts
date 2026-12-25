import * as THREE from 'three';
import { clone as cloneScene } from 'three/examples/jsm/utils/SkeletonUtils.js';
import type { Vec3 } from '../types';

export interface GroundedOptions {
  position?: Vec3;
  rotationYDeg?: number;
  scale?: number | Vec3;
  name?: string;
}

export interface GroundedResult {
  group: THREE.Group;
  inner: THREE.Object3D;
  sourceSize: THREE.Vector3;
}

/**
 * Clone a glTF scene and ground it:
 *   Box3 → XZ centre + lowest point to local y=0 → uniform scale → rotation_y → position.
 * The wrapper is a plain Group: rotation and placement never mutate the cached source.
 */
export function buildGroundedInstance(source: THREE.Object3D, options: GroundedOptions = {}): GroundedResult {
  const inner = cloneScene(source);
  inner.updateMatrixWorld(true);

  const box = new THREE.Box3().setFromObject(inner);
  const sourceSize = new THREE.Vector3(1, 1, 1);
  if (!box.isEmpty()) {
    box.getSize(sourceSize);
    const centre = box.getCenter(new THREE.Vector3());
    // Translation lives in the wrapper's parent space (identity), so world deltas are exact.
    inner.position.x -= centre.x;
    inner.position.z -= centre.z;
    inner.position.y -= box.min.y;
  }

  const group = new THREE.Group();
  group.name = options.name ?? 'env-item';
  group.add(inner);

  const scale = options.scale ?? 1;
  if (Array.isArray(scale)) {
    group.scale.set(scale[0] || 1, scale[1] || 1, scale[2] || 1);
  } else {
    group.scale.setScalar(Number.isFinite(scale) && scale !== 0 ? scale : 1);
  }
  group.rotation.y = THREE.MathUtils.degToRad(options.rotationYDeg ?? 0);

  const p = options.position ?? [0, 0, 0];
  group.position.set(p[0] ?? 0, p[1] ?? 0, p[2] ?? 0);

  return { group, inner, sourceSize };
}

function safeRatio(target: number, measured: number): number {
  if (!Number.isFinite(target) || target <= 0) return 1;
  if (!Number.isFinite(measured) || measured < 1e-5) return 1;
  return target / measured;
}

export interface FittedBoxResult {
  /** Wrapper with identity transform (plus fit scale) — the prop rig drives its pose. */
  group: THREE.Group;
  inner: THREE.Object3D;
  sourceSize: THREE.Vector3;
}

/**
 * glTF-backed box prop: clone, centre on the rigid-body origin and scale
 * non-uniformly so the bounding extents equal the manifest `size`.
 * Body-centre pose updates are applied to the wrapper (T · R · S).
 */
export function buildFittedBoxInstance(source: THREE.Object3D, size: Vec3, name = 'prop-gltf'): FittedBoxResult {
  const inner = cloneScene(source);
  inner.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(inner);
  const sourceSize = new THREE.Vector3(1, 1, 1);
  const group = new THREE.Group();
  group.name = name;
  group.add(inner);

  if (!box.isEmpty()) {
    box.getSize(sourceSize);
    const centre = box.getCenter(new THREE.Vector3());
    inner.position.x -= centre.x;
    inner.position.y -= centre.y;
    inner.position.z -= centre.z;
    group.scale.set(
      safeRatio(size[0], sourceSize.x),
      safeRatio(size[1], sourceSize.y),
      safeRatio(size[2], sourceSize.z),
    );
  }

  return { group, inner, sourceSize };
}

/** Traverse a scene graph and apply shadow flags; leaves materials/textures intact. */
export function applyEnvShadows(root: THREE.Object3D, castShadow: boolean): void {
  root.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (!mesh.isMesh) return;
    mesh.castShadow = castShadow;
    mesh.receiveShadow = true;
    mesh.frustumCulled = true;
  });
}
