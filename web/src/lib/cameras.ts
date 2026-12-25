import type { CameraSpec, ScenarioManifest } from '../types';

export const FALLBACK_CAMERA: CameraSpec = {
  id: 'overview',
  label: 'Overview',
  position: [4.4, 2.5, 5.2],
  target: [0.35, 0.9, 0],
  fov: 40,
};

function isVec3(value: unknown): value is [number, number, number] {
  return (
    Array.isArray(value) &&
    value.length >= 3 &&
    value.slice(0, 3).every((n) => typeof n === 'number' && Number.isFinite(n))
  );
}

/** Manifest cameras are authoritative; a single overview fallback keeps the console usable. */
export function resolveCameras(manifest: ScenarioManifest | null | undefined): CameraSpec[] {
  const raw = manifest?.cameras;
  if (Array.isArray(raw)) {
    const valid = raw
      .filter(
        (camera): camera is CameraSpec =>
          !!camera && typeof camera.id === 'string' && isVec3(camera.position),
      )
      .map<CameraSpec>((camera) => ({
        id: camera.id,
        label: camera.label || camera.id,
        position: [camera.position[0], camera.position[1], camera.position[2]],
        target: isVec3(camera.target) ? camera.target : [0.4, 0.9, 0],
        fov:
          typeof camera.fov === 'number' && Number.isFinite(camera.fov) && camera.fov > 5
            ? camera.fov
            : 40,
      }));
    if (valid.length > 0) return valid;
  }
  return [FALLBACK_CAMERA];
}
