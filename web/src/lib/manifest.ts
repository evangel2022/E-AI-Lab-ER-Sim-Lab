import type { AuxiliarySpec, ScenarioManifest } from '../types';

/**
 * The contract documents `auxiliary` at the manifest root while the running
 * backend nests it under `environment`; accept either without changing data.
 */
export function resolveAuxiliary(manifest: ScenarioManifest | null | undefined): AuxiliarySpec[] {
  if (!manifest) return [];
  if (Array.isArray(manifest.auxiliary) && manifest.auxiliary.length > 0) return manifest.auxiliary;
  if (Array.isArray(manifest.environment?.auxiliary)) return manifest.environment.auxiliary;
  return [];
}
