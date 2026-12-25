import { useEffect, useRef } from 'react';
import type { RefObject } from 'react';
import type { ScenarioManifest, SceneEventHandlers, SimState } from '../types';
import { SceneManager } from '../three/SceneManager';

interface StageCanvasProps {
  manifest: ScenarioManifest | null;
  cameraPreset: string;
  cameraNonce: number;
  stateRef: RefObject<SimState | null>;
  eventsRef: RefObject<SceneEventHandlers>;
  reducedMotion: boolean;
  onWebglError: (message: string) => void;
}

/**
 * Persistent full-bleed WebGL stage. The SceneManager instance survives scenario
 * switches; only its world is disposed and rebuilt. `cameraNonce` distinguishes a
 * user preset click from the initial per-scenario camera placement.
 */
export function StageCanvas({
  manifest,
  cameraPreset,
  cameraNonce,
  stateRef,
  eventsRef,
  reducedMotion,
  onWebglError,
}: StageCanvasProps) {
  const containerRef = useRef<HTMLDivElement>(null);
  const managerRef = useRef<SceneManager | null>(null);
  const lastNonceRef = useRef(cameraNonce);
  const cameraPresetRef = useRef(cameraPreset);
  const reducedMotionRef = useRef(reducedMotion);
  const onWebglErrorRef = useRef(onWebglError);

  cameraPresetRef.current = cameraPreset;
  reducedMotionRef.current = reducedMotion;
  onWebglErrorRef.current = onWebglError;

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    let manager: SceneManager | null = null;
    const bridgedEvents: SceneEventHandlers = {
      onProgress: (progress) => eventsRef.current?.onProgress(progress),
      onError: (message) => eventsRef.current?.onError(message),
      onContextLost: (lost) => eventsRef.current?.onContextLost(lost),
    };

    try {
      manager = new SceneManager(
        container,
        bridgedEvents,
        () => stateRef.current ?? null,
        () => reducedMotionRef.current,
      );
      managerRef.current = manager;
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      onWebglErrorRef.current(message || 'WebGL renderer could not be created');
      return;
    }

    return () => {
      managerRef.current = null;
      manager?.dispose();
    };
  }, [eventsRef, stateRef]);

  // Build a fresh world whenever the manifest changes; dispose the old one first.
  useEffect(() => {
    const manager = managerRef.current;
    if (!manager) return;
    lastNonceRef.current = cameraNonce;
    if (manifest) {
      manager.loadScenario(manifest);
    } else {
      manager.clearScenario();
    }
    // cameraNonce is intentionally captured only when the manifest changes.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [manifest]);

  // A preset click (nonce bump) starts a camera tween. The initial camera for each
  // scenario is applied immediately by loadScenario.
  useEffect(() => {
    if (lastNonceRef.current === cameraNonce) return;
    lastNonceRef.current = cameraNonce;
    managerRef.current?.setCameraPreset(cameraPresetRef.current, false);
  }, [cameraNonce]);

  return <div className="stage-canvas" ref={containerRef} data-testid="stage-canvas" />;
}
