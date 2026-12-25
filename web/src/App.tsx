import { useCallback, useEffect, useRef, useState } from 'react';
import type {
  ApiMeta,
  ErsimDebug,
  LoadProgress,
  ScenarioManifest,
  ScenarioSummary,
  SceneEventHandlers,
  SimpleCommandAction,
  SimCommand,
} from './types';
import { describeError, fetchCatalog, fetchManifest, fetchMeta } from './lib/api';
import { resolveCameras } from './lib/cameras';
import { pad2 } from './lib/format';
import { readScenarioHash, writeScenarioHash } from './lib/hash';
import { resolveAuxiliary } from './lib/manifest';
import { useReducedMotion } from './hooks/useReducedMotion';
import { useSimSocket } from './hooks/useSimSocket';
import { TopBar } from './components/TopBar';
import { Hero } from './components/Hero';
import { SidePanel } from './components/SidePanel';
import { StageCanvas } from './components/StageCanvas';
import { LoadingOverlay } from './components/LoadingOverlay';
import { ErrorScreen } from './components/ErrorScreen';

const EMPTY_DEBUG: ErsimDebug = {
  ready: false,
  scenario: 'home',
  connected: false,
  stateCount: 0,
  simTime: 0,
  state: null,
  meshCount: 0,
  cameraPreset: 'overview',
  lastError: null,
  linkStatus: 'connecting',
  reconnectAttempt: 0,
  wsRate: 0,
  envAssetsReady: 0,
  envAssetsTotal: 0,
  robotMeshesReady: 0,
  robotMeshesTotal: 0,
  propsReady: 0,
  propsTotal: 0,
  auxiliaryCount: 0,
  lastAck: null,
  lastErrorSource: null,
};

interface FatalState {
  kicker: string;
  title: string;
  message: string;
  detail: string | null;
  actionLabel: string;
  onAction: () => void;
}

export default function App() {
  const [catalog, setCatalog] = useState<ScenarioSummary[] | null>(null);
  const [meta, setMeta] = useState<ApiMeta | null>(null);
  const [catalogError, setCatalogError] = useState<string | null>(null);
  const [catalogAttempt, setCatalogAttempt] = useState(0);

  const [activeId, setActiveId] = useState<string>(() => readScenarioHash() ?? 'home');
  const [manifest, setManifest] = useState<ScenarioManifest | null>(null);
  const [manifestError, setManifestError] = useState<string | null>(null);
  const [manifestAttempt, setManifestAttempt] = useState(0);

  const [progress, setProgress] = useState<LoadProgress | null>(null);
  const [assetError, setAssetError] = useState<string | null>(null);
  const [commandError, setCommandError] = useState<string | null>(null);
  const [webglError, setWebglError] = useState<string | null>(null);
  const [contextLost, setContextLost] = useState(false);

  const [cameraPreset, setCameraPreset] = useState('overview');
  const [cameraNonce, setCameraNonce] = useState(0);
  const [overlayMounted, setOverlayMounted] = useState(true);

  const reducedMotion = useReducedMotion();
  const reducedMotionRef = useRef(reducedMotion);
  reducedMotionRef.current = reducedMotion;

  const socket = useSimSocket(activeId);
  const { stateRef } = socket;

  const activeIdRef = useRef(activeId);
  activeIdRef.current = activeId;
  const catalogRef = useRef(catalog);
  catalogRef.current = catalog;
  const manifestRef = useRef(manifest);
  manifestRef.current = manifest;

  const eventsRef = useRef<SceneEventHandlers>({
    onProgress: () => undefined,
    onError: () => undefined,
    onContextLost: () => undefined,
  });

  const debugRef = useRef<ErsimDebug>(EMPTY_DEBUG);

  // ---------------------------------------------------------------- derived

  const scenarioSummary = catalog?.find((scenario) => scenario.id === activeId) ?? null;
  const state = socket.state;
  const manifestForActive = manifest && manifest.id === activeId ? manifest : null;
  const activeProgress = progress && progress.scenario === activeId ? progress : null;
  const catalogReady = catalog !== null;
  const stateReceived = state !== null;

  const ready =
    !!manifestForActive &&
    activeProgress?.finalized === true &&
    stateReceived &&
    !webglError &&
    !manifestError &&
    !catalogError;

  const robotBodyCount = (manifestForActive?.robots ?? []).reduce(
    (sum, robot) => sum + (robot.visual?.bodies?.length ?? 0),
    0,
  );

  // --------------------------------------------------------------- callbacks

  const handleProgress = useCallback((next: LoadProgress) => {
    if (next.scenario !== activeIdRef.current) return;
    setProgress(next);
  }, []);

  const handleAssetError = useCallback((message: string) => {
    if (!message) return;
    setAssetError((previous) => previous ?? message);
  }, []);

  const handleContextLost = useCallback((lost: boolean) => {
    setContextLost(lost);
  }, []);

  const handleWebglError = useCallback((message: string) => {
    setWebglError(message || 'WebGL renderer could not be initialised');
  }, []);

  eventsRef.current = {
    onProgress: handleProgress,
    onError: handleAssetError,
    onContextLost: handleContextLost,
  };

  const sendRef = useRef(socket.send);
  sendRef.current = socket.send;
  const clearServerErrorRef = useRef(socket.clearServerError);
  clearServerErrorRef.current = socket.clearServerError;

  const dispatch = useCallback((command: SimCommand): boolean => {
    setCommandError(null);
    clearServerErrorRef.current();
    const sent = sendRef.current(command);
    if (!sent) setCommandError('Live link is not open — command not sent');
    return sent;
  }, []);

  // ------------------------------------------------------ manual joint stream

  const controlPendingRef = useRef<{ id: string; value: number } | null>(null);
  const controlTimerRef = useRef<number | null>(null);
  const controlLastSentRef = useRef(0);

  const sendControlNow = useCallback(
    (id: string, value: number) => {
      controlPendingRef.current = null;
      controlLastSentRef.current = performance.now();
      dispatch({ type: 'command', action: 'set_control', id, value });
    },
    [dispatch],
  );

  const handleControlInput = useCallback(
    (id: string, value: number) => {
      controlPendingRef.current = { id, value };
      const now = performance.now();
      const wait = 60 - (now - controlLastSentRef.current);
      if (wait <= 0) {
        if (controlTimerRef.current !== null) {
          window.clearTimeout(controlTimerRef.current);
          controlTimerRef.current = null;
        }
        sendControlNow(id, value);
      } else if (controlTimerRef.current === null) {
        controlTimerRef.current = window.setTimeout(() => {
          controlTimerRef.current = null;
          const pending = controlPendingRef.current;
          if (pending) sendControlNow(pending.id, pending.value);
        }, wait);
      }
    },
    [sendControlNow],
  );

  const handleControlCommit = useCallback(
    (id: string, value: number) => {
      controlPendingRef.current = null;
      if (controlTimerRef.current !== null) {
        window.clearTimeout(controlTimerRef.current);
        controlTimerRef.current = null;
      }
      controlLastSentRef.current = performance.now();
      dispatch({ type: 'command', action: 'set_control', id, value });
    },
    [dispatch],
  );

  useEffect(() => {
    controlPendingRef.current = null;
    if (controlTimerRef.current !== null) {
      window.clearTimeout(controlTimerRef.current);
      controlTimerRef.current = null;
    }
    setCommandError(null);
  }, [activeId]);

  useEffect(
    () => () => {
      if (controlTimerRef.current !== null) window.clearTimeout(controlTimerRef.current);
    },
    [],
  );

  const handleWave = useCallback(() => {
    if (manifestRef.current?.features?.wave !== true) return;
    if (stateRef.current?.mode === 'wave') return;
    dispatch({ type: 'command', action: 'wave' });
  }, [dispatch, stateRef]);

  const handleLunge = useCallback(() => {
    if (manifestRef.current?.features?.lunge !== true) return;
    if (stateRef.current?.mode === 'lunge') return;
    dispatch({ type: 'command', action: 'lunge' });
  }, [dispatch, stateRef]);

  const handleReset = useCallback(() => {
    dispatch({ type: 'command', action: 'reset' });
  }, [dispatch]);

  const handlePauseToggle = useCallback(() => {
    const paused = stateRef.current?.paused === true;
    dispatch({ type: 'command', action: paused ? 'resume' : 'pause' });
  }, [dispatch, stateRef]);

  const handleTaskCommand = useCallback(
    (action: string, payload?: Record<string, unknown>) => {
      dispatch({ type: 'command', action: action as SimpleCommandAction, ...(payload ?? {}) });
    },
    [dispatch],
  );

  const handleCameraSelect = useCallback((id: string) => {
    setCameraPreset(id);
    setCameraNonce((value) => value + 1);
  }, []);

  const selectScenario = useCallback((id: string) => {
    if (id === activeIdRef.current) return;
    writeScenarioHash(id);
    setActiveId(id);
  }, []);

  // ---------------------------------------------------------------- fetching

  useEffect(() => {
    const controller = new AbortController();
    let alive = true;
    setCatalog(null);
    setCatalogError(null);
    setMeta(null);

    Promise.allSettled([fetchCatalog(controller.signal), fetchMeta(controller.signal)]).then(
      ([catalogResult, metaResult]) => {
        if (!alive || controller.signal.aborted) return;
        if (metaResult.status === 'fulfilled') setMeta(metaResult.value);
        if (catalogResult.status === 'fulfilled') {
          const list = catalogResult.value;
          setCatalog(list);
          setActiveId((previous) => {
            if (list.some((scenario) => scenario.id === previous)) return previous;
            const first = list[0]?.id ?? 'home';
            writeScenarioHash(first);
            return first;
          });
        } else {
          setCatalogError(describeError(catalogResult.reason));
        }
      },
    );

    return () => {
      alive = false;
      controller.abort();
    };
  }, [catalogAttempt]);

  useEffect(() => {
    const onHashChange = () => {
      const id = readScenarioHash();
      if (!id) return;
      const list = catalogRef.current;
      if (list && !list.some((scenario) => scenario.id === id)) return;
      setActiveId((previous) => (previous === id ? previous : id));
    };
    window.addEventListener('hashchange', onHashChange);
    return () => window.removeEventListener('hashchange', onHashChange);
  }, []);

  useEffect(() => {
    if (!catalog) return;
    if (!catalog.some((scenario) => scenario.id === activeId)) return;

    const controller = new AbortController();
    let alive = true;

    setManifest(null);
    setManifestError(null);
    setProgress(null);
    setAssetError(null);
    setCommandError(null);
    setCameraPreset(resolveCameras(null)[0].id);
    setOverlayMounted(true);

    fetchManifest(activeId, controller.signal)
      .then((next) => {
        if (!alive || controller.signal.aborted) return;
        setManifest(next);
        setCameraPreset(resolveCameras(next)[0].id);
      })
      .catch((error: unknown) => {
        if (!alive || controller.signal.aborted) return;
        if (error instanceof DOMException && error.name === 'AbortError') return;
        setManifestError(describeError(error));
      });

    return () => {
      alive = false;
      controller.abort();
    };
  }, [activeId, manifestAttempt, catalog]);

  useEffect(() => {
    document.title = manifestForActive
      ? `${manifestForActive.title} — ER-Sim Lab`
      : 'ER-Sim Lab — P0.1 Field Validation';
  }, [manifestForActive]);

  // ------------------------------------------------------------ boot overlay

  useEffect(() => {
    if (ready) {
      const timer = window.setTimeout(() => setOverlayMounted(false), 560);
      return () => window.clearTimeout(timer);
    }
    setOverlayMounted(true);
    return undefined;
  }, [ready]);

  const showOverlay = !ready || overlayMounted;

  // ------------------------------------------------------------- debug bridge

  let lastError: string | null = null;
  let lastErrorSource: ErsimDebug['lastErrorSource'] = null;
  if (assetError) {
    lastError = assetError;
    lastErrorSource = 'asset';
  } else if (webglError) {
    lastError = webglError;
    lastErrorSource = 'runtime';
  } else if (socket.socketError) {
    lastError = socket.socketError;
    lastErrorSource = 'link';
  } else if (socket.serverError) {
    lastError = socket.serverError;
    lastErrorSource = 'server';
  } else if (commandError) {
    lastError = commandError;
    lastErrorSource = 'server';
  } else if (manifestError) {
    lastError = manifestError;
    lastErrorSource = 'link';
  } else if (catalogError) {
    lastError = catalogError;
    lastErrorSource = 'link';
  }

  debugRef.current = {
    ready,
    scenario: activeId,
    connected: socket.status === 'live',
    stateCount: socket.stateCount,
    simTime: typeof state?.sim_time === 'number' ? state.sim_time : 0,
    state,
    meshCount: activeProgress?.meshCount ?? 0,
    cameraPreset,
    lastError,
    linkStatus: socket.status,
    reconnectAttempt: socket.attempt,
    wsRate: socket.rate,
    envAssetsReady: activeProgress?.envObjects ?? 0,
    envAssetsTotal: activeProgress?.envTotal ?? 0,
    robotMeshesReady: activeProgress?.robotGroups ?? 0,
    robotMeshesTotal: robotBodyCount,
    propsReady: activeProgress?.propObjects ?? 0,
    propsTotal: activeProgress?.propsTotal ?? 0,
    auxiliaryCount: activeProgress?.auxiliaryBuilt ?? 0,
    lastAck: socket.lastAck,
    lastErrorSource,
  };

  useEffect(() => {
    const hook: ErsimDebug = Object.freeze({
      get ready() {
        return debugRef.current.ready;
      },
      get scenario() {
        return debugRef.current.scenario;
      },
      get connected() {
        return debugRef.current.connected;
      },
      get stateCount() {
        return debugRef.current.stateCount;
      },
      get simTime() {
        return debugRef.current.simTime;
      },
      get state() {
        return debugRef.current.state;
      },
      get meshCount() {
        return debugRef.current.meshCount;
      },
      get cameraPreset() {
        return debugRef.current.cameraPreset;
      },
      get lastError() {
        return debugRef.current.lastError;
      },
      get linkStatus() {
        return debugRef.current.linkStatus;
      },
      get reconnectAttempt() {
        return debugRef.current.reconnectAttempt;
      },
      get wsRate() {
        return debugRef.current.wsRate;
      },
      get envAssetsReady() {
        return debugRef.current.envAssetsReady;
      },
      get envAssetsTotal() {
        return debugRef.current.envAssetsTotal;
      },
      get robotMeshesReady() {
        return debugRef.current.robotMeshesReady;
      },
      get robotMeshesTotal() {
        return debugRef.current.robotMeshesTotal;
      },
      get propsReady() {
        return debugRef.current.propsReady;
      },
      get propsTotal() {
        return debugRef.current.propsTotal;
      },
      get auxiliaryCount() {
        return debugRef.current.auxiliaryCount;
      },
      get lastAck() {
        return debugRef.current.lastAck;
      },
      get lastErrorSource() {
        return debugRef.current.lastErrorSource;
      },
    });
    Object.defineProperty(window, '__ERSIM__', {
      value: hook,
      configurable: true,
      enumerable: true,
      writable: false,
    });
    return () => {
      if (window.__ERSIM__ === hook) {
        delete window.__ERSIM__;
      }
    };
  }, []);

  // ------------------------------------------------------------------ fatal

  const retryCatalog = useCallback(() => {
    setCatalogAttempt((value) => value + 1);
  }, []);

  const retryManifest = useCallback(() => {
    setManifestAttempt((value) => value + 1);
  }, []);

  let fatal: FatalState | null = null;
  if (webglError) {
    fatal = {
      kicker: 'GRAPHICS SUBSYSTEM · UNAVAILABLE',
      title: 'WebGL could not start.',
      message:
        'The field console needs hardware-accelerated WebGL to render the live Three.js stage. Enable WebGL or try a Chromium-based browser with GPU acceleration.',
      detail: webglError,
      actionLabel: 'RELOAD CONSOLE',
      onAction: () => window.location.reload(),
    };
  } else if (catalogError && !catalog) {
    fatal = {
      kicker: 'API LINK · OFFLINE',
      title: 'Field console cannot reach the lab.',
      message:
        'The scenario catalog at /api/scenarios did not answer. The FastAPI backend may still be starting or the dev proxy is not running.',
      detail: catalogError,
      actionLabel: 'RETRY CONNECTION',
      onAction: retryCatalog,
    };
  } else if (manifestError && !manifestForActive && catalogReady) {
    fatal = {
      kicker: 'SCENE MANIFEST · UNAVAILABLE',
      title: 'This scene could not be rigged.',
      message: `The manifest for “${activeId}” failed to load. No geometry or state is shown until the manifest is available.`,
      detail: manifestError,
      actionLabel: 'RETRY MANIFEST',
      onAction: retryManifest,
    };
  }

  // ------------------------------------------------------------------- views

  const physicsLabel = manifestForActive?.physics?.version
    ? `${manifestForActive.physics.engine ?? 'MuJoCo'} ${manifestForActive.physics.version}`
    : (meta?.physics ?? null);

  const attributionParts = manifestForActive?.attribution?.length
    ? manifestForActive.attribution
    : meta?.attribution
      ? [meta.attribution]
      : [];
  const auxiliaryNote = resolveAuxiliary(manifestForActive).length
    ? 'Auxiliary pallet geometry — project-generated, not third-party art'
    : null;
  const attribution = attributionParts.length
    ? [...attributionParts, ...(auxiliaryNote ? [auxiliaryNote] : [])].join(' · ')
    : auxiliaryNote ?? '';

  return (
    <div className={`app${ready ? ' is-ready' : ''}`} data-scenario={activeId}>
      <div className="stage" id="ersim-stage">
        <StageCanvas
          manifest={manifestForActive}
          cameraPreset={cameraPreset}
          cameraNonce={cameraNonce}
          stateRef={stateRef}
          eventsRef={eventsRef}
          reducedMotion={reducedMotion}
          onWebglError={handleWebglError}
        />
        <div className="stage-shade" aria-hidden="true" />
        <div className="stage-vignette" aria-hidden="true" />
        <div className="stage-grain" aria-hidden="true" />
      </div>

      <TopBar
        scenarios={catalog ?? []}
        activeId={activeId}
        onSelect={selectScenario}
        linkStatus={socket.status}
        attempt={socket.attempt}
        physicsLabel={physicsLabel}
      />

      <Hero
        manifest={manifestForActive}
        summary={scenarioSummary}
        meta={meta}
        scenarioCount={catalog?.length ?? 4}
      />

      <SidePanel
        manifest={manifestForActive}
        scenarioId={activeId}
        state={state}
        linkStatus={socket.status}
        attempt={socket.attempt}
        rate={socket.rate}
        assetError={assetError}
        serverError={socket.serverError}
        commandError={commandError}
        lastAck={socket.lastAck}
        connected={socket.status === 'live'}
        cameraPreset={cameraPreset}
        onCameraSelect={handleCameraSelect}
        onControlInput={handleControlInput}
        onControlCommit={handleControlCommit}
        onWave={handleWave}
        onReset={handleReset}
        onPauseToggle={handlePauseToggle}
        onLunge={handleLunge}
        onTaskCommand={handleTaskCommand}
      />

      <footer className="site-footer">
        <div className="footer-trust">
          <span className="footer-trust-mark" aria-hidden="true" />
          <span className="footer-trust-text">
            MuJoCo <span className="footer-arrow">→</span> WebSocket <span className="footer-arrow">→</span>{' '}
            Three.js <span className="footer-dot">·</span> poses from live physics, no baked animation
          </span>
        </div>
        <div className="footer-attribution" title={attribution || undefined}>
          <span className="footer-attribution-key">LICENSES</span>
          <span className="footer-attribution-text">
            {attribution || 'Robot meshes · MuJoCo Menagerie — Environment · Poly Haven (CC0)'}
          </span>
        </div>
      </footer>

      {ready && socket.status !== 'live' && !fatal ? (
        <div className="reconnect-banner" role="status" data-testid="reconnect-banner">
          <span className="reconnect-dot" aria-hidden="true" />
          <span className="reconnect-title">LIVE LINK INTERRUPTED</span>
          <span className="reconnect-sub">
            {socket.status === 'reconnecting'
              ? `RECONNECTING · ATTEMPT ${pad2(socket.attempt)} · EXPONENTIAL BACKOFF`
              : 'RE-ESTABLISHING HANDSHAKE'}
          </span>
        </div>
      ) : null}

      {contextLost && !webglError ? (
        <div className="context-banner" role="alert" data-testid="context-lost-banner">
          <span className="context-dot" aria-hidden="true" />
          <span>GRAPHICS CONTEXT LOST — WAITING FOR GPU RESTORE</span>
          <button type="button" onClick={() => window.location.reload()}>
            RELOAD
          </button>
        </div>
      ) : null}

      {showOverlay && !fatal ? (
        <LoadingOverlay
          leaving={ready}
          manifest={manifestForActive}
          progress={activeProgress}
          linkStatus={socket.status}
          attempt={socket.attempt}
          stateReceived={stateReceived}
          assetError={assetError}
          catalogReady={catalogReady}
        />
      ) : null}

      {fatal ? (
        <ErrorScreen
          kicker={fatal.kicker}
          title={fatal.title}
          message={fatal.message}
          detail={fatal.detail}
          actionLabel={fatal.actionLabel}
          onAction={fatal.onAction}
        />
      ) : null}
    </div>
  );
}
