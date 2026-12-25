import type { LinkStatus, LoadProgress, ScenarioManifest } from '../types';
import { pad2 } from '../lib/format';
import { BrandGlyph } from './Icons';

type StepState = 'done' | 'active' | 'pending' | 'error';

interface Step {
  index: string;
  label: string;
  detail: string;
  state: StepState;
}

interface LoadingOverlayProps {
  leaving: boolean;
  manifest: ScenarioManifest | null;
  progress: LoadProgress | null;
  linkStatus: LinkStatus;
  attempt: number;
  stateReceived: boolean;
  assetError: string | null;
  catalogReady: boolean;
}

function statusWord(state: StepState): string {
  switch (state) {
    case 'done':
      return 'READY';
    case 'active':
      return 'LOADING';
    case 'error':
      return 'FALLBACK';
    default:
      return 'QUEUED';
  }
}

export function LoadingOverlay({
  leaving,
  manifest,
  progress,
  linkStatus,
  attempt,
  stateReceived,
  assetError,
  catalogReady,
}: LoadingOverlayProps) {
  const steps: Step[] = [];

  steps.push({
    index: '01',
    label: 'Scene manifest',
    detail: manifest ? `${manifest.title} · Y-up contract` : catalogReady ? 'Fetching /api/scenarios' : 'Negotiating API',
    state: manifest ? 'done' : 'active',
  });

  const hdri = progress?.hdri ?? 'idle';
  steps.push({
    index: '02',
    label: 'Stage & HDRI',
    detail:
      hdri === 'error'
        ? 'RGBE unavailable · analytic fallback'
        : hdri === 'ready' && !manifest?.environment?.hdri_url
          ? 'Analytic stage lights'
          : 'PMREM environment · field reticle',
    state: !manifest || hdri === 'idle' ? 'pending' : hdri === 'ready' ? 'done' : hdri === 'error' ? 'error' : 'active',
  });

  const robotsDone = progress?.robotsDone ?? 0;
  const robotTotal = progress?.robotTotal ?? 0;
  const robotFailed = progress?.robotFailed ?? 0;
  const robotsFinished = !!progress && robotsDone >= robotTotal;
  steps.push({
    index: '03',
    label: 'Robot meshes',
    detail: progress
      ? `${robotsDone} / ${robotTotal} STL geoms${robotFailed ? ` · ${robotFailed} failed` : ''}`
      : 'STL cache · z-up → y-up',
    state: !progress ? 'pending' : !robotsFinished ? 'active' : robotFailed > 0 ? 'error' : 'done',
  });

  const envDone = progress?.envDone ?? 0;
  const envTotal = progress?.envTotal ?? 0;
  const envFailed = progress?.envFailed ?? 0;
  const envFinished = !!progress && envDone >= envTotal;
  steps.push({
    index: '04',
    label: 'Environment set',
    detail: progress
      ? `${envDone} / ${envTotal} glTF instances${envFailed ? ` · ${envFailed} failed` : ''}`
      : 'Poly Haven · grounded clones',
    state: !progress ? 'pending' : !envFinished ? 'active' : envFailed > 0 ? 'error' : 'done',
  });

  if ((progress?.propsTotal ?? 0) > 0) {
    const propsTotal = progress?.propsTotal ?? 0;
    const propsDone = progress?.propsDone ?? 0;
    steps.push({
      index: '05',
      label: 'Dynamic props',
      detail: `${propsDone} / ${propsTotal} bodies · ${progress?.auxiliaryBuilt ?? 0} aux`,
      state: propsDone >= propsTotal ? 'done' : 'active',
    });
  }

  const liveIndex = pad2(steps.length + 1);
  const liveState: StepState = stateReceived ? 'done' : linkStatus === 'reconnecting' ? 'error' : 'active';
  const liveDetail = stateReceived
    ? linkStatus === 'live'
      ? 'Authoritative state stream open'
      : 'State cached · reconnecting'
    : linkStatus === 'reconnecting'
      ? `Reconnecting · attempt ${pad2(attempt)}`
      : 'Opening /ws/sim handshake';
  steps.push({ index: liveIndex, label: 'Live link', detail: liveDetail, state: liveState });

  let percent = 0;
  if (manifest) percent += 8;
  else if (catalogReady) percent += 2;
  if (progress) {
    percent += progress.hdri === 'loading' ? 0 : 8;
    percent += progress.robotTotal > 0 ? (progress.robotsDone / progress.robotTotal) * 36 : 36;
    percent += progress.envTotal > 0 ? (progress.envDone / progress.envTotal) * 24 : 24;
    percent += progress.propsTotal > 0 ? (progress.propsDone / progress.propsTotal) * 8 : 8;
  }
  if (stateReceived) percent += 16;
  const pct = Math.min(100, Math.round(percent));

  const note = assetError
    ? `Asset fallback active · ${assetError}`
    : linkStatus === 'reconnecting'
      ? `Live link unavailable — retrying with exponential backoff (attempt ${pad2(attempt)}). The scene keeps its last verified state.`
      : 'Poses are read from the authoritative WebSocket stream; no baked animation is used anywhere in this console.';

  return (
    <div
      className={`boot-overlay${leaving ? ' is-leaving' : ''}`}
      role="status"
      aria-live="polite"
      aria-hidden={leaving || undefined}
      data-testid="boot-overlay"
      data-leaving={String(leaving)}
    >
      <div className="boot-grid" aria-hidden="true" />
      <div className="boot-glow boot-glow--orange" aria-hidden="true" />
      <div className="boot-glow boot-glow--cyan" aria-hidden="true" />

      <div className="boot-top">
        <div className="boot-brand">
          <BrandGlyph size={34} />
          <span>
            ER-SIM <i>/</i> LAB
          </span>
        </div>
        <div className="boot-top-right">
          <span>P0.1 FIELD VALIDATION</span>
          <i aria-hidden="true" />
          <span>MUJOCO → THREE.JS</span>
        </div>
      </div>

      <div className="boot-center">
        <div className="boot-kicker">
          <span className="boot-kicker-line" aria-hidden="true" />
          LIVE PHYSICS HANDSHAKE
        </div>
        <h2 className="boot-title">
          Calibrating <em>the field.</em>
        </h2>
        <p className="boot-lede">
          Rigging robot meshes, Poly Haven set pieces and the HDRI light stage, then joining the
          authoritative physics stream.
        </p>

        <div className="boot-meter">
          <div className="boot-meter-head">
            <span>SYSTEM READINESS</span>
            <span className="boot-pct" data-testid="boot-percent">
              {pad2(pct)}
              <i>%</i>
            </span>
          </div>
          <div
            className="boot-bar"
            role="progressbar"
            aria-valuemin={0}
            aria-valuemax={100}
            aria-valuenow={pct}
            aria-label="Scene loading progress"
          >
            <span style={{ width: `${Math.max(pct, 3)}%` }} />
            <span className="boot-bar-ticks" aria-hidden="true" />
          </div>
        </div>

        <ol className="boot-steps">
          {steps.map((step) => (
            <li key={step.index} className="boot-step" data-state={step.state}>
              <span className="boot-step-index">{step.index}</span>
              <span className={`boot-step-mark boot-step-mark--${step.state}`} aria-hidden="true">
                {step.state === 'done' ? '✓' : step.state === 'error' ? '!' : ''}
              </span>
              <span className="boot-step-label">{step.label}</span>
              <span className="boot-step-detail">{step.detail}</span>
              <span className="boot-step-state">{statusWord(step.state)}</span>
            </li>
          ))}
        </ol>

        <p className={`boot-note${assetError || linkStatus === 'reconnecting' ? ' is-warn' : ''}`}>{note}</p>
      </div>

      <div className="boot-foot">
        <span>MuJoCo → WebSocket → Three.js</span>
        <span className="boot-foot-mid" aria-hidden="true" />
        <span>POSES FROM LIVE PHYSICS · NO BAKED ANIMATION</span>
      </div>
    </div>
  );
}
