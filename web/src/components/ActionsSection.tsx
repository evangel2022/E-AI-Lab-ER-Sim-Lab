import type { AckInfo, ScenarioFeatures, SimState } from '../types';
import { ClashIcon, PauseIcon, PlayIcon, ResetIcon, WaveIcon } from './Icons';
import { SectionHead } from './SectionHead';

interface ActionsSectionProps {
  features: ScenarioFeatures;
  state: SimState | null;
  connected: boolean;
  lastAck: AckInfo | null;
  serverError: string | null;
  commandError: string | null;
  onWave: () => void;
  onReset: () => void;
  onPauseToggle: () => void;
  onLunge: () => void;
}

export function ActionsSection({
  features,
  state,
  connected,
  lastAck,
  serverError,
  commandError,
  onWave,
  onReset,
  onPauseToggle,
  onLunge,
}: ActionsSectionProps) {
  const ready = connected && !!state;
  const mode = state?.mode ?? 'idle';
  const paused = state?.paused === true;
  const waving = mode === 'wave';
  const clashing = mode === 'lunge';
  const waveEnabled = features.wave === true;
  const lungeEnabled = features.lunge === true;

  const error = serverError ?? commandError;
  const ackText = lastAck
    ? `ACK · ${lastAck.action.toUpperCase()} · ${lastAck.ok ? 'ACCEPTED' : 'REJECTED'}`
    : 'COMMAND CHANNEL · READY';
  const statusClass = error ? 'is-error' : lastAck?.ok ? 'is-ok' : 'is-idle';

  return (
    <section className="panel-section actions-section" aria-labelledby="actions-heading" data-testid="actions-section">
      <SectionHead
        index="03"
        title="ACTIONS"
        id="actions-heading"
        meta={<span className="section-kicker">SERVER-AUTHORITATIVE</span>}
      />

      <div className="action-stack">
        {waveEnabled ? (
          <button
            type="button"
            className={`btn btn--primary wave-btn${waving ? ' is-running' : ''}`}
            onClick={onWave}
            disabled={!ready || waving}
            aria-busy={waving}
            aria-label="Wave right arm"
            data-testid="wave-button"
          >
            <span className="btn-icon">
              {waving ? <span className="spinner" aria-hidden="true" /> : <WaveIcon size={18} />}
            </span>
            <span className="btn-label">WAVE RIGHT ARM</span>
            <span className="btn-aside">{waving ? 'EXECUTING' : 'SERVER TARGET'}</span>
          </button>
        ) : null}

        {lungeEnabled ? (
          <button
            type="button"
            className={`btn btn--primary clash-btn${clashing ? ' is-running' : ''}`}
            onClick={onLunge}
            disabled={!ready || clashing}
            aria-busy={clashing}
            aria-label="Clash test"
            data-testid="clash-button"
          >
            <span className="btn-icon">
              {clashing ? <span className="spinner" aria-hidden="true" /> : <ClashIcon size={18} />}
            </span>
            <span className="btn-label">CLASH TEST</span>
            <span className="btn-aside">{clashing ? 'LUNGE ACTIVE' : 'LAUNCH COLLISION'}</span>
          </button>
        ) : null}

        <div className="action-row">
          <button
            type="button"
            className="btn btn--ghost"
            onClick={onReset}
            disabled={!ready}
            title="Restores the initial pose and re-arms the gravity probe / carton stack / clash positions."
            data-testid="reset-button"
          >
            <ResetIcon size={16} />
            <span className="btn-label">RESET</span>
          </button>
          <button
            type="button"
            className={`btn btn--ghost toggle-btn${paused ? ' is-paused' : ''}`}
            onClick={onPauseToggle}
            disabled={!ready}
            aria-pressed={paused}
            aria-label={paused ? 'Resume simulation' : 'Pause simulation'}
            data-testid="pause-button"
            data-paused={String(paused)}
          >
            {paused ? <PlayIcon size={15} /> : <PauseIcon size={16} />}
            <span className="btn-label">{paused ? 'RESUME' : 'PAUSE'}</span>
          </button>
        </div>
      </div>

      <div className={`command-status ${statusClass}`} role="status" aria-live="polite" data-testid="ack-status">
        <span className="command-status-dot" aria-hidden="true" />
        <span className="command-status-text">{error ?? ackText}</span>
      </div>
    </section>
  );
}
