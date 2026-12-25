import { useRef } from 'react';
import type { ContactPair, LinkStatus, ScenarioManifest, SimState } from '../types';
import { fixed, pad2, shortBodyName } from '../lib/format';
import { SectionHead } from './SectionHead';
import { Sparkline } from './Sparkline';

interface TelemetryPanelProps {
  state: SimState | null;
  manifest: ScenarioManifest | null;
  scenarioId: string;
  linkStatus: LinkStatus;
  attempt: number;
  rate: number;
  assetError: string | null;
}

interface TraceSample {
  time: number;
  root: number | null;
}

function isRobotPair(pair: ContactPair, robotIds: string[]): boolean {
  const a = pair.a ?? '';
  const b = pair.b ?? '';
  const ownerA = robotIds.find((id) => a.startsWith(`${id}/`));
  const ownerB = robotIds.find((id) => b.startsWith(`${id}/`));
  return !!ownerA && !!ownerB && ownerA !== ownerB;
}

function formatPair(pair: ContactPair): string {
  return `${shortBodyName(pair.a)} ↔ ${shortBodyName(pair.b)}`;
}

export function TelemetryPanel({
  state,
  manifest,
  scenarioId,
  linkStatus,
  attempt,
  rate,
  assetError,
}: TelemetryPanelProps) {
  const historyRef = useRef<TraceSample[]>([]);
  const historyScenarioRef = useRef('');
  const lastSampleTimeRef = useRef<number | null>(null);

  if (historyScenarioRef.current !== scenarioId) {
    historyScenarioRef.current = scenarioId;
    historyRef.current = [];
    lastSampleTimeRef.current = null;
  }

  const telemetry = state?.telemetry;
  const contacts = state?.contacts;
  const primaryRobotId = manifest?.primary_robot ?? manifest?.robots?.[0]?.id ?? '';
  const robotIds = (manifest?.robots ?? []).map((robot) => robot.id);
  const rootHeight =
    (primaryRobotId ? telemetry?.robot_heights?.[primaryRobotId] : undefined) ??
    telemetry?.root_height ??
    null;
  const contactCount = typeof contacts?.count === 'number' ? contacts.count : null;
  const robotRobot = typeof contacts?.robot_robot === 'number' ? contacts.robot_robot : null;
  const fps = typeof telemetry?.fps === 'number' ? telemetry.fps : null;
  const simTime = typeof state?.sim_time === 'number' ? state.sim_time : null;
  const paused = state?.paused === true;
  const mode = paused ? 'paused' : (state?.mode ?? 'idle');
  const isArena = manifest?.id === 'arena' || (manifest?.features?.lunge ?? false);
  const activeMode = state?.mode === 'wave' || state?.mode === 'lunge';

  // Sample the real root-height trace at ~20 Hz of simulation time (3 s window).
  if (state && simTime !== null) {
    const last = lastSampleTimeRef.current;
    if (last === null || simTime < last || simTime - last >= 0.045) {
      lastSampleTimeRef.current = simTime;
      historyRef.current.push({ time: simTime, root: rootHeight });
      if (historyRef.current.length > 60) historyRef.current.shift();
    }
  }
  const rootSeries = historyRef.current.map((sample) => sample.root);
  const finiteRoots = rootSeries.filter((value): value is number => typeof value === 'number');
  const rootMin = finiteRoots.length ? Math.min(...finiteRoots) : null;
  const rootMax = finiteRoots.length ? Math.max(...finiteRoots) : null;

  const pairs = (contacts?.pairs ?? []).slice(0, 2);
  const hasRobotPair = (contacts?.pairs ?? []).some((pair) => isRobotPair(pair, robotIds));
  const physics = manifest?.physics;
  const engine = physics?.engine ?? 'MuJoCo';
  const version = physics?.version ?? '—';
  const timestep = typeof physics?.timestep === 'number' ? physics.timestep : null;
  const rateHz = typeof physics?.rate_hz === 'number' ? physics.rate_hz : null;

  return (
    <section className="panel-section telemetry" aria-labelledby="telemetry-heading" data-testid="telemetry">
      <SectionHead
        index="01"
        title="TELEMETRY"
        id="telemetry-heading"
        meta={
          <span
            className={`mode-chip${activeMode ? ' is-active' : ''}${paused ? ' is-paused' : ''}${
              state?.mode === 'lunge' ? ' is-clash' : ''
            }`}
            data-testid="mode-chip"
            data-mode={mode}
          >
            <i aria-hidden="true" />
            {mode.toUpperCase()}
          </span>
        }
      />

      {linkStatus !== 'live' ? (
        <div className="link-warning" role="status" data-testid="link-warning">
          <span className="link-warning-dot" aria-hidden="true" />
          {linkStatus === 'reconnecting'
            ? `LINK INTERRUPTED — RECONNECTING · ATTEMPT ${pad2(attempt)}`
            : 'LIVE LINK HANDSHAKE — SYNCING STATE STREAM'}
        </div>
      ) : null}

      <div className="metric-grid">
        <div className="metric metric--lg">
          <span className="metric-label">SIM TIME</span>
          <span className="metric-value">
            <span className="metric-num" data-testid="sim-time">
              {fixed(simTime, 2, '—')}
            </span>
            <span className="metric-unit">s</span>
          </span>
        </div>
        <div className="metric metric--lg">
          <span className="metric-label">ROOT HEIGHT</span>
          <span className="metric-value">
            <span className="metric-num" data-testid="root-height">
              {fixed(rootHeight, 3, '—')}
            </span>
            <span className="metric-unit">m</span>
          </span>
        </div>
        <div className="metric metric--lg">
          <span className="metric-label">CONTACTS</span>
          <span className="metric-value">
            <span className="metric-num" data-testid="contact-count">
              {contactCount === null ? '—' : contactCount}
            </span>
            <span className="metric-unit">ct</span>
          </span>
        </div>
        <div className={`metric metric--sm${isArena ? ' metric--emphasis' : ''}`}>
          <span className="metric-label">
            ROBOT <span className="metric-arrow">↔</span> ROBOT
            {isArena ? <span className="metric-flag">ARENA</span> : null}
          </span>
          <span className="metric-value">
            <span
              className={`metric-num${robotRobot !== null && robotRobot > 0 ? ' is-hot' : ''}`}
              data-testid="robot-robot-count"
            >
              {robotRobot === null ? '—' : robotRobot}
            </span>
            <span className="metric-unit">ct</span>
          </span>
        </div>
        <div className="metric metric--sm">
          <span className="metric-label">PHYSICS FPS</span>
          <span className="metric-value">
            <span className="metric-num" data-testid="physics-fps">
              {fixed(fps, 1, '—')}
            </span>
            <span className="metric-unit">Hz</span>
          </span>
        </div>
        <div className="metric metric--sm">
          <span className="metric-label">WS RATE</span>
          <span className="metric-value">
            <span className="metric-num" data-testid="ws-rate">
              {linkStatus === 'live' ? rate : '—'}
            </span>
            <span className="metric-unit">/s</span>
          </span>
        </div>
      </div>

      <div className="trace">
        <div className="trace-head">
          <span className="trace-title">
            <span className="trace-mark" aria-hidden="true" />
            ROOT TRACE · 3 s
          </span>
          <span className="trace-range">
            {rootMin !== null && rootMax !== null
              ? `${rootMin.toFixed(3)} – ${rootMax.toFixed(3)} m`
              : 'awaiting samples'}
          </span>
        </div>
        <Sparkline values={rootSeries} label="Primary robot root height over the last three seconds of simulation time" />
        <div className="trace-scale" aria-hidden="true">
          <span>−3 s</span>
          <span>NOW</span>
        </div>
      </div>

      <div className={`contact-line${hasRobotPair ? ' is-hot' : ''}`}>
        <span className="contact-line-key">PAIR TRACE</span>
        <span className="contact-line-value" data-testid="contact-pairs">
          {pairs.length > 0 ? pairs.map(formatPair).join('  ·  ') : 'NO CONTACT PAIRS REPORTED'}
        </span>
      </div>

      <div className="spec-row">
        <span className="spec-item">
          <i>ENGINE</i>
          {engine} {version}
        </span>
        <span className="spec-item">
          <i>DT</i>
          {fixed(timestep, 3, '—')} s
        </span>
        {rateHz !== null ? (
          <span className="spec-item">
            <i>SIM HZ</i>
            {rateHz}
          </span>
        ) : null}
        <span className="spec-item">
          <i>SEQ</i>
          {typeof state?.seq === 'number' ? state.seq : '—'}
        </span>
      </div>

      {assetError ? (
        <div className="inline-warning" role="status" data-testid="asset-warning">
          <span className="inline-warning-tag">ASSET</span>
          <span>{assetError}</span>
        </div>
      ) : null}
    </section>
  );
}
