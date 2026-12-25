import { useState } from 'react';
import type { AckInfo, SimState } from '../types';

interface P4SectionProps {
  state: SimState | null;
  connected: boolean;
  onCommand: (action: string, payload?: Record<string, unknown>) => void;
  onReset: () => void;
  onPauseToggle: () => void;
  lastAck: AckInfo | null;
  serverError: string | null;
  commandError: string | null;
}

const LAYOUTS = [
  { id: 'two', label: '2 cartons · s+m' },
  { id: 'stack', label: '2 cartons · stack (instability probe)' },
  { id: 'three', label: '3 cartons · s+m+l (experimental)' },
];
const FAULTS = [
  { id: '', label: 'none' },
  { id: 'grasp_miss', label: 'grasp_miss (recover)' },
  { id: 'slip', label: 'slip on last carton (recover)' },
  { id: 'timeout', label: 'timeout stall (recover)' },
  { id: 'collision', label: 'collision (safe stop)' },
  { id: 'unreachable', label: 'unreachable target (IK_FAILED)' },
];

export function P4Section({ state, connected, onCommand, onReset, onPauseToggle, lastAck, serverError, commandError }: P4SectionProps) {
  const [layout, setLayout] = useState('two');
  const [fault, setFault] = useState('');
  const [recovery, setRecovery] = useState(true);
  const p4 = state?.p4 as Record<string, any> | undefined;
  const task = state?.task as Record<string, any> | undefined;
  const active = Boolean(task?.active);
  const phase = String(task?.phase ?? p4?.phase ?? 'IDLE');
  const cargoes = (p4?.cargoes as any[]) ?? [];
  const events = (p4?.events as any[]) ?? [];
  const metrics = (p4?.metrics as Record<string, any>) ?? {};
  const stability = (p4?.stability as Record<string, any>) ?? {};
  const plan = p4?.plan as Record<string, any> | undefined;
  const flags = (p4?.flags as Record<string, boolean>) ?? {};

  return (
    <section className="grasp-section adaptive-section" data-testid="p4-warehouse-section" aria-label="P4 warehouse logistics control">
      <div className="grasp-head">
        <div>
          <div className="section-kicker">P4 · PERCEIVE · PLAN · PICK · PLACE · CHECK</div>
          <h2 className="grasp-title">Warehouse logistics</h2>
        </div>
        <span className={`grasp-status ${active ? 'is-live' : task?.success ? 'is-ok' : task?.failed ? 'is-bad' : ''}`} data-testid="p4-status">
          {active ? 'RUNNING' : task?.success ? 'PASS' : task?.failed ? 'FAILED' : 'IDLE'}
        </span>
      </div>
      <div className="grasp-phase" data-testid="p4-phase" data-phase={phase}>
        <span className="grasp-phase-key">PHASE</span>
        <span className="grasp-phase-val">{phase}</span>
        <span className="grasp-phase-key" style={{ marginLeft: 8 }}>CARTON</span>
        <span className="grasp-phase-val" data-testid="p4-current">{Math.min(Number(p4?.current ?? 0) + 1, Number(p4?.cargo_total ?? 0) || 0)} / {p4?.cargo_total ?? 0}</span>
      </div>
      <div className="grasp-readout">
        <div><span>MODE</span><strong data-testid="p4-mode">{p4?.mode ?? '—'}</strong></div>
        <div><span>FAULT</span><strong data-testid="p4-fault">{p4?.fault ?? 'none'}</strong></div>
        <div><span>RECOVERY</span><strong data-testid="p4-recovery">{p4?.recovery?.kind ?? '—'} · {p4?.recovery?.attempt ?? 0}</strong></div>
        <div><span>IK TRIES</span><strong data-testid="p4-ik">{plan?.ik_precheck_attempts ?? '—'}</strong></div>
        <div><span>GRIP CONTACTS</span><strong data-testid="p4-grip">{p4?.grip_contacts ?? 0}</strong></div>
        <div><span>IN-HAND RGB-D</span><strong data-testid="p4-inhand">{p4?.inhand ? (p4.inhand.used ? 'used' : 'prior') : '—'}</strong></div>
        <div><span>PALLET STABLE</span><strong data-testid="p4-stability">{stability.stable === true ? 'YES' : stability.stable === false ? 'NO' : '—'}</strong></div>
        <div><span>PLACE ERR (mean / max)</span><strong data-testid="p4-place-error">{stability.mean_place_error_mm != null ? `${stability.mean_place_error_mm} / ${stability.max_place_error_mm} mm` : '—'}</strong></div>
      </div>
      <div className="grasp-flags" aria-label="Task flags">
        {['observe', 'grasp', 'lift', 'transport', 'place', 'recovery'].map((key) => (
          <span key={key} className={`grasp-flag${flags[key] ? ' is-on' : ''}`}>{key}</span>
        ))}
      </div>
      {task?.fail_reason ? <div className="grasp-fail" role="alert" data-testid="p4-fail-reason">FAILURE · {String(task.fail_reason)}</div> : null}
      {task?.success ? <div className="grasp-success" data-testid="p4-success-note">All cartons placed on the pallet; support / tilt / speed / place-error checks recorded in the stability panel.</div> : null}

      <div className="adaptive-targets">
        <div className="adaptive-subhead"><span>CARTONS · perceived RGB-D + live physics</span><em>shelf → pallet</em></div>
        <div data-testid="p4-cargo-list" style={{ display: 'grid', gap: 5, marginTop: 6 }}>
          {cargoes.map((c) => (
            <div key={c.id} data-testid={`p4-cargo-${c.id}`} style={{ display: 'grid', gridTemplateColumns: 'auto 1fr auto', gap: 8, alignItems: 'center', fontFamily: "'IBM Plex Mono', monospace", fontSize: 10, padding: '4px 6px', border: '1px solid rgba(232,238,246,.1)', borderRadius: 2 }}>
              <span style={{ width: 10, height: 10, background: c.hex, display: 'inline-block', borderRadius: 1 }} />
              <span>{c.id} · {c.type} · {c.status}{c.place_error_mm != null ? ` · ${c.place_error_mm} mm` : ''}</span>
              <span style={{ color: c.supported ? '#8df5c8' : '#ffc38a' }}>{c.tilt_deg != null ? `${c.tilt_deg}°` : '—'} · {c.supported === true ? 'supported' : c.supported === false ? 'unsupported' : '—'}</span>
            </div>
          ))}
        </div>
      </div>

      <div className="adaptive-targets">
        <div className="adaptive-subhead"><span>PLAN / CONTROL</span><em>layout · fault · recovery</em></div>
        <div style={{ display: 'grid', gap: 5, marginTop: 6 }}>
          <label style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3' }}>LAYOUT
            <select data-testid="p4-layout-select" value={layout} disabled={active} onChange={(e) => setLayout(e.target.value)} style={{ marginLeft: 8, background: '#11161d', color: '#dfe6ee', border: '1px solid #2a3340', fontSize: 10, padding: '3px 4px' }}>
              {LAYOUTS.map((l) => <option key={l.id} value={l.id}>{l.label}</option>)}
            </select>
          </label>
          <label style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3' }}>FAULT
            <select data-testid="p4-fault-select" value={fault} disabled={active} onChange={(e) => setFault(e.target.value)} style={{ marginLeft: 8, background: '#11161d', color: '#dfe6ee', border: '1px solid #2a3340', fontSize: 10, padding: '3px 4px' }}>
              {FAULTS.map((f) => <option key={f.id} value={f.id}>{f.label}</option>)}
            </select>
          </label>
          <label style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3' }}>
            <input type="checkbox" data-testid="p4-recovery-toggle" checked={recovery} disabled={active} onChange={(e) => setRecovery(e.target.checked)} /> recovery enabled
          </label>
        </div>
        <div className="grasp-actions">
          <button type="button" className="grasp-btn grasp-btn--primary" data-testid="p4-start" disabled={!connected || active} onClick={() => onCommand('start_task', { layout, ...(fault ? { fault } : {}), recovery })}>Start P4 task</button>
          <button type="button" className="grasp-btn grasp-btn--danger" data-testid="p4-abort" disabled={!connected || !active} onClick={() => onCommand('abort_task')}>Abort</button>
          <button type="button" className="grasp-btn" data-testid="p4-reset" disabled={!connected || active} onClick={onReset}>Reset</button>
          <button type="button" className="grasp-btn" data-testid="p4-pause" disabled={!connected} onClick={onPauseToggle}>{state?.paused ? 'Resume' : 'Pause'}</button>
        </div>
        {lastAck?.action === 'start_task' ? <div style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3' }} data-testid="p4-last-ack">ack · trial {String((lastAck as unknown as Record<string, unknown>).trial_id ?? '—')}</div> : null}
        {serverError ? <div className="grasp-fail">SERVER · {serverError}</div> : null}
        {commandError ? <div className="grasp-fail">COMMAND · {commandError}</div> : null}
      </div>

      <div className="adaptive-targets">
        <div className="adaptive-subhead"><span>EVENT TRACE · real contact / recovery</span><em>last {events.length}</em></div>
        <div data-testid="p4-events" style={{ display: 'grid', gap: 2, maxHeight: 120, overflow: 'auto', fontFamily: 'monospace', fontSize: 9, color: '#9aa6b5', marginTop: 4 }}>
          {events.slice(-10).map((e, i) => (
            <div key={i}>{String(e.t_task ?? e.t_sim ?? '')}s · {String(e.phase)}{e.reason ? ` · ${String(e.reason)}` : ''}{e.force_N != null ? ` · ${e.force_N} N` : ''}{e.verify_mm != null ? ` · ${e.verify_mm} mm` : ''}</div>
          ))}
        </div>
      </div>
      {p4?.metrics && Object.keys(metrics).length > 0 ? (
        <div className="adaptive-targets">
          <div className="adaptive-subhead"><span>FINAL METRICS</span><em>task-scoped</em></div>
          <div data-testid="p4-metrics" style={{ fontFamily: 'monospace', fontSize: 9, color: '#9aa6b5', lineHeight: 1.6 }}>
            moved {String(metrics.cargo_moved ?? '—')}/{String(metrics.cargo_total ?? '—')} · recovered {String(metrics.recovered ?? '—')} · time {String(metrics.task_time_s ?? '—')} s · guard {String(metrics.numeric_guard_triggered ?? '—')}
          </div>
        </div>
      ) : null}
    </section>
  );
}
