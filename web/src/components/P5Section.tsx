import { useState } from 'react';
import type { AckInfo, SimState } from '../types';

interface P5SectionProps {
  state: SimState | null;
  connected: boolean;
  onCommand: (action: string, payload?: Record<string, unknown>) => void;
  onReset: () => void;
  onPauseToggle: () => void;
  lastAck: AckInfo | null;
  serverError: string | null;
  commandError: string | null;
}

const BEHAVIORS = [
  { id: 'contact', label: 'contact · approach & touch' },
  { id: 'avoid', label: 'avoid · defender evades' },
  { id: 'block', label: 'block · defender holds, attacker retreats' },
  { id: 'attack_defense', label: 'attack_defence · research push (sim only)' },
  { id: 'interrupt', label: 'interrupt · control loss & recovery' },
];
const Y_OFFSETS = [0, 0.03, -0.03];

export function P5Section({ state, connected, onCommand, onReset, onPauseToggle, serverError, commandError }: P5SectionProps) {
  const [behavior, setBehavior] = useState('contact');
  const [yOffset, setYOffset] = useState(0);
  const [pushMm, setPushMm] = useState(8);
  const p5 = state?.p5 as Record<string, any> | undefined;
  const task = state?.task as Record<string, any> | undefined;
  const active = Boolean(task?.active);
  const phase = String(task?.phase ?? p5?.phase ?? 'IDLE');
  const events = (p5?.events as any[]) ?? [];
  const metrics = (p5?.metrics as Record<string, any>) ?? {};
  const rs = (p5?.robot_state as Record<string, string>) ?? {};
  const tools = (p5?.tools as Record<string, any>) ?? {};

  return (
    <section className="grasp-section adaptive-section" data-testid="p5-multi-robot-section" aria-label="P5 multi-robot interaction control">
      <div className="grasp-head">
        <div>
          <div className="section-kicker">P5 · TWO ROBOTS · REAL CONTACT · STATE MACHINES</div>
          <h2 className="grasp-title">Multi-robot interaction</h2>
        </div>
        <span className={`grasp-status ${active ? 'is-live' : task?.success ? 'is-ok' : task?.failed ? 'is-bad' : ''}`} data-testid="p5-status">
          {active ? 'RUNNING' : task?.success ? 'PASS' : task?.failed ? 'FAILED' : 'IDLE'}
        </span>
      </div>
      <div className="grasp-phase" data-testid="p5-phase" data-phase={phase}>
        <span className="grasp-phase-key">PHASE</span>
        <span className="grasp-phase-val">{phase}</span>
        <span className="grasp-phase-key" style={{ marginLeft: 8 }}>BEHAVIOUR</span>
        <span className="grasp-phase-val" data-testid="p5-behavior-current">{p5?.behavior ?? '—'}</span>
      </div>
      <div className="grasp-readout">
        <div><span>ROBOT A</span><strong data-testid="p5-state-a">{rs.A ?? '—'}</strong></div>
        <div><span>ROBOT B</span><strong data-testid="p5-state-b">{rs.B ?? '—'}</strong></div>
        <div><span>CONTACT</span><strong data-testid="p5-contact-state">{p5?.contact_state ?? '—'}</strong></div>
        <div><span>PEAK FORCE</span><strong data-testid="p5-force">{p5?.max_force_N ?? 0} N</strong></div>
        <div><span>CONTACT EPISODES</span><strong data-testid="p5-contact-events">{p5?.contact_events ?? 0}</strong></div>
        <div><span>MIN TOOL DIST</span><strong data-testid="p5-distance">{p5?.min_distance_mm ?? '—'} mm</strong></div>
        <div><span>INTERRUPTED</span><strong data-testid="p5-interrupted">{p5?.interrupted ? 'YES · recovered' : 'no'}</strong></div>
        <div><span>TOOLS</span><strong data-testid="p5-tools">{tools.A ? `${Number(tools.A.world_mj?.[0]).toFixed(2)}, ${Number(tools.A.world_mj?.[1]).toFixed(2)}, ${Number(tools.A.world_mj?.[2]).toFixed(2)}` : '—'}</strong></div>
      </div>
      <div className="grasp-flags" aria-label="Task flags">
        {['contact', 'avoid', 'block', 'attack', 'interrupt', 'recovery'].map((key) => (
          <span key={key} className={`grasp-flag${p5?.behavior === key || (key === 'interrupt' && p5?.interrupted) ? ' is-on' : ''}`}>{key}</span>
        ))}
      </div>
      {task?.fail_reason ? <div className="grasp-fail" role="alert" data-testid="p5-fail-reason">FAILURE · {String(task.fail_reason)}</div> : null}
      {task?.success ? <div className="grasp-success" data-testid="p5-success-note">Behaviour expectation met: real tool-tool contact records, robot state transitions and metrics are captured. Simulation-only research; no real-world attack capability.</div> : null}
      <div style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3', lineHeight: 1.5, marginTop: 6 }}>
        SIMULATION-ONLY RESEARCH · two TALOS fixed-base arms · tool–tool contacts are real MuJoCo forces; no real-world attack capability is modelled or claimed.
      </div>

      <div className="adaptive-targets">
        <div className="adaptive-subhead"><span>BEHAVIOUR</span><em>A ↔ B · centre 0.56, −0.33, 0.995</em></div>
        <div style={{ display: 'grid', gap: 5, marginTop: 6 }}>
          <label style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3' }}>BEHAVIOUR
            <select data-testid="p5-behavior-select" value={behavior} disabled={active} onChange={(e) => setBehavior(e.target.value)} style={{ marginLeft: 8, background: '#11161d', color: '#dfe6ee', border: '1px solid #2a3340', fontSize: 10, padding: '3px 4px' }}>
              {BEHAVIORS.map((b) => <option key={b.id} value={b.id}>{b.label}</option>)}
            </select>
          </label>
          <label style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3' }}>Y OFFSET
            <select data-testid="p5-yoffset-select" value={yOffset} disabled={active} onChange={(e) => setYOffset(Number(e.target.value))} style={{ marginLeft: 8, background: '#11161d', color: '#dfe6ee', border: '1px solid #2a3340', fontSize: 10, padding: '3px 4px' }}>
              {Y_OFFSETS.map((v) => <option key={v} value={v}>{v >= 0 ? '+' : ''}{v.toFixed(2)} m</option>)}
            </select>
          </label>
          <label style={{ fontFamily: 'monospace', fontSize: 9, color: '#8a94a3' }}>PUSH (attack_defence, mm)
            <input data-testid="p5-push-input" type="number" min={0} max={20} step={1} value={pushMm} disabled={active} onChange={(e) => setPushMm(Number(e.target.value))} style={{ marginLeft: 8, width: 52, background: '#11161d', color: '#dfe6ee', border: '1px solid #2a3340', fontSize: 10, padding: '3px 4px' }} />
          </label>
        </div>
        <div className="grasp-actions">
          <button type="button" className="grasp-btn grasp-btn--primary" data-testid="p5-start" disabled={!connected || active} onClick={() => onCommand('start_task', { behavior, y_offset: yOffset, push_mm: pushMm, ...(behavior === 'interrupt' ? { interrupt: true } : {}) })}>Start P5 behaviour</button>
          <button type="button" className="grasp-btn grasp-btn--danger" data-testid="p5-abort" disabled={!connected || !active} onClick={() => onCommand('abort_task')}>Abort</button>
          <button type="button" className="grasp-btn" data-testid="p5-reset" disabled={!connected || active} onClick={onReset}>Reset</button>
          <button type="button" className="grasp-btn" data-testid="p5-pause" disabled={!connected} onClick={onPauseToggle}>{state?.paused ? 'Resume' : 'Pause'}</button>
        </div>
        {serverError ? <div className="grasp-fail">SERVER · {serverError}</div> : null}
        {commandError ? <div className="grasp-fail">COMMAND · {commandError}</div> : null}
      </div>

      <div className="adaptive-targets">
        <div className="adaptive-subhead"><span>STATE MACHINE / CONTACT EVENTS</span><em>per robot + system</em></div>
        <div data-testid="p5-events" style={{ display: 'grid', gap: 2, maxHeight: 130, overflow: 'auto', fontFamily: 'monospace', fontSize: 9, color: '#9aa6b5', marginTop: 4 }}>
          {events.slice(-12).map((e, i) => (
            <div key={i}>{Number(e.t_task ?? 0).toFixed(2)}s · {String(e.event)}{e.robot ? ` · ${String(e.robot)}` : ''}{e.state ? ` · ${String(e.state)}` : ''}{e.force_N != null ? ` · ${String(e.force_N)} N` : ''}</div>
          ))}
        </div>
      </div>
      {p5?.metrics && Object.keys(metrics).length > 0 ? (
        <div className="adaptive-targets">
          <div className="adaptive-subhead"><span>FINAL METRICS</span><em>task-scoped</em></div>
          <div data-testid="p5-metrics" style={{ fontFamily: 'monospace', fontSize: 9, color: '#9aa6b5', lineHeight: 1.6 }}>
            peak {String(metrics.max_contact_force_N ?? '—')} N · contact episodes {String(metrics.contact_events ?? '—')} · min dist {String(metrics.min_tool_distance_mm ?? '—')} mm · goal A {String(metrics.goal_err_A_mm ?? '—')} mm · goal B {String(metrics.goal_err_B_mm ?? '—')} mm · disp B {String(metrics.displacement_B_mm ?? '—')} mm · guard {String(metrics.guard ?? false)}
          </div>
        </div>
      ) : null}
    </section>
  );
}
