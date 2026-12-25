import type { AckInfo, SimState } from '../types';

interface GraspSectionProps {
  state: SimState | null;
  connected: boolean;
  onCommand: (action: string) => void;
  onReset: () => void;
  onPauseToggle: () => void;
  lastAck: AckInfo | null;
  serverError: string | null;
  commandError: string | null;
}

const PHASE_LABEL: Record<string, string> = {
  IDLE: 'IDLE · reset done',
  INITIALIZE: 'INITIALIZE · settle arm',
  APPROACH: 'APPROACH · open hand to cup',
  PRE_GRASP: 'PRE_GRASP · position jaws',
  GRIPPER_CLOSE: 'GRIPPER_CLOSE · close jaws',
  GRASP_VERIFY: 'GRASP_VERIFY · contact check',
  LIFT: 'LIFT · vertical lift',
  TRANSPORT: 'TRANSPORT · carry to pad',
  PLACE: 'PLACE · lower onto pad',
  GRIPPER_OPEN: 'GRIPPER_OPEN · release',
  RETREAT: 'RETREAT · leave target',
  PLACE_VERIFY: 'PLACE_VERIFY · settle check',
  COMPLETED: 'COMPLETED · success',
  GRASP_FAILED: 'GRASP_FAILED',
  OBJECT_DROPPED: 'OBJECT_DROPPED',
  COLLISION: 'COLLISION',
  UNSTABLE: 'UNSTABLE',
  TIMEOUT: 'TIMEOUT',
  ABORTED: 'ABORTED',
  PLACE_FAILED: 'PLACE_FAILED',
};

export function GraspSection({
  state,
  connected,
  onCommand,
  onReset,
  onPauseToggle,
  lastAck,
  serverError,
  commandError,
}: GraspSectionProps) {
  const task = state?.task;
  const phase = task?.phase ?? 'IDLE';
  const active = !!task?.active;
  const paused = !!state?.paused;
  const failed = !!task?.failed;
  const flags = task?.flags;
  const bad = failed || phase === 'GRASP_FAILED' || phase === 'OBJECT_DROPPED' || phase === 'TIMEOUT' || phase === 'ABORTED' || phase === 'PLACE_FAILED';

  return (
    <section className="grasp-section" data-testid="p1-grasp-section" aria-label="P1 grasp task control">
      <div className="grasp-head">
        <div>
          <div className="section-kicker">P1 · REAL GRASP CLOSED LOOP</div>
          <h2 className="grasp-title">Cup transfer task</h2>
        </div>
        <span className={`grasp-status${task?.success ? ' is-ok' : bad ? ' is-bad' : active ? ' is-live' : ''}`} data-testid="p1-task-status">
          {task?.success ? 'SUCCESS' : bad ? 'FAILED' : active ? 'RUNNING' : 'IDLE'}
        </span>
      </div>
      <div className="grasp-phase" data-testid="p1-phase" data-phase={phase}>
        <span className="grasp-phase-key">PHASE</span>
        <span className="grasp-phase-val">{PHASE_LABEL[phase] ?? phase}</span>
      </div>
      <div className="grasp-readout">
        <div><span>TRIAL</span><strong data-testid="p1-trial">{task?.trial_id != null ? `#${String(task.trial_id).padStart(2, '0')}` : '—'}</strong></div>
        <div><span>CUP HEIGHT</span><strong data-testid="p1-cup-height">{task ? `${task.cup_height.toFixed(3)} m` : '—'}</strong></div>
        <div><span>XY ERROR</span><strong data-testid="p1-xy-error">{task ? `${task.cup_xy_error_mm.toFixed(1)} mm` : '—'}</strong></div>
        <div><span>TIME</span><strong>{task ? `${task.task_time_s.toFixed(1)} s` : '—'}</strong></div>
      </div>
      <div className="grasp-flags" aria-label="Task flags">
        {(['grasp', 'lift', 'transport', 'place'] as const).map((key) => (
          <span key={key} className={`grasp-flag${flags?.[key] ? ' is-on' : ''}`} data-testid={`p1-flag-${key}`}>
            {key}
          </span>
        ))}
      </div>
      {task?.fail_reason ? (
        <div className="grasp-fail" role="alert" data-testid="p1-fail-reason">
          FAILURE · {task.fail_reason}
        </div>
      ) : null}
      {task?.success ? (
        <div className="grasp-success" data-testid="p1-success-note">
          Cup placed on target pad · xy error {task.cup_xy_error_mm.toFixed(1)} mm · released and settled.
        </div>
      ) : null}
      <div className="grasp-actions">
        <button type="button" className="grasp-btn grasp-btn--primary" data-testid="p1-start" disabled={!connected || active} onClick={() => onCommand('start_task')}>
          START TASK
        </button>
        <button type="button" className="grasp-btn grasp-btn--danger" data-testid="p1-abort" disabled={!connected || !active} onClick={() => onCommand('abort_task')}>
          ABORT
        </button>
        <button type="button" className="grasp-btn" data-testid="p1-pause" disabled={!connected} onClick={onPauseToggle}>
          {paused ? 'RESUME' : 'PAUSE'}
        </button>
        <button type="button" className="grasp-btn" data-testid="p1-step" disabled={!connected || !paused} onClick={() => onCommand('step')}>
          SINGLE STEP
        </button>
        <button type="button" className="grasp-btn" data-testid="p1-gripper-open" disabled={!connected || active} onClick={() => onCommand('gripper_open')}>
          OPEN JAWS
        </button>
        <button type="button" className="grasp-btn" data-testid="p1-gripper-close" disabled={!connected || active} onClick={() => onCommand('gripper_close')}>
          CLOSE JAWS
        </button>
        <button type="button" className="grasp-btn grasp-btn--ghost" data-testid="p1-reset" disabled={!connected} onClick={onReset}>
          RESET SCENE
        </button>
      </div>
      <div className="grasp-log" data-testid="p1-event-log">
        {(task?.events ?? []).slice(-4).map((ev, i) => (
          <span key={`${ev.phase}-${i}`}>
            {ev.phase} · {Number(ev.t_task ?? 0).toFixed(2)}s
          </span>
        ))}
      </div>
      <div className="grasp-note">
        Fixed-base tabletop task · project parallel-jaw cup adapter · real TALOS arm joints &amp; cup contacts. Not TALOS original gripper.
      </div>
      {commandError || serverError ? (
        <div className="grasp-error" role="alert">{commandError || serverError}</div>
      ) : null}
      {lastAck ? <div className="grasp-ack" aria-hidden="true">ACK · {lastAck.action}</div> : null}
    </section>
  );
}
