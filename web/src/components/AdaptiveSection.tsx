import { useState } from 'react';
import type { AckInfo, SimState } from '../types';

interface AdaptiveSectionProps {
  state: SimState | null;
  connected: boolean;
  onCommand: (action: string, payload?: Record<string, unknown>) => void;
  onReset: () => void;
  onPauseToggle: () => void;
  lastAck: AckInfo | null;
  serverError: string | null;
  commandError: string | null;
}

const PHASE_LABEL: Record<string, string> = {
  IDLE: 'IDLE · scene ready',
  SCENE_OBSERVATION: 'SCENE_OBSERVATION · RGB-D capture',
  OBJECT_ESTIMATION: 'OBJECT_ESTIMATION · cup / target / obstacle',
  TARGET_SELECTION: 'TARGET_SELECTION · validate perceived target',
  MOTION_PLANNING: 'MOTION_PLANNING · IK + obstacle clearance',
  PRE_GRASP: 'PRE_GRASP · closed-loop approach',
  CONTACT_APPROACH: 'CONTACT_APPROACH · open jaws around cup',
  GRASP_VERIFY: 'GRASP_VERIFY · contact / creep control',
  LIFT_VERIFY: 'LIFT_VERIFY · contact-stable lift',
  CLOSED_LOOP_TRANSPORT: 'CLOSED_LOOP_TRANSPORT · carry above obstacle',
  TARGET_REESTIMATION: 'TARGET_REESTIMATION · second RGB-D look',
  PLACE: 'PLACE · lower onto perceived target',
  GRIPPER_OPEN_PLACE: 'RELEASE · open jaws',
  RELEASE_VERIFY: 'RELEASE_VERIFY · settle + verify',
  TASK_COMPLETED: 'TASK_COMPLETED · success',
  PERCEPTION_FAILED: 'PERCEPTION_FAILED',
  IK_FAILED: 'IK_FAILED',
  COLLISION: 'COLLISION',
  GRASP_FAILED: 'GRASP_FAILED',
  SLIPPING: 'SLIPPING',
  OBJECT_DROPPED: 'OBJECT_DROPPED',
  CONTROL_UNSTABLE: 'CONTROL_UNSTABLE',
  CONTACT_ABNORMAL: 'CONTACT_ABNORMAL',
  TIMEOUT: 'TIMEOUT',
  ABORTED: 'ABORTED',
  PLACE_FAILED: 'PLACE_FAILED',
  FAILURE_CLASSIFICATION: 'FAILURE_CLASSIFICATION · classify failure',
  ROBOT_SAFE_STATE: 'ROBOT_SAFE_STATE · open jaws / retract',
  OBJECT_STATE_REESTIMATION: 'OBJECT_STATE_REESTIMATION · re-observe cup (RGB-D)',
  RECOVERY_PLANNING: 'RECOVERY_PLANNING · replan from observed pose',
  REGRASP_OR_REPLAN: 'REGRASP_OR_REPLAN · re-grasp / re-place',
  RECOVERY_VERIFY: 'RECOVERY_VERIFY · verify recovered task',
  RESUME_OR_ABORT: 'RESUME_OR_ABORT',
  RECOVERY_FAILED: 'RECOVERY_FAILED',
};

const CONTACT_LABEL: Record<string, string> = {
  NO_CONTACT: 'NO CONTACT',
  INITIAL_CONTACT: 'INITIAL CONTACT',
  STABLE_GRASP: 'STABLE GRASP',
  SLIPPING: 'SLIPPING',
  OBJECT_DROPPED: 'OBJECT DROPPED',
  CONTACT_ABNORMAL: 'CONTACT ABNORMAL',
  COLLISION: 'COLLISION',
};

const TARGETS = [
  { key: 'T0', label: 'T0 · A', xy: [0.600, -0.273] },
  { key: 'T1', label: 'T1 · B', xy: [0.640, -0.305] },
  { key: 'T2', label: 'T2 · C', xy: [0.620, -0.355] },
];

function num(v: unknown, digits = 1): string {
  return typeof v === 'number' && Number.isFinite(v) ? v.toFixed(digits) : '—';
}

export function AdaptiveSection({
  state,
  connected,
  onCommand,
  onReset,
  onPauseToggle,
  lastAck,
  serverError,
  commandError,
}: AdaptiveSectionProps) {
  const task = state?.task;
  const p2 = state?.p2;
  const p3 = state?.p3 ?? p2;
  const isP3 = !!p3?.cup_type;
  const phase = task?.phase ?? 'IDLE';
  const active = !!task?.active;
  const paused = !!state?.paused;
  const failed = !!task?.failed;
  const flags = task?.flags;
  const per = p2?.perception;
  const ctl = p2?.control;
  const con = p2?.contact;
  const rst = p2?.reset;
  const p31 = p3?.p3_1;
  const obsSeq = p2?.observation_seq ?? 0;
  const debug = !!p2?.debug;
  const [fault, setFault] = useState('');
  const [recoveryOn, setRecoveryOn] = useState(true);
  const recoveryState = p3?.recovery_state ?? task?.recovery ?? null;
  const recoverySteps = (recoveryState?.executed ?? []) as string[];
  const bad = failed || ['GRASP_FAILED', 'OBJECT_DROPPED', 'TIMEOUT', 'ABORTED', 'PLACE_FAILED', 'PERCEPTION_FAILED', 'IK_FAILED', 'SLIPPING', 'CONTROL_UNSTABLE', 'COLLISION', 'CONTACT_ABNORMAL'].includes(phase);
  const imgSrc = per?.image_overlay ? `${per.image_overlay}${per.image_overlay.includes('?') ? '&' : '?'}v=${obsSeq}` : null;

  const flagsList = ['perception', 'grasp', 'lift', 'transport', 'place'] as const;

  return (
    <section className="grasp-section adaptive-section" data-testid={isP3 ? 'p3-generalist-section' : 'p2-adaptive-section'} aria-label={isP3 ? 'P3 generalist adaptive grasp control' : 'P2 adaptive grasp control'}>
      <div className="grasp-head">
        <div>
          <div className="section-kicker">{isP3 ? 'P3 · GENERALIZE · ALIGN · RECOVER' : 'P2 · PERCEIVE · CLOSED-LOOP · ADAPT'}</div>
          <h2 className="grasp-title">{isP3 ? 'Generalist cup transfer' : 'Adaptive cup transfer'}</h2>
        </div>
        <span className={`grasp-status${task?.success ? ' is-ok' : bad ? ' is-bad' : active ? ' is-live' : ''}`} data-testid={isP3 ? 'p3-task-status' : 'p2-task-status'}>
          {task?.success ? (task?.recovered ? 'RECOVERED' : 'SUCCESS') : bad ? 'FAILED' : active ? 'RUNNING' : 'IDLE'}
        </span>
      </div>
      <div className="grasp-phase" data-testid="p2-phase" data-phase={phase}>
        <span className="grasp-phase-key">PHASE</span>
        <span className="grasp-phase-val">{PHASE_LABEL[phase] ?? phase}</span>
      </div>
      <div className="grasp-readout">
        <div><span>TRIAL</span><strong data-testid="p2-trial">{task?.trial_id != null ? `#${String(task.trial_id).padStart(2, '0')}` : '—'}</strong></div>
        <div><span>CUP HEIGHT</span><strong>{task ? `${task.cup_height.toFixed(3)} m` : '—'}</strong></div>
        <div><span>XY ERROR</span><strong data-testid="p2-xy-error">{task ? `${task.cup_xy_error_mm.toFixed(1)} mm` : '—'}</strong></div>
        <div><span>TIME</span><strong>{task ? `${task.task_time_s.toFixed(1)} s` : '—'}</strong></div>
      </div>
      {isP3 ? (
        <div className="adaptive-targets p3-cup-select">
          <div className="adaptive-subhead"><span>CUP TYPE · real assets &amp; collision</span><em>handle collision + yaw-aware grasp</em></div>
          <div className="adaptive-target-row">
            {[{ k: 'mug', l: 'MUG' }, { k: 'espresso', l: 'ESPRESSO' }, { k: 'tumbler', l: 'TUMBLER' }].map((c) => (
              <button key={c.k} type="button" className={`grasp-btn adaptive-target-btn${p3?.cup_type === c.k ? ' is-selected' : ''}`}
                data-testid={`p3-cup-${c.k}`} disabled={!connected || active}
                onClick={() => onCommand('select_cup', { cup_type: c.k })}>{c.l}</button>
            ))}
            <span className="adaptive-target-cur" data-testid="p3-cup-current">{p3?.cup_type ?? '—'}</span>
          </div>
          <div className="adaptive-target-row p3-yaw-row">
            <span className="p3-yaw-label">HANDLE DIR</span>
            {[-20, 0, 20].map((deg) => (
              <button key={deg} type="button"
                className={`grasp-btn adaptive-target-btn${Math.abs((p3?.handle_dir_requested_deg ?? 0) - deg) < 1 && p3?.handle_applicable ? ' is-selected' : ''}`}
                data-testid={`p3-yaw-${deg < 0 ? '-20' : deg === 0 ? '0' : '20'}`}
                disabled={!connected || active || p3?.handle_applicable === false}
                title={p3?.handle_applicable === false ? 'tumbler is axisymmetric — yaw not applicable' : `reset cup with handle direction ${deg} deg`}
                onClick={() => onCommand('set_yaw', { yaw_deg: deg })}>
                {deg > 0 ? `+${deg}°` : `${deg}°`}
              </button>
            ))}
            <span className="adaptive-target-cur" data-testid="p3-yaw-current">{p3?.handle_applicable ? `${num(p3?.handle_dir_requested_deg, 0)}°` : 'n/a · tumbler'}</span>
          </div>
        </div>
      ) : null}
      <div className="grasp-flags" aria-label="Task flags">
        {flagsList.map((key) => (
          <span key={key} className={`grasp-flag${flags?.[key] ? ' is-on' : ''}`} data-testid={`p2-flag-${key}`}>
            {key}
          </span>
        ))}
      </div>
      {task?.fail_reason ? (
        <div className="grasp-fail" role="alert" data-testid="p2-fail-reason">FAILURE · {task.fail_reason}{p2?.perception?.errors?.length ? ` · ${p2.perception.errors[0]}` : ''}</div>
      ) : null}
      {task?.success ? (
        <div className="grasp-success" data-testid="p2-success-note">
          Perceived, grasped, carried and placed · final xy {num(task.cup_xy_error_mm, 1)} mm on target pad · slip events {task.slip_events ?? 0} · drop events {task.drop_events ?? 0}.
        </div>
      ) : null}

      <div className="adaptive-targets">
        <div className="adaptive-subhead"><span>TARGET SELECTION</span><em>manual preset · perceived teal pad</em></div>
        <div className="adaptive-target-row">
          {TARGETS.map((t) => (
            <button
              key={t.key}
              type="button"
              className={`grasp-btn adaptive-target-btn${p2?.target?.id === t.key ? ' is-selected' : ''}`}
              data-testid={`p2-target-${t.key}`}
              disabled={!connected || active}
              title={`x=${t.xy[0].toFixed(3)} m, y=${t.xy[1].toFixed(3)} m (MuJoCo)`}
              onClick={() => onCommand('select_target', { target_key: t.key })}
            >
              {t.label}
            </button>
          ))}
          <span className="adaptive-target-cur" data-testid="p2-target-current">
            {p2?.target ? `(${num(p2.target.x, 3)}, ${num(p2.target.y, 3)})` : '—'}
          </span>
        </div>
      </div>

      <div className="adaptive-obs">
        <div className="adaptive-subhead"><span>CAMERA OBSERVATION</span><em>MuJoCo RGB-D 640×480 · no GT in control</em></div>
        {imgSrc ? (
          <img className="adaptive-obs-img" data-testid="p2-observation" src={imgSrc} alt="MuJoCo camera with perception overlay: cup, target and obstacle" />
        ) : (
          <div className="adaptive-obs-placeholder" data-testid="p2-observation-placeholder">waiting for camera frame — reset or start a task</div>
        )}
        <div className="adaptive-obs-meta">
          <span>seq <b>{obsSeq}</b></span>
          <span>perception <b>{num(per?.timing_ms?.total, 0)} ms</b></span>
          <span className={`adaptive-conf${(per?.cup?.confidence ?? 0) >= 0.6 ? '' : ' is-low'}`}>cup conf <b>{num(per?.cup?.confidence, 2)}</b></span>
          <span className="adaptive-dot">·</span>
          <span>target conf <b>{num(per?.target?.confidence, 2)}</b></span>
        </div>
      </div>

      <div className="adaptive-grid">
        <div className="adaptive-card">
          <div className="adaptive-card-title">PERCEPTION · estimate (GT not used)</div>
          <dl>
            <dt>cup xy</dt><dd data-testid="p2-perc-cup">{per?.cup ? `${num(per.cup.x, 3)}, ${num(per.cup.y, 3)} m` : '—'}</dd>
            <dt>{isP3 ? 'handle dir / yaw' : 'cup yaw'}</dt><dd data-testid={isP3 ? 'p3-perc-yaw' : undefined}>{per?.cup ? (per.cup.yaw_deg != null ? `${num(per.cup.yaw_deg, 1)}°` : (isP3 ? 'n/a (tumbler)' : '—')) : '—'}</dd>
            {isP3 ? <><dt>handle pixels</dt><dd data-testid="p3-handle-pixels">{per?.cup?.handle_pixels ?? 0} · {per?.cup ? (per.cup.handles_visible ? 'visible' : 'none') : '—'}</dd></> : null}
            <dt>target xy</dt><dd data-testid="p2-perc-target">{per?.target ? `${num(per.target.x, 3)}, ${num(per.target.y, 3)} m` : '—'}</dd>
            <dt>obstacle</dt><dd data-testid="p2-perc-obstacle">{per?.obstacle ? `${num(per.obstacle.x, 3)}, ${num(per.obstacle.y, 3)} · top ${num(per.obstacle.z_top, 3)}` : 'none'}</dd>
            <dt>perception err</dt><dd>{per?.eval ? `cup ${num(per.eval.cup_xy_err_mm, 1)} mm · yaw ${num(per.eval.cup_yaw_err_deg, 1)}° · target ${num(per.eval.target_xy_err_mm, 1)} mm` : '—'}</dd>
            <dt>re-estimated</dt><dd>{p3?.perception?.reestimate ? 'yes (before place)' : '—'}</dd>
            {isP3 ? <><dt>cup class</dt><dd data-testid="p3-cup-class">{p3?.cup_type ?? '—'} · {p3?.handle_applicable ? 'handled' : 'axisymmetric'}</dd>
              <dt>in-hand cup</dt><dd data-testid="p3-perc-inhand">{p3?.control?.cup_inhand ? `${num(p3.control.cup_inhand.x, 3)}, ${num(p3.control.cup_inhand.y, 3)} m` : '—'}</dd></> : null}
          </dl>
        </div>
        <div className="adaptive-card">
          <div className="adaptive-card-title">CLOSED-LOOP END EFFECTOR</div>
          <dl>
            <dt>target</dt><dd>{ctl?.target ? `${num(ctl.target[0], 3)}, ${num(ctl.target[1], 3)}, ${num(ctl.target[2], 3)}` : '—'}</dd>
            <dt>actual</dt><dd>{ctl?.actual ? `${num(ctl.actual[0], 3)}, ${num(ctl.actual[1], 3)}, ${num(ctl.actual[2], 3)}` : '—'}</dd>
            <dt>pos err</dt><dd data-testid="p2-ctl-pos-err">{num(ctl?.pos_err_mm, 1)} mm</dd>
            <dt>max / mean err</dt><dd>{num(ctl?.max_pos_err_mm, 1)} / {num(ctl?.mean_pos_err_mm, 1)} mm</dd>
            <dt>max rot err</dt><dd>{num(ctl?.max_rot_err_deg, 1)}°</dd>
            <dt>joint step / speed</dt><dd>{num(ctl?.max_joint_step_rad, 4)} rad · {num(ctl?.max_joint_speed, 2)} rad/s</dd>
            <dt>joint limit hits</dt><dd>{ctl?.joint_limit_hits ?? '—'}</dd>
          </dl>
        </div>
      </div>

      {isP3 ? (
        <div className="adaptive-grid">
          <div className="adaptive-card">
            <div className="adaptive-card-title">YAW ALIGNMENT · wrist target vs actual</div>
            <dl>
              <dt>yaw target (initial)</dt><dd data-testid="p3-yaw-cmd">{ctl?.yaw_cmd_deg != null ? `${num(ctl.yaw_cmd_deg, 1)}°` : '—'}</dd>
              <dt>yaw actual</dt><dd data-testid="p3-yaw-actual">{ctl?.yaw_actual_deg != null ? `${num(ctl.yaw_actual_deg, 1)}°` : '—'}</dd>
              <dt>yaw tracking err</dt><dd data-testid="p3-yaw-err">{ctl?.yaw_err_deg != null ? `${num(ctl.yaw_err_deg, 2)}°` : '—'}</dd>
              <dt>perception yaw err</dt><dd>{num(per?.eval?.cup_yaw_err_deg, 2)}°{p3?.handle_applicable ? '' : ' (n/a)'}</dd>
              <dt>handle dir</dt><dd>{per?.cup?.handle_angle_deg != null ? `${num(per.cup.handle_angle_deg, 1)}°` : '—'}</dd>
              <dt>jaw / adapter</dt><dd>{p3?.plan?.jaw_close != null ? `close ${num(p3.plan.jaw_close, 3)} m` : '—'} · project parallel-jaw</dd>
            </dl>
          </div>
          <div className="adaptive-card">
            <div className="adaptive-card-title">CLOSED-LOOP PLACEMENT · no fixed +18 mm bias</div>
            <dl>
              <dt>in-hand offset</dt><dd data-testid="p3-inhand">{ctl?.inhand_used ? `${ctl?.inhand_offset_mm ? `${num(ctl.inhand_offset_mm[0], 1)}, ${num(ctl.inhand_offset_mm[1], 1)}, ${num(ctl.inhand_offset_mm[2], 1)} mm` : '—'}` : 'fallback (0,0)'}</dd>
              <dt>in-hand err</dt><dd data-testid="p3-inhand-err">{ctl?.cup_inhand_xy_err_mm != null ? `${num(ctl.cup_inhand_xy_err_mm, 1)} mm` : 'fallback'}</dd>
              <dt>post-release verify</dt><dd data-testid="p3-place-verify">{ctl?.place_error_verify_mm != null ? `${num(ctl.place_error_verify_mm, 1)} mm` : '—'}</dd>
              <dt>final cup xy err</dt><dd data-testid="p3-final-xy">{ctl?.cup_xy_err_mm_final != null ? `${num(ctl.cup_xy_err_mm_final, 2)} mm` : '—'}</dd>
              <dt>re-place corrections</dt><dd data-testid="p3-place-adjust">{ctl?.place_adjustments ?? 0} / 2 · trigger &gt; {num(ctl?.place_verify_tol_mm ?? 8, 0)} mm</dd>
              <dt>acceptance / support</dt><dd data-testid="p3-place-policy">≤ {num(ctl?.place_accept_mm ?? 20, 0)} mm · {p31?.cup_supported ? 'supported on pad' : (p31?.cup_supported === false ? 'NOT supported' : '—')} · {p31?.cup_on_target_pad ? 'on target pad' : 'off pad'}{p31?.place_accept_used ? ' · accepted at limit' : ''}</dd>
              <dt>place method</dt><dd>RGB-D in-hand offset → re-estimated target → contact lower → post-release RGB-D verify</dd>
            </dl>
          </div>
        </div>
      ) : null}

      <div className="adaptive-contact">
        <div className="adaptive-subhead"><span>CONTACT &amp; SLIP FEEDBACK</span><em>MuJoCo contact forces · not hardware sensors</em></div>
        <div className="adaptive-contact-row">
          <span className={`adaptive-contact-badge state-${(con?.state ?? 'NO_CONTACT').toLowerCase()}`} data-testid="p2-contact-state">{CONTACT_LABEL[con?.state ?? 'NO_CONTACT'] ?? con?.state ?? 'NO CONTACT'}</span>
          <span>contacts <b data-testid="p2-contact-count">{con?.count ?? 0}</b></span>
          <span>force Σ <b>{num(con?.force_sum_N, 1)} N</b></span>
          <span>max <b>{num(con?.force_max_N, 1)} N</b></span>
          <span>slip events <b data-testid="p2-slip-events">{con?.slip_events ?? 0}</b></span>
          <span>drops <b data-testid="p2-drop-events">{con?.drop_events ?? 0}</b></span>
          {isP3 ? <><span>handle <b data-testid="p3-handle-contacts">{con?.handle_contacts ?? 0}</b></span><span>collisions <b>{con?.collision_count ?? 0}</b></span><span>abnormal <b>{con?.contact_abnormal_count ?? 0}</b></span><span>grip drift <b data-testid="p3-grip-drift">{num(con?.grip_drift_max_mm, 1)}</b> mm · tighten {con?.grip_stability_tighten ?? 0}</span></> : null}
        </div>
        <div className="adaptive-contact-log" data-testid="p2-contact-log">
          {(con?.contact_states ?? []).slice(-6).map((c, i) => (
            <span key={`${c.t}-${i}`}>{num(c.t, 2)}s {c.state} · n={c.n} · F={num(c.force, 1)}N</span>
          ))}
        </div>
      </div>

      {isP3 ? (
        <div className={`adaptive-contact p3-recovery${recoveryState ? ' is-active-recovery' : ''}`} data-testid="p3-recovery-panel">
          <div className="adaptive-subhead"><span>FAULT DETECTION &amp; AUTONOMOUS RECOVERY</span><em>FAILURE_CLASSIFICATION → SAFE → RE-OBSERVE → REPLAN → VERIFY</em></div>
          <div className="adaptive-contact-row">
            <span className={`adaptive-contact-badge ${recoveryState ? (recoveryState.success === false || task?.failed ? 'state-contact_abnormal' : 'state-stable_grasp') : 'state-no_contact'}`} data-testid="p3-recovery-state">
              {recoveryState ? (recoveryState.success === true ? 'RECOVERED' : (recoveryState.success === false || task?.failed ? 'RECOVERY FAILED' : 'RECOVERING')) : 'NO RECOVERY TRIGGERED'}
            </span>
            <span>fault <b data-testid="p3-recovery-fault">{task?.fault ?? '—'}</b></span>
            <span>original <b data-testid="p3-recovery-original">{recoveryState?.original_failure ?? '—'}</b></span>
            <span>class <b data-testid="p3-recovery-class">{recoveryState?.classification ?? '—'}</b></span>
            <span>attempts <b>{recoveryState?.attempt ?? 0}</b> / 1</span>
          </div>
          <div className="adaptive-contact-row" data-testid="p3-recovery-p31">
            <span>IK precheck <b data-testid="p3-ik-precheck">{p31?.ik_precheck_ok == null ? '—' : (p31.ik_precheck_ok ? 'PASS' : 'UNREACHABLE')}</b></span>
            <span>fallback <b data-testid="p3-ik-fallback">{p31?.fallback_used ? String(p31.fallback_label ?? 'yes') : (p31?.ik_unreachable ? 'none · safe stop' : (p31?.ik_precheck_ok === false ? '—' : 'not needed'))}</b></span>
            <span>safe state <b data-testid="p3-safe-state">{p31?.safe_state_ok == null ? '—' : (p31.safe_state_ok ? 'OK' : 'FAIL')}</b></span>
            <span>control stable <b data-testid="p3-control-stable">{p31?.control_stable == null ? '—' : (p31.control_stable ? 'YES' : 'NO')}</b></span>
            <span>reachability <b data-testid="p3-reachability">{p31?.reachability_ok == null ? '—' : (p31.reachability_ok ? 'OK' : 'FAIL')}</b></span>
            <span>numeric guard <b data-testid="p3-numeric-guard">{p31?.numeric_guard_triggered ? 'TRIGGERED' : 'clean'}</b></span>
          </div>
          <div className="adaptive-contact-log" data-testid="p3-recovery-steps">
            {recoveryState ? (recoverySteps.length ? recoverySteps.slice(-14).map((s, i) => <span key={`${s}-${i}`}>{s}</span>) : <span>classification pending…</span>) : (
              <span>No failure yet. Fault 注入 + START 将触发真实故障、检测与恢复；掉落后重新观察真实杯位（不复位）。</span>
            )}
          </div>
        </div>
      ) : null}

      <div className="adaptive-grid">
        <div className="adaptive-card">
          <div className="adaptive-card-title">STABILITY-BASED START (not fixed wait)</div>
          <dl>
            <dt>settled in</dt><dd data-testid="p2-reset-settle">{num(rst?.settle_s, 2)} s</dd>
            <dt>stable</dt><dd>{rst?.stable ? 'yes' : rst ? 'no' : '—'}</dd>
            <dt>criteria</dt><dd>arm+torso vel &lt; {num(rst?.arm_vel_tol, 3)} rad/s · adapter &lt; {num(rst?.adapter_speed_tol, 4)} m/s · cup &lt; {num(rst?.cup_speed_tol, 4)} m/s · hold {num(rst?.hold_s, 2)} s</dd>
            <dt>final arms / cup</dt><dd>{num(rst?.final_arm_vel, 4)} rad/s · {num(rst?.final_cup_speed, 4)} m/s</dd>
            <dt>obstacle</dt><dd>{p2?.plan ? (p2.plan.obstacle_near ? `near path · raise to ${num(p2.plan.lift_z, 3)} m · clearance ${num(p2.plan.obstacle_clearance, 3)} m` : `clear · lift z ${num(p2.plan.lift_z, 3)} m`) : '—'}</dd>
          </dl>
        </div>
        <div className="adaptive-card">
          <div className="adaptive-card-title">DEBUG · GROUND TRUTH COMPARISON</div>
          <label className="adaptive-debug-toggle">
            <input type="checkbox" data-testid="p2-debug-toggle" checked={debug} disabled={!connected} onChange={(e) => onCommand('set_debug', { on: e.target.checked })} />
            <span>show GT (evaluation only)</span>
          </label>
          {debug && p2?.gt_debug ? (
            <dl data-testid="p2-gt-debug">
              <dt>GT cup</dt><dd>{num(p2.gt_debug.cup?.x, 3)}, {num(p2.gt_debug.cup?.y, 3)} · yaw {num(p2.gt_debug.cup?.yaw_deg, 1)}°</dd>
              <dt>GT target</dt><dd>{num(p2.gt_debug.target?.x, 3)}, {num(p2.gt_debug.target?.y, 3)}</dd>
              <dt>GT obstacle</dt><dd>{num(p2.gt_debug.obstacle?.x, 3)}, {num(p2.gt_debug.obstacle?.y, 3)} · top {num(p2.gt_debug.obstacle?.top_z, 3)}</dd>
              <dt>cup xy err</dt><dd>{num(per?.eval?.cup_xy_err_mm, 2)} mm · yaw {num(per?.eval?.cup_yaw_err_deg, 2)}°</dd>
            </dl>
          ) : (
            <div className="adaptive-debug-note">GT is hidden from the normal UI. The controller always uses the RGB-D estimate, never the GT block.</div>
          )}
        </div>
      </div>

      <div className="grasp-actions">
        <button type="button" className="grasp-btn grasp-btn--primary" data-testid={isP3 ? 'p3-start' : 'p2-start'} disabled={!connected || active}
          onClick={() => onCommand('start_task', { ...(fault ? { fault } : {}), ...(isP3 ? { recovery: recoveryOn, allow_adjust: true } : {}) })}>
          START TASK
        </button>
        <button type="button" className="grasp-btn grasp-btn--danger" data-testid="p2-abort" disabled={!connected || !active} onClick={() => onCommand('abort_task')}>
          ABORT
        </button>
        <button type="button" className="grasp-btn" data-testid="p2-pause" disabled={!connected} onClick={onPauseToggle}>
          {paused ? 'RESUME' : 'PAUSE'}
        </button>
        <button type="button" className="grasp-btn" data-testid="p2-step" disabled={!connected || !paused} onClick={() => onCommand('step')}>
          SINGLE STEP
        </button>
        <button type="button" className="grasp-btn grasp-btn--ghost" data-testid="p2-reset" disabled={!connected} onClick={onReset}>
          RESET SCENE
        </button>
        <select className="adaptive-fault-select" data-testid={isP3 ? 'p3-fault-select' : 'p2-fault-select'} value={fault} onChange={(e) => setFault(e.target.value)} disabled={active} aria-label="Fault injection for demonstration">
          <option value="">FAULT: none</option>
          {isP3 ? (
            <>
              <option value="collision">collision (handle)</option>
              <option value="gripper_blocked">gripper_blocked</option>
              <option value="timeout">timeout</option>
              <option value="contact_abnormal">contact_abnormal</option>
              <option value="place_failed">place_failed</option>
              <option value="early_release">object_dropped / early_release</option>
              <option value="slip">slip</option>
              <option value="perception_brief">perception_brief</option>
              <option value="weak_grip">weak_grip</option>
            </>
          ) : (
            <>
              <option value="weak_grip">weak_grip</option>
              <option value="early_release">early_release</option>
              <option value="slip">slip</option>
            </>
          )}
        </select>
        {isP3 ? (
          <label className="p3-recovery-toggle" title="When enabled, a detected failure triggers safe-state, RGB-D re-observation, replanning and one recovery attempt.">
            <input type="checkbox" data-testid="p3-recovery-toggle" checked={recoveryOn} disabled={active} onChange={(e) => setRecoveryOn(e.target.checked)} />
            <span>recovery</span>
          </label>
        ) : null}
      </div>

      <div className="adaptive-history" data-testid="p2-history">
        <div className="adaptive-subhead"><span>TASK EXECUTION RECORD</span><em>last runs from backend</em></div>
        {(task?.history ?? []).length === 0 ? (
          <div className="adaptive-debug-note">No trials yet. Start a task or select another target preset.</div>
        ) : (
          <table>
            <thead><tr><th>#</th><th>result</th><th>cup → target</th><th>xy</th><th>slip</th><th>time</th>{isP3 ? <th>rec / adj</th> : null}</tr></thead>
            <tbody>
              {(task?.history ?? []).map((h, i) => {
                const r = h as { trial_id?: number; success?: boolean; cup_key?: string; target_id?: string; cup_xy_err_mm_final?: number; slip_events?: number; task_time_s?: number; fail_reason?: string; recovered?: boolean; place_adjustments?: number; cup_type?: string };
                return (
                  <tr key={`${r.trial_id}-${i}`} className={r.success ? 'is-ok' : 'is-bad'}>
                    <td>{r.trial_id != null ? String(r.trial_id).padStart(2, '0') : '—'}</td>
                    <td>{r.success ? 'COMPLETED' : (r.fail_reason ?? 'FAILED')}</td>
                    <td>{isP3 && r.cup_type ? `${r.cup_type} · ` : ''}{r.cup_key ?? '—'} → {r.target_id ?? '—'}</td>
                    <td>{num(r.cup_xy_err_mm_final, 1)} mm</td>
                    <td>{r.slip_events ?? 0}</td>
                    <td>{num(r.task_time_s, 1)} s</td>
                    {isP3 ? <td>{r.recovered ? 'recovered' : '—'} / {r.place_adjustments ?? 0}</td> : null}
                  </tr>
                );
              })}
            </tbody>
          </table>
        )}
      </div>

      <div className="grasp-log" data-testid="p2-event-log">
        {(task?.events ?? []).slice(-4).map((ev, i) => (
          <span key={`${ev.phase}-${i}`}>
            {ev.phase} · {Number(ev.t_task ?? 0).toFixed(2)}s
          </span>
        ))}
      </div>
      <div className="grasp-note">
        Fixed-base tabletop task · project parallel-jaw cup adapter · real TALOS arm joints · MuJoCo RGB-D perception (RGB + depth, no GT in control) · simulated contact forces (not hardware force sensors).
      </div>
      {commandError || serverError ? (
        <div className="grasp-error" role="alert">{commandError || serverError}</div>
      ) : null}
      {lastAck ? <div className="grasp-ack" aria-hidden="true">ACK · {lastAck.action}</div> : null}
    </section>
  );
}
