import { useId, useRef, useState } from 'react';
import type { CSSProperties } from 'react';
import type { ControlSpec, SimState } from '../types';
import { clamp, pct, signed } from '../lib/format';
import { SectionHead } from './SectionHead';

interface ControlSectionProps {
  controls: ControlSpec[];
  state: SimState | null;
  connected: boolean;
  onInput: (id: string, value: number) => void;
  onCommit: (id: string, value: number) => void;
}

interface ControlSliderProps {
  control: ControlSpec;
  measured: number | undefined;
  target: number | undefined;
  disabled: boolean;
  onInput: (id: string, value: number) => void;
  onCommit: (id: string, value: number) => void;
}

function ControlSlider({ control, measured, target, disabled, onInput, onCommit }: ControlSliderProps) {
  const inputId = useId();
  const min = typeof control.min === 'number' && Number.isFinite(control.min) ? control.min : -Math.PI;
  const max = typeof control.max === 'number' && Number.isFinite(control.max) ? control.max : Math.PI;
  const fallback = clamp(control.default ?? 0, min, max);
  const serverTarget = typeof target === 'number' && Number.isFinite(target) ? target : undefined;
  const serverValue = clamp(serverTarget ?? measured ?? fallback, min, max);

  // While the pointer/key is held we show the value being commanded; the moment it is
  // released the thumb returns to the server-reported `targets` value. MEASURED is
  // always exactly state.controls[id] — never a locally simulated joint angle.
  const [dragValue, setDragValue] = useState<number | null>(null);
  const dragRef = useRef<number | null>(null);
  const value = dragValue ?? serverValue;
  const fill = pct(value, min, max);

  const handleChange = (next: number) => {
    setDragValue(next);
    dragRef.current = next;
    onInput(control.id, next);
  };

  const finish = () => {
    if (dragRef.current !== null) {
      onCommit(control.id, dragRef.current);
      dragRef.current = null;
    }
    setDragValue(null);
  };

  const label = control.label ?? control.id;
  const joint = control.joint ?? control.id;
  const measuredText = typeof measured === 'number' && Number.isFinite(measured) ? signed(measured, 3) : '—';
  const targetText = dragValue !== null ? signed(dragValue, 3) : serverTarget !== undefined ? signed(serverTarget, 3) : '—';

  return (
    <div className="control" data-testid={`control-${control.id}`}>
      <div className="control-head">
        <div className="control-titles">
          <label className="control-label" htmlFor={inputId}>
            {label}
          </label>
          <span className="control-joint">{joint}</span>
        </div>
        <span className="control-unit">{control.unit ?? 'rad'}</span>
      </div>

      <div className="control-readouts">
        <div className="control-readout">
          <span className="readout-key">MEASURED</span>
          <span className="readout-val">
            <b data-testid={`control-measured-${control.id}`}>{measuredText}</b>
            <i>{control.unit ?? 'rad'}</i>
          </span>
        </div>
        <div className="control-readout control-readout--target">
          <span className="readout-key">
            TARGET{dragValue !== null ? <em> · COMMANDING</em> : null}
          </span>
          <span className="readout-val">
            <b data-testid={`control-target-${control.id}`}>{targetText}</b>
            <i>{control.unit ?? 'rad'}</i>
          </span>
        </div>
      </div>

      <div className="slider-shell">
        <input
          id={inputId}
          className="range"
          type="range"
          min={min}
          max={max}
          step={0.01}
          value={value}
          disabled={disabled}
          style={{ '--fill': `${fill}%` } as CSSProperties}
          aria-label={`${label} joint target`}
          aria-valuetext={`${value.toFixed(2)} radians; measured ${measuredText} radians`}
          data-testid={`control-slider-${control.id}`}
          onChange={(event) => handleChange(Number(event.target.value))}
          onPointerUp={finish}
          onPointerCancel={finish}
          onKeyUp={(event) => {
            if (event.key.startsWith('Arrow') || event.key === 'Home' || event.key === 'End' || event.key === 'PageUp' || event.key === 'PageDown') {
              finish();
            }
          }}
          onBlur={finish}
        />
        <div className="slider-scale" aria-hidden="true">
          <span>{signed(min, 2)}</span>
          <span className="slider-scale-mid">0</span>
          <span>{signed(max, 2)}</span>
        </div>
      </div>
    </div>
  );
}

export function ControlSection({ controls, state, connected, onInput, onCommit }: ControlSectionProps) {
  const disabled = !connected || !state;
  const hasControls = controls.length > 0;

  return (
    <section className="panel-section control-section" aria-labelledby="control-heading" data-testid="control-section">
      <SectionHead
        index="02"
        title="JOINT CONTROL"
        id="control-heading"
        meta={<span className="section-kicker">CONTINUUM</span>}
      />

      {hasControls ? (
        <>
          {controls.map((control) => (
            <ControlSlider
              key={control.id}
              control={control}
              measured={state?.controls?.[control.id]}
              target={state?.targets?.[control.id]}
              disabled={disabled}
              onInput={onInput}
              onCommit={onCommit}
            />
          ))}
          <p className="control-note">
            <span className="note-mark" aria-hidden="true" />
            <code>set_control</code> → real MuJoCo target. The thumb tracks the controller target; MEASURED
            follows live state — no local joint animation.
          </p>
        </>
      ) : (
        <div className="empty-note" data-testid="no-controls-note">
          <span className="empty-note-tag">NO MANUAL JOINT</span>
          <p>
            Arena exposes no free hinge channel. The robots are driven by the server-side clash
            sequence — fire <strong>CLASH TEST</strong> to launch a real physical collision.
          </p>
        </div>
      )}
    </section>
  );
}
