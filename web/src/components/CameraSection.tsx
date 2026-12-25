import type { CameraSpec } from '../types';
import { CameraIcon } from './Icons';
import { SectionHead } from './SectionHead';

interface CameraSectionProps {
  cameras: CameraSpec[];
  activeId: string;
  onSelect: (id: string) => void;
}

export function CameraSection({ cameras, activeId, onSelect }: CameraSectionProps) {
  const columns = cameras.length <= 3 ? Math.max(1, cameras.length) : 2;

  return (
    <section className="panel-section camera-section" aria-labelledby="camera-heading" data-testid="camera-section">
      <SectionHead
        index="04"
        title="CAMERA"
        id="camera-heading"
        meta={<span className="section-kicker">PRESETS</span>}
      />
      <div
        className="camera-grid"
        style={{ gridTemplateColumns: `repeat(${columns}, minmax(0, 1fr))` }}
        role="group"
        aria-label="Camera presets"
      >
        {cameras.map((camera) => {
          const active = camera.id === activeId;
          return (
            <button
              key={camera.id}
              type="button"
              className={`cam-btn${active ? ' is-active' : ''}`}
              onClick={() => onSelect(camera.id)}
              aria-pressed={active}
              data-testid={`camera-preset-${camera.id}`}
              data-camera={camera.id}
              title={`Move camera to ${camera.label ?? camera.id}`}
            >
              <CameraIcon size={14} />
              <span className="cam-label">{camera.label ?? camera.id}</span>
              <span className="cam-indicator" aria-hidden="true" />
            </button>
          );
        })}
      </div>
    </section>
  );
}
