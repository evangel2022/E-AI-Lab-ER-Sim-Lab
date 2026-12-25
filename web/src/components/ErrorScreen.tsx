import { AlertIcon, BrandGlyph, ResetIcon } from './Icons';

interface ErrorScreenProps {
  kicker: string;
  title: string;
  message: string;
  detail?: string | null;
  actionLabel: string;
  onAction?: () => void;
  secondaryLabel?: string;
  onSecondary?: () => void;
}

/** Full-screen failure state for unreachable catalog/manifest or missing WebGL. */
export function ErrorScreen({
  kicker,
  title,
  message,
  detail,
  actionLabel,
  onAction,
  secondaryLabel,
  onSecondary,
}: ErrorScreenProps) {
  return (
    <div className="fatal-screen" role="alert" data-testid="error-screen">
      <div className="fatal-grid" aria-hidden="true" />
      <div className="fatal-glow" aria-hidden="true" />
      <div className="fatal-top">
        <div className="boot-brand">
          <BrandGlyph size={34} />
          <span>
            ER-SIM <i>/</i> LAB
          </span>
        </div>
        <span className="fatal-top-tag">P0.1 FIELD VALIDATION</span>
      </div>
      <div className="fatal-body">
        <div className="fatal-icon">
          <AlertIcon size={26} />
        </div>
        <div className="fatal-kicker">{kicker}</div>
        <h1 className="fatal-title">{title}</h1>
        <p className="fatal-message">{message}</p>
        {detail ? <pre className="fatal-detail">{detail}</pre> : null}
        <div className="fatal-actions">
          {onAction ? (
            <button type="button" className="btn btn--primary fatal-btn" onClick={onAction} data-testid="error-action">
              <ResetIcon size={16} />
              <span>{actionLabel}</span>
            </button>
          ) : null}
          {secondaryLabel && onSecondary ? (
            <button type="button" className="btn btn--ghost fatal-btn" onClick={onSecondary}>
              <span>{secondaryLabel}</span>
            </button>
          ) : null}
        </div>
        <p className="fatal-hint">
          Backend expected at the same origin via <code>/api</code> and <code>/ws</code>. Confirm the FastAPI
          process is running and the built console is mounted at <code>/</code>.
        </p>
      </div>
      <div className="fatal-foot">
        <span>MuJoCo → WebSocket → Three.js</span>
        <span>NO BAKED ANIMATION</span>
      </div>
    </div>
  );
}
