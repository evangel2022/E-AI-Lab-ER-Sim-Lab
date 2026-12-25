import type { KeyboardEvent } from 'react';
import type { LinkStatus, ScenarioSummary } from '../types';
import { pad2 } from '../lib/format';
import { BrandGlyph } from './Icons';

interface TopBarProps {
  scenarios: ScenarioSummary[];
  activeId: string;
  onSelect: (id: string) => void;
  linkStatus: LinkStatus;
  attempt: number;
  physicsLabel: string | null;
}

function linkText(status: LinkStatus, attempt: number): string {
  if (status === 'live') return 'LIVE';
  if (status === 'reconnecting') return `RECONNECTING · ${pad2(attempt)}`;
  return 'SYNCING';
}

export function TopBar({ scenarios, activeId, onSelect, linkStatus, attempt, physicsLabel }: TopBarProps) {
  const handleTabKey = (event: KeyboardEvent<HTMLButtonElement>, index: number) => {
    if (event.key !== 'ArrowRight' && event.key !== 'ArrowLeft') return;
    event.preventDefault();
    const next = (index + (event.key === 'ArrowRight' ? 1 : -1) + scenarios.length) % scenarios.length;
    const target = scenarios[next];
    if (!target) return;
    onSelect(target.id);
    requestAnimationFrame(() => {
      document.getElementById(`scene-tab-${target.id}`)?.focus();
    });
  };

  return (
    <header className="topbar">
      <div className="brand" aria-label="ER-Sim Lab">
        <BrandGlyph size={34} className="brand-glyph" />
        <div className="brand-text">
          <div className="brand-name">
            ER-SIM <span className="brand-slash">/</span> LAB
          </div>
          <div className="brand-sub">FIELD VALIDATION CONSOLE</div>
        </div>
        <div className="brand-badge">
          <span className="brand-badge-dot" aria-hidden="true" />
          {activeId === 'warehouse_logistics' ? 'P4 WAREHOUSE LOGISTICS' : activeId === 'multi_robot' ? 'P5 MULTI-ROBOT · SIM ONLY' : activeId === 'home_generalist' ? 'P3 FIELD VALIDATION' : activeId === 'home_adaptive' ? 'P2 FIELD VALIDATION' : 'P1 FIELD VALIDATION'}
        </div>
      </div>

      <nav className="scene-tabs" aria-label="Scenarios" role="tablist">
        {scenarios.length === 0 ? (
          <>
            <span className="scene-tab scene-tab--skeleton" aria-hidden="true" />
            <span className="scene-tab scene-tab--skeleton" aria-hidden="true" />
            <span className="scene-tab scene-tab--skeleton" aria-hidden="true" />
          </>
        ) : (
          scenarios.map((scenario, index) => {
            const active = scenario.id === activeId;
            return (
              <button
                key={scenario.id}
                type="button"
                role="tab"
                id={`scene-tab-${scenario.id}`}
                aria-selected={active}
                aria-controls="ersim-stage"
                tabIndex={active ? 0 : -1}
                className={`scene-tab${active ? ' is-active' : ''}`}
                data-testid={`scene-tab-${scenario.id}`}
                data-scenario={scenario.id}
                onClick={() => onSelect(scenario.id)}
                onKeyDown={(event) => handleTabKey(event, index)}
              >
                <span className="scene-tab-index">{pad2(scenario.index ?? index + 1)}</span>
                <span className="scene-tab-label">{scenario.title}</span>
                <span className="scene-tab-marker" aria-hidden="true" />
              </button>
            );
          })
        )}
      </nav>

      <div className="topbar-right">
        {physicsLabel ? <span className="topbar-physics">{physicsLabel}</span> : null}
        <span className="topbar-link-caption">WS LINK</span>
        <div
          className={`link-pill link-pill--${linkStatus}`}
          role="status"
          aria-live="polite"
          data-testid="link-status"
          data-status={linkStatus}
        >
          <span className="link-dot" aria-hidden="true" />
          <span className="link-text">{linkText(linkStatus, attempt)}</span>
        </div>
      </div>
    </header>
  );
}
