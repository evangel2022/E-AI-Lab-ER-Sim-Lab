import type { ApiMeta, ScenarioManifest, ScenarioSummary } from '../types';
import { pad2 } from '../lib/format';
import { resolveAuxiliary } from '../lib/manifest';
import { ArrowUpRight, MouseIcon } from './Icons';

interface HeroProps {
  manifest: ScenarioManifest | null;
  summary: ScenarioSummary | null;
  meta: ApiMeta | null;
  scenarioCount: number;
}

export function Hero({ manifest, summary, meta, scenarioCount }: HeroProps) {
  const title = manifest?.title ?? summary?.title ?? 'ER-Sim Lab';
  const subtitle = manifest?.subtitle ?? summary?.subtitle ?? '';
  const description = manifest?.description ?? summary?.description ?? '';
  const index = manifest?.index ?? summary?.index ?? '01';
  const kicker = manifest?.kicker ?? summary?.kicker ?? 'FIELD VALIDATION';
  const robots = manifest?.robots ?? [];
  const primary = robots.find((robot) => robot.id === manifest?.primary_robot) ?? robots[0];
  const physicsVersion = manifest?.physics?.version ?? meta?.physics?.replace(/^MuJoCo\s*/i, '') ?? '';
  const physicsEngine = manifest?.physics?.engine ?? 'MuJoCo';
  const licenses = Array.from(new Set(robots.map((robot) => robot.license).filter(Boolean))) as string[];
  const licenseUrl = primary?.license_url;
  const auxiliaryCount = resolveAuxiliary(manifest).length;

  return (
    <section className="hero" aria-label="Scenario brief">
      <div className="hero-kicker">
        <span className="hero-kicker-index">SCENE {pad2(index)}</span>
        <span className="hero-kicker-rule" aria-hidden="true" />
        <span className="hero-kicker-label">{kicker}</span>
        <span className="hero-kicker-count" aria-label={`Scene ${Number(index) || 1} of ${scenarioCount || 3}`}>
          {pad2(index)} / {pad2(scenarioCount || 3)}
        </span>
      </div>

      <h1 className="hero-title">{title}</h1>
      {subtitle ? (
        <p className="hero-subtitle">
          <span className="hero-subtitle-dash" aria-hidden="true" />
          <em>{subtitle}</em>
        </p>
      ) : null}

      {description ? <p className="hero-desc">{description}</p> : <div className="hero-desc-skeleton" aria-hidden="true" />}

      {robots.length > 0 ? (
        <div className="hero-chips" aria-label="Scene assets and licenses">
          {robots.map((robot) => (
            <span className="chip chip--robot" key={robot.id}>
              <span className="chip-dot" aria-hidden="true" />
              <span className="chip-strong">{robot.display_name ?? robot.id}</span>
              {typeof robot.joint_count === 'number' ? (
                <span className="chip-dim">{robot.joint_count} DoF</span>
              ) : null}
            </span>
          ))}
          {licenses.length > 0 ? (
            licenseUrl ? (
              <a
                className="chip chip--link"
                href={licenseUrl}
                target="_blank"
                rel="noreferrer"
                title="Open license metadata"
              >
                {licenses.join(' / ')}
                <ArrowUpRight size={11} />
              </a>
            ) : (
              <span className="chip">{licenses.join(' / ')}</span>
            )
          ) : null}
          <span className="chip chip--env">
            <span className="chip-env-mark" aria-hidden="true" />
            Poly Haven · CC0
          </span>
          {physicsVersion ? (
            <span className="chip chip--mono">
              {physicsEngine} {physicsVersion}
            </span>
          ) : null}
          {auxiliaryCount > 0 ? (
            <span className="chip chip--aux" title="Project-generated helper geometry, not third-party final art">
              Aux geometry · pallet
            </span>
          ) : null}
        </div>
      ) : null}

      <div className="hero-hint" aria-hidden="true">
        <MouseIcon size={13} />
        <span>DRAG TO ORBIT</span>
        <i />
        <span>SCROLL TO ZOOM</span>
        <i />
        <span>RIGHT-DRAG TO PAN</span>
      </div>
    </section>
  );
}
