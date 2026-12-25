import type { AckInfo, LinkStatus, ScenarioManifest, SimState } from '../types';
import { resolveCameras } from '../lib/cameras';
import { TelemetryPanel } from './TelemetryPanel';
import { ControlSection } from './ControlSection';
import { ActionsSection } from './ActionsSection';
import { CameraSection } from './CameraSection';
import { GraspSection } from './GraspSection';
import { AdaptiveSection } from './AdaptiveSection';
import { P4Section } from './P4Section';
import { P5Section } from './P5Section';

interface SidePanelProps {
  manifest: ScenarioManifest | null;
  scenarioId: string;
  state: SimState | null;
  linkStatus: LinkStatus;
  attempt: number;
  rate: number;
  assetError: string | null;
  serverError: string | null;
  commandError: string | null;
  lastAck: AckInfo | null;
  connected: boolean;
  cameraPreset: string;
  onCameraSelect: (id: string) => void;
  onControlInput: (id: string, value: number) => void;
  onControlCommit: (id: string, value: number) => void;
  onWave: () => void;
  onReset: () => void;
  onPauseToggle: () => void;
  onLunge: () => void;
  onTaskCommand: (action: string, payload?: Record<string, unknown>) => void;
}

export function SidePanel({
  manifest,
  scenarioId,
  state,
  linkStatus,
  attempt,
  rate,
  assetError,
  serverError,
  commandError,
  lastAck,
  connected,
  cameraPreset,
  onCameraSelect,
  onControlInput,
  onControlCommit,
  onWave,
  onReset,
  onPauseToggle,
  onLunge,
  onTaskCommand,
}: SidePanelProps) {
  const primaryRobot = manifest?.robots?.find((robot) => robot.id === manifest.primary_robot) ?? manifest?.robots?.[0];
  const controls = primaryRobot?.controls ?? [];
  const cameras = resolveCameras(manifest);
  const features = manifest?.features ?? {};

  return (
    <aside className="panel" aria-label="Telemetry and controls" data-testid="side-panel">
      <span className="panel-corner panel-corner--tl" aria-hidden="true" />
      <span className="panel-corner panel-corner--tr" aria-hidden="true" />
      <span className="panel-corner panel-corner--bl" aria-hidden="true" />
      <span className="panel-corner panel-corner--br" aria-hidden="true" />
      <div className="panel-accent" aria-hidden="true" />

      <div className="panel-scroll">
        {features.p4_task ? (
          <P4Section
            state={state}
            connected={connected}
            onCommand={onTaskCommand}
            onReset={onReset}
            onPauseToggle={onPauseToggle}
            lastAck={lastAck}
            serverError={serverError}
            commandError={commandError}
          />
        ) : features.p5_task ? (
          <P5Section
            state={state}
            connected={connected}
            onCommand={onTaskCommand}
            onReset={onReset}
            onPauseToggle={onPauseToggle}
            lastAck={lastAck}
            serverError={serverError}
            commandError={commandError}
          />
        ) : features.adaptive_task ? (
          <AdaptiveSection
            state={state}
            connected={connected}
            onCommand={onTaskCommand}
            onReset={onReset}
            onPauseToggle={onPauseToggle}
            lastAck={lastAck}
            serverError={serverError}
            commandError={commandError}
          />
        ) : features.grasp_task ? (
          <GraspSection
            state={state}
            connected={connected}
            onCommand={onTaskCommand}
            onReset={onReset}
            onPauseToggle={onPauseToggle}
            lastAck={lastAck}
            serverError={serverError}
            commandError={commandError}
          />
        ) : null}
        <TelemetryPanel
          state={state}
          manifest={manifest}
          scenarioId={scenarioId}
          linkStatus={linkStatus}
          attempt={attempt}
          rate={rate}
          assetError={assetError}
        />
        {!features.adaptive_task && !features.p4_task && !features.p5_task ? (
          <>
            <ControlSection
              controls={controls}
              state={state}
              connected={connected}
              onInput={onControlInput}
              onCommit={onControlCommit}
            />
            <ActionsSection
              features={features}
              state={state}
              connected={connected}
              lastAck={lastAck}
              serverError={serverError}
              commandError={commandError}
              onWave={onWave}
              onReset={onReset}
              onPauseToggle={onPauseToggle}
              onLunge={onLunge}
            />
          </>
        ) : null}
        <CameraSection cameras={cameras} activeId={cameraPreset} onSelect={onCameraSelect} />
      </div>
    </aside>
  );
}
