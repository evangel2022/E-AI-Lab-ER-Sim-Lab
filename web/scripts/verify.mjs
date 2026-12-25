#!/usr/bin/env node
/**
 * ER-Sim Lab — real-backend browser verification.
 *
 *   node scripts/verify.mjs                         # against http://127.0.0.1:8000
 *   node scripts/verify.mjs --url http://127.0.0.1:8000 --out preview
 *   CHROME_PATH="<path-to-your-chrome-executable>" node scripts/verify.mjs
 *
 * Uses the system Chrome (playwright-core, no bundled browser). Every assertion
 * runs against the real FastAPI + MuJoCo service; nothing is mocked. Commands
 * (set_control / wave / pause / reset / lunge) mutate the shared simulation
 * session, so do not run this concurrently with another interactive E2E run.
 */
import { chromium } from 'playwright-core';
import { createHash } from 'node:crypto';
import { mkdir } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(here, '..');

function arg(name, fallback) {
  const index = process.argv.indexOf(`--${name}`);
  return index >= 0 && process.argv[index + 1] ? process.argv[index + 1] : fallback;
}

const baseUrl = arg('url', 'http://127.0.0.1:8000').replace(/\/$/, '');
const outDir = path.resolve(webRoot, arg('out', 'preview'));
const shots = !process.argv.includes('--no-shots');
const headless = !process.argv.includes('--headed');
const chromePath =
  process.env.CHROME_PATH ||
  (process.platform === 'win32'
    ? path.join(process.env.PROGRAMFILES || process.env['PROGRAMFILES(X86)'] || '', 'Google', 'Chrome', 'Application', 'chrome.exe')
    : process.platform === 'darwin'
      ? '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome'
      : '/usr/bin/google-chrome');

const checks = [];
function check(name, condition, detail = '') {
  const pass = !!condition;
  checks.push({ name, pass, detail });
  console.log(`${pass ? '  PASS' : '  FAIL'}  ${name}${detail ? ` — ${detail}` : ''}`);
  return pass;
}
function approx(a, b, tolerance = 0.05) {
  return typeof a === 'number' && typeof b === 'number' && Math.abs(a - b) <= tolerance;
}
function hashBuffer(buffer) {
  return createHash('sha1').update(buffer).digest('hex');
}

const browser = await chromium.launch({
  executablePath: chromePath,
  headless,
  args: [
    '--enable-unsafe-swiftshader',
    '--use-angle=swiftshader',
    '--ignore-gpu-blocklist',
    '--disable-dev-shm-usage',
    '--hide-scrollbars',
  ],
});

const context = await browser.newContext({
  viewport: { width: 1440, height: 900 },
  deviceScaleFactor: 1,
  reducedMotion: 'no-preference',
});
const page = await context.newPage();

const consoleErrors = [];
const consoleWarnings = [];
const badResponses = [];
const pageErrors = [];
page.on('console', (message) => {
  if (message.type() === 'error') consoleErrors.push(message.text());
  if (message.type() === 'warning') consoleWarnings.push(message.text());
});
page.on('pageerror', (error) => pageErrors.push(error.message));
page.on('response', (response) => {
  if (response.status() >= 400) badResponses.push(`${response.status()} ${response.url()}`);
});

const debug = () =>
  page.evaluate(() => {
    const d = window.__ERSIM__;
    if (!d) return null;
    return {
      ready: d.ready,
      scenario: d.scenario,
      connected: d.connected,
      stateCount: d.stateCount,
      simTime: d.simTime,
      state: d.state,
      meshCount: d.meshCount,
      cameraPreset: d.cameraPreset,
      lastError: d.lastError,
      linkStatus: d.linkStatus,
      reconnectAttempt: d.reconnectAttempt,
      wsRate: d.wsRate,
      envAssetsReady: d.envAssetsReady,
      envAssetsTotal: d.envAssetsTotal,
      robotMeshesReady: d.robotMeshesReady,
      robotMeshesTotal: d.robotMeshesTotal,
      propsReady: d.propsReady,
      propsTotal: d.propsTotal,
      auxiliaryCount: d.auxiliaryCount,
      lastAck: d.lastAck,
      lastErrorSource: d.lastErrorSource,
    };
  });

async function waitReady(scenario, timeout = 120000) {
  await page.waitForFunction(
    (id) => {
      const d = window.__ERSIM__;
      return !!d && d.ready === true && d.scenario === id && !!d.state && d.state.scenario === id;
    },
    scenario,
    { timeout },
  );
  await page.waitForTimeout(900);
  return debug();
}

async function shot(name) {
  if (!shots) return;
  await page.screenshot({ path: path.join(outDir, name), animations: 'disabled' });
}

async function canvasHash() {
  const buffer = await page.locator('[data-testid="stage-canvas"]').screenshot();
  return hashBuffer(buffer);
}

async function clickScenario(id) {
  await page.locator(`[data-testid="scene-tab-${id}"]`).click();
  await page.waitForFunction(
    (sid) => {
      const d = window.__ERSIM__;
      return !!d && d.scenario === sid && !!d.state && d.state.scenario === sid;
    },
    id,
    { timeout: 15000 },
  );
  return waitReady(id);
}

async function waitFor(predicate, timeout = 12000, interval = 120) {
  const started = Date.now();
  let last = null;
  while (Date.now() - started < timeout) {
    last = await debug();
    try {
      if (last && (await predicate(last))) return last;
    } catch {
      /* keep polling */
    }
    await page.waitForTimeout(interval);
  }
  return last;
}

try {
  await mkdir(outDir, { recursive: true });
  console.log(`\nER-Sim Lab verify → ${baseUrl}\n`);

  // ---------------------------------------------------------------- boot / home
  await page.goto(`${baseUrl}/#/home`, { waitUntil: 'domcontentloaded' });
  let d = await waitReady('home');
  check('home: debug hook exposed', !!d);
  check('home: ready after manifest + meshes + first state', d?.ready === true);
  check('home: live WebSocket connected', d?.connected === true && d?.linkStatus === 'live');
  check('home: state stream incrementing', (d?.stateCount ?? 0) > 5, `stateCount=${d?.stateCount}`);
  check('home: first state matches scenario', d?.state?.scenario === 'home');
  check('home: no load/WS error', d?.lastError === null, String(d?.lastError ?? ''));
  check(
    'home: env glTF instances complete',
    d?.envAssetsTotal > 0 && d?.envAssetsReady === d?.envAssetsTotal,
    `${d?.envAssetsReady}/${d?.envAssetsTotal}`,
  );
  check(
    'home: robot body groups built',
    d?.robotMeshesReady === d?.robotMeshesTotal && d?.robotMeshesTotal >= 30,
    `${d?.robotMeshesReady}/${d?.robotMeshesTotal}`,
  );
  check('home: probe prop built', d?.propsReady === 1 && d?.propsTotal === 1);
  check('home: meshCount = robot groups + env objects', d?.meshCount === d?.robotMeshesReady + d?.envAssetsReady, `meshCount=${d?.meshCount}`);
  check('home: initial camera preset is manifest first', d?.cameraPreset === 'overview');
  check('home: 3D canvas present', (await page.locator('[data-testid="stage-canvas"] canvas').count()) === 1);

  // Body poses are state-driven: sample two states and confirm they differ over time.
  const sampleA = d.state;
  await page.waitForTimeout(900);
  const dLater = await debug();
  const bodiesA = sampleA.robots?.g1?.bodies ?? {};
  const bodiesB = dLater?.state?.robots?.g1?.bodies ?? {};
  // G1 holds a stable stance, so the pelvis is nearly static after settling.
  // Find any body whose authoritative pose changed instead of assuming the root moved.
  const bodyKey = Object.keys(bodiesA).find((key) => JSON.stringify(bodiesA[key]) !== JSON.stringify(bodiesB[key]));
  const poseA = bodyKey ? bodiesA[bodyKey] : undefined;
  const poseB = bodyKey ? bodiesB[bodyKey] : undefined;
  check(
    'home: robot body pose advances from WebSocket states',
    Array.isArray(poseA) && Array.isArray(poseB) && JSON.stringify(poseA) !== JSON.stringify(poseB),
    `body=${bodyKey}`,
  );
  check('home: sim time advances', (dLater?.simTime ?? 0) > (d?.simTime ?? 0), `${d?.simTime} → ${dLater?.simTime}`);

  // HUD must reflect real state (not invented values).
  const hud = await page.evaluate(() => ({
    simTime: document.querySelector('[data-testid="sim-time"]')?.textContent?.trim(),
    rootHeight: document.querySelector('[data-testid="root-height"]')?.textContent?.trim(),
    contacts: document.querySelector('[data-testid="contact-count"]')?.textContent?.trim(),
    robotRobot: document.querySelector('[data-testid="robot-robot-count"]')?.textContent?.trim(),
    mode: document.querySelector('[data-testid="mode-chip"]')?.getAttribute('data-mode'),
    link: document.querySelector('[data-testid="link-status"]')?.getAttribute('data-status'),
  }));
  check('home: HUD sim time ≈ state.sim_time', approx(Number(hud.simTime), dLater?.state?.sim_time, 0.25), `${hud.simTime} vs ${dLater?.state?.sim_time}`);
  check(
    'home: HUD root height ≈ telemetry.robot_heights[primary]',
    approx(Number(hud.rootHeight), dLater?.state?.telemetry?.robot_heights?.g1, 0.002),
    `${hud.rootHeight} vs ${dLater?.state?.telemetry?.robot_heights?.g1}`,
  );
  check('home: HUD contacts ≈ state.contacts.count', Number(hud.contacts) === dLater?.state?.contacts?.count, `${hud.contacts} vs ${dLater?.state?.contacts?.count}`);
  check('home: HUD link pill shows live', hud.link === 'live');

  // Layout at 1440×900.
  const layout = await page.evaluate(() => {
    const rect = (selector) => {
      const el = document.querySelector(selector);
      return el ? el.getBoundingClientRect().toJSON() : null;
    };
    const scroll = document.querySelector('.panel-scroll');
    const trust = document.querySelector('.footer-trust');
    const attr = document.querySelector('.footer-attribution');
    const overlap = (a, b) => !!a && !!b && a.left < b.right && b.left < a.right && a.top < b.bottom && b.top < a.bottom;
    return {
      viewport: { w: window.innerWidth, h: window.innerHeight },
      docWidth: document.documentElement.scrollWidth,
      bodyWidth: document.body.scrollWidth,
      hero: rect('.hero'),
      panel: rect('.panel'),
      footer: rect('.site-footer'),
      tabs: rect('.scene-tabs'),
      topbar: rect('.topbar'),
      trust: trust ? trust.getBoundingClientRect().toJSON() : null,
      attr: attr ? attr.getBoundingClientRect().toJSON() : null,
      panelScroll: scroll ? { client: scroll.clientHeight, content: scroll.scrollHeight } : null,
      overlap,
      overlay: document.querySelector('[data-testid="boot-overlay"]')?.getAttribute('data-leaving') ?? 'unmounted',
    };
  });
  check('1440: no horizontal overflow', layout.docWidth <= 1440 && layout.bodyWidth <= 1440, `doc=${layout.docWidth}, body=${layout.bodyWidth}`);
  check('1440: hero clear of telemetry panel', !!layout.hero && !!layout.panel && layout.hero.right <= layout.panel.left, `hero.right=${Math.round(layout.hero?.right)}, panel.left=${Math.round(layout.panel?.left)}`);
  check('1440: panel fully inside viewport', !!layout.panel && layout.panel.bottom <= 900 && layout.panel.top >= 60, `top=${Math.round(layout.panel?.top)}, bottom=${Math.round(layout.panel?.bottom)}`);
  check('1440: panel content fits without clipping', !!layout.panelScroll && layout.panelScroll.content <= layout.panelScroll.client + 2, `content=${layout.panelScroll?.content}, client=${layout.panelScroll?.client}`);
  check('1440: footer inside viewport', !!layout.footer && layout.footer.bottom <= 900.5 && layout.footer.left >= 0);
  check('1440: footer trust clear of attribution', !!layout.trust && !!layout.attr && layout.trust.right <= layout.attr.left + 1, `trust.right=${Math.round(layout.trust?.right)}, attr.left=${Math.round(layout.attr?.left)}`);
  check('home: boot overlay dismissed', layout.overlay === 'unmounted' || layout.overlay === 'true', String(layout.overlay));
  await shot('preview-home-1440.png');

  // --------------------------------------------------------- camera presets
  const camIds = await page.locator('[data-testid^="camera-preset-"]').evaluateAll((els) => els.map((el) => el.getAttribute('data-camera')));
  check('home: camera buttons rendered from manifest', camIds.length === 4, camIds.join(', '));
  const beforeCam = await canvasHash();
  if (camIds.includes('robot')) {
    await page.locator('[data-testid="camera-preset-robot"]').click();
    await page.waitForFunction(() => window.__ERSIM__?.cameraPreset === 'robot', undefined, { timeout: 5000 });
    await page.waitForTimeout(1300);
    const afterCam = await canvasHash();
    check('camera: preset click updates cameraPreset', (await debug())?.cameraPreset === 'robot');
    check('camera: preset physically moves the rendered view', afterCam !== beforeCam);
    await page.locator('[data-testid="camera-preset-overview"]').click();
    await page.waitForTimeout(1200);
  }

  // Orbit drag + wheel zoom (manual OrbitControls), preset label preserved.
  const hashBeforeOrbit = await canvasHash();
  await page.mouse.move(740, 430);
  await page.mouse.down();
  await page.mouse.move(860, 470, { steps: 14 });
  await page.mouse.up();
  await page.waitForTimeout(800);
  const hashAfterOrbit = await canvasHash();
  check('camera: user orbit drag changes the view', hashAfterOrbit !== hashBeforeOrbit);
  check('camera: orbit does not fabricate a preset change', (await debug())?.cameraPreset === 'overview');
  const hashBeforeWheel = await canvasHash();
  await page.mouse.move(750, 440);
  await page.mouse.wheel(0, 320);
  await page.waitForTimeout(900);
  const hashAfterWheel = await canvasHash();
  check('camera: wheel zoom changes the view', hashAfterWheel !== hashBeforeWheel);
  await page.locator('[data-testid="camera-preset-overview"]').click();
  await page.waitForTimeout(1100);

  // ------------------------------------------------------- manual joint control
  const controlId = 'right_shoulder_pitch';
  const slider = page.locator(`[data-testid="control-slider-${controlId}"]`);
  check('control: manual joint slider present', (await slider.count()) === 1);
  const controlMeta = dLater?.state?.controls?.[controlId] !== undefined ? dLater.state : null;
  check('control: state exposes measured + target', !!controlMeta && typeof controlMeta.controls?.[controlId] === 'number' && typeof controlMeta.targets?.[controlId] === 'number');
  const targetBefore = controlMeta?.targets?.[controlId];
  await slider.focus();
  await page.keyboard.press('End');
  const targetMax = await waitFor((snap) => Math.abs((snap.state?.targets?.[controlId] ?? -99) - 1.8) < 0.06, 6000);
  check('control: slider sends set_control → server target reaches max', approx(targetMax?.state?.targets?.[controlId], 1.8, 0.08), `target=${targetMax?.state?.targets?.[controlId]}, was=${targetBefore}`);
  await page.waitForTimeout(1200);
  const measuredAfter = (await debug())?.state?.controls?.[controlId];
  check('control: measured angle moves toward target from live physics', typeof measuredAfter === 'number' && measuredAfter > (targetBefore ?? 0.2) + 0.08, `measured ${targetBefore} → ${measuredAfter}`);
  const ackAfterControl = await page.locator('[data-testid="ack-status"]').textContent();
  check('control: command ack visible', /ACK/i.test(ackAfterControl ?? ''), (ackAfterControl ?? '').trim());

  // Reset → re-arm probe, restore initial pose/targets.
  const probeBeforeReset = (await debug())?.state?.props?.probe?.[1];
  await page.locator('[data-testid="reset-button"]').click();
  const resetSnap = await waitFor((snap) => snap.lastAck?.action === 'reset' && snap.lastAck?.ok === true, 6000);
  check('reset: command acknowledged', resetSnap?.lastAck?.action === 'reset' && resetSnap?.lastAck?.ok === true);
  const rearmed = await waitFor((snap) => (snap.state?.props?.probe?.[1] ?? 0) > 0.95, 6000);
  check('reset: probe re-armed above the table', (rearmed?.state?.props?.probe?.[1] ?? 0) > 0.95, `probe.y ${probeBeforeReset} → ${rearmed?.state?.props?.probe?.[1]}`);
  const targetReset = await waitFor((snap) => approx(snap.state?.targets?.[controlId], 0.2, 0.25), 6000);
  check('reset: joint target returns to home value', approx(targetReset?.state?.targets?.[controlId], 0.2, 0.25), `target=${targetReset?.state?.targets?.[controlId]}`);

  // Wave: server drives the real arm; button executes + disables while mode==='wave'.
  await page.locator('[data-testid="wave-button"]').click();
  const waveSnap = await waitFor((snap) => snap.state?.mode === 'wave', 6000);
  check('wave: state.mode becomes "wave"', waveSnap?.state?.mode === 'wave', `mode=${waveSnap?.state?.mode}`);
  check('wave: button disabled while executing', await page.locator('[data-testid="wave-button"]').isDisabled());
  const waveAck = await waitFor((snap) => snap.lastAck?.action === 'wave', 4000);
  check('wave: server acknowledged wave', waveAck?.lastAck?.action === 'wave');
  const waveDone = await waitFor((snap) => snap.state?.mode === 'idle', 30000);
  check('wave: returns to idle when the real arm sweep ends', waveDone?.state?.mode === 'idle', `mode=${waveDone?.state?.mode}`);

  // Pause / resume round-trip.
  await page.locator('[data-testid="pause-button"]').click();
  const pausedSnap = await waitFor((snap) => snap.state?.paused === true, 6000);
  check('pause: state.paused becomes true', pausedSnap?.state?.paused === true);
  check('pause: button label flips to RESUME', /RESUME/i.test((await page.locator('[data-testid="pause-button"]').textContent()) ?? ''));
  const timeWhilePausedA = (await debug())?.state?.sim_time;
  await page.waitForTimeout(700);
  const timeWhilePausedB = (await debug())?.state?.sim_time;
  check('pause: simulation time frozen while paused', approx(timeWhilePausedA, timeWhilePausedB, 0.004), `${timeWhilePausedA} → ${timeWhilePausedB}`);
  await page.locator('[data-testid="pause-button"]').click();
  const resumedSnap = await waitFor((snap) => snap.state?.paused === false && snap.state?.sim_time > (timeWhilePausedB ?? 0) + 0.15, 8000);
  check('resume: state.paused false and time advances', resumedSnap?.state?.paused === false, `t=${resumedSnap?.state?.sim_time}`);

  // ---------------------------------------------------------------- warehouse
  d = await clickScenario('warehouse');
  check('warehouse: ready + live', d?.ready === true && d?.state?.scenario === 'warehouse' && d?.connected === true);
  check('warehouse: env glTF complete (5 items)', d?.envAssetsReady === d?.envAssetsTotal && d?.envAssetsTotal === 5, `${d?.envAssetsReady}/${d?.envAssetsTotal}`);
  check('warehouse: 3 carton box props render from state', d?.propsReady === 3 && d?.propsTotal === 3 && Object.keys(d?.state?.props ?? {}).length === 3, JSON.stringify(Object.keys(d?.state?.props ?? {})));
  check('warehouse: auxiliary pallet geometry built', d?.auxiliaryCount === 1, `aux=${d?.auxiliaryCount}`);
  check('warehouse: no load errors', d?.lastError === null, String(d?.lastError ?? ''));
  check('warehouse: scene switched state cleanly', d?.state?.scenario === 'warehouse' && d?.meshCount === d?.robotMeshesReady + d?.envAssetsReady, `meshCount=${d?.meshCount}`);
  await page.waitForTimeout(1400);
  await shot('preview-warehouse-1440.png');
  const whCams = await page.locator('[data-testid^="camera-preset-"]').evaluateAll((els) => els.map((el) => el.getAttribute('data-camera')));
  check('warehouse: camera presets follow manifest', whCams.length === 3, whCams.join(', '));
  if (whCams.includes('cargo')) {
    const beforeCargo = await canvasHash();
    await page.locator('[data-testid="camera-preset-cargo"]').click();
    await page.waitForTimeout(1300);
    check('warehouse: cargo preset updates camera', (await debug())?.cameraPreset === 'cargo' && (await canvasHash()) !== beforeCargo);
    await page.locator('[data-testid="camera-preset-overview"]').click();
    await page.waitForTimeout(1000);
  }
  // Carton poses must be tracked from state (after settling, positions differ from spawn if any).
  const cartonY = (await debug())?.state?.props?.carton_a?.[1];
  check('warehouse: carton pose present from state', typeof cartonY === 'number', `carton_a.y=${cartonY}`);

  // -------------------------------------------------------------------- arena
  d = await clickScenario('arena');
  check('arena: ready + live', d?.ready === true && d?.state?.scenario === 'arena' && d?.connected === true);
  check('arena: two robots present (g1 + talos)', !!d?.state?.robots?.g1 && !!d?.state?.robots?.talos && d?.robotMeshesTotal === 75, `meshes=${d?.robotMeshesReady}/${d?.robotMeshesTotal}`);
  check('arena: env complete (4 items)', d?.envAssetsReady === d?.envAssetsTotal && d?.envAssetsTotal === 4, `${d?.envAssetsReady}/${d?.envAssetsTotal}`);
  check('arena: no manual sliders exposed', (await page.locator('input[type="range"]').count()) === 0);
  check('arena: no-controls note present', (await page.locator('[data-testid="no-controls-note"]').count()) === 1);
  check('arena: CLASH TEST button visible', await page.locator('[data-testid="clash-button"]').isVisible());
  check('arena: WAVE button hidden (feature off)', (await page.locator('[data-testid="wave-button"]').count()) === 0);
  await page.waitForTimeout(1600);
  await shot('preview-arena-1440.png');
  const arenaCams = await page.locator('[data-testid^="camera-preset-"]').evaluateAll((els) => els.map((el) => el.getAttribute('data-camera')));
  check('arena: camera presets follow manifest', arenaCams.length === 3, arenaCams.join(', '));

  await page.locator('[data-testid="clash-button"]').click();
  const clashSnap = await waitFor((snap) => snap.state?.mode === 'lunge' || (snap.state?.contacts?.robot_robot ?? 0) > 0, 8000);
  check('clash: lunge engages (mode or robot-robot contact)', clashSnap?.state?.mode === 'lunge' || (clashSnap?.state?.contacts?.robot_robot ?? 0) > 0, `mode=${clashSnap?.state?.mode}, rr=${clashSnap?.state?.contacts?.robot_robot}`);
  let maxRobotRobot = 0;
  let sawLungeButtonDisabled = false;
  const clashStart = Date.now();
  while (Date.now() - clashStart < 14000) {
    const snap = await debug();
    maxRobotRobot = Math.max(maxRobotRobot, snap?.state?.contacts?.robot_robot ?? 0);
    if (snap?.state?.mode === 'lunge' && (await page.locator('[data-testid="clash-button"]').isDisabled())) sawLungeButtonDisabled = true;
    if (snap?.state?.mode === 'idle' && maxRobotRobot > 0) break;
    await page.waitForTimeout(150);
  }
  check('clash: robot-robot contacts observed during lunge', maxRobotRobot > 0, `max robot_robot=${maxRobotRobot}`);
  check('clash: button disables while lunge active', sawLungeButtonDisabled);
  check('arena: HUD highlights robot↔robot metric', (await page.locator('.telemetry .metric--emphasis').count()) === 1);
  await page.waitForTimeout(800);
  await shot('preview-arena-after-clash-1440.png');

  // --------------------------------------------------------------- 1280×800
  await page.setViewportSize({ width: 1280, height: 800 });
  d = await clickScenario('home');
  check('1280: home ready after resize/switch', d?.ready === true && d?.state?.scenario === 'home');
  await page.waitForTimeout(1400);
  const layout1280 = await page.evaluate(() => {
    const panel = document.querySelector('.panel')?.getBoundingClientRect();
    const hero = document.querySelector('.hero')?.getBoundingClientRect();
    const footer = document.querySelector('.site-footer')?.getBoundingClientRect();
    const scroll = document.querySelector('.panel-scroll');
    return {
      docWidth: document.documentElement.scrollWidth,
      bodyWidth: document.body.scrollWidth,
      panel: panel?.toJSON() ?? null,
      hero: hero?.toJSON() ?? null,
      footer: footer?.toJSON() ?? null,
      panelScroll: scroll ? { client: scroll.clientHeight, content: scroll.scrollHeight } : null,
    };
  });
  check('1280: no horizontal overflow', layout1280.docWidth <= 1280 && layout1280.bodyWidth <= 1280, `doc=${layout1280.docWidth}`);
  check('1280: hero clear of panel', !!layout1280.hero && !!layout1280.panel && layout1280.hero.right <= layout1280.panel.left, `hero.right=${Math.round(layout1280.hero?.right)}, panel.left=${Math.round(layout1280.panel?.left)}`);
  check('1280: panel sits inside viewport above footer', !!layout1280.panel && layout1280.panel.bottom <= (layout1280.footer?.top ?? 800) + 1, `panel.bottom=${Math.round(layout1280.panel?.bottom)}, footer.top=${Math.round(layout1280.footer?.top)}`);
  await shot('preview-home-1280x800.png');

  // ------------------------------------------------------------- diagnostics
  const relevantWarnings = consoleWarnings.filter(
    (text) => !/GL Driver Message|ReadPixels|PCFSoftShadowMap has been removed|RGBELoader has been deprecated/.test(text),
  );
  check('console: no page errors', pageErrors.length === 0, pageErrors.slice(0, 3).join(' | '));
  check('console: no console errors', consoleErrors.length === 0, consoleErrors.slice(0, 3).join(' | '));
  check('network: no HTTP >= 400 responses', badResponses.length === 0, badResponses.slice(0, 3).join(' | '));
  check('console: no unexpected warnings', relevantWarnings.length === 0, relevantWarnings.slice(0, 3).join(' | '));
  if (consoleWarnings.some((text) => /RGBELoader has been deprecated/.test(text))) {
    console.log('  NOTE  known warning (documented): RGBELoader is deprecated in three r180+; kept per build contract.');
  }
  if (consoleWarnings.some((text) => /PCFSoftShadowMap has been removed/.test(text))) {
    console.log('  NOTE  known warning: three r188 falls back from PCFSoftShadowMap to PCFShadowMap.');
  }
} catch (error) {
  check('verification run completed', false, error instanceof Error ? error.message : String(error));
  try {
    await page.screenshot({ path: path.join(outDir, 'verify-failure.png') });
  } catch {
    /* ignore */
  }
} finally {
  await browser.close();
}

const failed = checks.filter((item) => !item.pass);
console.log(`\n${checks.length - failed.length}/${checks.length} checks passed.`);
if (failed.length > 0) {
  console.log('FAILED:');
  for (const item of failed) console.log(`  - ${item.name}${item.detail ? ` (${item.detail})` : ''}`);
}
process.exit(failed.length > 0 ? 1 : 0);
