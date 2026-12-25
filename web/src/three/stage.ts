import * as THREE from 'three';

export interface StageConfig {
  floorColor: string;
  gridColor: string;
  background: string;
  floorSize: [number, number];
  stageIndex: string;
  gridOpacity?: number;
}

export interface Stage {
  group: THREE.Group;
  radius: number;
  contactShadowTexture: THREE.CanvasTexture;
}

function context2d(width: number, height: number): CanvasRenderingContext2D {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext('2d');
  if (!ctx) throw new Error('2D canvas context unavailable');
  return ctx;
}

function rgba(hex: string, alpha: number): string {
  const raw = hex.replace('#', '');
  const value =
    raw.length === 3
      ? raw
          .split('')
          .map((c) => c + c)
          .join('')
      : raw.padEnd(6, '0').slice(0, 6);
  const r = parseInt(value.slice(0, 2), 16) || 0;
  const g = parseInt(value.slice(2, 4), 16) || 0;
  const b = parseInt(value.slice(4, 6), 16) || 0;
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

function mixHex(a: string, b: string, t: number): string {
  const parse = (hex: string) => {
    const raw = hex.replace('#', '');
    const value =
      raw.length === 3
        ? raw
            .split('')
            .map((c) => c + c)
            .join('')
        : raw.padEnd(6, '0').slice(0, 6);
    return [
      parseInt(value.slice(0, 2), 16) || 0,
      parseInt(value.slice(2, 4), 16) || 0,
      parseInt(value.slice(4, 6), 16) || 0,
    ];
  };
  const ca = parse(a);
  const cb = parse(b);
  const c = ca.map((v, i) => Math.round(v + (cb[i] - v) * t));
  return `#${c.map((v) => v.toString(16).padStart(2, '0')).join('')}`;
}

/** Soft, mottled lab-concrete map generated locally so no external texture is needed. */
function createFloorTexture(baseColor: string): THREE.CanvasTexture {
  const size = 512;
  const ctx = context2d(size, size);
  ctx.fillStyle = baseColor;
  ctx.fillRect(0, 0, size, size);

  // Broad tonal clouds (subtle, tile-safe enough at this repeat count).
  for (let i = 0; i < 34; i += 1) {
    const x = Math.random() * size;
    const y = Math.random() * size;
    const radius = 40 + Math.random() * 150;
    const bright = Math.random() > 0.5;
    const gradient = ctx.createRadialGradient(x, y, 0, x, y, radius);
    gradient.addColorStop(0, bright ? 'rgba(255,255,255,0.035)' : 'rgba(0,0,0,0.06)');
    gradient.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = gradient;
    ctx.fillRect(x - radius, y - radius, radius * 2, radius * 2);
  }

  // Fine aggregate speckle.
  for (let i = 0; i < 5200; i += 1) {
    const x = Math.random() * size;
    const y = Math.random() * size;
    const r = Math.random() * 1.5 + 0.3;
    const light = Math.random() > 0.58;
    ctx.fillStyle = light
      ? `rgba(255,255,255,${0.015 + Math.random() * 0.035})`
      : `rgba(0,0,0,${0.03 + Math.random() * 0.05})`;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fill();
  }

  // A few hairline scratches for a worked-surface feel.
  for (let i = 0; i < 22; i += 1) {
    const x = Math.random() * size;
    const y = Math.random() * size;
    const length = 18 + Math.random() * 90;
    const angle = Math.random() * Math.PI;
    ctx.strokeStyle = `rgba(255,255,255,${0.018 + Math.random() * 0.03})`;
    ctx.lineWidth = 0.7;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + Math.cos(angle) * length, y + Math.sin(angle) * length);
    ctx.stroke();
  }

  const texture = new THREE.CanvasTexture(ctx.canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(5, 5);
  texture.anisotropy = 8;
  texture.needsUpdate = true;
  return texture;
}

/**
 * Floor reticle: a crisp 0.5 m field grid, 2 m majors, a calibrated 3.15 m stage
 * ring with degree ticks and a warm quadrant arc. Drawn once to a canvas so the
 * grid fades organically toward the fog without any runtime shader risk.
 */
function createGridTexture(
  gridColor: string,
  accent: string,
  radius: number,
  stageIndex: string,
): THREE.CanvasTexture {
  const size = 2048;
  const ctx = context2d(size, size);
  const half = size / 2;
  const pxPerM = half / radius;
  const X = (x: number) => half + x * pxPerM;
  const Z = (z: number) => half + z * pxPerM;

  ctx.clearRect(0, 0, size, size);
  ctx.lineCap = 'butt';

  const span = Math.ceil(radius / 0.5) * 0.5;
  // Minor 0.5 m grid.
  ctx.strokeStyle = rgba(gridColor, 0.42);
  ctx.lineWidth = 1.2;
  for (let v = -span; v <= span + 0.001; v += 0.5) {
    ctx.beginPath();
    ctx.moveTo(X(v), Z(-span));
    ctx.lineTo(X(v), Z(span));
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(X(-span), Z(v));
    ctx.lineTo(X(span), Z(v));
    ctx.stroke();
  }

  // Major 2 m grid.
  ctx.strokeStyle = rgba(gridColor, 0.8);
  ctx.lineWidth = 2.2;
  for (let v = -Math.floor(radius / 2) * 2; v <= radius; v += 2) {
    ctx.beginPath();
    ctx.moveTo(X(v), Z(-span));
    ctx.lineTo(X(v), Z(span));
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(X(-span), Z(v));
    ctx.lineTo(X(span), Z(v));
    ctx.stroke();
  }

  // Origin cross-hair ticks.
  ctx.strokeStyle = rgba('#e8eef4', 0.5);
  ctx.lineWidth = 2.4;
  for (const [x1, z1, x2, z2] of [
    [-0.34, 0, 0.34, 0],
    [0, -0.34, 0, 0.34],
  ] as const) {
    ctx.beginPath();
    ctx.moveTo(X(x1), Z(z1));
    ctx.lineTo(X(x2), Z(z2));
    ctx.stroke();
  }

  // Stage ring + degree ticks.
  const ringR = 3.15;
  ctx.strokeStyle = rgba('#dfe7ee', 0.52);
  ctx.lineWidth = 2.2;
  ctx.beginPath();
  ctx.arc(half, half, ringR * pxPerM, 0, Math.PI * 2);
  ctx.stroke();

  ctx.strokeStyle = rgba('#dfe7ee', 0.32);
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.arc(half, half, 1.35 * pxPerM, 0, Math.PI * 2);
  ctx.stroke();

  for (let deg = 0; deg < 360; deg += 5) {
    const major = deg % 30 === 0;
    const angle = (deg * Math.PI) / 180;
    const r1 = ringR + 0.05;
    const r2 = ringR + (major ? 0.25 : 0.12);
    ctx.strokeStyle = rgba('#e8eef4', major ? 0.68 : 0.36);
    ctx.lineWidth = major ? 2.4 : 1.5;
    ctx.beginPath();
    ctx.moveTo(half + Math.cos(angle) * r1 * pxPerM, half + Math.sin(angle) * r1 * pxPerM);
    ctx.lineTo(half + Math.cos(angle) * r2 * pxPerM, half + Math.sin(angle) * r2 * pxPerM);
    ctx.stroke();
  }

  // Warm orientation arc over the +X quadrant (camera-facing side of the dial).
  ctx.strokeStyle = rgba(accent, 0.95);
  ctx.lineWidth = 4;
  ctx.beginPath();
  ctx.arc(half, half, ringR * pxPerM, -Math.PI * 0.2, Math.PI * 0.2);
  ctx.stroke();

  ctx.fillStyle = rgba(accent, 0.95);
  for (const sign of [-1, 1]) {
    const angle = sign * Math.PI * 0.2;
    const x = half + Math.cos(angle) * ringR * pxPerM;
    const y = half + Math.sin(angle) * ringR * pxPerM;
    ctx.beginPath();
    ctx.arc(x, y, 4.5, 0, Math.PI * 2);
    ctx.fill();
  }

  // Stencilled floor legends (quiet, like a lab bay marking).
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  try {
    ctx.letterSpacing = '0.2em';
  } catch {
    /* older canvas implementations ignore letterSpacing */
  }
  ctx.fillStyle = 'rgba(214, 223, 232, 0.55)';
  ctx.font = '600 24px "JetBrains Mono", ui-monospace, monospace';
  ctx.fillText(`ER-SIM / LAB   STAGE ${stageIndex}`, X(0), Z(-3.52));
  ctx.fillStyle = 'rgba(190, 202, 214, 0.36)';
  ctx.font = '500 16px "JetBrains Mono", ui-monospace, monospace';
  ctx.fillText('FIELD GRID  0.50 m   ·   Y-UP   ·   LIVE POSE', X(0), Z(-3.83));

  // Radial fade mask: keep the centre crisp, let the outer field dissolve.
  ctx.globalCompositeOperation = 'destination-in';
  const mask = ctx.createRadialGradient(half, half, 0, half, half, half);
  mask.addColorStop(0, 'rgba(0,0,0,1)');
  mask.addColorStop(0.38, 'rgba(0,0,0,1)');
  mask.addColorStop(0.7, 'rgba(0,0,0,0.62)');
  mask.addColorStop(0.93, 'rgba(0,0,0,0)');
  mask.addColorStop(1, 'rgba(0,0,0,0)');
  ctx.fillStyle = mask;
  ctx.fillRect(0, 0, size, size);
  ctx.globalCompositeOperation = 'source-over';

  const texture = new THREE.CanvasTexture(ctx.canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  texture.needsUpdate = true;
  return texture;
}

function createContactShadowTexture(): THREE.CanvasTexture {
  const size = 256;
  const ctx = context2d(size, size);
  const gradient = ctx.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
  gradient.addColorStop(0, 'rgba(0,0,0,0.92)');
  gradient.addColorStop(0.34, 'rgba(0,0,0,0.62)');
  gradient.addColorStop(0.62, 'rgba(0,0,0,0.26)');
  gradient.addColorStop(0.86, 'rgba(0,0,0,0.06)');
  gradient.addColorStop(1, 'rgba(0,0,0,0)');
  ctx.fillStyle = gradient;
  ctx.fillRect(0, 0, size, size);
  const texture = new THREE.CanvasTexture(ctx.canvas);
  texture.colorSpace = THREE.NoColorSpace;
  texture.needsUpdate = true;
  return texture;
}

/** Builds the full-bleed lab stage: apron, floor disc, floor reticle and shadow texture. */
export function createStage(config: StageConfig): Stage {
  const group = new THREE.Group();
  group.name = 'ersim-stage';

  const [width, depth] = config.floorSize;
  const radius = THREE.MathUtils.clamp(Math.max(width, depth) * 0.72, 7, 18);

  // Far apron: dark matte ground so the disc edge never reads as a floating plate.
  const apronColor = mixHex(config.background, config.floorColor, 0.38);
  const apronGeo = new THREE.CircleGeometry(radius * 5.5, 64);
  apronGeo.rotateX(-Math.PI / 2);
  const apronMat = new THREE.MeshStandardMaterial({
    color: new THREE.Color(apronColor),
    roughness: 0.96,
    metalness: 0.02,
    envMapIntensity: 0.2,
  });
  const apron = new THREE.Mesh(apronGeo, apronMat);
  apron.name = 'stage-apron';
  apron.position.y = -0.014;
  apron.receiveShadow = true;
  group.add(apron);

  // Main lab floor disc.
  const floorTexture = createFloorTexture(config.floorColor);
  const floorGeo = new THREE.CircleGeometry(radius, 128);
  floorGeo.rotateX(-Math.PI / 2);
  const floorMat = new THREE.MeshStandardMaterial({
    map: floorTexture,
    color: 0xffffff,
    roughness: 0.7,
    metalness: 0.16,
    envMapIntensity: 0.62,
  });
  const floor = new THREE.Mesh(floorGeo, floorMat);
  floor.name = 'stage-floor';
  floor.receiveShadow = true;
  group.add(floor);

  // Floor reticle (alpha overlay just above the floor).
  const gridTexture = createGridTexture(config.gridColor, '#ff7a1a', radius, config.stageIndex);
  const gridGeo = new THREE.CircleGeometry(radius, 128);
  gridGeo.rotateX(-Math.PI / 2);
  const gridMat = new THREE.MeshBasicMaterial({
    map: gridTexture,
    transparent: true,
    depthWrite: false,
    toneMapped: false,
    opacity: config.gridOpacity ?? 0.8,
  });
  const grid = new THREE.Mesh(gridGeo, gridMat);
  grid.name = 'stage-reticle';
  grid.position.y = 0.006;
  grid.renderOrder = 2;
  group.add(grid);

  // A whisper of a warm stage wash, purely a lighting cue — no physics meaning.
  const glowGeo = new THREE.CircleGeometry(4.6, 64);
  glowGeo.rotateX(-Math.PI / 2);
  const glowCanvas = context2d(256, 256);
  const glowGradient = glowCanvas.createRadialGradient(128, 128, 0, 128, 128, 128);
  glowGradient.addColorStop(0, 'rgba(255, 132, 46, 0.11)');
  glowGradient.addColorStop(0.45, 'rgba(255, 122, 26, 0.045)');
  glowGradient.addColorStop(1, 'rgba(255, 122, 26, 0)');
  glowCanvas.fillStyle = glowGradient;
  glowCanvas.fillRect(0, 0, 256, 256);
  const glowTexture = new THREE.CanvasTexture(glowCanvas.canvas);
  glowTexture.colorSpace = THREE.SRGBColorSpace;
  const glowMat = new THREE.MeshBasicMaterial({
    map: glowTexture,
    transparent: true,
    depthWrite: false,
    toneMapped: false,
    blending: THREE.AdditiveBlending,
    opacity: 0.9,
  });
  const glow = new THREE.Mesh(glowGeo, glowMat);
  glow.name = 'stage-wash';
  glow.position.y = 0.004;
  glow.renderOrder = 1;
  group.add(glow);

  return {
    group,
    radius,
    contactShadowTexture: createContactShadowTexture(),
  };
}

/** Soft grounding blob that follows a robot root; complements the PCF-soft key shadow. */
export function createContactShadow(texture: THREE.Texture, width = 2.1, depth = 1.9): THREE.Mesh {
  const geo = new THREE.PlaneGeometry(width, depth);
  geo.rotateX(-Math.PI / 2);
  const mat = new THREE.MeshBasicMaterial({
    map: texture,
    transparent: true,
    depthWrite: false,
    toneMapped: false,
    opacity: 0.72,
  });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.name = 'robot-contact-shadow';
  mesh.position.y = 0.009;
  mesh.renderOrder = 1;
  return mesh;
}
