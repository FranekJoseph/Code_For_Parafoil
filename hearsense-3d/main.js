// HearSense — Interactive 3D Model
// Procedurally builds the full wearable (ear-mic array, neckband compute unit,
// AR glasses, haptic wristband) and drives a live directional-haptic demo.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

/* =====================================================================
   0. Reference data (from HearSense F5 / F4 / Hardware v6.0 specs)
   ===================================================================== */
const MOTOR_POS = [0, 90, 180, 270];              // M0 front, M1 right, M2 back, M3 left
const MOTOR_NAME = ['M0', 'M1', 'M2', 'M3'];
const MOTOR_CLOCK = ['12 o’clock', '3 o’clock', '6 o’clock', '9 o’clock'];

// Tacton temporal patterns → returns level 0..1 and whether the one-shot finished.
// t is milliseconds since the pattern started.
const PATTERNS = {
  0: { name: 'Speech',        amp: 0.40, loop: true,  env: t => (t % 400) < 200 ? 1 : 0 },
  1: { name: 'Alert',         amp: 0.90, loop: false, len: 300,
       env: t => (t < 80) ? 1 : (t < 130) ? 0 : (t < 210) ? 1 : 0 },
  2: { name: 'Urgent',        amp: 1.00, loop: true,  env: t => {
         const c = t % 500; if (c >= 300) return 0;      // 200 ms gap after the burst
         return (c % 100) < 60 ? 1 : 0; } },
  3: { name: 'Environmental', amp: 0.25, loop: false, len: 100,
       env: t => t < 50 ? t / 50 : t < 100 ? 1 - (t - 50) / 50 : 0 },
  4: { name: 'Name called',   amp: 0.80, loop: false, len: 400,
       env: t => t < 200 ? t / 200 : t < 400 ? 1 : 0 },
};

const SPECS = {
  head:     { title: 'Wearer', body: 'The system is head-relative: azimuth 0° is directly ahead, 90° is the wearer’s right, 180° behind, 270° left.', specs: {} },
  earhook:  { title: 'Ear-hook Mic Array', body: 'Four ICS-43434 MEMS microphones — one forward-facing and one rear-facing per ear. The 17 cm cross-ear baseline resolves azimuth; the 2 cm same-ear baseline resolves front/back.',
              specs: { Microphones: '4× ICS-43434', SNR: '64 dBA', 'Cross-ear': '~17 cm', 'Same-ear': '2–3 cm', Rate: '48 kHz / 24-bit' } },
  neckband: { title: 'Neckband Compute Unit', body: 'Raspberry Pi CM5 runs speech-to-text, EfficientAT sound classification and GCC-PHAT direction-of-arrival — fully on-device, no cloud.',
              specs: { Compute: 'CM5 Lite 8GB', CPU: '4× Cortex-A76', Weight: '~192 g', Runtime: '~118 min', Links: 'WiFi 5 GHz + BLE' } },
  glasses:  { title: 'INMO Air3 AR Glasses', body: 'Optional heads-up compass widget showing the live azimuth, confidence and sound label over WiFi WebSocket at 20 Hz.',
              specs: { Display: '1920×1080 µOLED', FOV: '36°', Update: '20 Hz', Weight: '~73 g' } },
  wristpod: { title: 'Wristband Pod (12 o’clock)', body: 'XIAO nRF52840 MCU + 4× DRV2603 auto-resonance drivers. Receives BLE commands and renders phantom-sensation haptics locally.',
              specs: { MCU: 'nRF52840', Drivers: '4× DRV2603', PWM: '20 kHz / 800-step', Battery: '500 mAh LiPo', BLE: '7.5–15 ms' } },
  motor:    { title: 'C10-100 LRA Motor', body: 'Coin-type linear resonant actuator. Four of them at 12/3/6/9 o’clock encode 8 directions through phantom-sensation interpolation.',
              specs: { Type: 'LRA (Z-axis)', Resonance: '174 Hz ±8', Amplitude: '1.5 G', 'Rise time': '37 ms', Spacing: '~42.5 mm' } },
  strap:    { title: 'Wrist Strap', body: '22 mm nylon webbing, 140–210 mm adjustable. Motor pockets at 3/6/9 o’clock; wires routed through a stitched channel.', specs: { Width: '22 mm', Fit: '140–210 mm' } },
};

/* =====================================================================
   1. Renderer / scene / camera / controls
   ===================================================================== */
const viewport = document.getElementById('viewport');
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
} catch (e) {
  document.getElementById('webgl-error').hidden = false;
  throw e;
}
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(viewport.clientWidth, viewport.clientHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
viewport.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x070b12);
scene.fog = new THREE.FogExp2(0x070b12, 0.028);

const camera = new THREE.PerspectiveCamera(46, viewport.clientWidth / viewport.clientHeight, 0.1, 100);
camera.position.set(5.6, 4.6, 8.4);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.minDistance = 3;
controls.maxDistance = 20;
controls.maxPolarAngle = Math.PI * 0.92;
controls.target.set(0.3, 1.9, 0.2);

/* =====================================================================
   2. Lighting + stage
   ===================================================================== */
scene.add(new THREE.HemisphereLight(0x9fc4ff, 0x0a1018, 0.55));

const keyLight = new THREE.DirectionalLight(0xffffff, 2.1);
keyLight.position.set(6, 10, 7);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.near = 1; keyLight.shadow.camera.far = 40;
keyLight.shadow.camera.left = -10; keyLight.shadow.camera.right = 10;
keyLight.shadow.camera.top = 10; keyLight.shadow.camera.bottom = -10;
keyLight.shadow.bias = -0.0004;
scene.add(keyLight);

const rimLight = new THREE.DirectionalLight(0x4aa8ff, 1.4);
rimLight.position.set(-8, 5, -6);
scene.add(rimLight);

const fillLight = new THREE.PointLight(0x35d0ba, 0.8, 30);
fillLight.position.set(0, 3, 6);
scene.add(fillLight);

// Ground disc + grid
const ground = new THREE.Mesh(
  new THREE.CircleGeometry(16, 64),
  new THREE.MeshStandardMaterial({ color: 0x0a1119, roughness: 0.95, metalness: 0.1 })
);
ground.rotation.x = -Math.PI / 2;
ground.position.y = -2.4;
ground.receiveShadow = true;
scene.add(ground);

const grid = new THREE.PolarGridHelper(15, 16, 8, 64, 0x1b2740, 0x141d2e);
grid.position.y = -2.39;
scene.add(grid);

/* =====================================================================
   3. Materials
   ===================================================================== */
const M = {
  skin:   new THREE.MeshStandardMaterial({ color: 0x2a3346, roughness: 0.7, metalness: 0.15 }),
  body:   new THREE.MeshStandardMaterial({ color: 0x1c2740, roughness: 0.8, metalness: 0.1 }),
  dark:   new THREE.MeshStandardMaterial({ color: 0x11161f, roughness: 0.5, metalness: 0.6 }),
  band:   new THREE.MeshStandardMaterial({ color: 0x161d2b, roughness: 0.85, metalness: 0.1 }),
  pod:    new THREE.MeshStandardMaterial({ color: 0x1a2334, roughness: 0.4, metalness: 0.7 }),
  accent: new THREE.MeshStandardMaterial({ color: 0x35d0ba, roughness: 0.3, metalness: 0.4, emissive: 0x0d4b43, emissiveIntensity: 0.6 }),
  glass:  new THREE.MeshPhysicalMaterial({ color: 0x8fd8ff, roughness: 0.05, metalness: 0, transmission: 0.85, thickness: 0.4, transparent: true, opacity: 0.5 }),
  mic:    new THREE.MeshStandardMaterial({ color: 0x0c0f16, roughness: 0.3, metalness: 0.8, emissive: 0x113355, emissiveIntensity: 0.4 }),
};
function motorMat() {
  return new THREE.MeshStandardMaterial({ color: 0x243247, roughness: 0.35, metalness: 0.6, emissive: 0x35d0ba, emissiveIntensity: 0 });
}

/* =====================================================================
   4. Label sprites
   ===================================================================== */
const labelSprites = [];
function makeLabel(text, color = '#35d0ba') {
  const pad = 24, fs = 44;
  const c = document.createElement('canvas');
  const ctx = c.getContext('2d');
  ctx.font = `700 ${fs}px Segoe UI, sans-serif`;
  const w = ctx.measureText(text).width;
  c.width = w + pad * 2; c.height = fs + pad;
  ctx.font = `700 ${fs}px Segoe UI, sans-serif`;
  ctx.fillStyle = 'rgba(9,14,22,0.86)';
  roundRect(ctx, 0, 0, c.width, c.height, 16); ctx.fill();
  ctx.strokeStyle = color; ctx.lineWidth = 3;
  roundRect(ctx, 2, 2, c.width - 4, c.height - 4, 14); ctx.stroke();
  ctx.fillStyle = '#e8eef7'; ctx.textBaseline = 'middle'; ctx.textAlign = 'center';
  ctx.fillText(text, c.width / 2, c.height / 2 + 2);
  const tex = new THREE.CanvasTexture(c);
  tex.anisotropy = 4;
  const spr = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  const H = 0.2;
  spr.scale.set(c.width / c.height * H, H, 1);
  spr.renderOrder = 999;
  labelSprites.push(spr);
  return spr;
}
function roundRect(ctx, x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

/* =====================================================================
   5. Build the model
   ===================================================================== */
const model = new THREE.Group();
scene.add(model);

const pickables = [];          // meshes that respond to hover/click
function tag(mesh, key) { mesh.userData.component = key; pickables.push(mesh); return mesh; }
// remember rest positions so "exploded view" can offset them
const explode = [];
function explodable(obj, dir) { explode.push({ obj, rest: obj.position.clone(), dir: dir.clone() }); }

/* ---- 5a. Person ---- */
const person = new THREE.Group();
model.add(person);

const head = tag(new THREE.Mesh(new THREE.SphereGeometry(0.95, 48, 48), M.skin), 'head');
head.scale.set(0.92, 1.08, 1.0);
head.position.set(0, 3.0, 0);
head.castShadow = true;
person.add(head);

const nose = new THREE.Mesh(new THREE.ConeGeometry(0.14, 0.34, 16), M.skin);
nose.position.set(0, 2.92, 0.94); nose.rotation.x = Math.PI / 2;
person.add(nose);

const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.34, 0.42, 0.7, 32), M.skin);
neck.position.set(0, 2.3, 0); neck.castShadow = true;
person.add(neck);

const torso = new THREE.Mesh(new THREE.CylinderGeometry(0.95, 1.25, 2.1, 40), M.body);
torso.position.set(0, 0.95, 0); torso.castShadow = true;
person.add(torso);
const shoulders = new THREE.Mesh(new THREE.CapsuleGeometry(0.32, 2.0, 8, 24), M.body);
shoulders.rotation.z = Math.PI / 2; shoulders.position.set(0, 1.85, 0); shoulders.castShadow = true;
person.add(shoulders);

/* ---- 5b. Ear hooks + 4 mics ---- */
const micDots = [];
function buildEar(side) {
  const g = new THREE.Group();
  const x = side * 0.92;
  const ear = tag(new THREE.Mesh(new THREE.TorusGeometry(0.2, 0.06, 12, 24, Math.PI * 1.4), M.dark), 'earhook');
  ear.position.set(x, 3.0, -0.05); ear.rotation.y = side * Math.PI / 2; ear.castShadow = true;
  g.add(ear);
  // hook arm
  const arm = new THREE.Mesh(new THREE.TorusGeometry(0.26, 0.03, 8, 20, Math.PI), M.dark);
  arm.position.set(x, 2.86, -0.1); arm.rotation.set(Math.PI / 2, 0, side * 0.4);
  g.add(arm);
  // two mic pods: front + rear
  [['front', 0.22], ['rear', -0.28]].forEach(([role, dz]) => {
    const pod = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.1, 0.1, 0.08, 16), M.pod), 'earhook');
    pod.rotation.z = Math.PI / 2;
    pod.position.set(x + side * 0.06, 3.02, dz);
    pod.castShadow = true;
    g.add(pod);
    const dot = new THREE.Mesh(new THREE.CircleGeometry(0.045, 16), M.mic);
    dot.position.set(x + side * 0.17, 3.02, dz); dot.rotation.y = side * Math.PI / 2;
    g.add(dot); micDots.push(dot);
  });
  explodable(g, new THREE.Vector3(side, 0.2, 0));
  return g;
}
person.add(buildEar(1));
person.add(buildEar(-1));
const earLabel = makeLabel('Ear-mic array (4×)'); earLabel.position.set(-1.7, 3.5, 0); person.add(earLabel);

/* ---- 5c. Neckband ---- */
const neckband = new THREE.Group();
// C-shaped band around the neck base (opening at the front)
const bandCurve = tag(new THREE.Mesh(
  new THREE.TorusGeometry(0.62, 0.075, 16, 48, Math.PI * 1.35), M.band), 'neckband');
bandCurve.position.set(0, 2.02, -0.05);
bandCurve.rotation.set(Math.PI / 2, 0, -Math.PI * 0.175);
bandCurve.castShadow = true;
neckband.add(bandCurve);
// compute pod on the right collar
const nbPod = tag(new THREE.Mesh(new THREE.BoxGeometry(0.34, 0.16, 0.5), M.pod), 'neckband');
nbPod.position.set(0.5, 2.0, 0.28); nbPod.rotation.y = -0.5; nbPod.castShadow = true;
neckband.add(nbPod);
const nbLed = new THREE.Mesh(new THREE.SphereGeometry(0.03, 12, 12), M.accent);
nbLed.position.set(0.62, 2.06, 0.42); neckband.add(nbLed);
explodable(neckband, new THREE.Vector3(0, -0.4, 0.6));
person.add(neckband);
const nbLabel = makeLabel('Neckband compute (CM5)', '#4aa8ff'); nbLabel.position.set(1.9, 2.0, 0.3); person.add(nbLabel);

/* ---- 5d. AR glasses ---- */
const glasses = new THREE.Group();
const gframe = tag(new THREE.Mesh(new THREE.TorusGeometry(0.62, 0.028, 8, 40), M.dark), 'glasses');
gframe.position.set(0, 3.06, 0.72); gframe.scale.set(1, 0.42, 1);
glasses.add(gframe);
[-0.28, 0.28].forEach(dx => {
  const lens = tag(new THREE.Mesh(new THREE.CircleGeometry(0.24, 32), M.glass), 'glasses');
  lens.position.set(dx, 3.06, 0.79);
  glasses.add(lens);
});
const gtemple = new THREE.Mesh(new THREE.BoxGeometry(1.2, 0.03, 0.03), M.dark);
gtemple.position.set(0, 3.12, 0.4); glasses.add(gtemple);
explodable(glasses, new THREE.Vector3(0, 0.5, 0.5));
person.add(glasses);

// floating compass HUD to the upper-right, clear of the head
const hud = makeHudSprite();
hud.position.set(2.35, 4.25, 0.1);
person.add(hud);
const hudLink = new THREE.Line(
  new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0.35, 3.1, 0.75), new THREE.Vector3(2.0, 4.0, 0.15)]),
  new THREE.LineBasicMaterial({ color: 0x35d0ba, transparent: true, opacity: 0.4 }));
person.add(hudLink);
function makeHudSprite() {
  const c = document.createElement('canvas'); c.width = c.height = 256;
  const spr = new THREE.Sprite(new THREE.SpriteMaterial({ transparent: true, depthTest: false }));
  spr.scale.set(0.95, 0.95, 1); spr.renderOrder = 998;
  spr.userData.canvas = c; spr.userData.ctx = c.getContext('2d');
  spr.userData.tex = new THREE.CanvasTexture(c);
  spr.material.map = spr.userData.tex;
  return spr;
}

/* ---- 5e. Forearm + haptic wristband (hero component) ---- */
const wrist = new THREE.Group();
wrist.position.set(2.5, 0.55, 1.6);
wrist.rotation.set(-0.5, -0.35, 0.35);
wrist.scale.setScalar(0.82);
person.add(wrist);

// forearm
const forearm = new THREE.Mesh(new THREE.CylinderGeometry(0.4, 0.46, 2.2, 32), M.skin);
forearm.castShadow = true; wrist.add(forearm);
const hand = new THREE.Mesh(new THREE.SphereGeometry(0.42, 24, 24), M.skin);
hand.position.y = 1.25; hand.scale.set(1, 0.8, 0.7); wrist.add(hand);

// strap
const strap = tag(new THREE.Mesh(new THREE.TorusGeometry(0.5, 0.12, 20, 48), M.band), 'strap');
strap.rotation.x = Math.PI / 2; strap.castShadow = true; wrist.add(strap);

// four motors at 12/3/6/9 around the wrist (local XZ plane)
const motors = [];
const motorGlow = [];
MOTOR_POS.forEach((deg, i) => {
  const a = THREE.MathUtils.degToRad(deg);
  const px = Math.sin(a) * 0.5, pz = Math.cos(a) * 0.5;
  const mg = new THREE.Group();
  mg.position.set(px, 0, pz);
  // orient motor to face outward
  mg.lookAt(px * 2, 0, pz * 2);

  const mat = motorMat();
  mat.emissiveIntensity = 0.15;               // resting glow so all 4 positions read
  const body = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.18, 0.18, 0.13, 24), mat), i === 0 ? 'wristpod' : 'motor');
  body.rotation.x = Math.PI / 2; body.castShadow = true;
  mg.add(body);
  // motor index label on the wrist
  const ml = makeLabel(MOTOR_NAME[i], '#4aa8ff');
  ml.scale.multiplyScalar(0.5); ml.position.set(0, 0.3, 0.1);
  mg.add(ml);
  // glow ring that pulses with amplitude
  const ring = new THREE.Mesh(
    new THREE.TorusGeometry(0.19, 0.02, 8, 28),
    new THREE.MeshBasicMaterial({ color: 0x35d0ba, transparent: true, opacity: 0 }));
  ring.position.z = 0.07; mg.add(ring);
  wrist.add(mg);
  motors.push({ group: mg, mat, ring, deg });
  motorGlow.push(ring);
});
// the 12 o'clock houses the electronics pod
const podBox = tag(new THREE.Mesh(new THREE.BoxGeometry(0.34, 0.14, 0.26), M.pod), 'wristpod');
const a0 = 0; podBox.position.set(Math.sin(a0) * 0.5, 0, Math.cos(a0) * 0.5 + 0.06);
podBox.castShadow = true; wrist.add(podBox);

const wristLabel = makeLabel('Haptic wristband', '#35d0ba');
wristLabel.position.set(0, 1.35, 0); wrist.add(wristLabel);

/* =====================================================================
   6. Sound source, waves, DOA arrow
   ===================================================================== */
const soundGroup = new THREE.Group();
scene.add(soundGroup);
const SOUND_R = 3.5, SOUND_Y = 3.0;

const soundCore = new THREE.Mesh(
  new THREE.SphereGeometry(0.16, 24, 24),
  new THREE.MeshBasicMaterial({ color: 0xffb454 }));
soundGroup.add(soundCore);
const soundHalo = new THREE.Mesh(
  new THREE.SphereGeometry(0.24, 24, 24),
  new THREE.MeshBasicMaterial({ color: 0xffb454, transparent: true, opacity: 0.25 }));
soundGroup.add(soundHalo);
const srcLight = new THREE.PointLight(0xffb454, 1.2, 8);
soundGroup.add(srcLight);

// expanding wave rings
const waves = [];
for (let i = 0; i < 4; i++) {
  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.3, 0.36, 40),
    new THREE.MeshBasicMaterial({ color: 0xffb454, transparent: true, opacity: 0.5, side: THREE.DoubleSide }));
  ring.userData.phase = i / 4;
  soundGroup.add(ring); waves.push(ring);
}

// DOA arrow from head toward source
const doaArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 3, 0), 3, 0x35d0ba, 0.5, 0.28);
scene.add(doaArrow);

// azimuth ground ring (compass) around the wearer
const compass = new THREE.Mesh(
  new THREE.RingGeometry(SOUND_R - 0.06, SOUND_R + 0.02, 96),
  new THREE.MeshBasicMaterial({ color: 0x2a3a55, transparent: true, opacity: 0.5, side: THREE.DoubleSide }));
compass.rotation.x = -Math.PI / 2; compass.position.y = -2.35;
scene.add(compass);

/* =====================================================================
   7. Signal-flow packets  (mic → neckband → wrist)
   ===================================================================== */
const flowPackets = [];
const flowMat = new THREE.MeshBasicMaterial({ color: 0x4aa8ff });
function flowPath() {
  const wp = new THREE.Vector3();
  podBox.getWorldPosition(wp);
  return [
    new THREE.Vector3(-0.9, 3.02, 0.0),   // left ear mic
    new THREE.Vector3(0.55, 2.02, 0.3),    // neckband pod
    new THREE.Vector3(1.4, 1.6, 1.0),      // mid
    wp,                                     // wrist pod
  ];
}
for (let i = 0; i < 3; i++) {
  const p = new THREE.Mesh(new THREE.SphereGeometry(0.07, 12, 12), flowMat.clone());
  p.userData.t = i / 3;
  scene.add(p); flowPackets.push(p);
}

/* =====================================================================
   8. State + UI wiring
   ===================================================================== */
const state = {
  azimuth: 45,
  pattern: 1,
  playing: false,
  playStart: 0,
  autoOrbit: false,
  showWaves: true,
  showFlow: true,
  showLabels: true,
  exploded: false,
  intensity: 1,
};

// ---- dial ----
const dial = document.getElementById('dial');
const dctx = dial.getContext('2d');
let dialDragging = false;
function dialXY(e) {
  const r = dial.getBoundingClientRect();
  const cx = e.touches ? e.touches[0].clientX : e.clientX;
  const cy = e.touches ? e.touches[0].clientY : e.clientY;
  return { x: cx - r.left - dial.width / 2, y: cy - r.top - dial.height / 2 };
}
function setAzFromPointer(e) {
  const { x, y } = dialXY(e);
  let deg = Math.atan2(x, -y) * 180 / Math.PI;   // 0 at top, clockwise
  if (deg < 0) deg += 360;
  state.azimuth = deg;
}
dial.addEventListener('pointerdown', e => { dialDragging = true; state.autoOrbit = false; document.getElementById('btn-auto').classList.remove('on'); setAzFromPointer(e); });
window.addEventListener('pointermove', e => { if (dialDragging) setAzFromPointer(e); });
window.addEventListener('pointerup', () => dialDragging = false);

function drawDial() {
  const w = dial.width, h = dial.height, cx = w / 2, cy = h / 2, R = 96;
  dctx.clearRect(0, 0, w, h);
  // outer ring
  dctx.strokeStyle = '#22304a'; dctx.lineWidth = 2;
  dctx.beginPath(); dctx.arc(cx, cy, R, 0, Math.PI * 2); dctx.stroke();
  // cardinal ticks + labels
  const card = [['F', 0], ['R', 90], ['B', 180], ['L', 270]];
  dctx.fillStyle = '#8a9bb5'; dctx.font = '600 13px Segoe UI'; dctx.textAlign = 'center'; dctx.textBaseline = 'middle';
  card.forEach(([lbl, d]) => {
    const a = (d - 90) * Math.PI / 180;
    dctx.fillText(lbl, cx + Math.cos(a) * (R + 16), cy + Math.sin(a) * (R + 16));
  });
  // head icon
  dctx.fillStyle = '#2a3346'; dctx.beginPath(); dctx.arc(cx, cy, 20, 0, Math.PI * 2); dctx.fill();
  dctx.fillStyle = '#35d0ba'; dctx.beginPath(); dctx.moveTo(cx, cy - 26); dctx.lineTo(cx - 5, cy - 18); dctx.lineTo(cx + 5, cy - 18); dctx.fill();
  // active motors highlight (arc segments)
  MOTOR_POS.forEach((deg, i) => {
    const amp = lastMotorAmp[i] || 0;
    if (amp < 0.02) return;
    const a = (deg - 90) * Math.PI / 180;
    dctx.strokeStyle = `rgba(53,208,186,${0.25 + amp * 0.65})`;
    dctx.lineWidth = 4 + amp * 8;
    dctx.beginPath();
    dctx.arc(cx, cy, R - 14, a - 0.35, a + 0.35); dctx.stroke();
  });
  // source direction
  const sa = (state.azimuth - 90) * Math.PI / 180;
  const sx = cx + Math.cos(sa) * (R - 30), sy = cy + Math.sin(sa) * (R - 30);
  dctx.strokeStyle = '#ffb454'; dctx.lineWidth = 2.5;
  dctx.beginPath(); dctx.moveTo(cx, cy); dctx.lineTo(sx, sy); dctx.stroke();
  dctx.fillStyle = '#ffb454';
  dctx.beginPath(); dctx.arc(sx, sy, 8, 0, Math.PI * 2); dctx.fill();
  dctx.fillStyle = '#07101a'; dctx.font = '700 11px Segoe UI'; dctx.fillText('♪', sx, sy + 1);
}

// ---- motor bars in panel ----
const motorBars = document.getElementById('motor-bars');
const barFills = [], barVals = [];
MOTOR_NAME.forEach((n, i) => {
  const el = document.createElement('div');
  el.className = 'motor';
  el.innerHTML = `<div class="mhead"><span class="mname">${n}</span><span class="mpos">${MOTOR_CLOCK[i]}</span></div>
    <div class="track"><div class="fill"></div></div><div class="mval">0</div>`;
  motorBars.appendChild(el);
  barFills.push(el.querySelector('.fill'));
  barVals.push(el.querySelector('.mval'));
});

// ---- controls ----
document.getElementById('sel-pattern').addEventListener('change', e => {
  state.pattern = +e.target.value; playPattern();
});
document.getElementById('btn-play').addEventListener('click', playPattern);
const btnAuto = document.getElementById('btn-auto');
btnAuto.addEventListener('click', () => {
  state.autoOrbit = !state.autoOrbit;
  btnAuto.classList.toggle('on', state.autoOrbit);
  if (state.autoOrbit && !state.playing) playPattern();
});
function playPattern() { state.playing = true; state.playStart = clock.getElapsedTime() * 1000; }

document.getElementById('tg-labels').addEventListener('change', e => { state.showLabels = e.target.checked; });
document.getElementById('tg-explode').addEventListener('change', e => { state.exploded = e.target.checked; });
document.getElementById('tg-waves').addEventListener('change', e => { state.showWaves = e.target.checked; });
document.getElementById('tg-flow').addEventListener('change', e => { state.showFlow = e.target.checked; });
document.getElementById('tg-rotate').addEventListener('change', e => { controls.autoRotate = e.target.checked; controls.autoRotateSpeed = 0.8; });

// ---- scene focus tabs ----
const FOCUS = {
  overview: { target: [0.3, 1.9, 0.2], pos: [5.6, 4.6, 8.4] },
  head:     { target: [0, 3.0, 0], pos: [3.4, 3.6, 4.4] },
  wrist:    { target: [2.5, 0.55, 1.6], pos: [3.4, 1.4, 3.7] },
  glasses:  { target: [0, 3.1, 0.8], pos: [0.4, 3.4, 4.2] },
};
let camTween = null;
document.querySelectorAll('#scene-tabs button').forEach(btn => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('#scene-tabs button').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    const f = FOCUS[btn.dataset.focus];
    camTween = { t: 0, fromP: camera.position.clone(), toP: new THREE.Vector3(...f.pos),
                 fromT: controls.target.clone(), toT: new THREE.Vector3(...f.target) };
  });
});

/* =====================================================================
   9. Raycasting — hover labels + click inspector
   ===================================================================== */
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
const hoverLabel = document.getElementById('hover-label');
let hovered = null;

renderer.domElement.addEventListener('pointermove', e => {
  const r = renderer.domElement.getBoundingClientRect();
  pointer.x = ((e.clientX - r.left) / r.width) * 2 - 1;
  pointer.y = -((e.clientY - r.top) / r.height) * 2 + 1;
  hoverLabel.style.left = e.clientX + 'px';
  hoverLabel.style.top = e.clientY + 'px';
});
renderer.domElement.addEventListener('click', () => {
  if (hovered) showInspector(hovered.userData.component);
});

function updateHover() {
  raycaster.setFromCamera(pointer, camera);
  const hits = raycaster.intersectObjects(pickables, false);
  const obj = hits.length ? hits[0].object : null;
  if (obj !== hovered) {
    hovered = obj;
    if (obj) {
      const spec = SPECS[obj.userData.component];
      hoverLabel.textContent = spec ? spec.title : obj.userData.component;
      hoverLabel.hidden = false;
      renderer.domElement.style.cursor = 'pointer';
    } else {
      hoverLabel.hidden = true;
      renderer.domElement.style.cursor = 'grab';
    }
  }
}

const inspector = document.getElementById('inspector');
function showInspector(key) {
  const s = SPECS[key]; if (!s) return;
  inspector.hidden = false;
  document.getElementById('insp-title').textContent = s.title;
  document.getElementById('insp-body').textContent = s.body;
  const dl = document.getElementById('insp-specs');
  dl.innerHTML = '';
  for (const [k, v] of Object.entries(s.specs)) {
    dl.insertAdjacentHTML('beforeend', `<dt>${k}</dt><dd>${v}</dd>`);
  }
  inspector.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
}

/* =====================================================================
   10. Core math — phantom sensation + confidence
   ===================================================================== */
let lastMotorAmp = [0, 0, 0, 0];

function phantomWeights(az) {
  // energy model between the two flanking motors (Israr–Poupyrev)
  const w = [0, 0, 0, 0];
  // find flanking motor indices
  const seg = ((az % 360) + 360) % 360 / 90;   // 0..4
  const i = Math.floor(seg) % 4;
  const j = (i + 1) % 4;
  const beta = seg - Math.floor(seg);
  w[i] = Math.sqrt(1 - beta);
  w[j] = Math.sqrt(beta);
  // dorsal compensation: M2 (6 o'clock, back of wrist) is ~10 dB less sensitive
  w[2] *= 1.35;
  return w;
}
function confidence(az) {
  // broadside (90/270) most reliable, endfire (0/180) least — matches F4 projections
  const rad = az * Math.PI / 180;
  return 0.62 + 0.33 * Math.abs(Math.sin(rad));
}

/* =====================================================================
   11. Animation loop
   ===================================================================== */
const clock = new THREE.Clock();
const tmp = new THREE.Vector3();

function updateHud(az, fb, conf) {
  const ctx = hud.userData.ctx, c = hud.userData.canvas;
  ctx.clearRect(0, 0, 256, 256);
  ctx.strokeStyle = 'rgba(53,208,186,0.9)'; ctx.lineWidth = 4;
  ctx.beginPath(); ctx.arc(128, 128, 96, 0, Math.PI * 2); ctx.stroke();
  ctx.fillStyle = 'rgba(9,14,22,0.65)'; ctx.fill();
  // cardinal
  ctx.fillStyle = '#8a9bb5'; ctx.font = '600 20px Segoe UI'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  [['F', 0], ['R', 90], ['B', 180], ['L', 270]].forEach(([l, d]) => {
    const a = (d - 90) * Math.PI / 180;
    ctx.fillText(l, 128 + Math.cos(a) * 78, 128 + Math.sin(a) * 78);
  });
  // needle
  const a = (az - 90) * Math.PI / 180;
  ctx.strokeStyle = '#ffb454'; ctx.lineWidth = 6; ctx.lineCap = 'round';
  ctx.beginPath(); ctx.moveTo(128, 128); ctx.lineTo(128 + Math.cos(a) * 70, 128 + Math.sin(a) * 70); ctx.stroke();
  ctx.fillStyle = '#e8eef7'; ctx.font = '700 30px Segoe UI';
  ctx.fillText(Math.round(az) + '°', 128, 118);
  ctx.font = '600 18px Segoe UI'; ctx.fillStyle = '#35d0ba';
  ctx.fillText(fb, 128, 146);
  hud.userData.tex.needsUpdate = true;
}

function animate() {
  requestAnimationFrame(animate);
  const dt = clock.getDelta();
  const now = clock.getElapsedTime();
  const nowMs = now * 1000;

  // auto-orbit source
  if (state.autoOrbit) state.azimuth = (state.azimuth + dt * 45) % 360;

  const az = state.azimuth;
  const azRad = az * Math.PI / 180;
  const fb = (az > 90 && az < 270) ? 'back' : 'front';
  const conf = confidence(az);

  // position the sound source
  const sx = Math.sin(azRad) * SOUND_R, sz = Math.cos(azRad) * SOUND_R;
  soundGroup.position.set(sx, SOUND_Y, sz);
  soundHalo.scale.setScalar(1 + Math.sin(now * 5) * 0.12);

  // waves
  waves.forEach(ring => {
    ring.visible = state.showWaves;
    ring.lookAt(camera.position);
    let p = (ring.userData.phase + now * 0.5) % 1;
    const s = 0.35 + p * 1.6;
    ring.scale.setScalar(s);
    ring.material.opacity = state.showWaves ? (1 - p) * 0.42 : 0;
  });

  // DOA arrow
  tmp.set(sx, SOUND_Y, sz).sub(new THREE.Vector3(0, 3, 0));
  const len = tmp.length();
  doaArrow.position.set(0, 3, 0);
  doaArrow.setDirection(tmp.clone().normalize());
  doaArrow.setLength(len - 0.5, 0.5, 0.28);
  const arrowCol = new THREE.Color().setHSL(0.45 * conf, 0.7, 0.55);
  doaArrow.setColor(arrowCol);

  // ---- pattern envelope ----
  let env = 0;
  if (state.playing) {
    const P = PATTERNS[state.pattern];
    const t = nowMs - state.playStart;
    if (!P.loop && t > P.len) {
      env = 0;
      if (!state.autoOrbit) state.playing = false; else state.playStart = nowMs;
    } else {
      env = P.env(t) * P.amp;
    }
  }

  // ---- phantom sensation → motor amplitudes ----
  const w = phantomWeights(az);
  const amps = w.map(x => Math.min(1, x * env * state.intensity));
  lastMotorAmp = amps;

  motors.forEach((m, i) => {
    const amp = amps[i];
    m.mat.emissiveIntensity = 0.15 + amp * 2.4;
    const pulse = 1 + amp * 0.35 * (0.6 + 0.4 * Math.sin(now * 60));
    m.group.scale.setScalar(pulse);
    m.ring.material.opacity = amp * 0.9;
    m.ring.scale.setScalar(1 + amp * 0.6);
    // panel bars
    barFills[i].style.width = (amp * 100).toFixed(0) + '%';
    barVals[i].textContent = Math.round(amp * 255);
  });

  // mic dots gently glow with the source proximity
  micDots.forEach(d => { d.material.emissiveIntensity = 0.4 + 0.4 * Math.abs(Math.sin(now * 3)); });

  // ---- signal packets ----
  const path = flowPath();
  flowPackets.forEach(p => {
    p.visible = state.showFlow && env > 0.01;
    p.userData.t = (p.userData.t + dt * 0.6) % 1;
    const seg = p.userData.t * (path.length - 1);
    const si = Math.floor(seg), f = seg - si;
    p.position.lerpVectors(path[si], path[Math.min(si + 1, path.length - 1)], f);
    const gl = 0.5 + 0.5 * Math.sin(now * 20);
    p.material.color.setRGB(0.29 * gl + 0.1, 0.66, 1);
  });

  // ---- pipeline highlight ----
  const stages = ['mic', 'doa', 'cls', 'ble', 'hap'];
  const activeStage = env > 0.01 ? stages[Math.floor(now * 4) % stages.length] : null;
  document.querySelectorAll('#pipeline li').forEach(li => {
    li.classList.toggle('active', li.dataset.stage === activeStage);
  });

  // ---- exploded view ----
  explode.forEach(({ obj, rest, dir }) => {
    const target = state.exploded ? rest.clone().add(dir.clone().multiplyScalar(1.4)) : rest;
    obj.position.lerp(target, 0.12);
  });

  // labels visibility + face camera scaling
  labelSprites.forEach(s => { s.visible = state.showLabels; });
  hud.visible = state.showLabels;

  // camera tween
  if (camTween) {
    camTween.t = Math.min(1, camTween.t + dt * 1.6);
    const e = 1 - Math.pow(1 - camTween.t, 3);
    camera.position.lerpVectors(camTween.fromP, camTween.toP, e);
    controls.target.lerpVectors(camTween.fromT, camTween.toT, e);
    if (camTween.t >= 1) camTween = null;
  }

  // panel readouts
  roAz.textContent = Math.round(az) + '°';
  roFb.textContent = fb;
  roConf.textContent = conf.toFixed(2);
  roLat.textContent = (env > 0.01 ? 82 : 0) + ' ms';

  updateHud(az, fb, conf);
  drawDial();
  controls.update();
  renderer.render(scene, camera);
  updateHover();
}

const roAz = document.getElementById('ro-azimuth');
const roFb = document.getElementById('ro-fb');
const roConf = document.getElementById('ro-conf');
const roLat = document.getElementById('ro-latency');

/* =====================================================================
   12. Boot
   ===================================================================== */
window.addEventListener('resize', () => {
  camera.aspect = viewport.clientWidth / viewport.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(viewport.clientWidth, viewport.clientHeight);
});

document.getElementById('loading').style.display = 'none';
playPattern();       // start with a demo buzz
animate();
