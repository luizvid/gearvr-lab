import * as THREE from 'three';
import { GearVRController, ACTIVATION_VARIANTS, CMD, parsePacket, loadVariant, saveVariant } from './gearvr.js';
import { ImuFusion, loadAxes, saveAxes, clearAxes, solveAxes } from './imu.js';

const $ = (s) => document.querySelector(s);
const logEl = $('#log');
function log(msg) {
  const t = new Date().toLocaleTimeString();
  logEl.textContent = `[${t}] ${msg}\n` + logEl.textContent.slice(0, 4000);
}

// ---------- Settings (persisted per device) ----------
const DEFAULTS = {
  ipd: 63, screenW: 143, k1: 0.22, k2: 0.24, radius: 35, fov: 90, zoom: 1.0,
  beta: 0.08, invX: false, invY: false, invZ: false, bigEndian: false,
};
let settings = { ...DEFAULTS };
try { Object.assign(settings, JSON.parse(localStorage.getItem('gearvr-settings') || '{}')); } catch {}
function saveSettings() { try { localStorage.setItem('gearvr-settings', JSON.stringify(settings)); } catch {} }

document.querySelectorAll('[data-setting]').forEach((el) => {
  const key = el.dataset.setting;
  const out = document.querySelector(`[data-out="${key}"]`);
  const apply = () => {
    settings[key] = el.type === 'checkbox' ? el.checked : parseFloat(el.value);
    if (out) out.textContent = el.value;
    if (key === 'beta') fusion.beta = settings.beta;
    if (key === 'bigEndian' && ctrl) ctrl.bigEndian = settings.bigEndian;
    saveSettings();
  };
  if (el.type === 'checkbox') el.checked = !!settings[key];
  else el.value = settings[key];
  if (out) out.textContent = el.value;
  el.addEventListener('input', apply);
});
$('#reset-settings').addEventListener('click', () => {
  settings = { ...DEFAULTS }; saveSettings(); location.reload();
});

// ---------- Controller state ----------
const fusion = new ImuFusion({ beta: settings.beta, axes: loadAxes() });
fusion
  .on('bias', ({ bias, std }) => log(`bias gyro (rad/s): ${bias.map((v) => v.toFixed(4)).join(', ')} · ruído ${std.toFixed(4)}`))
  .on('biasRetry', (std) => log(`controle mexeu durante a calibração (ruído ${std.toFixed(3)}), repetindo — deixe parado`))
  .on('clock', (tps) => log(`relógio do controle: ${Math.round(tps)} ticks/s — dt pelo timestamp do dispositivo`));
const state = { connected: false, pkt: null, rate: 0, prevButtons: {} };

// Fixed body-frame offset that compensates how the IMU sits inside the controller.
// Learned by HOME+TRIGGER (pitch part) and kept across sessions.
const mountQ = new THREE.Quaternion();
try {
  const m = JSON.parse(localStorage.getItem('gearvr-mount') || 'null');
  if (Array.isArray(m) && m.length === 4) mountQ.fromArray(m);
} catch {}
const saveMount = () => { try { localStorage.setItem('gearvr-mount', JSON.stringify(mountQ.toArray())); } catch {} };
const mountPitchDeg = () => THREE.MathUtils.radToDeg(2 * Math.atan2(mountQ.x, mountQ.w));
const sensorQ = new THREE.Quaternion();
const recenterQ = new THREE.Quaternion();
const controllerQ = new THREE.Quaternion();
// Sensor frame (z up, y forward) -> three.js frame (y up, -z forward).
const BASIS = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
const BASIS_INV = BASIS.clone().invert();

let ctrl = null;
let rateCount = 0;
setInterval(() => { state.rate = rateCount; rateCount = 0; }, 1000);

function startCalibration(n = 150) {
  fusion.startBiasCalibration(n);
  log('calibrando gyro — mantenha o controle parado…');
}

function onData(pkt) {
  rateCount++;
  state.pkt = pkt;
  diag.push(pkt);
  const s = [settings.invX ? -1 : 1, settings.invY ? -1 : 1, settings.invZ ? -1 : 1];
  const input = s.every((v) => v === 1) ? pkt
    : { ...pkt, gyro: pkt.gyro.map((v, i) => v * s[i]), accel: pkt.accel.map((v, i) => v * s[i]) };
  const [w, x, y, z] = fusion.update(input, performance.now());
  wizardFeed(pkt, fusion.lastDt);
  sensorQ.set(x, y, z, w);
  controllerQ.copy(rawQ()).multiply(mountQ).premultiply(recenterQ);
  handleButtons(pkt.buttons);
}

function rawQ() {
  return BASIS.clone().multiply(sensorQ).multiply(BASIS_INV);
}

function pitchOf(q) {
  const f = new THREE.Vector3(0, 0, -1).applyQuaternion(q);
  return Math.asin(THREE.MathUtils.clamp(f.y, -1, 1));
}

function yawOf(q) {
  const f = new THREE.Vector3(0, 0, -1).applyQuaternion(q);
  return Math.atan2(-f.x, -f.z);
}

function recenter() {
  const head = activeCamera().getWorldQuaternion(new THREE.Quaternion());
  // Pitch error goes into the body-frame offset around the controller's lateral axis.
  // Assumes the controller is held without roll while recentering.
  const err = pitchOf(rawQ().multiply(mountQ)) - pitchOf(head);
  mountQ.multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -err)).normalize();
  saveMount();
  const aligned = rawQ().multiply(mountQ);
  recenterQ.setFromAxisAngle(new THREE.Vector3(0, 1, 0), yawOf(head) - yawOf(aligned));
  controllerQ.copy(aligned).premultiply(recenterQ);
  log(`recentralizado · offset de inclinação ${mountPitchDeg().toFixed(1)}°`);
}

// ---------- Axis calibration wizard ----------
// Finds how the IMU is mounted inside the controller from three gestures.
const WIZ = [
  null,
  { kind: 'still', text: '1/3 · Deite o controle na mesa, botões para cima, ponta apontando para frente. Não toque nele (3 s).' },
  { kind: 'turn', key: 'yawTurn', text: '2/3 · Sem tirar da mesa, gire o controle ~90° para a DIREITA (sentido horário visto de cima). Depois aperte o GATILHO.' },
  { kind: 'turn', key: 'pitchUp', text: '3/3 · Pegue o controle apontando para frente e levante a PONTA ~45° para cima, sem girar o pulso. Depois aperte o GATILHO.' },
];
const wizard = { step: 0, still: null, acc: null, data: {} };
const wizText = (t) => { $('#wiz-text').textContent = t; };

function wizardStart() {
  if (!state.pkt) { wizText('Conecte o controle primeiro.'); return; }
  Object.assign(wizard, { step: 1, data: {}, acc: null, still: { samples: [], t0: performance.now() } });
  $('#wiz-out').textContent = '';
  document.body.classList.add('wizard');
  wizText(WIZ[1].text);
}

function wizardCancel(msg = 'Cancelado.') {
  wizard.step = 0;
  document.body.classList.remove('wizard');
  wizText(msg);
}

function wizardFeed(pkt, dt) {
  const s = WIZ[wizard.step];
  if (!s) return;
  if (s.kind === 'still') {
    const st = wizard.still;
    st.samples.push(pkt);
    if (performance.now() - st.t0 < 3000) return;
    const avg = (k, i) => st.samples.reduce((acc, p) => acc + p[k][i], 0) / st.samples.length;
    const gm = [0, 1, 2].map((i) => avg('gyro', i));
    const noise = Math.max(...[0, 1, 2].map((i) => Math.sqrt(st.samples.reduce((acc, p) => acc + (p.gyro[i] - gm[i]) ** 2, 0) / st.samples.length)));
    if (noise > 0.03) {
      Object.assign(st, { samples: [], t0: performance.now() });
      wizText(`Detectei movimento (ruído ${noise.toFixed(3)}). ${WIZ[1].text}`);
      return;
    }
    fusion.bias = gm;
    fusion.restStd = Math.min(0.04, Math.max(0.008, noise * 3));
    wizard.data.gravity = [0, 1, 2].map((i) => avg('accel', i));
    wizard.data.noise = noise;
    wizardNext();
    return;
  }
  for (let i = 0; i < 3; i++) wizard.acc[i] += (pkt.gyro[i] - fusion.bias[i]) * dt;
}

function wizardNext() {
  const s = WIZ[wizard.step];
  if (s?.kind === 'turn') wizard.data[s.key] = [...wizard.acc];
  if (s?.kind === 'still' && !wizard.data.gravity) return; // still step ends by itself
  wizard.step++;
  if (wizard.step < WIZ.length) {
    wizard.acc = [0, 0, 0];
    wizText(WIZ[wizard.step].text);
    return;
  }
  try {
    const { axes, report } = solveAxes(wizard.data);
    saveAxes(axes);
    fusion.setAxes(axes);
    mountQ.identity(); saveMount();
    recenterQ.identity();
    // Manual axis inversions are superseded by the calibrated axes.
    for (const k of ['invX', 'invY', 'invZ']) {
      settings[k] = false;
      const el = document.querySelector(`[data-setting="${k}"]`);
      if (el) el.checked = false;
    }
    saveSettings();
    const f = (v) => `[${v.map((x) => x.toFixed(2)).join(', ')}]`;
    $('#wiz-out').textContent = [
      `ponta (F) ${f(axes.F)} · cima (U) ${f(axes.U)} · direita (R) ${f(axes.R)} · gyro ${axes.gyroSign > 0 ? 'normal' : 'invertido'}`,
      `giro medido ${report.yawDeg.toFixed(0)}° (pureza ${(report.yawPurity * 100).toFixed(0)}%) · ponta ${report.pitchDeg.toFixed(0)}° (pureza ${(report.pitchPurity * 100).toFixed(0)}%)`,
      `ruído parado ${wizard.data.noise.toFixed(4)} rad/s`,
    ].join('\n');
    wizardCancel('Pronto! Eixos salvos. Aponte para frente e faça Home + Gatilho.');
    log('eixos calibrados');
  } catch (e) {
    wizard.step = 3;
    wizard.acc = [0, 0, 0];
    wizText(`${e.message}. Vamos repetir: ${WIZ[3].text}`);
    if (/direita/.test(e.message)) { wizard.step = 2; wizText(`${e.message}. Vamos repetir: ${WIZ[2].text}`); }
  }
}

$('#wiz-start').addEventListener('click', wizardStart);
$('#wiz-next').addEventListener('click', () => wizard.step > 0 && wizardNext());
$('#wiz-cancel').addEventListener('click', () => wizardCancel());
$('#wiz-reset').addEventListener('click', () => {
  clearAxes(); fusion.setAxes(null); mountQ.identity(); saveMount();
  wizText('Eixos voltaram ao padrão.');
});

// ---------- Diagnostics ----------
const diag = {
  recording: false,
  rows: [],
  push(pkt) { if (this.recording) this.rows.push({ t: performance.now(), pkt }); },
};

function summarize(rows) {
  const n = rows.length;
  if (n < 10) return `poucos pacotes (${n}). O controle está enviando dados?`;
  const avg = (a) => a.reduce((s, v) => s + v, 0) / a.length;
  const std = (a) => { const m = avg(a); return Math.sqrt(avg(a.map((v) => (v - m) ** 2))); };
  const med = (a) => [...a].sort((x, y) => x - y)[Math.floor(a.length / 2)];
  const f = (v, d = 3) => v.toFixed(d);
  const vec = (k, src = (r) => r.pkt) => [0, 1, 2].map((i) => rows.map((r) => src(r)[k][i]));
  const dur = (rows[n - 1].t - rows[0].t) / 1000;
  const wall = rows.slice(1).map((r, i) => r.t - rows[i].t);
  const dev = rows.slice(1).map((r, i) => (r.pkt.timestamp - rows[i].pkt.timestamp + 2 ** 32) % 2 ** 32);
  const f1dt = rows.map((r) => (r.pkt.frame1.timestamp - r.pkt.timestamp + 2 ** 32) % 2 ** 32);
  const acc = vec('accel').map(avg);
  const accN = Math.hypot(...acc);
  const gyr = vec('gyro');
  const acc1 = vec('accel', (r) => r.pkt.frame1).map(avg);
  const mag = vec('mag').map(avg);
  const ctl = new THREE.Euler().setFromQuaternion(rawQ(), 'YXZ');
  return [
    `pacotes ${n} em ${f(dur, 2)}s = ${f(n / dur, 1)}/s`,
    `intervalo navegador: med ${f(med(wall), 1)}ms max ${f(Math.max(...wall), 1)}ms rajada(<3ms) ${Math.round((wall.filter((v) => v < 3).length / wall.length) * 100)}%`,
    `ts dispositivo Δ: med ${med(dev)} min ${Math.min(...dev)} max ${Math.max(...dev)} ≈ ${Math.round(dev.reduce((s, v) => s + v, 0) / dur)} ticks/s`,
    `frame1 ts-ts0: med ${med(f1dt)}`,
    `accel média [${acc.map((v) => f(v / accN)).join(', ')}] |a|=${f(accN, 4)}`,
    `accel frame1 [${acc1.map((v) => f(v / (Math.hypot(...acc1) || 1))).join(', ')}]`,
    `gyro média [${gyr.map((a) => f(avg(a), 4)).join(', ')}] desvio [${gyr.map((a) => f(std(a), 4)).join(', ')}]`,
    `mag média [${mag.map((v) => f(v, 1)).join(', ')}]`,
    `fusão: bias [${fusion.bias.map((v) => f(v, 4)).join(', ')}] relógio ${fusion.usingDeviceClock ? Math.round(fusion.clock.ticksPerSec) + ' ticks/s' : 'navegador'}`,
    `pose bruta: pitch ${f(THREE.MathUtils.radToDeg(ctl.x), 1)}° roll ${f(THREE.MathUtils.radToDeg(ctl.z), 1)}° · offset montagem ${f(mountPitchDeg(), 1)}°`,
    `eixos: F [${fusion.axes.F.map((v) => f(v, 2)).join(', ')}] U [${fusion.axes.U.map((v) => f(v, 2)).join(', ')}] gyro ${fusion.axes.gyroSign} · repouso ${f(fusion.restStd, 3)}`,
    `ajustes: inv ${+settings.invX}${+settings.invY}${+settings.invZ} be ${+settings.bigEndian} β ${settings.beta}`,
  ].join('\n');
}

$('#diag-run').addEventListener('click', () => {
  if (!state.pkt) { $('#diag-out').textContent = 'conecte o controle primeiro'; return; }
  diag.rows = [];
  diag.recording = true;
  $('#diag-out').textContent = 'medindo 3 s… mantenha o controle nivelado, apontando para frente, parado';
  setTimeout(() => {
    diag.recording = false;
    $('#diag-out').textContent = summarize(diag.rows);
  }, 3000);
});
$('#diag-copy').addEventListener('click', async () => {
  try { await navigator.clipboard.writeText($('#diag-out').textContent); log('diagnóstico copiado'); }
  catch { log('não consegui copiar — selecione o texto manualmente'); }
});
$('#reset-mount').addEventListener('click', () => {
  mountQ.identity(); saveMount(); log('offset de montagem zerado');
});

function handleButtons(b) {
  const p = state.prevButtons;
  // HOME held + TRIGGER = recenter; TRIGGER alone = interact (or advance the axis wizard).
  if (b.trigger && !p.trigger) {
    if (wizard.step > 0) wizardNext();
    else if (b.home) recenter();
    else onTrigger();
  }
  if (b.back && !p.back && stereo.active) stopStereo();
  state.prevButtons = { ...b };
}

// ---------- Connection UI ----------
const variantSel = $('#variant');
Object.keys(ACTIVATION_VARIANTS).forEach((k) => variantSel.append(new Option(k, k)));
variantSel.value = loadVariant();
variantSel.addEventListener('change', () => saveVariant(variantSel.value));
const statusEl = $('#status');
function setStatus(s) {
  statusEl.textContent = s;
  statusEl.dataset.state = s;
  state.connected = s === 'connected';
  document.body.classList.toggle('is-connected', state.connected);
}
setStatus(GearVRController.supported() ? 'idle' : 'sem Web Bluetooth');

$('#connect').addEventListener('click', async () => {
  if (!GearVRController.supported()) {
    log('navigator.bluetooth indisponível. Use Chrome Android em HTTPS.');
    return;
  }
  try {
    ctrl = new GearVRController({ onData, onState: setStatus, onLog: log });
    ctrl.bigEndian = settings.bigEndian;
    await ctrl.connect(variantSel.value);
    startCalibration();
    setTimeout(() => {
      if (ctrl && ctrl.packets === 0) {
        log(`nenhum pacote de sensor em 3s (curtos: ${ctrl.shortPackets}). Troque a variante e clique "Reativar".`);
      }
    }, 3000);
  } catch (e) {
    log(`erro: ${e.name}: ${e.message}`);
    setStatus('error');
  }
});
$('#disconnect').addEventListener('click', () => ctrl?.disconnect());
$('#reactivate').addEventListener('click', () => ctrl?.activate(variantSel.value).catch((e) => log(e.message)));
$('#calibrate').addEventListener('click', () => startCalibration());
$('#recenter').addEventListener('click', recenter);
document.querySelectorAll('[data-cmd]').forEach((b) =>
  b.addEventListener('click', () => ctrl?.send(CMD[b.dataset.cmd]).then(() => log(`cmd ${b.dataset.cmd}`)).catch((e) => log(e.message))));

// ---------- Scene ----------
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.xr.enabled = true;
renderer.xr.setReferenceSpaceType('local');
$('#stage').append(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b0f14);
scene.fog = new THREE.Fog(0x0b0f14, 6, 18);
const camera = new THREE.PerspectiveCamera(70, window.innerWidth / window.innerHeight, 0.05, 100);
scene.add(camera);

scene.add(new THREE.HemisphereLight(0xcfe3ff, 0x202530, 1.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.2);
sun.position.set(2, 4, 1);
scene.add(sun);

const floor = new THREE.GridHelper(30, 30, 0x3a8dde, 0x1c2733);
floor.position.y = -1.6;
scene.add(floor);

const targets = [];
for (let i = 0; i < 9; i++) {
  const a = (i - 4) * 0.32;
  const m = new THREE.Mesh(
    new THREE.BoxGeometry(0.35, 0.35, 0.35),
    new THREE.MeshStandardMaterial({ color: new THREE.Color().setHSL(i / 9, 0.6, 0.55), roughness: 0.5 }),
  );
  m.position.set(Math.sin(a) * 3, (i % 3 - 1) * 0.5, -Math.cos(a) * 3);
  m.userData.spin = 0;
  scene.add(m);
  targets.push(m);
}

// Controller model + ray
const controller = new THREE.Group();
const body = new THREE.Mesh(
  new THREE.CylinderGeometry(0.018, 0.024, 0.13, 20).rotateX(Math.PI / 2),
  new THREE.MeshStandardMaterial({ color: 0x2b2f36, roughness: 0.4 }),
);
const pad = new THREE.Mesh(
  new THREE.CircleGeometry(0.016, 24).rotateX(-Math.PI / 2),
  new THREE.MeshStandardMaterial({ color: 0x555b66 }),
);
pad.position.set(0, 0.0245, -0.03);
const padDot = new THREE.Mesh(new THREE.SphereGeometry(0.003), new THREE.MeshBasicMaterial({ color: 0x4fd1ff }));
padDot.position.copy(pad.position).add(new THREE.Vector3(0, 0.002, 0));
controller.add(body, pad, padDot);
const rayGeom = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -1)]);
const ray = new THREE.Line(rayGeom, new THREE.LineBasicMaterial({ color: 0x4fd1ff }));
ray.position.z = -0.065;
controller.add(ray);
const reticle = new THREE.Mesh(new THREE.RingGeometry(0.02, 0.03, 24), new THREE.MeshBasicMaterial({ color: 0x4fd1ff, side: THREE.DoubleSide }));
scene.add(controller, reticle);

// In-world HUD panel (visible inside the headset)
const hudCanvas = document.createElement('canvas');
hudCanvas.width = 512; hudCanvas.height = 256;
const hudCtx = hudCanvas.getContext('2d');
const hudTex = new THREE.CanvasTexture(hudCanvas);
const hudPanel = new THREE.Mesh(new THREE.PlaneGeometry(1.2, 0.6), new THREE.MeshBasicMaterial({ map: hudTex, transparent: true }));
hudPanel.position.set(0, -0.75, -1.6);
hudPanel.rotation.x = -0.35;
scene.add(hudPanel);

function drawHud() {
  const c = hudCtx, p = state.pkt;
  c.clearRect(0, 0, 512, 256);
  c.fillStyle = 'rgba(12,18,26,0.85)';
  c.beginPath(); c.roundRect(0, 0, 512, 256, 18); c.fill();
  c.fillStyle = '#cfe3ff'; c.font = '600 22px system-ui';
  c.fillText(`Gear VR Controller · ${statusEl.textContent} · ${state.rate} Hz`, 20, 36);
  if (!p) return;
  const e = new THREE.Euler().setFromQuaternion(controllerQ, 'YXZ');
  c.font = '18px ui-monospace, monospace';
  c.fillText(`yaw ${deg(e.y)}  pitch ${deg(e.x)}  roll ${deg(e.z)}`, 20, 70);
  c.fillText(`touch x ${p.touch.x}  y ${p.touch.y}`, 20, 100);
  const names = ['trigger', 'home', 'back', 'touchpad', 'volUp', 'volDown'];
  names.forEach((n, i) => {
    const x = 20 + (i % 3) * 160, y = 140 + Math.floor(i / 3) * 44;
    c.fillStyle = p.buttons[n] ? '#4fd1ff' : '#1f2a36';
    c.beginPath(); c.roundRect(x, y - 26, 148, 36, 10); c.fill();
    c.fillStyle = p.buttons[n] ? '#04121c' : '#8aa0b8';
    c.fillText(n, x + 12, y - 2);
  });
  hudTex.needsUpdate = true;
}
const deg = (r) => `${(r * 180 / Math.PI).toFixed(0)}°`.padStart(5);

// ---------- Interaction ----------
const raycaster = new THREE.Raycaster();
let hovered = null;
function onTrigger() {
  if (!hovered) return;
  hovered.material.color.setHSL(Math.random(), 0.7, 0.55);
  hovered.userData.spin = 1;
}

const headPos = new THREE.Vector3();
const headQ = new THREE.Quaternion();
const tmpV = new THREE.Vector3();
function updateController(cam) {
  cam.getWorldPosition(headPos);
  cam.getWorldQuaternion(headQ);
  const yaw = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yawOf(headQ));
  controller.position.copy(headPos).add(tmpV.set(0.22, -0.45, -0.3).applyQuaternion(yaw));
  controller.quaternion.copy(controllerQ);
  controller.visible = state.connected || !!state.pkt;

  const p = state.pkt;
  if (p) {
    padDot.visible = p.touch.touched;
    padDot.position.set(p.touch.nx * 0.014, 0.0265, -0.03 + p.touch.ny * 0.014);
  }

  const origin = ray.getWorldPosition(new THREE.Vector3());
  const dir = new THREE.Vector3(0, 0, -1).applyQuaternion(controller.quaternion);
  raycaster.set(origin, dir);
  const hit = controller.visible ? raycaster.intersectObjects(targets)[0] : null;
  if (hovered && hovered !== hit?.object) hovered.material.emissive?.setHex(0x000000);
  hovered = hit?.object || null;
  if (hovered) hovered.material.emissive.setHex(0x223344);
  const len = hit ? hit.distance : 5;
  ray.scale.z = len;
  ray.material.color.setHex(p?.buttons.trigger ? 0xffffff : 0x4fd1ff);
  reticle.visible = !!hit;
  if (hit) {
    reticle.position.copy(hit.point);
    reticle.lookAt(headPos);
  }
}

// ---------- Head tracking for stereo fallback ----------
const devQ = new THREE.Quaternion();
let hasDeviceOrientation = false;
const zee = new THREE.Vector3(0, 0, 1);
const q1 = new THREE.Quaternion(-Math.sqrt(0.5), 0, 0, Math.sqrt(0.5));
window.addEventListener('deviceorientation', (e) => {
  if (e.alpha == null) return;
  hasDeviceOrientation = true;
  const d2r = Math.PI / 180;
  const euler = new THREE.Euler(e.beta * d2r, e.alpha * d2r, -e.gamma * d2r, 'YXZ');
  const orient = (screen.orientation?.angle ?? window.orientation ?? 0) * d2r;
  devQ.setFromEuler(euler).multiply(q1).multiply(new THREE.Quaternion().setFromAxisAngle(zee, -orient));
});

// ---------- Stereo fallback with lens distortion ----------
const stereo = { active: false, rtL: null, rtR: null, camL: null, camR: null, quad: null, mat: null };
function initStereo() {
  stereo.rtL = new THREE.WebGLRenderTarget(1024, 1024);
  stereo.rtR = new THREE.WebGLRenderTarget(1024, 1024);
  stereo.camL = new THREE.PerspectiveCamera(90, 1, 0.05, 100);
  stereo.camR = new THREE.PerspectiveCamera(90, 1, 0.05, 100);
  camera.add(stereo.camL, stereo.camR);
  stereo.mat = new THREE.ShaderMaterial({
    uniforms: {
      tL: { value: stereo.rtL.texture }, tR: { value: stereo.rtR.texture },
      screenMm: { value: new THREE.Vector2() }, ipd: { value: 63 },
      k: { value: new THREE.Vector2() }, radius: { value: 35 }, extent: { value: new THREE.Vector2() },
    },
    vertexShader: 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
    fragmentShader: `
      precision highp float;
      varying vec2 vUv;
      uniform sampler2D tL, tR;
      uniform vec2 screenMm, k, extent;
      uniform float ipd, radius;
      void main(){
        vec2 mm = vUv * screenMm;
        bool left = vUv.x < 0.5;
        vec2 lens = vec2(screenMm.x * 0.5 + (left ? -ipd : ipd) * 0.5, screenMm.y * 0.5);
        vec2 d = mm - lens;
        float r2 = dot(d, d) / (radius * radius);
        d *= 1.0 + k.x * r2 + k.y * r2 * r2;
        vec2 uv = 0.5 + d / (2.0 * extent);
        if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) { gl_FragColor = vec4(0,0,0,1); return; }
        gl_FragColor = left ? texture2D(tL, uv) : texture2D(tR, uv);
      }`,
    depthTest: false, depthWrite: false,
  });
  stereo.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), stereo.mat);
  stereo.quad.frustumCulled = false;
  stereo.scene = new THREE.Scene();
  stereo.scene.add(stereo.quad);
  stereo.orthoCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
}

async function startStereo() {
  if (!stereo.rtL) initStereo();
  try { await document.documentElement.requestFullscreen({ navigationUI: 'hide' }); } catch {}
  try { await screen.orientation.lock('landscape'); } catch {}
  stereo.active = true;
  document.body.classList.add('stereo');
  onResize();
  log('modo estéreo (fallback). Back no controle ou toque duplo para sair.');
}
function stopStereo() {
  stereo.active = false;
  document.body.classList.remove('stereo');
  if (document.fullscreenElement) document.exitFullscreen().catch(() => {});
  onResize();
}
$('#stereo').addEventListener('click', startStereo);
renderer.domElement.addEventListener('dblclick', () => stereo.active && stopStereo());

function renderStereo() {
  const w = window.innerWidth, h = window.innerHeight;
  const pxPerMm = w / settings.screenW;
  const screenMm = new THREE.Vector2(settings.screenW, h / pxPerMm);
  const halfH = screenMm.y / 2;
  const extent = new THREE.Vector2(settings.screenW / 4, halfH).multiplyScalar(settings.zoom);
  const aspect = extent.x / extent.y;
  const u = stereo.mat.uniforms;
  u.screenMm.value.copy(screenMm);
  u.ipd.value = settings.ipd;
  u.k.value.set(settings.k1, settings.k2);
  u.radius.value = settings.radius;
  u.extent.value.copy(extent);

  const eyeW = Math.round(Math.min(2048, (w / 2) * renderer.getPixelRatio() * 1.3));
  const eyeH = Math.round(eyeW / aspect);
  for (const [cam, rt, sign] of [[stereo.camL, stereo.rtL, -1], [stereo.camR, stereo.rtR, 1]]) {
    if (rt.width !== eyeW || rt.height !== eyeH) rt.setSize(eyeW, eyeH);
    cam.fov = settings.fov; cam.aspect = aspect; cam.updateProjectionMatrix();
    cam.position.set(sign * settings.ipd / 2000, 0, 0);
    renderer.setRenderTarget(rt);
    renderer.render(scene, cam);
  }
  renderer.setRenderTarget(null);
  renderer.render(stereo.scene, stereo.orthoCam);
}

// ---------- WebXR ----------
const vrBtn = $('#vr');
if (navigator.xr) {
  navigator.xr.isSessionSupported('immersive-vr').then((ok) => {
    vrBtn.disabled = !ok;
    vrBtn.title = ok ? '' : 'immersive-vr não suportado neste navegador';
    if (!ok) log('WebXR immersive-vr não suportado — use o modo Estéreo.');
  });
} else {
  vrBtn.disabled = true;
  log('navigator.xr ausente — use o modo Estéreo.');
}
let xrSession = null;
vrBtn.addEventListener('click', async () => {
  if (xrSession) { xrSession.end(); return; }
  try {
    xrSession = await navigator.xr.requestSession('immersive-vr', { optionalFeatures: ['local-floor'] });
    xrSession.addEventListener('end', () => { xrSession = null; vrBtn.textContent = 'Entrar em VR (WebXR)'; });
    await renderer.xr.setSession(xrSession);
    vrBtn.textContent = 'Sair do VR';
  } catch (e) {
    log(`WebXR: ${e.message}`);
  }
});

function activeCamera() {
  return renderer.xr.isPresenting ? renderer.xr.getCamera() : camera;
}

// ---------- Live DOM HUD ----------
const dom = {
  yaw: $('#yaw'), pitch: $('#pitch'), roll: $('#roll'), rate: $('#rate'),
  tx: $('#tx'), ty: $('#ty'), dot: $('#pad-dot'), raw: $('#raw'),
  accel: $('#accel'), gyro: $('#gyro'), temp: $('#temp'),
};
function updateDomHud() {
  const p = state.pkt;
  dom.rate.textContent = `${state.rate} Hz`;
  if (!p) return;
  const e = new THREE.Euler().setFromQuaternion(controllerQ, 'YXZ');
  dom.yaw.textContent = deg(e.y); dom.pitch.textContent = deg(e.x); dom.roll.textContent = deg(e.z);
  dom.tx.textContent = p.touch.x; dom.ty.textContent = p.touch.y;
  dom.dot.style.opacity = p.touch.touched ? 1 : 0.15;
  dom.dot.style.left = `${(p.touch.nx + 1) * 50}%`;
  dom.dot.style.top = `${(p.touch.ny + 1) * 50}%`;
  document.querySelectorAll('[data-btn]').forEach((el) => el.classList.toggle('on', !!p.buttons[el.dataset.btn]));
  dom.accel.textContent = p.accel.map((v) => v.toFixed(3)).join('  ');
  dom.gyro.textContent = p.gyro.map((v) => v.toFixed(3)).join('  ');
  dom.temp.textContent = p.temperature;
  dom.raw.textContent = Array.from(p.raw, (b) => b.toString(16).padStart(2, '0')).join(' ');
}

// ---------- Loop ----------
let lastHud = 0;
renderer.setAnimationLoop((t) => {
  if (!renderer.xr.isPresenting && hasDeviceOrientation && (stereo.active || $('#gyro-look').checked)) {
    camera.quaternion.copy(devQ);
  }
  updateController(activeCamera());
  for (const m of targets) {
    if (m.userData.spin > 0) { m.rotation.y += m.userData.spin * 0.2; m.userData.spin *= 0.95; }
  }
  if (t - lastHud > 100) { drawHud(); updateDomHud(); lastHud = t; }
  if (stereo.active && !renderer.xr.isPresenting) renderStereo();
  else renderer.render(scene, camera);
});

function onResize() {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
}
window.addEventListener('resize', onResize);

// Debug hook: feed synthetic/replayed packets without hardware.
window.gearvrDebug = {
  feed: (bytes) => {
    const p = parsePacket(new DataView(new Uint8Array(bytes).buffer), { bigEndian: settings.bigEndian });
    if (p) { state.connected = true; onData(p); }
  },
  state, recenter, startStereo, stopStereo,
};

if (!window.isSecureContext) log('Contexto não seguro: Web Bluetooth exige HTTPS.');
