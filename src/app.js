import * as THREE from 'three';
import { GearVRController, Madgwick, ACTIVATION_VARIANTS, CMD, parsePacket } from './gearvr.js';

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
const fusion = new Madgwick(settings.beta);
const state = {
  connected: false, pkt: null, rate: 0, lastT: 0,
  bias: [0, 0, 0], calib: null, // {sum:[], n, target}
  homeDownAt: 0, prevButtons: {},
};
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
  state.calib = { sum: [0, 0, 0], n: 0, target: n };
  log('calibrando gyro — mantenha o controle parado…');
}

function onData(pkt) {
  rateCount++;
  const now = performance.now();
  const dt = state.lastT ? Math.min(0.05, Math.max(0.001, (now - state.lastT) / 1000)) : 1 / 60;
  state.lastT = now;
  state.pkt = pkt;

  if (state.calib) {
    const c = state.calib;
    for (let i = 0; i < 3; i++) c.sum[i] += pkt.gyro[i];
    if (++c.n >= c.target) {
      state.bias = c.sum.map((s) => s / c.n);
      state.calib = null;
      fusion.reset();
      log(`bias gyro (rad/s): ${state.bias.map((v) => v.toFixed(4)).join(', ')}`);
    }
  }

  const sx = settings.invX ? -1 : 1, sy = settings.invY ? -1 : 1, sz = settings.invZ ? -1 : 1;
  const g = pkt.gyro.map((v, i) => v - state.bias[i]);
  const [w, x, y, z] = fusion.update(
    sx * g[0], sy * g[1], sz * g[2],
    sx * pkt.accel[0], sy * pkt.accel[1], sz * pkt.accel[2], dt,
  );
  sensorQ.set(x, y, z, w);
  controllerQ.copy(BASIS).multiply(sensorQ).multiply(BASIS_INV).premultiply(recenterQ);

  handleButtons(pkt.buttons);
}

function yawOf(q) {
  const f = new THREE.Vector3(0, 0, -1).applyQuaternion(q);
  return Math.atan2(-f.x, -f.z);
}

function recenter() {
  const raw = BASIS.clone().multiply(sensorQ).multiply(BASIS_INV);
  const headYaw = yawOf(activeCamera().getWorldQuaternion(new THREE.Quaternion()));
  const yaw = yawOf(raw);
  recenterQ.setFromAxisAngle(new THREE.Vector3(0, 1, 0), headYaw - yaw);
  log('recentralizado');
}

function handleButtons(b) {
  const p = state.prevButtons;
  if (b.home && !p.home) state.homeDownAt = performance.now();
  if (b.home && state.homeDownAt && performance.now() - state.homeDownAt > 800) {
    state.homeDownAt = 0;
    recenter();
  }
  if (!b.home) state.homeDownAt = 0;
  if (b.trigger && !p.trigger) onTrigger();
  if (b.back && !p.back && stereo.active) stopStereo();
  state.prevButtons = { ...b };
}

// ---------- Connection UI ----------
const variantSel = $('#variant');
Object.keys(ACTIVATION_VARIANTS).forEach((k) => variantSel.append(new Option(k, k)));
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
