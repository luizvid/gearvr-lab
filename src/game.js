import { GearVRController, ACTIVATION_VARIANTS, parsePacket, loadVariant, saveVariant } from './gearvr.js';
import { AimTracker } from './aim.js';
import { loadAxes } from './imu.js';

const $ = (s) => document.querySelector(s);
const canvas = $('#game');
const ctx = canvas.getContext('2d');

// ---------- Settings ----------
const SPAN_MIN = 8, SPAN_MAX = 60;
const DEFAULTS = { spanDeg: 20, invertX: false, invertY: false, smoothing: true };
const settings = { ...DEFAULTS };
try { Object.assign(settings, JSON.parse(localStorage.getItem('pulso-settings') || '{}')); } catch {}
if (settings.spanDeg === 40) settings.spanDeg = DEFAULTS.spanDeg; // old default was too wide for a TV
const save = () => { try { localStorage.setItem('pulso-settings', JSON.stringify(settings)); } catch {} };

let best = 0;
try { best = Number(localStorage.getItem('pulso-best')) || 0; } catch {}

// ---------- Input ----------
const tracker = new AimTracker({
  spanDeg: settings.spanDeg, invertX: settings.invertX, invertY: settings.invertY, smoothing: settings.smoothing,
  axes: loadAxes(),
});
const axesCalibrated = !!loadAxes();
let ctrl = null;
let input = null; // 'controller' | 'mouse'
const mouse = { x: 0, y: 0, down: false };
let rate = 0, rateCount = 0;
setInterval(() => { rate = rateCount; rateCount = 0; }, 1000);

tracker
  .on('calibrate', () => {
    toast('MIRA CENTRALIZADA');
    sfx.calib();
    if (game.mode === 'calib') startCountdown();
  })
  .on('fire', () => onFire())
  .on('back', () => onBack())
  .on('volUp', () => setSpan(Math.round(settings.spanDeg * 0.85)))
  .on('volDown', () => setSpan(Math.round(settings.spanDeg / 0.85)))
  .on('bias', () => toast('GIROSCÓPIO CALIBRADO'))
  .on('biasRetry', () => toast('MANTENHA O CONTROLE PARADO'));

function feed(pkt) {
  rateCount++;
  tracker.update(pkt);
}

function setSpan(v) {
  settings.spanDeg = Math.max(SPAN_MIN, Math.min(SPAN_MAX, v));
  tracker.set({ spanDeg: settings.spanDeg });
  $('#in-span').value = settings.spanDeg;
  $('#out-span').textContent = settings.spanDeg;
  save();
  toast(`${settings.spanDeg}° PARA CRUZAR A TELA`);
}

function pointer() {
  if (input === 'controller') {
    return {
      x: clamp(tracker.x, 0, 1) * W, y: clamp(tracker.y, 0, 1) * H,
      out: tracker.x < 0 || tracker.x > 1 || tracker.y < 0 || tracker.y > 1,
      rx: tracker.x, ry: tracker.y, down: !!tracker.buttons.trigger, ok: tracker.calibrated,
    };
  }
  return { x: mouse.x, y: mouse.y, out: false, down: mouse.down, ok: input === 'mouse' };
}

// ---------- Menu wiring ----------
const connEl = $('#conn');
function setConn(text, state) { connEl.textContent = `controle: ${text}`; connEl.dataset.state = state || ''; }
$('#axes-hint').hidden = axesCalibrated;

const variantSel = $('#in-variant');
Object.keys(ACTIVATION_VARIANTS).forEach((k) => variantSel.append(new Option(k, k)));
variantSel.value = loadVariant();
variantSel.addEventListener('change', () => saveVariant(variantSel.value));

$('#in-span').value = settings.spanDeg;
$('#out-span').textContent = settings.spanDeg;
$('#in-span').addEventListener('input', (e) => {
  settings.spanDeg = +e.target.value; $('#out-span').textContent = settings.spanDeg;
  tracker.set({ spanDeg: settings.spanDeg }); save();
});
for (const [id, key] of [['#in-invx', 'invertX'], ['#in-invy', 'invertY'], ['#in-smooth', 'smoothing']]) {
  const el = $(id);
  el.checked = settings[key];
  el.addEventListener('change', () => { settings[key] = el.checked; tracker.set({ [key]: el.checked }); save(); });
}

$('#btn-connect').addEventListener('click', async () => {
  sfx.init();
  if (!GearVRController.supported()) {
    setConn('Web Bluetooth indisponível (use Chrome Android em HTTPS)', 'error');
    return;
  }
  try {
    ctrl = new GearVRController({
      onData: feed,
      onState: (s) => {
        const labels = { requesting: 'procurando…', connecting: 'conectando…', connected: 'conectado', disconnected: 'desconectado' };
        setConn(labels[s] || s, s === 'connected' ? 'connected' : s === 'disconnected' ? 'error' : '');
        if (s === 'disconnected') {
          toast('CONTROLE DESCONECTADO');
          if (game.mode === 'play') game.mode = 'paused';
        }
      },
      onLog: (m) => console.info('[gearvr]', m),
    });
    await ctrl.connect(variantSel.value);
    input = 'controller';
    tracker.startBiasCalibration(120);
    showMode('calib');
    setTimeout(() => {
      if (ctrl && ctrl.packets === 0) setConn(`conectado, mas sem dados — troque a "Ativação BLE" em Ajustes`, 'error');
    }, 3000);
  } catch (e) {
    setConn(`${e.name}: ${e.message}`, 'error');
  }
});

$('#btn-mouse').addEventListener('click', () => {
  sfx.init();
  input = 'mouse';
  startCountdown();
});

$('#btn-fullscreen').addEventListener('click', async () => {
  try {
    await document.documentElement.requestFullscreen({ navigationUI: 'hide' });
    await screen.orientation.lock('landscape');
  } catch {}
});

// Mouse / touch / keyboard fallback
canvas.addEventListener('pointermove', (e) => { mouse.x = e.clientX; mouse.y = e.clientY; });
canvas.addEventListener('pointerdown', (e) => {
  mouse.x = e.clientX; mouse.y = e.clientY; mouse.down = true;
  if (input === 'mouse') onFire();
});
window.addEventListener('pointerup', () => { mouse.down = false; });
$('#over').addEventListener('pointerdown', () => input === 'mouse' && onFire());
window.addEventListener('keydown', (e) => {
  if (e.repeat) return;
  if (e.code === 'Space') { e.preventDefault(); onFire(); }
  if (e.code === 'Escape') onBack();
  if (e.code === 'KeyC' && input === 'controller') tracker.calibrate();
});

// ---------- Game state ----------
const ROUND = 60;
const KINDS = {
  ring: { r: 0.075, life: 2.6, pts: 100, color: '#3ee6ff', weight: 60 },
  swift: { r: 0.05, life: 1.9, pts: 250, color: '#ff4fd8', weight: 22, speed: 0.22 },
  gold: { r: 0.045, life: 1.25, pts: 600, color: '#ffd23e', weight: 6 },
  bomb: { r: 0.075, life: 3.0, pts: -400, color: '#ff4d5e', weight: 12 },
};
const game = {
  mode: 'menu', t: 0, countdown: 0, spawnIn: 0,
  score: 0, combo: 0, bestCombo: 0, shots: 0, hits: 0,
  targets: [], particles: [], texts: [], shake: 0, flash: 0,
};

function showMode(mode) {
  game.mode = mode;
  $('#menu').classList.toggle('hidden', mode !== 'menu');
  $('#calib').classList.toggle('hidden', mode !== 'calib');
  $('#over').classList.toggle('hidden', mode !== 'over');
  document.body.classList.toggle('playing', mode === 'play' || mode === 'countdown' || mode === 'paused');
}

function startCountdown() {
  Object.assign(game, { score: 0, combo: 0, bestCombo: 0, shots: 0, hits: 0, t: 0, targets: [], particles: [], texts: [], spawnIn: 0.4 });
  game.countdown = 3;
  showMode('countdown');
  sfx.tick();
  keepAwake();
}

function endRound() {
  showMode('over');
  sfx.end();
  const isBest = game.score > best;
  if (isBest) { best = game.score; try { localStorage.setItem('pulso-best', String(best)); } catch {} }
  $('#final-score').textContent = game.score.toLocaleString('pt-BR');
  const acc = game.shots ? Math.round((game.hits / game.shots) * 100) : 0;
  $('#final-stats').textContent = `acertos ${game.hits}/${game.shots} · precisão ${acc}% · combo máx ${game.bestCombo}`;
  $('#final-best').textContent = isBest ? 'novo recorde!' : `recorde: ${best.toLocaleString('pt-BR')}`;
}

function onFire() {
  switch (game.mode) {
    case 'play': shoot(); break;
    case 'paused': game.mode = 'play'; break;
    case 'over': startCountdown(); break;
    case 'menu':
      if (input === 'controller') tracker.calibrated ? startCountdown() : showMode('calib');
      break;
    default: break;
  }
}

function onBack() {
  if (game.mode === 'play' || game.mode === 'countdown') { game.mode = 'paused'; sfx.tick(); }
  else if (game.mode === 'paused' || game.mode === 'over' || game.mode === 'calib') showMode('menu');
}

function multiplier() { return Math.min(5, 1 + Math.floor(game.combo / 5)); }

function shoot() {
  const p = pointer();
  if (!p.ok) return;
  game.shots++;
  game.flash = 0.06;
  const ux = p.x / H, uy = p.y / H;
  let hit = null, bestD = Infinity;
  for (const t of game.targets) {
    const d = Math.hypot(t.x - ux, t.y - uy);
    if (d < t.r * 1.12 && d < bestD) { hit = t; bestD = d; }
  }
  if (!hit) {
    game.combo = 0;
    sfx.shot();
    burst(ux, uy, '#7d8bab', 6, 0.25);
    return;
  }
  hit.dead = true;
  const k = KINDS[hit.kind];
  if (hit.kind === 'bomb') {
    game.score = Math.max(0, game.score + k.pts);
    game.combo = 0;
    game.shake = 0.45;
    sfx.bomb();
    burst(hit.x, hit.y, k.color, 28, 0.9);
    floatText(hit.x, hit.y, `${k.pts}`, k.color);
    return;
  }
  game.hits++;
  game.combo++;
  game.bestCombo = Math.max(game.bestCombo, game.combo);
  const gained = k.pts * multiplier();
  game.score += gained;
  sfx.hit(game.combo);
  burst(hit.x, hit.y, k.color, hit.kind === 'gold' ? 30 : 18, 0.6);
  floatText(hit.x, hit.y, `+${gained}`, k.color);
}

function pickKind() {
  const total = Object.values(KINDS).reduce((s, k) => s + k.weight, 0);
  let r = Math.random() * total;
  for (const [name, k] of Object.entries(KINDS)) { if ((r -= k.weight) <= 0) return name; }
  return 'ring';
}

function spawn() {
  const kind = pickKind();
  const k = KINDS[kind];
  const aspect = W / H;
  for (let tries = 0; tries < 10; tries++) {
    const x = rand(k.r + 0.06, aspect - k.r - 0.06);
    const y = rand(0.16 + k.r, 0.94 - k.r);
    if (game.targets.every((t) => Math.hypot(t.x - x, t.y - y) > t.r + k.r + 0.04)) {
      const a = Math.random() * Math.PI * 2;
      const speed = k.speed || 0;
      game.targets.push({ kind, x, y, r: k.r, born: game.t, life: k.life, vx: Math.cos(a) * speed, vy: Math.sin(a) * speed });
      return;
    }
  }
}

function burst(x, y, color, n, power) {
  for (let i = 0; i < n; i++) {
    const a = Math.random() * Math.PI * 2;
    const s = power * (0.3 + Math.random());
    game.particles.push({ x, y, vx: Math.cos(a) * s, vy: Math.sin(a) * s, life: 0.5 + Math.random() * 0.4, age: 0, color });
  }
}
function floatText(x, y, text, color) { game.texts.push({ x, y, text, color, age: 0 }); }

function update(dt) {
  game.shake = Math.max(0, game.shake - dt);
  game.flash = Math.max(0, game.flash - dt);
  for (const p of game.particles) { p.age += dt; p.x += p.vx * dt; p.y += p.vy * dt; p.vx *= 0.92; p.vy *= 0.92; }
  game.particles = game.particles.filter((p) => p.age < p.life);
  for (const t of game.texts) t.age += dt;
  game.texts = game.texts.filter((t) => t.age < 0.9);

  if (game.mode === 'countdown') {
    const before = Math.ceil(game.countdown);
    game.countdown -= dt;
    if (Math.ceil(game.countdown) !== before && game.countdown > 0) sfx.tick();
    if (game.countdown <= 0) { showMode('play'); sfx.go(); }
    return;
  }
  if (game.mode !== 'play') return;

  game.t += dt;
  if (game.t >= ROUND) { endRound(); return; }
  const progress = game.t / ROUND;
  game.spawnIn -= dt;
  const maxAlive = 3 + Math.floor(progress * 4);
  if (game.spawnIn <= 0 && game.targets.length < maxAlive) {
    spawn();
    game.spawnIn = lerp(0.95, 0.42, progress) * rand(0.7, 1.3);
  }
  const aspect = W / H;
  for (const t of game.targets) {
    t.x += t.vx * dt; t.y += t.vy * dt;
    if (t.x < t.r || t.x > aspect - t.r) t.vx *= -1;
    if (t.y < 0.14 + t.r || t.y > 1 - t.r) t.vy *= -1;
    if (game.t - t.born > t.life) {
      t.dead = true;
      if (t.kind !== 'bomb') { game.combo = 0; burst(t.x, t.y, '#3a4660', 8, 0.2); }
    }
  }
  game.targets = game.targets.filter((t) => !t.dead);
}

// ---------- Rendering ----------
let W = 0, H = 0, DPR = 1;
function resize() {
  DPR = Math.min(2, window.devicePixelRatio || 1);
  W = window.innerWidth; H = window.innerHeight;
  canvas.width = Math.round(W * DPR); canvas.height = Math.round(H * DPR);
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
  tracker.set({ aspect: W / H });
  if (!mouse.x) { mouse.x = W / 2; mouse.y = H / 2; }
}
window.addEventListener('resize', resize);
resize();

function drawBackground(p) {
  ctx.fillStyle = '#07090f';
  ctx.fillRect(0, 0, W, H);
  const gap = Math.max(28, H / 14);
  const ox = ((-(p.x - W / 2) * 0.03) % gap + gap) % gap;
  const oy = ((-(p.y - H / 2) * 0.03) % gap + gap) % gap;
  ctx.fillStyle = 'rgba(80, 110, 170, 0.22)';
  for (let x = ox; x < W; x += gap) for (let y = oy; y < H; y += gap) ctx.fillRect(x - 1, y - 1, 2, 2);
  const g = ctx.createRadialGradient(W / 2, H / 2, H * 0.2, W / 2, H / 2, Math.max(W, H) * 0.75);
  g.addColorStop(0, 'rgba(7,9,15,0)');
  g.addColorStop(1, 'rgba(7,9,15,0.85)');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, W, H);
}

function drawTarget(t) {
  const k = KINDS[t.kind];
  const age = game.t - t.born;
  const remain = 1 - age / t.life;
  const pop = Math.min(1, age / 0.15);
  const x = t.x * H, y = t.y * H, r = t.r * H * (0.6 + 0.4 * pop);
  ctx.save();
  ctx.globalAlpha = remain < 0.25 ? 0.5 + 0.5 * Math.abs(Math.sin(age * 20)) : 1;
  if (t.kind === 'bomb') {
    const pulse = 1 + Math.sin(age * 8) * 0.05;
    ctx.fillStyle = 'rgba(255,77,94,0.18)';
    circle(x, y, r * 1.25 * pulse); ctx.fill();
    ctx.fillStyle = k.color;
    circle(x, y, r * 0.8 * pulse); ctx.fill();
    ctx.strokeStyle = '#2a0a10'; ctx.lineWidth = r * 0.16; ctx.lineCap = 'round';
    const s = r * 0.32;
    ctx.beginPath(); ctx.moveTo(x - s, y - s); ctx.lineTo(x + s, y + s); ctx.moveTo(x + s, y - s); ctx.lineTo(x - s, y + s); ctx.stroke();
  } else {
    ctx.strokeStyle = k.color;
    ctx.globalAlpha *= 0.25; ctx.lineWidth = r * 0.5; circle(x, y, r * 0.85); ctx.stroke();
    ctx.globalAlpha /= 0.25;
    ctx.lineWidth = Math.max(2, r * 0.1); circle(x, y, r); ctx.stroke();
    circle(x, y, r * 0.55); ctx.stroke();
    ctx.fillStyle = k.color; circle(x, y, r * 0.18); ctx.fill();
    // life timer arc
    ctx.lineWidth = Math.max(2, r * 0.07);
    ctx.globalAlpha *= 0.8;
    ctx.beginPath(); ctx.arc(x, y, r * 1.25, -Math.PI / 2, -Math.PI / 2 + Math.PI * 2 * remain); ctx.stroke();
  }
  ctx.restore();
}

function drawCrosshair(p) {
  if (!p.ok) return;
  const r = Math.max(14, H * 0.03);
  const color = p.down ? '#ffffff' : '#3ee6ff';
  ctx.save();
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2.5;
  circle(p.x, p.y, r); ctx.stroke();
  const g = r * 0.45, l = r * 0.9;
  ctx.beginPath();
  ctx.moveTo(p.x - r - l, p.y); ctx.lineTo(p.x - r + g, p.y);
  ctx.moveTo(p.x + r - g, p.y); ctx.lineTo(p.x + r + l, p.y);
  ctx.moveTo(p.x, p.y - r - l); ctx.lineTo(p.x, p.y - r + g);
  ctx.moveTo(p.x, p.y + r - g); ctx.lineTo(p.x, p.y + r + l);
  ctx.stroke();
  circle(p.x, p.y, 3); ctx.fill();
  if (p.out) {
    // Off-screen indicator: arrow on the edge pointing where the controller aims.
    const ang = Math.atan2(p.ry - 0.5, (p.rx - 0.5) * (W / H));
    ctx.translate(p.x, p.y); ctx.rotate(ang);
    ctx.beginPath(); ctx.moveTo(r * 2.2, 0); ctx.lineTo(r * 1.4, -r * 0.6); ctx.lineTo(r * 1.4, r * 0.6); ctx.closePath(); ctx.fill();
  }
  ctx.restore();
}

function drawHud(p) {
  const fs = Math.max(18, H * 0.055);
  ctx.save();
  ctx.textBaseline = 'top';
  ctx.font = `700 ${fs}px 'Chakra Petch', system-ui`;
  ctx.fillStyle = '#e8f0ff';
  ctx.textAlign = 'left';
  ctx.fillText(game.score.toLocaleString('pt-BR'), H * 0.04, H * 0.03);
  ctx.textAlign = 'center';
  const left = Math.max(0, ROUND - game.t);
  ctx.fillStyle = left < 10 ? '#ff4d5e' : '#e8f0ff';
  ctx.fillText(left.toFixed(left < 10 ? 1 : 0), W / 2, H * 0.03);
  ctx.textAlign = 'right';
  const m = multiplier();
  ctx.fillStyle = m > 1 ? '#ffd23e' : '#7d8bab';
  ctx.fillText(`x${m}`, W - H * 0.04, H * 0.03);
  ctx.font = `500 ${fs * 0.42}px 'JetBrains Mono', monospace`;
  ctx.fillStyle = '#7d8bab';
  ctx.fillText(`combo ${game.combo}`, W - H * 0.04, H * 0.03 + fs * 1.05);
  // time bar
  ctx.fillStyle = 'rgba(62,230,255,0.25)';
  ctx.fillRect(0, 0, W * (left / ROUND), 3);

  ctx.textAlign = 'left';
  ctx.textBaseline = 'bottom';
  const src = input === 'controller' ? `controle ${rate} Hz · HOME+GATILHO centraliza` : input === 'mouse' ? 'mouse / toque' : '';
  ctx.fillText(src, H * 0.04, H - H * 0.025);
  ctx.restore();
}

function drawCenterText(text, sub) {
  ctx.save();
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillStyle = '#e8f0ff';
  ctx.font = `700 ${H * 0.22}px 'Chakra Petch', system-ui`;
  ctx.fillText(text, W / 2, H / 2);
  if (sub) {
    ctx.font = `500 ${H * 0.04}px 'Chakra Petch', system-ui`;
    ctx.fillStyle = '#7d8bab';
    ctx.fillText(sub, W / 2, H / 2 + H * 0.16);
  }
  ctx.restore();
}

function render() {
  const p = pointer();
  ctx.save();
  if (game.shake > 0) {
    const s = game.shake * H * 0.04;
    ctx.translate(rand(-s, s), rand(-s, s));
  }
  drawBackground(p);
  const inRound = game.mode === 'play' || game.mode === 'paused';
  if (inRound) game.targets.forEach(drawTarget);
  for (const q of game.particles) {
    ctx.globalAlpha = 1 - q.age / q.life;
    ctx.fillStyle = q.color;
    ctx.fillRect(q.x * H - 2, q.y * H - 2, 4, 4);
  }
  ctx.globalAlpha = 1;
  ctx.textAlign = 'center';
  ctx.font = `700 ${H * 0.045}px 'Chakra Petch', system-ui`;
  for (const t of game.texts) {
    ctx.globalAlpha = 1 - t.age / 0.9;
    ctx.fillStyle = t.color;
    ctx.fillText(t.text, t.x * H, t.y * H - t.age * H * 0.08);
  }
  ctx.globalAlpha = 1;
  if (inRound || game.mode === 'countdown') drawHud(p);
  if (game.mode === 'countdown') drawCenterText(String(Math.ceil(game.countdown)), 'mire no centro');
  if (game.mode === 'paused') {
    ctx.fillStyle = 'rgba(7,9,15,0.6)'; ctx.fillRect(0, 0, W, H);
    drawCenterText('PAUSA', 'gatilho continua · back sai');
  }
  if (game.flash > 0) { ctx.fillStyle = `rgba(255,255,255,${game.flash})`; ctx.fillRect(0, 0, W, H); }
  ctx.restore();
  if (game.mode !== 'calib') drawCrosshair(p);
}

let last = performance.now();
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  update(dt);
  render();
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

// ---------- Sound ----------
const sfx = (() => {
  let ac = null, noise = null;
  const init = () => {
    if (ac) { ac.resume(); return; }
    try {
      ac = new AudioContext();
      noise = ac.createBuffer(1, ac.sampleRate * 0.2, ac.sampleRate);
      const d = noise.getChannelData(0);
      for (let i = 0; i < d.length; i++) d[i] = (Math.random() * 2 - 1) * (1 - i / d.length);
    } catch { ac = null; }
  };
  const tone = (freq, dur, type = 'sine', gain = 0.12, to = null, delay = 0) => {
    if (!ac) return;
    const t0 = ac.currentTime + delay;
    const o = ac.createOscillator(), g = ac.createGain();
    o.type = type; o.frequency.setValueAtTime(freq, t0);
    if (to) o.frequency.exponentialRampToValueAtTime(to, t0 + dur);
    g.gain.setValueAtTime(gain, t0); g.gain.exponentialRampToValueAtTime(0.0001, t0 + dur);
    o.connect(g).connect(ac.destination); o.start(t0); o.stop(t0 + dur + 0.02);
  };
  const hiss = (dur = 0.08, gain = 0.08) => {
    if (!ac) return;
    const s = ac.createBufferSource(), g = ac.createGain();
    s.buffer = noise; g.gain.value = gain;
    s.connect(g).connect(ac.destination); s.start(); s.stop(ac.currentTime + dur);
  };
  return {
    init,
    shot: () => { hiss(0.06, 0.07); tone(420, 0.08, 'square', 0.04, 180); },
    hit: (combo) => { hiss(0.05, 0.05); tone(520 * Math.pow(1.06, Math.min(combo, 20)), 0.12, 'triangle', 0.14); },
    bomb: () => { hiss(0.2, 0.18); tone(140, 0.35, 'sawtooth', 0.14, 40); },
    tick: () => tone(660, 0.08, 'sine', 0.08),
    go: () => { tone(880, 0.18, 'triangle', 0.12); },
    calib: () => { tone(740, 0.08, 'sine', 0.1); tone(1110, 0.12, 'sine', 0.1, null, 0.08); },
    end: () => { tone(660, 0.15, 'triangle', 0.1); tone(495, 0.15, 'triangle', 0.1, null, 0.15); tone(330, 0.3, 'triangle', 0.1, null, 0.3); },
  };
})();

// ---------- Helpers ----------
let toastTimer = 0;
function toast(msg) {
  const el = $('#toast');
  el.textContent = msg;
  el.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove('show'), 1400);
}
let wakeLock = null;
async function keepAwake() {
  try { if (!wakeLock && navigator.wakeLock) { wakeLock = await navigator.wakeLock.request('screen'); wakeLock.addEventListener('release', () => { wakeLock = null; }); } } catch {}
}
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible' && game.mode !== 'menu') keepAwake(); });

function circle(x, y, r) { ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); }
function rand(a, b) { return a + Math.random() * (b - a); }
function lerp(a, b, t) { return a + (b - a) * t; }
function clamp(v, a, b) { return Math.max(a, Math.min(b, v)); }

// Debug hook: drive the game with synthetic or recorded packets, no hardware needed.
window.pulsoDebug = {
  feed: (bytes) => {
    const pkt = parsePacket(new DataView(new Uint8Array(bytes).buffer));
    if (!pkt) return;
    if (input !== 'controller') { input = 'controller'; if (game.mode === 'menu') showMode('calib'); }
    feed(pkt);
  },
  tracker, game,
};
