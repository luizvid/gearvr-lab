import test from 'node:test';
import assert from 'node:assert/strict';
import { AimTracker, OneEuro } from '../src/aim.js';

const NO_BTN = { trigger: false, home: false, back: false, touchpad: false, volUp: false, volDown: false };
const pkt = (gyro = [0, 0, 0], buttons = {}) => ({ gyro, accel: [0, 0, 1], buttons: { ...NO_BTN, ...buttons } });

function tracker(opts = {}) {
  // fusionBeta 0: pure gyro integration, so synthetic rotations are not pulled back by gravity.
  return new AimTracker({ fusionBeta: 0, smoothing: false, spanDeg: 40, aspect: 2, ...opts });
}

function run(t, packets, start = 0) {
  let now = start;
  for (const p of packets) { now += 10; t.update(p, now); }
  return now;
}

const rotate = (axis, degTotal, steps = 50) => {
  const rate = (degTotal * Math.PI) / 180 / (steps * 0.01);
  const g = [0, 0, 0];
  g[axis] = rate;
  return Array.from({ length: steps }, () => pkt(g));
};

test('HOME held + TRIGGER calibrates and does not fire', () => {
  const t = tracker();
  const events = [];
  t.on('calibrate', () => events.push('calibrate')).on('fire', () => events.push('fire')).on('home', () => events.push('home'));
  run(t, [pkt(), pkt([0, 0, 0], { home: true }), pkt([0, 0, 0], { home: true, trigger: true }), pkt([0, 0, 0], { home: true }), pkt()]);
  assert.deepEqual(events, ['calibrate']);
  assert.ok(t.calibrated);
  assert.equal(t.x, 0.5);
  assert.equal(t.y, 0.5);
});

test('TRIGGER alone fires; HOME tap alone emits home', () => {
  const t = tracker();
  const events = [];
  t.on('fire', () => events.push('fire')).on('home', () => events.push('home'));
  run(t, [pkt(), pkt([0, 0, 0], { trigger: true }), pkt(), pkt([0, 0, 0], { home: true }), pkt()]);
  assert.deepEqual(events, ['fire', 'home']);
});

test('turning right moves pointer right, half span reaches the edge', () => {
  const t = tracker();
  const now = run(t, [pkt()]);
  t.calibrate();
  run(t, rotate(2, -20), now); // negative z rate = clockwise seen from above = tip turns right
  assert.ok(Math.abs(t.x - 1) < 0.02, `x=${t.x}`);
  assert.ok(Math.abs(t.y - 0.5) < 0.02, `y=${t.y}`);
});

test('tilting up moves pointer up, scaled by aspect', () => {
  const t = tracker();
  const now = run(t, [pkt()]);
  t.calibrate();
  run(t, rotate(0, 5), now); // +x rotation lifts the +y tip
  // vertical span = 40/2 = 20 deg, so 5 deg up = quarter of height above center
  assert.ok(Math.abs(t.y - 0.25) < 0.02, `y=${t.y}`);
  assert.ok(Math.abs(t.x - 0.5) < 0.02, `x=${t.x}`);
});

test('recalibrating re-centers after drift', () => {
  const t = tracker();
  let now = run(t, [pkt()]);
  t.calibrate();
  now = run(t, rotate(2, 30), now);
  assert.ok(t.x < 0.2);
  run(t, [pkt([0, 0, 0], { home: true }), pkt([0, 0, 0], { home: true, trigger: true })], now);
  assert.equal(t.x, 0.5);
});

test('invertX flips horizontal direction', () => {
  const t = tracker({ invertX: true });
  const now = run(t, [pkt()]);
  t.calibrate();
  run(t, rotate(2, -10), now);
  assert.ok(t.x < 0.5);
});

test('gyro bias calibration removes constant drift', () => {
  const t = tracker();
  t.startBiasCalibration(20);
  let now = run(t, Array.from({ length: 20 }, () => pkt([0.01, -0.02, 0.05])));
  t.calibrate();
  run(t, Array.from({ length: 200 }, () => pkt([0.01, -0.02, 0.05])), now);
  assert.ok(Math.abs(t.x - 0.5) < 0.01, `x=${t.x}`);
});

test('OneEuro converges to a constant input', () => {
  const f = new OneEuro();
  let v = 0;
  for (let i = 0; i < 200; i++) v = f.filter(i === 0 ? 0 : 1, 0.016);
  assert.ok(Math.abs(v - 1) < 0.01);
});
