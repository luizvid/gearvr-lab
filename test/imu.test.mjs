import test from 'node:test';
import assert from 'node:assert/strict';
import { ImuFusion } from '../src/imu.js';

const pkt = (gyro = [0, 0, 0], timestamp) => ({ gyro, accel: [0, 0, 1], timestamp });

test('learns device clock and uses it even when packets arrive in bursts', () => {
  const f = new ImuFusion({ beta: 0, autoBias: false });
  const TICKS = 1_000_000; // microseconds
  let ts = 0, wall = 0;
  // 3 packets per BLE burst every 45 ms; device samples every 15 ms.
  for (let i = 0; i < 300; i++) {
    ts += 15_000;
    if (i % 3 === 0) wall += 45;
    f.update(pkt([0, 0, 0], ts), wall + (i % 3) * 0.2);
  }
  assert.ok(f.usingDeviceClock);
  assert.ok(Math.abs(f.clock.ticksPerSec - TICKS) / TICKS < 0.05, `tps=${f.clock.ticksPerSec}`);

  // 90 deg/s for 1 s of device time must integrate to ~90 deg despite the bursts.
  f.reset();
  for (let i = 0; i < 66; i++) {
    ts += 15_000;
    if (i % 3 === 0) wall += 45;
    f.update(pkt([0, 0, Math.PI / 2], ts), wall + (i % 3) * 0.2);
  }
  const yaw = 2 * Math.atan2(f.q[3], f.q[0]);
  assert.ok(Math.abs(yaw - (Math.PI / 2) * 0.99) < 0.05, `yaw=${yaw}`);
});

test('first packet snaps tilt to gravity (no slow convergence)', () => {
  const f = new ImuFusion({ beta: 0.05 });
  const a = [0, Math.sin(Math.PI / 6), Math.cos(Math.PI / 6)]; // tip tilted 30 deg up
  const [w, x, y, z] = f.update({ gyro: [0, 0, 0], accel: a }, 0);
  const fz = 2 * (y * z + w * x); // world z of the body +y (tip) axis
  assert.ok(Math.abs(Math.asin(fz) - Math.PI / 6) < 0.01, `pitch=${Math.asin(fz)}`);
});

test('falls back to wall clock without timestamps', () => {
  const f = new ImuFusion({ beta: 0, autoBias: false });
  for (let i = 0; i <= 100; i++) f.update(pkt([0, 0, Math.PI / 2]), i * 10);
  const yaw = 2 * Math.atan2(f.q[3], f.q[0]);
  assert.ok(Math.abs(yaw - Math.PI / 2) < 0.03, `yaw=${yaw}`);
});

test('bias calibration retries when the controller moves', () => {
  const f = new ImuFusion({ autoBias: false });
  const events = [];
  f.on('biasRetry', () => events.push('retry')).on('bias', () => events.push('bias'));
  f.startBiasCalibration(20);
  let t = 0;
  for (let i = 0; i < 20; i++) f.update(pkt([i % 2 ? 0.5 : -0.5, 0, 0]), (t += 10));
  for (let i = 0; i < 20; i++) f.update(pkt([0.02, 0, -0.01]), (t += 10));
  assert.deepEqual(events, ['retry', 'bias']);
  assert.ok(Math.abs(f.bias[0] - 0.02) < 1e-9 && Math.abs(f.bias[2] + 0.01) < 1e-9);
});

test('auto bias converges while resting and ignores deliberate turns', () => {
  const f = new ImuFusion();
  let t = 0;
  for (let i = 0; i < 600; i++) f.update(pkt([0.03, -0.02, 0.04]), (t += 10));
  assert.ok(Math.abs(f.bias[2] - 0.04) < 0.002, `bias=${f.bias}`);
  const before = [...f.bias];
  for (let i = 0; i < 300; i++) f.update(pkt([0, 0, 0.6]), (t += 10));
  assert.deepEqual(f.bias, before);
});
