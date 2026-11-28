import test from 'node:test';
import assert from 'node:assert/strict';
import { ImuFusion, solveAxes } from '../src/imu.js';

// Hypothetical mounting: tip along sensor -z, buttons (up) along sensor +y, right along +x.
const MOUNT = { R: [1, 0, 0], F: [0, 0, -1], U: [0, 1, 0] };
const scale = (v, s) => v.map((x) => x * s);
const close = (a, b, eps = 1e-6) => a.every((v, i) => Math.abs(v - b[i]) < eps);

test('solveAxes recovers a rotated IMU mounting', () => {
  const { axes, report } = solveAxes({
    gravity: scale(MOUNT.U, 0.98),
    yawTurn: scale(MOUNT.U, -Math.PI / 2), // turn right = clockwise about up
    pitchUp: scale(MOUNT.R, Math.PI / 4), // tip up = positive about right
  });
  assert.equal(axes.gyroSign, 1);
  assert.ok(close(axes.R, MOUNT.R) && close(axes.F, MOUNT.F) && close(axes.U, MOUNT.U), JSON.stringify(axes));
  assert.ok(Math.abs(report.yawDeg - 90) < 1e-6 && Math.abs(report.pitchDeg - 45) < 1e-6);
});

test('solveAxes detects an inverted gyro', () => {
  const { axes } = solveAxes({
    gravity: MOUNT.U,
    yawTurn: scale(MOUNT.U, Math.PI / 2),
    pitchUp: scale(MOUNT.R, -Math.PI / 4),
  });
  assert.equal(axes.gyroSign, -1);
  assert.ok(close(axes.F, MOUNT.F), JSON.stringify(axes));
});

test('solveAxes rejects gestures that are too small', () => {
  assert.throws(() => solveAxes({ gravity: [0, 0, 1], yawTurn: [0, 0, -0.1], pitchUp: [0.8, 0, 0] }), /direita/);
  assert.throws(() => solveAxes({ gravity: [0, 0, 1], yawTurn: [0, 0, -1.5], pitchUp: [0.1, 0, 0] }), /ponta/);
});

test('with calibrated axes, flat = level, rolling the wrist changes roll, not yaw', () => {
  const f = new ImuFusion({ beta: 0, autoBias: false, axes: { ...MOUNT, gyroSign: 1 } });
  let t = 0;
  f.update({ gyro: [0, 0, 0], accel: MOUNT.U }, (t += 10));
  // Roll = rotation about the tip axis (sensor -z): 60 deg.
  for (let i = 0; i < 100; i++) f.update({ gyro: scale(MOUNT.F, Math.PI / 3), accel: MOUNT.U }, (t += 10));
  const [w, x, y, z] = f.q;
  const tip = [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
  assert.ok(close(tip, [0, 1, 0], 0.03), `tip moved: ${tip}`); // tip direction unchanged
  const rollAngle = 2 * Math.atan2(y, w); // rotation about body +y (tip)
  assert.ok(Math.abs(rollAngle - Math.PI / 3) < 0.03, `roll=${rollAngle}`);
});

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
