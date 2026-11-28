import test from 'node:test';
import assert from 'node:assert/strict';
import { parsePacket, Madgwick } from '../src/gearvr.js';

function packet({ accel = [0, 0, 0], gyro = [0, 0, 0], tx = 0, ty = 0, buttons = 0 } = {}) {
  const buf = new ArrayBuffer(60);
  const dv = new DataView(buf);
  accel.forEach((v, i) => dv.setInt16(4 + i * 2, v, true));
  gyro.forEach((v, i) => dv.setInt16(10 + i * 2, v, true));
  dv.setUint8(54, (tx >> 6) & 0x0f);
  dv.setUint8(55, ((tx & 0x3f) << 2) | ((ty >> 8) & 0x03));
  dv.setUint8(56, ty & 0xff);
  dv.setUint8(58, buttons);
  return dv;
}

test('short packets are ignored', () => {
  assert.equal(parsePacket(new DataView(new ArrayBuffer(2))), null);
});

test('touchpad x/y round-trip over the full range', () => {
  for (const [x, y] of [[0, 0], [157, 158], [315, 315], [1, 314], [63, 256]]) {
    const p = parsePacket(packet({ tx: x, ty: y }));
    assert.deepEqual([p.touch.x, p.touch.y], [x, y]);
  }
});

test('button bits map to names', () => {
  const p = parsePacket(packet({ buttons: 0b101011 }));
  assert.deepEqual(p.buttons, { trigger: true, home: true, back: false, touchpad: true, volUp: false, volDown: true });
});

test('int16 fields are signed little-endian', () => {
  const p = parsePacket(packet({ gyro: [-1000, 0, 1000] }));
  assert.ok(p.gyro[0] < 0 && p.gyro[2] > 0);
  assert.ok(Math.abs(p.gyro[0] + p.gyro[2]) < 1e-9);
});

test('madgwick converges to gravity-aligned orientation and integrates gyro', () => {
  const f = new Madgwick(0.5);
  for (let i = 0; i < 2000; i++) f.update(0, 0, 0, 1, 0, 0, 0.01); // gravity along +x
  const [w, x, y, z] = f.q;
  // body +x should map to world +z: rotated z component of (1,0,0)
  const wz = 2 * (x * z - w * y);
  assert.ok(wz > 0.99, `got ${wz}`);

  const g = new Madgwick(0);
  for (let i = 0; i < 100; i++) g.update(0, 0, Math.PI / 2, 0, 0, 0, 0.01); // 90°/s about z for 1s
  const yaw = 2 * Math.atan2(g.q[3], g.q[0]);
  assert.ok(Math.abs(yaw - Math.PI / 2) < 0.01, `yaw ${yaw}`);
});
