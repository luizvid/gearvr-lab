// Orientation fusion for the Gear VR controller IMU, shared by the lab and the game.
// - dt comes from the controller's own timestamp (BLE delivers packets in bursts,
//   so wall-clock dt loses rotation and makes the pointer "slide").
// - Gyro bias calibration rejects samples taken while the controller moves.
// - While the controller rests, the bias is re-estimated automatically.
import { Madgwick } from './gearvr.js';

const mean = (arr) => arr.reduce((s, v) => s + v, 0) / arr.length;

export class ImuFusion {
  constructor({ beta = 0.05, autoBias = true } = {}) {
    this.madgwick = new Madgwick(beta);
    this.initialized = false;
    this.autoBias = autoBias;
    this.bias = [0, 0, 0];
    this.biasCalib = null;
    this.rest = ImuFusion.emptyWindow();
    this.lastWall = null;
    this.lastTs = null;
    this.lastDt = 1 / 60;
    this.clock = { wallSum: 0, devSum: 0, n: 0, ticksPerSec: null };
    this.listeners = {};
  }

  static emptyWindow() { return { n: 0, sum: [0, 0, 0], sq: [0, 0, 0] }; }

  get q() { return this.madgwick.q; }
  get beta() { return this.madgwick.beta; }
  set beta(v) { this.madgwick.beta = v; }
  get usingDeviceClock() { return !!this.clock.ticksPerSec; }

  on(ev, fn) { (this.listeners[ev] ||= []).push(fn); return this; }
  emit(ev, data) { (this.listeners[ev] || []).forEach((fn) => fn(data)); }

  /** Next packet re-initializes tilt straight from gravity. */
  reset() { this.madgwick.reset(); this.initialized = false; }

  /** Snap orientation so the measured gravity points to world +z (no slow convergence). */
  _initFromAccel(a) {
    const n = Math.hypot(a[0], a[1], a[2]);
    if (!n) return;
    const [ux, uy, uz] = [a[0] / n, a[1] / n, a[2] / n];
    let q = uz < -0.9999 ? [0, 1, 0, 0] : [1 + uz, uy, -ux, 0];
    const qn = Math.hypot(...q);
    this.madgwick.q = q.map((v) => v / qn);
    this.initialized = true;
  }

  startBiasCalibration(n = 120) {
    this.biasCalib = { samples: [], target: n, retries: 0 };
  }

  /** @returns quaternion [w, x, y, z] in the sensor/world frame (world z up). */
  update(pkt, nowMs = performance.now()) {
    const dt = this._dt(pkt, nowMs);
    this.lastDt = dt;
    this._trackBias(pkt.gyro);
    if (!this.initialized) this._initFromAccel(pkt.accel);
    const g = pkt.gyro;
    const b = this.bias;
    return this.madgwick.update(g[0] - b[0], g[1] - b[1], g[2] - b[2], pkt.accel[0], pkt.accel[1], pkt.accel[2], dt);
  }

  _dt(pkt, nowMs) {
    const wall = this.lastWall === null ? null : (nowMs - this.lastWall) / 1000;
    this.lastWall = nowMs;

    let dev = null;
    if (Number.isFinite(pkt.timestamp)) {
      if (this.lastTs !== null) {
        dev = pkt.timestamp - this.lastTs;
        if (dev < 0) dev += 2 ** 32;
      }
      this.lastTs = pkt.timestamp;
    }

    // Learn the device clock rate against wall time. Bursts average out, and the
    // estimate keeps refining for the whole session (long-run ratio).
    const c = this.clock;
    if (dev !== null && wall !== null && dev > 0 && dev < 2 ** 31 && wall < 1) {
      c.wallSum += wall;
      c.devSum += dev;
      c.n++;
      if (c.ticksPerSec) {
        c.ticksPerSec = c.devSum / c.wallSum;
      } else if (c.n >= 120 && c.wallSum >= 1.5) {
        const tps = c.devSum / c.wallSum;
        if (Number.isFinite(tps) && tps >= 100) {
          c.ticksPerSec = tps;
          this.emit('clock', tps);
        } else {
          Object.assign(c, { wallSum: 0, devSum: 0, n: 0 });
        }
      }
    }

    if (c.ticksPerSec && dev !== null) {
      const dt = dev / c.ticksPerSec;
      if (dt > 0 && dt < 0.2) return dt;
    }
    if (wall === null) return 1 / 60;
    return Math.min(0.1, Math.max(0.0005, wall));
  }

  _trackBias(gyro) {
    if (this.biasCalib) {
      const c = this.biasCalib;
      c.samples.push(gyro);
      if (c.samples.length < c.target) return;
      const m = [0, 1, 2].map((i) => mean(c.samples.map((s) => s[i])));
      const std = Math.max(...[0, 1, 2].map((i) => Math.sqrt(mean(c.samples.map((s) => (s[i] - m[i]) ** 2)))));
      if (std > 0.03 && c.retries < 10) {
        c.samples = [];
        c.retries++;
        this.emit('biasRetry', std);
        return;
      }
      this.bias = m;
      this.biasCalib = null;
      this.emit('bias', { bias: m, std });
      return;
    }
    if (!this.autoBias) return;

    // Rest detection by variance (independent of the current bias estimate).
    const w = this.rest;
    for (let i = 0; i < 3; i++) { w.sum[i] += gyro[i]; w.sq[i] += gyro[i] * gyro[i]; }
    if (++w.n < 60) return;
    const m = w.sum.map((s) => s / w.n);
    const std = Math.max(...w.sq.map((s, i) => Math.sqrt(Math.max(0, s / w.n - m[i] * m[i]))));
    const shift = Math.max(...m.map((v, i) => Math.abs(v - this.bias[i])));
    this.rest = ImuFusion.emptyWindow();
    // Quiet window and close to the known bias: treat as rest, not a slow deliberate turn.
    if (std < 0.015 && shift < 0.1) {
      this.bias = this.bias.map((b, i) => b * 0.6 + m[i] * 0.4);
      this.emit('biasTrack', this.bias);
    }
  }
}
