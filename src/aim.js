// Turns Gear VR controller packets into a 2D screen pointer (Wii-remote style aiming).
// Calibration gesture: hold HOME and press TRIGGER -> current direction becomes screen center.
import { ImuFusion } from './imu.js';

/** One Euro filter: low jitter when still, low lag when moving fast. */
export class OneEuro {
  constructor(minCutoff = 1.2, beta = 0.03, dCutoff = 1.0) {
    this.minCutoff = minCutoff;
    this.beta = beta;
    this.dCutoff = dCutoff;
    this.x = null;
    this.dx = 0;
  }
  static alpha(cutoff, dt) {
    const tau = 1 / (2 * Math.PI * cutoff);
    return 1 / (1 + tau / dt);
  }
  reset(v = null) { this.x = v; this.dx = 0; }
  filter(v, dt) {
    if (this.x === null) { this.x = v; return v; }
    const d = (v - this.x) / dt;
    this.dx += OneEuro.alpha(this.dCutoff, dt) * (d - this.dx);
    const cutoff = this.minCutoff + this.beta * Math.abs(this.dx);
    this.x += OneEuro.alpha(cutoff, dt) * (v - this.x);
    return this.x;
  }
}

const wrapPi = (a) => Math.atan2(Math.sin(a), Math.cos(a));

/**
 * Sensor frame assumption: +y points out of the controller tip, +z up when held flat.
 * Heading grows when the tip turns right; pitch grows when the tip tilts up.
 */
export class AimTracker {
  constructor(opts = {}) {
    this.opts = {
      spanDeg: 40, // horizontal angle that covers the full screen width
      aspect: 16 / 9, // screen width / height
      invertX: false,
      invertY: false,
      fusionBeta: 0.05,
      smoothing: true,
      ...opts,
    };
    this.fusion = new ImuFusion({ beta: this.opts.fusionBeta, axes: this.opts.axes || null });
    this.fusion
      .on('bias', (d) => this.emit('bias', d))
      .on('biasRetry', (std) => this.emit('biasRetry', std));
    this.ref = null;
    this.heading = 0;
    this.pitch = 0;
    this.x = 0.5;
    this.y = 0.5;
    this.rawX = 0.5;
    this.rawY = 0.5;
    this.buttons = {};
    this.comboArmed = false;
    this.fx = new OneEuro();
    this.fy = new OneEuro();
    this.listeners = {};
  }

  get calibrated() { return this.ref !== null; }

  on(ev, fn) { (this.listeners[ev] ||= []).push(fn); return this; }
  emit(ev, data) { (this.listeners[ev] || []).forEach((fn) => fn(data)); }

  set(opts) {
    Object.assign(this.opts, opts);
    if ('fusionBeta' in opts) this.fusion.beta = opts.fusionBeta;
  }

  get bias() { return this.fusion.bias; }

  /** Average gyro over n packets while the controller rests, to remove drift. */
  startBiasCalibration(n = 120) {
    this.fusion.startBiasCalibration(n);
  }

  /** Make the current pointing direction the screen center. */
  calibrate() {
    this.ref = { heading: this.heading, pitch: this.pitch };
    this.fx.reset(0.5);
    this.fy.reset(0.5);
    this.x = this.y = this.rawX = this.rawY = 0.5;
    this.emit('calibrate');
  }

  /** @param pkt parsed packet from parsePacket(); @param nowMs timestamp in ms */
  update(pkt, nowMs = performance.now()) {
    const [w, x, y, z] = this.fusion.update(pkt, nowMs);
    const dt = this.fusion.lastDt;

    // Controller tip (+y body axis) expressed in the world frame.
    const fx = 2 * (x * y - w * z);
    const fy = 1 - 2 * (x * x + z * z);
    const fz = 2 * (y * z + w * x);
    this.heading = Math.atan2(fx, fy);
    this.pitch = Math.asin(Math.max(-1, Math.min(1, fz)));

    if (this.ref) {
      const span = (this.opts.spanDeg * Math.PI) / 180;
      const dx = wrapPi(this.heading - this.ref.heading) * (this.opts.invertX ? -1 : 1);
      const dy = (this.pitch - this.ref.pitch) * (this.opts.invertY ? -1 : 1);
      this.rawX = 0.5 + dx / span;
      this.rawY = 0.5 - dy / (span / this.opts.aspect);
      if (this.opts.smoothing) {
        this.x = this.fx.filter(this.rawX, dt);
        this.y = this.fy.filter(this.rawY, dt);
      } else {
        this.x = this.rawX;
        this.y = this.rawY;
      }
    }

    this._updateButtons(pkt.buttons);
    this.emit('move', this);
  }

  _updateButtons(b) {
    const p = this.buttons;
    const rise = (k) => b[k] && !p[k];
    const fall = (k) => !b[k] && p[k];

    if (rise('trigger')) {
      if (b.home) {
        this.comboArmed = true;
        this.calibrate();
      } else {
        this.emit('fire', this);
      }
    }
    if (fall('trigger')) this.emit('release', this);
    if (fall('home')) {
      if (!this.comboArmed) this.emit('home');
      this.comboArmed = false;
    }
    if (rise('back')) this.emit('back');
    if (rise('touchpad')) this.emit('pad');
    if (rise('volUp')) this.emit('volUp');
    if (rise('volDown')) this.emit('volDown');
    this.buttons = { ...b };
  }
}
