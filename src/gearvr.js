// Gear VR Controller (SM-R324/R325) BLE protocol + IMU fusion.
// Protocol: service "Oculus Threemote", notify ...d281, write ...d282.

export const UUID = {
  SERVICE: '4f63756c-7573-2054-6872-65656d6f7465',
  NOTIFY: 'c8c51726-81bc-483b-a052-f7a14ea3d281',
  WRITE: 'c8c51726-81bc-483b-a052-f7a14ea3d282',
};

export const CMD = {
  OFF: [0x00, 0x00],
  SENSOR: [0x01, 0x00],
  FW_UPDATE: [0x02, 0x00],
  CALIBRATE: [0x03, 0x00],
  KEEP_ALIVE: [0x04, 0x00],
  SETTING: [0x05, 0x00],
  LPM_ENABLE: [0x06, 0x00],
  LPM_DISABLE: [0x07, 0x00],
  VR_MODE: [0x08, 0x00],
};

// Activation sequences. The first one is the default ('vr→sensor' works on the tested unit).
export const ACTIVATION_VARIANTS = {
  'vr→sensor': [CMD.VR_MODE, CMD.SENSOR],
  'sensor→vr→sensor': [CMD.SENSOR, CMD.VR_MODE, CMD.SENSOR],
  'sensor×2, vr×2': [CMD.SENSOR, CMD.SENSOR, CMD.VR_MODE, CMD.VR_MODE],
  'lpm off + sensor': [CMD.LPM_DISABLE, CMD.SENSOR, CMD.VR_MODE, CMD.SENSOR],
};

export const DEFAULT_VARIANT = Object.keys(ACTIVATION_VARIANTS)[0];

// Activation choice is shared by the lab and the game (same origin).
const VARIANT_KEY = 'gearvr-variant';
export function loadVariant() {
  try {
    const v = globalThis.localStorage?.getItem(VARIANT_KEY);
    if (v && ACTIVATION_VARIANTS[v]) return v;
  } catch {}
  return DEFAULT_VARIANT;
}
export function saveVariant(v) { try { globalThis.localStorage?.setItem(VARIANT_KEY, v); } catch {} }

const ACCEL_SCALE = 10000 * 9.80665 / 2048 * 0.00001; // arbitrary units; normalized in fusion
const GYRO_SCALE = 10000 * 0.017453292 / 14.285 * 0.0001; // rad/s
const MAG_SCALE = 0.06;

export const TOUCH_MAX = 315;

/**
 * Parse a sensor notification. Returns null for short (ack) packets.
 * @param {DataView} dv
 * @param {{bigEndian?: boolean}} opts
 */
export function parsePacket(dv, opts = {}) {
  if (dv.byteLength < 60) return null;
  const le = !opts.bigEndian;
  const i16 = (o) => dv.getInt16(o, le);
  const b = (o) => dv.getUint8(o);

  const btn = b(58);
  const tx = (((b(54) & 0x0f) << 6) + ((b(55) & 0xfc) >> 2)) & 0x3ff;
  const ty = (((b(55) & 0x03) << 8) + b(56)) & 0x3ff;

  return {
    timestamp: dv.getUint32(0, true),
    // Bytes 16-31 look like a second IMU frame (ts, accel, gyro); exposed for diagnostics only.
    frame1: {
      timestamp: dv.getUint32(16, true),
      accel: [i16(20) * ACCEL_SCALE, i16(22) * ACCEL_SCALE, i16(24) * ACCEL_SCALE],
      gyro: [i16(26) * GYRO_SCALE, i16(28) * GYRO_SCALE, i16(30) * GYRO_SCALE],
    },
    accel: [i16(4) * ACCEL_SCALE, i16(6) * ACCEL_SCALE, i16(8) * ACCEL_SCALE],
    gyro: [i16(10) * GYRO_SCALE, i16(12) * GYRO_SCALE, i16(14) * GYRO_SCALE],
    mag: [i16(32) * MAG_SCALE, i16(34) * MAG_SCALE, i16(36) * MAG_SCALE],
    temperature: b(57),
    touch: {
      x: tx,
      y: ty,
      touched: tx !== 0 || ty !== 0,
      nx: Math.min(1, tx / TOUCH_MAX) * 2 - 1,
      ny: Math.min(1, ty / TOUCH_MAX) * 2 - 1,
    },
    buttons: {
      trigger: !!(btn & 0x01),
      home: !!(btn & 0x02),
      back: !!(btn & 0x04),
      touchpad: !!(btn & 0x08),
      volUp: !!(btn & 0x10),
      volDown: !!(btn & 0x20),
    },
    raw: new Uint8Array(dv.buffer, dv.byteOffset, dv.byteLength),
  };
}

/** Madgwick AHRS (IMU variant: gyro + accel). Quaternion [w,x,y,z]. */
export class Madgwick {
  constructor(beta = 0.1) {
    this.beta = beta;
    this.q = [1, 0, 0, 0];
  }
  reset() { this.q = [1, 0, 0, 0]; }
  update(gx, gy, gz, ax, ay, az, dt) {
    let [q0, q1, q2, q3] = this.q;
    let qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
    let qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy);
    let qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx);
    let qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx);

    const an = Math.hypot(ax, ay, az);
    if (an > 0) {
      ax /= an; ay /= an; az /= an;
      const _2q0 = 2 * q0, _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3;
      const _4q0 = 4 * q0, _4q1 = 4 * q1, _4q2 = 4 * q2;
      const _8q1 = 8 * q1, _8q2 = 8 * q2;
      const q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
      let s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
      let s1 = _4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
      let s2 = 4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
      let s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay;
      const sn = Math.hypot(s0, s1, s2, s3);
      if (sn > 0) {
        s0 /= sn; s1 /= sn; s2 /= sn; s3 /= sn;
        qd0 -= this.beta * s0; qd1 -= this.beta * s1; qd2 -= this.beta * s2; qd3 -= this.beta * s3;
      }
    }
    q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
    const n = Math.hypot(q0, q1, q2, q3);
    this.q = [q0 / n, q1 / n, q2 / n, q3 / n];
    return this.q;
  }
}

/** Web Bluetooth client. Emits 'data', 'state', 'log' via callbacks. */
export class GearVRController {
  constructor({ onData, onState, onLog } = {}) {
    this.onData = onData || (() => {});
    this.onState = onState || (() => {});
    this.onLog = onLog || (() => {});
    this.device = null;
    this.writeChar = null;
    this.notifyChar = null;
    this.keepAliveTimer = null;
    this.bigEndian = false;
    this.packets = 0;
    this.shortPackets = 0;
    this._onNotify = this._onNotify.bind(this);
  }

  static supported() {
    return typeof navigator !== 'undefined' && !!navigator.bluetooth;
  }

  async connect(variant = DEFAULT_VARIANT) {
    this.onState('requesting');
    this.device = await navigator.bluetooth.requestDevice({
      filters: [{ namePrefix: 'Gear VR' }, { services: [UUID.SERVICE] }],
      optionalServices: [UUID.SERVICE],
    });
    this.onLog(`dispositivo: ${this.device.name || this.device.id}`);
    this.device.addEventListener('gattserverdisconnected', () => {
      this._stopKeepAlive();
      this.onState('disconnected');
      this.onLog('GATT desconectado');
    });
    this.onState('connecting');
    const server = await this.device.gatt.connect();
    const service = await server.getPrimaryService(UUID.SERVICE);
    this.writeChar = await service.getCharacteristic(UUID.WRITE);
    this.notifyChar = await service.getCharacteristic(UUID.NOTIFY);
    this.notifyChar.addEventListener('characteristicvaluechanged', this._onNotify);
    await this.notifyChar.startNotifications();
    this.onLog('notificações ativas');
    await this.activate(variant);
    this._startKeepAlive();
    this.onState('connected');
  }

  async activate(variant) {
    const seq = ACTIVATION_VARIANTS[variant] || ACTIVATION_VARIANTS[DEFAULT_VARIANT];
    for (const cmd of seq) {
      await this.send(cmd);
      await new Promise((r) => setTimeout(r, 60));
    }
    this.onLog(`ativação enviada: ${variant}`);
  }

  async send(cmd) {
    if (!this.writeChar) throw new Error('não conectado');
    const data = new Uint8Array(cmd);
    if (this.writeChar.writeValueWithResponse) await this.writeChar.writeValueWithResponse(data);
    else await this.writeChar.writeValue(data);
  }

  _startKeepAlive() {
    this._stopKeepAlive();
    this.keepAliveTimer = setInterval(() => {
      this.send(CMD.KEEP_ALIVE).catch((e) => this.onLog(`keepalive falhou: ${e.message}`));
    }, 10000);
  }
  _stopKeepAlive() {
    if (this.keepAliveTimer) clearInterval(this.keepAliveTimer);
    this.keepAliveTimer = null;
  }

  _onNotify(ev) {
    const dv = ev.target.value;
    const pkt = parsePacket(dv, { bigEndian: this.bigEndian });
    if (!pkt) {
      this.shortPackets++;
      return;
    }
    this.packets++;
    this.onData(pkt);
  }

  async disconnect() {
    this._stopKeepAlive();
    try { await this.send(CMD.OFF); } catch {}
    if (this.device?.gatt?.connected) this.device.gatt.disconnect();
  }
}
