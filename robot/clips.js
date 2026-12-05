// Motion clips: play any G1 motion clip (Unitree's CSV format) on the robot, either
//
//   exact    the clip is written straight into the robot's pose every step (no physics).
//            Never falls; shows the motion exactly as captured. Best for checking an avatar.
//   physics  a general motion-tracking policy (ProtoMotions tracker, via RoboJuDo) drives
//            the motors to follow the clip, with full physics. Hard clips can make it fall.
//
// CSV format (Unitree / LAFAN1 G1 retargeting): one row per frame,
//   root x y z, root quaternion x y z w, then the 29 joint angles in model order.
//
// Both players look like a policy controller to RobotSim (start/control/applyPD/done).

import { fetchBytes } from "./assets.js";
import { loadOrt } from "./policies.js";
import { qmul, qconj, qrot, qyaw } from "./quat.js";

const DT = 0.02; // 50 Hz, the rate the tracker was trained at

// ------------------------------------------------------------------ clip loading
export async function loadClip(sim, { url, bytes, fps = 30, name = "clip" }) {
  const text = new TextDecoder().decode(bytes ?? (await fetchBytes(url)));
  const rows = text.trim().split(/\r?\n/).map((l) => l.split(",").map(Number));
  const nj = sim.actuatedJointNames.length;
  if (!rows.length || rows[0].length !== 7 + nj)
    throw new Error(`${name}: expected ${7 + nj} columns (root xyz, quat xyzw, ${nj} joints), got ${rows[0]?.length}`);

  // Resample to 50 Hz.
  const T = (rows.length - 1) / fps;
  const n = Math.max(2, Math.floor(T / DT) + 1);
  const pos = new Float64Array(3 * n), quat = new Float64Array(4 * n), jp = new Float64Array(nj * n);
  for (let k = 0; k < n; k++) {
    const f = Math.min(k * DT * fps, rows.length - 1.0001);
    const i = Math.floor(f), u = f - i, A = rows[i], B = rows[i + 1];
    for (let c = 0; c < 3; c++) pos[3 * k + c] = A[c] * (1 - u) + B[c] * u;
    let q0 = [A[6], A[3], A[4], A[5]], q1 = [B[6], B[3], B[4], B[5]]; // -> w x y z
    if (q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3] < 0) q1 = q1.map((x) => -x);
    const q = q0.map((x, c) => x * (1 - u) + q1[c] * u);
    const norm = Math.hypot(...q);
    for (let c = 0; c < 4; c++) quat[4 * k + c] = q[c] / norm;
    for (let j = 0; j < nj; j++) jp[nj * k + j] = A[7 + j] * (1 - u) + B[7 + j] * u;
  }
  const jv = new Float64Array(nj * n);
  for (let k = 0; k < n; k++) {
    const a = Math.max(0, k - 1), b = Math.min(n - 1, k + 1);
    for (let j = 0; j < nj; j++) jv[nj * k + j] = (jp[nj * b + j] - jp[nj * a + j]) / ((b - a) * DT);
  }

  // Torso orientation per frame, by forward kinematics on a scratch copy of the model.
  const { mj, model } = sim;
  const d2 = new mj.MjData(model);
  const torso = new Float64Array(4 * n);
  const b = sim.baseQ, anchor = sim.anchorBody;
  for (let k = 0; k < n; k++) {
    for (let c = 0; c < 3; c++) d2.qpos[b + c] = pos[3 * k + c];
    for (let c = 0; c < 4; c++) d2.qpos[b + 3 + c] = quat[4 * k + c];
    for (let j = 0; j < nj; j++) d2.qpos[sim.jointQ[j]] = jp[nj * k + j];
    mj.mj_kinematics(model, d2);
    for (let c = 0; c < 4; c++) torso[4 * k + c] = d2.xquat[4 * anchor + c];
  }
  d2.delete();
  return { name, n, nj, pos, quat, jp, jv, torso, seconds: (n - 1) * DT };
}

// Base class: progress, alignment with where the robot stands now.
class ClipController {
  constructor(sim, clip) {
    this.sim = sim;
    this.clip = clip;
    this.name = clip.name;
    this.spec = { name: clip.name, step_dt: DT, description: "" };
    this.isLocomotion = false;
    this.motion = true;
    this.inferenceMs = 0;
    this.step = 0;
  }
  get motionSteps() { return this.clip.n; }
  get done() { return this.step >= this.clip.n; }
  get progress() { return Math.min(1, this.step / this.clip.n); }
  frameQuat(arr, k) { return [arr[4 * k], arr[4 * k + 1], arr[4 * k + 2], arr[4 * k + 3]]; }
}

// ------------------------------------------------------------------ exact playback
export class ClipPlayer extends ClipController {
  constructor(sim, clip) {
    super(sim, clip);
    this.kinematic = true;
    this.runner = { kind: "exact playback" };
    this.spec.description = "Exact playback of the clip (no physics)";
  }

  async start() {
    this.step = 0;
    const { sim, clip } = this;
    // Start where the robot stands, facing where it faces.
    this.alignQ = qmul(qyaw(sim.baseQuat()), qconj(qyaw(this.frameQuat(clip.quat, 0))));
    this.p0 = [clip.pos[0], clip.pos[1]];
    this.robotP0 = sim.rootPosition();
  }

  async control() {
    const { sim, clip } = this;
    const k = Math.min(this.step, clip.n - 1), nj = clip.nj;
    const q = sim.data.qpos, v = sim.data.qvel, b = sim.baseQ, d = sim.baseD;
    const p = qrot(this.alignQ, [clip.pos[3 * k] - this.p0[0], clip.pos[3 * k + 1] - this.p0[1], 0]);
    const prev = this._prevRoot;
    q[b] = this.robotP0[0] + p[0];
    q[b + 1] = this.robotP0[1] + p[1];
    q[b + 2] = clip.pos[3 * k + 2];
    const rq = qmul(this.alignQ, this.frameQuat(clip.quat, k));
    for (let c = 0; c < 4; c++) q[b + 3 + c] = rq[c];
    for (let j = 0; j < nj; j++) {
      q[sim.jointQ[j]] = clip.jp[nj * k + j];
      v[sim.jointD[j]] = clip.jv[nj * k + j];
    }
    for (let c = 0; c < 6; c++) v[d + c] = 0;
    if (prev) for (let c = 0; c < 3; c++) v[d + c] = (q[b + c] - prev[c]) / DT;
    this._prevRoot = [q[b], q[b + 1], q[b + 2]];
    this.step++;
  }

  applyPD() {}
}

// ------------------------------------------------------------------ physics tracking
// The tracker's ONNX file computes its own observations from raw inputs and returns
// absolute joint targets plus the PD gains to use.
const trackerSessions = new Map();
async function trackerSession(url) {
  if (!trackerSessions.has(url)) {
    trackerSessions.set(url, (async () => {
      const ort = await loadOrt();
      const session = await ort.InferenceSession.create(await fetchBytes(url), { executionProviders: ["wasm"] });
      return { ort, session };
    })());
    trackerSessions.get(url).catch(() => trackerSessions.delete(url));
  }
  return trackerSessions.get(url);
}

export class TrackerController extends ClipController {
  static async create(sim, clip, modelUrl) {
    const ctrl = new TrackerController(sim, clip);
    Object.assign(ctrl, await trackerSession(modelUrl));
    return ctrl;
  }

  constructor(sim, clip) {
    super(sim, clip);
    this.kinematic = false;
    this.runner = { kind: "onnx tracker" };
    this.spec.description = "AI motion tracker following the clip with full physics (hard clips can fall)";
    const nj = clip.nj;
    this.target = new Float64Array(nj);
    this.kp = new Float64Array(nj);
    this.kd = new Float64Array(nj);
    this.future = [1, 2, 4, 8];
  }

  anchorQuat() {
    const x = this.sim.data.xquat, a = this.sim.anchorBody;
    return [x[4 * a], x[4 * a + 1], x[4 * a + 2], x[4 * a + 3]];
  }

  async start() {
    this.step = 0;
    const { sim, clip } = this;
    this.alignQ = qmul(qyaw(this.anchorQuat()), qconj(qyaw(this.frameQuat(clip.torso, 0))));
    const q = sim.data.qpos;
    this.prevTargets = Float32Array.from(sim.jointQ, (a) => q[a]);
  }

  async control() {
    const { sim, clip, ort, future } = this;
    const nj = clip.nj, q = sim.data.qpos, v = sim.data.qvel, d = sim.baseD;
    const T = (data, shape) => new ort.Tensor("float32", data, shape);
    const xyzw = ([w, x, y, z]) => [x, y, z, w];

    const fRot = new Float32Array(4 * future.length), fPos = new Float32Array(nj * future.length), fVel = new Float32Array(nj * future.length);
    future.forEach((s, i) => {
      const k = Math.min(this.step + s, clip.n - 1);
      fRot.set(xyzw(qmul(this.alignQ, this.frameQuat(clip.torso, k))), 4 * i);
      fPos.set(clip.jp.subarray(nj * k, nj * k + nj), nj * i);
      fVel.set(clip.jv.subarray(nj * k, nj * k + nj), nj * i);
    });
    const feeds = {
      current_anchor_rot: T(Float32Array.from(xyzw(this.anchorQuat())), [1, 4]),
      current_dof_pos: T(Float32Array.from(sim.jointQ, (a) => q[a]), [1, nj]),
      current_dof_vel: T(Float32Array.from(sim.jointD, (a) => v[a]), [1, nj]),
      current_root_local_ang_vel: T(Float32Array.of(v[d + 3], v[d + 4], v[d + 5]), [1, 3]),
      historical_processed_actions: T(this.prevTargets, [1, 1, nj]),
      mimic_future_anchor_rot: T(fRot, [1, future.length, 4]),
      mimic_future_dof_pos: T(fPos, [1, future.length, nj]),
      mimic_future_dof_vel: T(fVel, [1, future.length, nj]),
    };
    const t0 = performance.now();
    const out = await this.session.run(feeds);
    this.inferenceMs = performance.now() - t0;
    this.target.set(out.joint_pos_targets.data);
    this.kp.set(out.stiffness_targets.data);
    this.kd.set(out.damping_targets.data);
    this.prevTargets = Float32Array.from(out.joint_pos_targets.data);
    this.step++;
  }

  applyPD() {
    const { sim } = this;
    const q = sim.data.qpos, v = sim.data.qvel, ctrl = sim.data.ctrl;
    for (let j = 0; j < this.target.length; j++)
      ctrl[sim.jointAct[j]] = this.kp[j] * (this.target[j] - q[sim.jointQ[j]]) - this.kd[j] * v[sim.jointD[j]];
  }
}
