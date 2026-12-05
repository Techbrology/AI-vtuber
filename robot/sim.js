// MuJoCo (WASM) simulation of a robot driven by switchable RL policies.
//
// Loads a robot folder described by config.json, copies its MJCF and mesh files into
// MuJoCo's in-memory filesystem, and runs the deployment loop: PD control at every
// physics step, the active policy every `step_dt / sim_dt` physics steps.

import loadMujoco from "./vendor/mujoco/mujoco.js";
import { PolicyController } from "./controller.js";
import { qyaw } from "./quat.js";
import { fetchBytes, fetchJson, isEmbedded } from "./assets.js";

// Path of the wasm file relative to the page (used by the standalone build).
const MUJOCO_WASM = "robot/vendor/mujoco/mujoco.wasm";

let mujocoPromise = null;
export function getMujoco() {
  mujocoPromise ??= (async () => {
    // In the standalone file the wasm is embedded; hand it to Emscripten directly.
    if (isEmbedded(MUJOCO_WASM)) return loadMujoco({ wasmBinary: await fetchBytes(MUJOCO_WASM) });
    return loadMujoco();
  })();
  return mujocoPromise;
}

// Copy an MJCF file and everything it references (includes, meshes, textures)
// into MEMFS under `root`. Returns the list of files written.
async function stageMjcf(mj, baseUrl, entry, root, onProgress) {
  const written = new Set();
  const mkdirs = (path) => {
    const parts = path.split("/").filter(Boolean);
    let cur = "";
    for (const p of parts.slice(0, -1)) {
      cur += "/" + p;
      try { mj.FS.mkdir(cur); } catch { /* exists */ }
    }
  };
  const write = (rel, bytes) => {
    const path = `${root}/${rel}`;
    mkdirs(path);
    mj.FS.writeFile(path, bytes);
    written.add(rel);
  };

  const pending = [];
  async function stageXml(rel) {
    if (written.has(rel)) return;
    const bytes = await fetchBytes(new URL(rel, baseUrl));
    write(rel, bytes);
    const text = new TextDecoder().decode(bytes);
    const dir = rel.includes("/") ? rel.slice(0, rel.lastIndexOf("/") + 1) : "";
    const meshdir = /<compiler[^>]*\bmeshdir="([^"]*)"/.exec(text)?.[1] ?? "";
    const texturedir = /<compiler[^>]*\btexturedir="([^"]*)"/.exec(text)?.[1] ?? "";
    const assetdir = /<compiler[^>]*\bassetdir="([^"]*)"/.exec(text)?.[1] ?? "";
    const withSlash = (d) => (d && !d.endsWith("/") ? d + "/" : d);

    const includes = [...text.matchAll(/<include\s+file="([^"]+)"/g)].map((m) => m[1]);
    for (const inc of includes) await stageXml(dir + inc);

    for (const m of text.matchAll(/<(mesh|texture|hfield|skin)\b[^>]*\bfile="([^"]+)"/g)) {
      const kind = m[1];
      const sub = withSlash(kind === "texture" ? texturedir || assetdir : meshdir || assetdir);
      const fileRel = dir + sub + m[2];
      if (written.has(fileRel)) continue;
      written.add(fileRel);
      pending.push(
        fetchBytes(new URL(fileRel, baseUrl)).then((b) => {
          write(fileRel, b);
          onProgress?.(fileRel);
        })
      );
    }
  }
  await stageXml(entry);
  await Promise.all(pending);
  return [...written];
}

export class RobotSim {
  static async load(robotUrl, { onStatus } = {}) {
    const baseUrl = new URL(robotUrl.endsWith("/") ? robotUrl : robotUrl + "/", location.href);
    onStatus?.("Loading MuJoCo (WebAssembly)…");
    const mj = await getMujoco();

    onStatus?.("Loading robot config…");
    const cfg = await fetchJson(new URL("config.json", baseUrl));

    onStatus?.("Loading robot model and meshes…");
    const root = "/robot_" + Math.random().toString(36).slice(2, 8);
    mj.FS.mkdir(root);
    let n = 0;
    await stageMjcf(mj, baseUrl, cfg.scene, root, () => onStatus?.(`Loading meshes… (${++n})`));

    onStatus?.("Compiling MuJoCo model…");
    const model = mj.MjModel.from_xml_path(`${root}/${cfg.scene}`);
    const sim = new RobotSim(mj, model, cfg, baseUrl);

    onStatus?.("Loading walking policy…");
    await sim.setPolicy(cfg.default_policy);
    return sim;
  }

  constructor(mj, model, cfg, baseUrl) {
    this.mj = mj;
    this.model = model;
    this.data = new mj.MjData(model);
    this.cfg = cfg;
    this.baseUrl = baseUrl;
    model.opt.timestep = cfg.sim_dt;

    // --- name lookups -----------------------------------------------------------
    const names = (count, get) => Array.from({ length: count }, (_, i) => {
      const acc = get(i);
      const name = acc.name;
      acc.delete();
      return name;
    });
    this.bodyNames = names(model.nbody, (i) => model.body(i));
    this.jointNames = names(model.njnt, (i) => model.jnt(i));
    this.jointIndex = new Map(this.jointNames.map((n, i) => [n, i]));
    this.actuatorForJoint = new Map();
    for (let a = 0; a < model.nu; a++) this.actuatorForJoint.set(model.actuator_trnid[2 * a], a);

    // Floating base: the first free joint.
    const FREE = mj.mjtJoint.mjJNT_FREE.value;
    const free = this.jointNames.findIndex((_, j) => model.jnt_type[j] === FREE);
    if (free < 0) throw new Error("Model has no free joint (floating base)");
    this.baseQ = model.jnt_qposadr[free];
    this.baseD = model.jnt_dofadr[free];
    this.actuatedJointNames = this.jointNames.filter((_, j) => j !== free);
    // Model-order addresses of the actuated joints (motion clips use this order).
    const ids = this.actuatedJointNames.map((n) => this.jointIndex.get(n));
    this.jointQ = Int32Array.from(ids, (j) => model.jnt_qposadr[j]);
    this.jointD = Int32Array.from(ids, (j) => model.jnt_dofadr[j]);
    this.jointAct = Int32Array.from(ids, (j) => this.actuatorForJoint.get(j) ?? -1);
    this.rootBody = this.bodyNames.indexOf(cfg.root_body ?? this.bodyNames[1]);
    this.anchorBody = this.bodyNames.indexOf(cfg.anchor_body ?? cfg.root_body ?? this.bodyNames[1]);

    this.policies = new Map(); // name -> Promise<PolicyController>
    this.controller = null;
    this.command = new Float64Array(3);
    this.perturb = null; // { body, localPoint:[3], target:[3] } for mouse dragging
    this.pushes = [];
    this.onPolicyChange = null;
    this.resetState();
  }

  // ---------------------------------------------------------------- policies
  get policyNames() {
    return this.cfg.policies;
  }

  loadPolicy(name) {
    if (!this.policies.has(name)) {
      const p = PolicyController.load(this, new URL(`policies/${name}/`, this.baseUrl).href);
      p.catch(() => this.policies.delete(name));
      this.policies.set(name, p);
    }
    return this.policies.get(name);
  }

  // The walk to go back to after a dance or clip (and after a reset): the last
  // walking move picked, or the robot's default.
  get walkPolicy() {
    return this._walkPolicy ?? this.cfg.default_policy;
  }

  // Switch the active policy (the robot keeps its current state).
  async setPolicy(name) {
    const ctrl = await this.loadPolicy(name);
    if (ctrl.isLocomotion) this._walkPolicy = name;
    await ctrl.start();
    this.controller = ctrl;
    this.controllerName = name;
    this.onPolicyChange?.(name, ctrl);
  }

  // ---------------------------------------------------------------- state
  resetState() {
    const { mj, model, data } = this;
    mj.mj_resetData(model, data);
    data.qpos[this.baseQ + 2] = this.cfg.init_height ?? data.qpos[this.baseQ + 2];
    const pose = this.cfg.init_pose ?? {};
    for (const [name, value] of Object.entries(pose)) {
      const j = this.jointIndex.get(name);
      if (j !== undefined) data.qpos[model.jnt_qposadr[j]] = value;
    }
    mj.mj_forward(model, data);
    this.pushes = [];
  }

  async reset() {
    this.resetState();
    this.command.fill(0);
    await this.setPolicy(this.walkPolicy);
  }

  get time() {
    return this.data.time;
  }

  // Advance one policy period. When a motion clip finishes, hand back to the walking policy.
  async controlStep() {
    const ctrl = this.controller;
    await ctrl.control();
    const n = Math.max(1, Math.round(ctrl.spec.step_dt / this.cfg.sim_dt));
    if (ctrl.kinematic) {
      // Exact clip playback: the clip sets the pose, no physics.
      this.data.time += n * this.cfg.sim_dt;
      this.mj.mj_forward(this.model, this.data);
      if (ctrl.done && this.controller === ctrl) await this.finishClip();
      return;
    }
    for (let s = 0; s < n; s++) {
      ctrl.applyPD();
      this.applyExternalForces();
      this.mj.mj_step(this.model, this.data);
    }
    if (ctrl.done && this.controller === ctrl) await this.setPolicy(this.walkPolicy);
  }

  // Play a motion clip controller (see clips.js). It hands back to walking when done.
  async playClip(ctrl) {
    await ctrl.start();
    this.controller = ctrl;
    this.controllerName = ctrl.name;
    this.onPolicyChange?.(ctrl.name, ctrl);
  }

  // After exact playback the robot may be mid-air or crouched: stand it up where it is.
  async finishClip() {
    const q = this.data.qpos, b = this.baseQ;
    const x = q[b], y = q[b + 1], yaw = qyaw(this.baseQuat());
    this.resetState();
    q[b] = x; q[b + 1] = y;
    for (let c = 0; c < 4; c++) q[b + 3 + c] = yaw[c];
    this.mj.mj_forward(this.model, this.data);
    await this.setPolicy(this.walkPolicy);
  }

  // ---------------------------------------------------------------- frames
  baseQuat() {
    const q = this.data.qpos, b = this.baseQ;
    return [q[b + 3], q[b + 4], q[b + 5], q[b + 6]];
  }

  anchorPose() {
    const { xpos, xquat } = this.data, b = this.anchorBody;
    return {
      pos: [xpos[3 * b], xpos[3 * b + 1], xpos[3 * b + 2]],
      quat: [xquat[4 * b], xquat[4 * b + 1], xquat[4 * b + 2], xquat[4 * b + 3]],
    };
  }

  rootPosition() {
    const q = this.data.qpos;
    return [q[this.baseQ], q[this.baseQ + 1], q[this.baseQ + 2]];
  }

  hasFallen() {
    if (this.controller?.kinematic) return false;
    const q = this.data.qpos, b = this.baseQ;
    const x = q[b + 4], y = q[b + 5];
    return 1 - 2 * (x * x + y * y) < 0.3; // body z-axis . world z
  }

  // ---------------------------------------------------------------- perturbations
  // Mouse-drag spring and timed pushes, written into xfrc_applied (world frame, at body CoM).
  applyExternalForces() {
    const { model, data } = this;
    const xfrc = data.xfrc_applied;
    xfrc.fill(0);

    const now = data.time;
    this.pushes = this.pushes.filter((p) => p.until > now);
    for (const p of this.pushes) for (let k = 0; k < 3; k++) xfrc[6 * p.body + k] += p.force[k];

    const g = this.perturb;
    if (!g) return;
    const b = g.body;
    const p = this.bodyPointWorld(b, g.localPoint);
    const vel = g.prev ? p.map((x, k) => (x - g.prev[k]) / model.opt.timestep) : [0, 0, 0];
    g.prev = p;
    const mass = model.body_subtreemass[b];
    const stiff = 120 * mass, damp = 2 * Math.sqrt(stiff * mass) * 0.6;
    const F = [0, 1, 2].map((k) => stiff * (g.target[k] - p[k]) - damp * vel[k]);
    const maxF = 60 * mass;
    const mag = Math.hypot(...F);
    if (mag > maxF) for (let k = 0; k < 3; k++) F[k] *= maxF / mag;
    const r = [0, 1, 2].map((k) => p[k] - data.xipos[3 * b + k]);
    const T = [r[1] * F[2] - r[2] * F[1], r[2] * F[0] - r[0] * F[2], r[0] * F[1] - r[1] * F[0]];
    for (let k = 0; k < 3; k++) {
      xfrc[6 * b + k] += F[k];
      xfrc[6 * b + 3 + k] += T[k];
    }
  }

  bodyPointWorld(b, local) {
    const { xpos, xmat } = this.data;
    const R = xmat.subarray(9 * b, 9 * b + 9);
    return [0, 1, 2].map((r) => xpos[3 * b + r] + R[3 * r] * local[0] + R[3 * r + 1] * local[1] + R[3 * r + 2] * local[2]);
  }

  bodyPointLocal(b, world) {
    const { xpos, xmat } = this.data;
    const R = xmat.subarray(9 * b, 9 * b + 9);
    const d = [0, 1, 2].map((k) => world[k] - xpos[3 * b + k]);
    return [0, 1, 2].map((c) => R[c] * d[0] + R[3 + c] * d[1] + R[6 + c] * d[2]);
  }

  push(strength = 120, duration = 0.15) {
    const ang = Math.random() * Math.PI * 2;
    this.pushes.push({
      body: this.rootBody,
      force: [Math.cos(ang) * strength, Math.sin(ang) * strength, 0],
      until: this.data.time + duration,
    });
  }

  // World-space pose of every body (MuJoCo Z-up frame), for retargeting onto other
  // skeletons such as a VRM avatar.
  bodyPoses() {
    const { xpos, xquat } = this.data;
    return this.bodyNames.map((name, b) => ({
      name,
      pos: [xpos[3 * b], xpos[3 * b + 1], xpos[3 * b + 2]],
      quat: [xquat[4 * b], xquat[4 * b + 1], xquat[4 * b + 2], xquat[4 * b + 3]], // w, x, y, z
    }));
  }

  jointAngles() {
    const q = this.data.qpos;
    return Object.fromEntries(this.actuatedJointNames.map((n) => [n, q[this.model.jnt_qposadr[this.jointIndex.get(n)]]]));
  }
}
