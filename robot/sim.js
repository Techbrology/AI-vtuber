// MuJoCo (WASM) simulation + RL locomotion controller.
//
// Loads a robot folder described by config.json, copies its MJCF and mesh files into
// MuJoCo's in-memory filesystem, and runs the same loop as unitree_rl_gym's
// deploy_mujoco.py: PD control at every physics step, the policy every
// `control_decimation` steps.

import loadMujoco from "./vendor/mujoco/mujoco.js";
import { createPolicy } from "./policies.js";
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
  static async load(robotUrl, { onStatus, policyOverride } = {}) {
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

    onStatus?.("Loading policy…");
    if (policyOverride) {
      const variant = cfg.policy_variants?.[policyOverride];
      if (!variant) throw new Error(`Policy variant "${policyOverride}" not in config.policy_variants`);
      cfg.policy = variant;
    }
    const policy = await createPolicy(cfg.policy, baseUrl);

    return new RobotSim(mj, model, cfg, policy);
  }

  constructor(mj, model, cfg, policy) {
    this.mj = mj;
    this.model = model;
    this.data = new mj.MjData(model);
    this.cfg = cfg;
    this.policy = policy;

    model.opt.timestep = cfg.sim_dt;
    this.decimation = cfg.control_decimation;

    // --- name lookups -----------------------------------------------------------
    this.bodyNames = [];
    for (let i = 0; i < model.nbody; i++) {
      const acc = model.body(i);
      this.bodyNames.push(acc.name);
      acc.delete();
    }
    const jointIndex = new Map();
    for (let i = 0; i < model.njnt; i++) {
      const acc = model.jnt(i);
      jointIndex.set(acc.name, i);
      acc.delete();
    }
    const actuatorForJoint = new Map();
    for (let a = 0; a < model.nu; a++) actuatorForJoint.set(model.actuator_trnid[2 * a], a);

    const nA = cfg.joints.length;
    this.nA = nA;
    this.qadr = new Int32Array(nA);
    this.dadr = new Int32Array(nA);
    this.act = new Int32Array(nA);
    cfg.joints.forEach((name, k) => {
      const j = jointIndex.get(name);
      if (j === undefined) throw new Error(`Joint "${name}" not found in model`);
      const a = actuatorForJoint.get(j);
      if (a === undefined) throw new Error(`No actuator drives joint "${name}"`);
      this.qadr[k] = model.jnt_qposadr[j];
      this.dadr[k] = model.jnt_dofadr[j];
      this.act[k] = a;
    });

    // Floating base: the first free joint.
    const FREE = mj.mjtJoint.mjJNT_FREE.value;
    let free = -1;
    for (let j = 0; j < model.njnt; j++) if (model.jnt_type[j] === FREE) { free = j; break; }
    if (free < 0) throw new Error("Model has no free joint (floating base)");
    this.baseQ = model.jnt_qposadr[free];
    this.baseD = model.jnt_dofadr[free];
    this.rootBody = this.bodyNames.indexOf(cfg.root_body ?? this.bodyNames[1]);

    this.kp = Float64Array.from(cfg.kp);
    this.kd = Float64Array.from(cfg.kd);
    this.defaults = Float64Array.from(cfg.default_angles);
    this.actionScale = cfg.action_scale;

    this.obsSize = cfg.observation.reduce((s, t) => s + termSize(t, nA), 0);
    this.obs = new Float32Array(this.obsSize);
    this.lastAction = new Float32Array(nA);
    this.target = Float64Array.from(this.defaults);

    this.command = Float64Array.from(cfg.command?.init ?? [0, 0, 0]);
    this.stepCount = 0;
    this.policyMs = 0;
    this.perturb = null; // { body, localPoint:[3], target:[3] } for mouse dragging
    this.pushes = [];
    this.reset();
  }

  reset() {
    const { mj, model, data } = this;
    mj.mj_resetData(model, data);
    // Start in the default standing pose.
    for (let k = 0; k < this.nA; k++) data.qpos[this.qadr[k]] = this.defaults[k];
    mj.mj_forward(model, data);
    this.policy.reset();
    this.lastAction.fill(0);
    this.target.set(this.defaults);
    this.stepCount = 0;
    this.pushes = [];
  }

  get time() {
    return this.data.time;
  }

  buildObservation() {
    const { data, obs, nA } = this;
    const q = data.qpos, v = data.qvel;
    let i = 0;
    for (const t of this.cfg.observation) {
      switch (t.term) {
        case "base_ang_vel": { // body frame for MuJoCo free joints
          const s = t.scale ?? 1;
          for (let k = 0; k < 3; k++) obs[i++] = v[this.baseD + 3 + k] * s;
          break;
        }
        case "base_lin_vel": { // rotate world linear velocity into the body frame
          const s = t.scale ?? 1;
          const b = this.worldToBody([v[this.baseD], v[this.baseD + 1], v[this.baseD + 2]]);
          for (let k = 0; k < 3; k++) obs[i++] = b[k] * s;
          break;
        }
        case "projected_gravity": {
          const w = q[this.baseQ + 3], x = q[this.baseQ + 4], y = q[this.baseQ + 5], z = q[this.baseQ + 6];
          obs[i++] = 2 * (-z * x + w * y);
          obs[i++] = -2 * (z * y + w * x);
          obs[i++] = 1 - 2 * (w * w + z * z);
          break;
        }
        case "command": {
          const s = t.scale ?? [1, 1, 1];
          for (let k = 0; k < 3; k++) obs[i++] = this.command[k] * (Array.isArray(s) ? s[k] : s);
          break;
        }
        case "joint_pos_rel": {
          const s = t.scale ?? 1;
          for (let k = 0; k < nA; k++) obs[i++] = (q[this.qadr[k]] - this.defaults[k]) * s;
          break;
        }
        case "joint_vel": {
          const s = t.scale ?? 1;
          for (let k = 0; k < nA; k++) obs[i++] = v[this.dadr[k]] * s;
          break;
        }
        case "last_action":
          for (let k = 0; k < nA; k++) obs[i++] = this.lastAction[k];
          break;
        case "gait_phase": {
          const phase = (data.time % t.period) / t.period;
          obs[i++] = Math.sin(2 * Math.PI * phase);
          obs[i++] = Math.cos(2 * Math.PI * phase);
          break;
        }
        default:
          throw new Error(`Unknown observation term "${t.term}"`);
      }
    }
    return obs;
  }

  worldToBody(vec) {
    const q = this.data.qpos;
    const w = q[this.baseQ + 3], x = -q[this.baseQ + 4], y = -q[this.baseQ + 5], z = -q[this.baseQ + 6];
    // rotate vec by conjugate quaternion
    const [vx, vy, vz] = vec;
    const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
    return [vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx)];
  }

  // Advance one control period: run the policy, then `decimation` physics steps.
  async controlStep() {
    const obs = this.buildObservation();
    const t0 = performance.now();
    const action = await this.policy.act(obs);
    this.policyMs = 0.9 * this.policyMs + 0.1 * (performance.now() - t0);
    for (let k = 0; k < this.nA; k++) {
      this.lastAction[k] = action[k];
      this.target[k] = action[k] * this.actionScale + this.defaults[k];
    }
    for (let s = 0; s < this.decimation; s++) this.physicsStep();
  }

  physicsStep() {
    const { mj, model, data } = this;
    const q = data.qpos, v = data.qvel, ctrl = data.ctrl;
    for (let k = 0; k < this.nA; k++) {
      ctrl[this.act[k]] = (this.target[k] - q[this.qadr[k]]) * this.kp[k] - v[this.dadr[k]] * this.kd[k];
    }
    this.applyExternalForces();
    mj.mj_step(model, data);
    this.stepCount++;
  }

  // Mouse-drag spring and timed pushes, written into xfrc_applied (world frame, at body CoM).
  applyExternalForces() {
    const { model, data } = this;
    const xfrc = data.xfrc_applied;
    xfrc.fill(0);

    const now = data.time;
    this.pushes = this.pushes.filter((p) => p.until > now);
    for (const p of this.pushes) {
      for (let k = 0; k < 3; k++) xfrc[6 * p.body + k] += p.force[k];
    }

    const g = this.perturb;
    if (!g) return;
    const b = g.body;
    const p = this.bodyPointWorld(b, g.localPoint);
    const vel = g.prev ? p.map((x, k) => (x - g.prev[k]) / model.opt.timestep) : [0, 0, 0];
    g.prev = p;
    const mass = model.body_subtreemass[b];
    const stiff = 120 * mass, damp = 2 * Math.sqrt(stiff * mass) * 0.6;
    const F = [0, 0, 0];
    for (let k = 0; k < 3; k++) F[k] = stiff * (g.target[k] - p[k]) - damp * vel[k];
    const maxF = 60 * mass;
    const mag = Math.hypot(...F);
    if (mag > maxF) for (let k = 0; k < 3; k++) F[k] *= maxF / mag;
    const c = [data.xipos[3 * b], data.xipos[3 * b + 1], data.xipos[3 * b + 2]];
    const r = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
    const T = [r[1] * F[2] - r[2] * F[1], r[2] * F[0] - r[0] * F[2], r[0] * F[1] - r[1] * F[0]];
    for (let k = 0; k < 3; k++) {
      xfrc[6 * b + k] += F[k];
      xfrc[6 * b + 3 + k] += T[k];
    }
  }

  bodyPointWorld(b, local) {
    const { xpos, xmat } = this.data;
    const R = xmat.subarray(9 * b, 9 * b + 9);
    return [0, 1, 2].map(
      (r) => xpos[3 * b + r] + R[3 * r] * local[0] + R[3 * r + 1] * local[1] + R[3 * r + 2] * local[2]
    );
  }

  bodyPointLocal(b, world) {
    const { xpos, xmat } = this.data;
    const R = xmat.subarray(9 * b, 9 * b + 9);
    const d = [world[0] - xpos[3 * b], world[1] - xpos[3 * b + 1], world[2] - xpos[3 * b + 2]];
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

  rootPosition() {
    const q = this.data.qpos;
    return [q[this.baseQ], q[this.baseQ + 1], q[this.baseQ + 2]];
  }

  hasFallen() {
    const q = this.data.qpos;
    const w = q[this.baseQ + 3], x = q[this.baseQ + 4], y = q[this.baseQ + 5], z = q[this.baseQ + 6];
    const upZ = 1 - 2 * (x * x + y * y); // body z-axis . world z
    return upZ < 0.3;
  }

  // World-space pose of every body (MuJoCo Z-up frame). Intended for retargeting
  // onto other skeletons (e.g. a VRM avatar).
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
    return Object.fromEntries(this.cfg.joints.map((n, k) => [n, q[this.qadr[k]]]));
  }
}

function termSize(t, nA) {
  switch (t.term) {
    case "base_ang_vel":
    case "base_lin_vel":
    case "projected_gravity":
    case "command":
      return 3;
    case "joint_pos_rel":
    case "joint_vel":
    case "last_action":
      return nA;
    case "gait_phase":
      return 2;
    default:
      throw new Error(`Unknown observation term "${t.term}"`);
  }
}
