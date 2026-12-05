// A policy controller in the style of IsaacLab / unitree_rl_lab deployments.
//
// Each policy folder holds a policy.json describing:
//   joints          policy joint order (names in the MuJoCo model)
//   kp, kd          PD gains per policy joint
//   default_pos     joint offsets used by joint_pos_rel
//   action_scale    target = action * action_scale + action_offset (offset defaults to default_pos)
//   step_dt         policy period (s)
//   observation     ordered terms, each with optional scale and history length
//   motion          (optional) reference clip to track: a CSV file, or embedded in the ONNX model
//   model / runner  the network (ONNX file, or a built-in runner such as lstm_mlp)
//
// Observation history follows IsaacLab: every term keeps its own buffer (oldest first)
// and the buffers are concatenated term by term.

import { createRunner } from "./policies.js";
import { fetchBytes } from "./assets.js";
import { qmul, qconj, qrot, qaxis, qyaw, qmat, qslerpish } from "./quat.js";

export class PolicyController {
  static async load(sim, folderUrl) {
    const base = new URL(folderUrl.endsWith("/") ? folderUrl : folderUrl + "/", location.href);
    const spec = JSON.parse(new TextDecoder().decode(await fetchBytes(new URL("policy.json", base))));
    const runner = await createRunner(spec, base);
    let csv = null;
    if (spec.motion?.source === "csv") csv = parseCsv(new TextDecoder().decode(await fetchBytes(new URL(spec.motion.file, base))));
    return new PolicyController(sim, spec, runner, csv);
  }

  constructor(sim, spec, runner, csv) {
    this.sim = sim;
    this.spec = spec;
    this.runner = runner;
    this.name = spec.name;
    const { model } = sim;
    const n = (this.n = spec.joints.length);

    this.qadr = new Int32Array(n);
    this.dadr = new Int32Array(n);
    this.act = new Int32Array(n);
    spec.joints.forEach((name, k) => {
      const j = sim.jointIndex.get(name);
      if (j === undefined) throw new Error(`${spec.name}: joint "${name}" not in model`);
      const a = sim.actuatorForJoint.get(j);
      if (a === undefined) throw new Error(`${spec.name}: no actuator for joint "${name}"`);
      this.qadr[k] = model.jnt_qposadr[j];
      this.dadr[k] = model.jnt_dofadr[j];
      this.act[k] = a;
    });

    const arr = (v, fill) => (Array.isArray(v) ? Float64Array.from(v) : new Float64Array(n).fill(v ?? fill));
    this.kp = arr(spec.kp);
    this.kd = arr(spec.kd);
    this.defaultPos = arr(spec.default_pos);
    this.actionScale = arr(spec.action_scale, 1);
    this.actionOffset = spec.action_offset ? arr(spec.action_offset) : this.defaultPos;
    this.target = Float64Array.from(this.defaultPos);
    this.lastAction = new Float32Array(n);

    this.isLocomotion = spec.observation.some((t) => /^(velocity_command|command_lin_vel)$/.test(t.term));
    this.motion = spec.motion ?? null;
    if (csv) this.setupCsvMotion(csv);
    this.obsSize = spec.observation.reduce((s, t) => s + this.termSize(t) * (t.history ?? 1), 0);
  }

  // ------------------------------------------------------------------ motion clip
  setupCsvMotion(rows) {
    const m = this.motion;
    this.csv = rows;
    const modelJoints = this.sim.actuatedJointNames; // model order (CSV column order)
    this.csvPerm = this.spec.joints.map((j) => modelJoints.indexOf(j));
    this.waist = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"].map((j) => modelJoints.indexOf(j));
    m.end ??= rows.length / m.fps;
    m.start ??= 0;
  }

  get motionSteps() {
    if (!this.motion) return Infinity;
    if (this.motion.source === "onnx") return this.motion.frames;
    return Math.floor((this.motion.end - this.motion.start) / this.spec.step_dt);
  }

  // Reference at policy step k: joint pos/vel (policy order), anchor position and quaternion.
  async reference(k) {
    const m = this.motion;
    if (m.source === "onnx") {
      const out = await this.runner.run(new Float32Array(this.obsSize), Math.min(k, m.frames));
      const a = m.anchor_index;
      return {
        jp: out.joint_pos, jv: out.joint_vel,
        pos: Array.from(out.body_pos_w.subarray(3 * a, 3 * a + 3)),
        quat: Array.from(out.body_quat_w.subarray(4 * a, 4 * a + 4)),
      };
    }
    const rows = this.csv, fps = m.fps;
    const t = m.start + k * this.spec.step_dt;
    const f = Math.min(t * fps, rows.length - 1.0001);
    const i = Math.floor(f), u = f - i;
    const A = rows[i], B = rows[i + 1];
    const nj = A.length - 7;
    const jpModel = new Float64Array(nj), jvModel = new Float64Array(nj);
    for (let j = 0; j < nj; j++) {
      jpModel[j] = A[7 + j] * (1 - u) + B[7 + j] * u;
      jvModel[j] = (B[7 + j] - A[7 + j]) * fps;
    }
    const rootQ = qslerpish([A[6], A[3], A[4], A[5]], [B[6], B[3], B[4], B[5]], u); // CSV stores x, y, z, w
    const w = this.waist;
    const torsoQ = qmul(qmul(qmul(rootQ, qaxis(2, jpModel[w[0]])), qaxis(0, jpModel[w[1]])), qaxis(1, jpModel[w[2]]));
    return {
      jp: this.csvPerm.map((j) => jpModel[j]),
      jv: this.csvPerm.map((j) => jvModel[j]),
      pos: [0, 1, 2].map((c) => A[c] * (1 - u) + B[c] * u),
      quat: torsoQ,
    };
  }

  // ------------------------------------------------------------------ lifecycle
  async start() {
    this.step = 0;
    this.footPhase = [0, Math.PI];
    this.standing = false;
    this.resettleUntil = 0;
    this._armTargets = null;
    this.lastAction.fill(0);
    this.runner.reset();
    if (this.motion) {
      // Align the clip's heading and start position with where the robot is now.
      const ref = await this.reference(0);
      const { pos, quat } = this.sim.anchorPose();
      this.alignQ = qmul(qyaw(quat), qconj(qyaw(ref.quat)));
      this.alignP0 = ref.pos;
      this.robotP0 = pos;
    }
    const terms = await this.currentTerms();
    this.history = terms.map((t, i) => Array.from({ length: this.spec.observation[i].history ?? 1 }, () => t));
    this.target.set(this.defaultPosFromState());
  }

  defaultPosFromState() {
    const q = this.sim.data.qpos;
    return Array.from(this.qadr, (a) => q[a]);
  }

  get done() {
    return this.motion ? this.step >= this.motionSteps : false;
  }

  get progress() {
    return this.motion ? Math.min(1, this.step / this.motionSteps) : 0;
  }

  termSize(t) {
    switch (t.term) {
      case "motion_command": return 2 * this.n;
      case "motion_anchor_pos_b": case "base_lin_vel": case "base_ang_vel":
      case "projected_gravity": case "velocity_command": return 3;
      case "motion_anchor_ori_b": return 6;
      case "joint_pos_rel": case "joint_vel": case "last_action": return this.n;
      case "gait_phase": case "command_lin_vel": case "foot_phase_sin": case "foot_phase_cos": return 2;
      case "command_ang_vel": return 1;
      default: throw new Error(`Unknown observation term "${t.term}"`);
    }
  }

  async currentTerms() {
    const { sim, spec, n } = this;
    const q = sim.data.qpos, v = sim.data.qvel;
    const bq = sim.baseQuat();
    const bv = sim.baseD;
    let ref, anchorQ, anchorP, robot;
    if (this.motion) {
      ref = await this.reference(this.step);
      anchorQ = qmul(this.alignQ, ref.quat);
      anchorP = qrot(this.alignQ, [0, 1, 2].map((c) => ref.pos[c] - this.alignP0[c]));
      anchorP[0] += this.robotP0[0];
      anchorP[1] += this.robotP0[1];
      anchorP[2] += this.alignP0[2];
      robot = sim.anchorPose();
    }
    return spec.observation.map((t) => {
      let x;
      switch (t.term) {
        case "motion_command": x = [...ref.jp, ...ref.jv]; break;
        case "motion_anchor_ori_b": {
          const R = qmat(qmul(qconj(robot.quat), anchorQ));
          x = [R[0], R[1], R[3], R[4], R[6], R[7]];
          break;
        }
        case "motion_anchor_pos_b":
          x = qrot(qconj(robot.quat), [0, 1, 2].map((c) => anchorP[c] - robot.pos[c]));
          break;
        case "base_lin_vel": x = qrot(qconj(bq), [v[bv], v[bv + 1], v[bv + 2]]); break;
        case "base_ang_vel": x = [v[bv + 3], v[bv + 4], v[bv + 5]]; break; // body frame for free joints
        case "projected_gravity": x = qrot(qconj(bq), [0, 0, -1]); break;
        case "velocity_command": x = this.clampedCommand(); break;
        case "joint_pos_rel": x = Array.from(this.qadr, (a, k) => q[a] - this.defaultPos[k]); break;
        case "joint_vel": x = Array.from(this.dadr, (a) => v[a]); break;
        case "last_action": x = Array.from(this.lastAction); break;
        case "gait_phase": {
          const phase = ((this.step * spec.step_dt) % t.period) / t.period;
          x = [Math.sin(2 * Math.PI * phase), Math.cos(2 * Math.PI * phase)];
          // mjlab policies see a zero clock when told to stand still.
          // If the feet are out of place (dragged, slid), keep the clock running for a
          // moment so the robot steps back under itself.
          if (t.still_zero !== undefined && Math.hypot(...this.clampedCommand()) < t.still_zero) {
            const time = sim.time;
            if (time >= this.resettleUntil && this.stanceOff()) this.resettleUntil = time + (spec.stance.resettle_time ?? 2);
            if (time >= this.resettleUntil) x = [0, 0];
          }
          break;
        }
        case "command_lin_vel": x = this.clampedCommand().slice(0, 2); break;
        case "command_ang_vel": x = this.clampedCommand().slice(2); break;
        case "foot_phase_sin": x = this.footPhase.map(Math.sin); break;
        case "foot_phase_cos": x = this.footPhase.map(Math.cos); break;
        default: throw new Error(`Unknown observation term "${t.term}"`);
      }
      const s = t.scale;
      if (s !== undefined) x = x.map((val, i) => val * (Array.isArray(s) ? s[i] : s));
      if (x.length !== this.termSize(t)) throw new Error(`term ${t.term}: size ${x.length}`);
      return x;
    });
  }

  clampedCommand() {
    const r = this.spec.command_range, c = this.sim.command;
    return [0, 1, 2].map((i) => (r ? Math.min(r.max[i], Math.max(r.min[i], c[i])) : c[i]));
  }

  // Per-foot gait clock (holosoma): left and right half a cycle apart while walking.
  // At zero command both feet get the same phase, which the policy was trained to read
  // as "stand still"; walking restarts from the initial phases.
  advanceFootPhase() {
    const fp = this.spec.foot_phase;
    if (!fp) return;
    const dphi = (2 * Math.PI * this.spec.step_dt) / fp.period;
    this.footPhase = this.footPhase.map((p) => ((((p + dphi + Math.PI) % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)) - Math.PI);
    const c = this.clampedCommand();
    const still = Math.hypot(c[0], c[1]) < 0.01 && Math.abs(c[2]) < 0.01;
    const time = this.sim.time;
    if (still && time < this.resettleUntil) {
      // Stepping in place to put the feet back under the body (see stanceOff).
    } else if (still && this.standing && this.stanceOff()) {
      this.resettleUntil = time + (this.spec.stance?.resettle_time ?? 2);
      this.footPhase = [0, Math.PI];
      this.standing = false;
    } else if (still) {
      this.footPhase = [Math.PI, Math.PI];
      this.standing = true;
    } else if (this.standing) {
      this.footPhase = [0, Math.PI];
      this.standing = false;
    }
  }

  // When standing, the policy holds its feet wherever they are: they can slowly slide
  // apart, or stay where someone dragged them. Report when the stance is off (feet too
  // wide, too narrow or one ahead of the other) so the robot steps back into place.
  stanceOff() {
    const st = this.spec.stance;
    if (!st) return false;
    const { sim } = this;
    this._feet ??= st.feet.map((n) => sim.bodyNames.indexOf(n));
    const x = sim.data.xpos, q = sim.baseQuat(), P = sim.rootBody;
    const yaw = Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const [l, r] = this._feet.map((b) => {
      const dx = x[3 * b] - x[3 * P], dy = x[3 * b + 1] - x[3 * P + 1];
      return [c * dx + s * dy, -s * dx + c * dy];
    });
    const w = l[1] - r[1];
    return w < st.width_range[0] || w > st.width_range[1] || Math.abs(l[0] - r[0]) > st.stagger_tolerance;
  }

  // Some walking policies hold the arms still. Replace their arm targets with a natural
  // swing: each arm follows the opposite leg's hip angle (so it stays in step), the
  // elbow bends more on the forward swing, and a slow sway keeps the arms alive when
  // standing. Smoothed so the arms never snap. The policy keeps its balance with it
  // (checked: walking, turning, stopping and 120 N shoves).
  swingArms(cfg) {
    const q = this.sim.data.qpos;
    const idx = (this._armIdx ??= Object.fromEntries(this.spec.joints.map((j, k) => [j, k])));
    const at = (j) => q[this.qadr[idx[j]]];
    const mean = (at("left_hip_pitch_joint") + at("right_hip_pitch_joint")) / 2;
    const breathe = (cfg.breathe ?? 0.03) * Math.sin(2 * Math.PI * 0.25 * this.sim.time);
    const want = {};
    for (const [side, opp, sign] of [["left", "right", 1], ["right", "left", -1]]) {
      const swing = (cfg.gain ?? 0.7) * (at(`${opp}_hip_pitch_joint`) - mean);
      want[`${side}_shoulder_pitch_joint`] = (cfg.shoulder_pitch ?? 0.15) + swing + breathe;
      want[`${side}_shoulder_roll_joint`] = sign * ((cfg.shoulder_roll ?? 0.12) + 0.02 * Math.abs(swing));
      want[`${side}_elbow_joint`] = (cfg.elbow ?? 0.45) + (cfg.elbow_forward ?? 0.5) * Math.max(0, -swing) + 0.1 * Math.max(0, swing);
      want[`${side}_wrist_roll_joint`] = 0;
    }
    const a = cfg.smooth ?? 0.35;
    this._armTargets ??= {};
    for (const [j, v] of Object.entries(want)) {
      const k = idx[j];
      if (k === undefined) continue;
      const prev = this._armTargets[j] ?? this.target[k];
      this.target[k] = this._armTargets[j] = prev + a * (v - prev);
    }
  }

  // One policy step: observe, run the network, update the PD targets.
  async control() {
    const terms = await this.currentTerms();
    this.history.forEach((h, i) => { h.shift(); h.push(terms[i]); });
    const obs = new Float32Array(this.obsSize);
    let o = 0;
    for (const h of this.history) for (const t of h) for (const val of t) obs[o++] = val;

    const t0 = performance.now();
    const out = await this.runner.run(obs, this.motion ? Math.min(this.step, this.motionSteps) : undefined);
    this.inferenceMs = performance.now() - t0;
    const a = out.actions;
    for (let k = 0; k < this.n; k++) {
      this.lastAction[k] = a[k];
      this.target[k] = a[k] * this.actionScale[k] + this.actionOffset[k];
    }
    if (this.spec.arm_swing) this.swingArms(this.spec.arm_swing);
    this.advanceFootPhase();
    this.step++;
  }

  // PD torques for one physics step.
  applyPD() {
    const { data } = this.sim;
    const q = data.qpos, v = data.qvel, ctrl = data.ctrl;
    for (let k = 0; k < this.n; k++) {
      ctrl[this.act[k]] = this.kp[k] * (this.target[k] - q[this.qadr[k]]) - this.kd[k] * v[this.dadr[k]];
    }
  }
}

function parseCsv(text) {
  return text
    .split(/\r?\n/)
    .filter((l) => l.trim())
    .map((l) => l.split(",").map(Number));
}
