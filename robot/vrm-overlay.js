// Drives a VRM avatar from the simulated robot: every frame, each robot link's rotation
// (relative to the robot's zero pose) is copied onto the matching VRM humanoid bone.
//
// Works on three-vrm's "normalized" humanoid bones, which all have an identity rest
// rotation in a frame aligned with the model (VRM 1.0: +Y up, +Z forward, +X = the
// character's left). The avatar is posed in that frame:
//
//   world(bone) = D(link) * C(bone)
//
// D is the link's rotation since the robot's zero pose, expressed in the avatar's frame.
// C is a fixed calibration that turns the avatar's rest pose (T-pose) into the robot's
// zero pose (arms hanging, forearms pointing forward, legs straight). It is found at load
// time by swinging each bone so it points the same way as the robot link it follows.
// Each bone starts from its parent's calibration, so the arm twists stay consistent.
//
// The avatar is scaled so its hip height matches the robot's, and its hips follow the
// robot's pelvis, so it sits on top of the robot and the feet land where the robot's do.

import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { VRMLoaderPlugin, VRMUtils } from "./vendor/three-vrm/three-vrm.module.min.js";
import { fetchBytes } from "./assets.js";

// VRM bone, robot link it follows, [from, to] robot links giving its rest direction.
// Listed parents-first. "spine" takes half of the waist rotation, "chest" all of it.
const SIDE = (s) => {
  const side = s === "l" ? "left" : "right";
  const L = (n) => `${side}_${n}_link`;
  const V = (n) => side + n;
  return [
    [V("UpperLeg"), L("hip_yaw"), [L("hip_yaw"), L("knee")], "hips"],
    [V("LowerLeg"), L("knee"), [L("knee"), L("ankle_roll")], V("UpperLeg")],
    [V("Foot"), L("ankle_roll"), null, V("LowerLeg")],
    [V("UpperArm"), L("shoulder_yaw"), [L("shoulder_yaw"), L("elbow")], "chest"],
    [V("LowerArm"), L("elbow"), [L("elbow"), L("wrist_roll")], V("UpperArm")],
    [V("Hand"), L("wrist_yaw"), [L("wrist_roll"), L("wrist_yaw")], V("LowerArm")],
  ];
};
const MAP = [
  ["hips", "pelvis", null, null],
  ["spine", ["pelvis", "torso_link"], null, "hips"],
  ["chest", "torso_link", null, "spine"],
  ...SIDE("l"),
  ...SIDE("r"),
];
// Child bone used to measure each VRM bone's rest direction.
const VRM_CHILD = {
  leftUpperLeg: "leftLowerLeg", leftLowerLeg: "leftFoot",
  rightUpperLeg: "rightLowerLeg", rightLowerLeg: "rightFoot",
  leftUpperArm: "leftLowerArm", leftLowerArm: "leftHand", leftHand: "leftMiddleProximal",
  rightUpperArm: "rightLowerArm", rightLowerArm: "rightHand", rightHand: "rightMiddleProximal",
};
const FINGERS = ["Index", "Middle", "Ring", "Little"];

const _q = new THREE.Quaternion();
const _q2 = new THREE.Quaternion();
const _v = new THREE.Vector3();

export class VrmAvatar {
  // source: URL of a .vrm file, or its bytes (ArrayBuffer / Uint8Array).
  static async load(source, sim, view) {
    const bytes = typeof source === "string" ? await fetchBytes(source) : new Uint8Array(source);
    const loader = new GLTFLoader();
    loader.register((parser) => new VRMLoaderPlugin(parser));
    const buffer = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
    const gltf = await loader.parseAsync(buffer, "");
    const vrm = gltf.userData.vrm;
    if (!vrm) throw new Error("This file has no VRM data (is it a .vrm?)");
    return new VrmAvatar(vrm, gltf, sim, view);
  }

  constructor(vrm, gltf, sim, view) {
    this.vrm = vrm;
    this.sim = sim;
    this.view = view;
    if (vrm.meta?.metaVersion === "0") VRMUtils.rotateVRM0(vrm); // VRM 0.x faces -Z
    VRMUtils.removeUnnecessaryVertices?.(gltf.scene);
    VRMUtils.combineSkeletons?.(gltf.scene);
    vrm.scene.traverse((o) => {
      if (o.isMesh) {
        o.frustumCulled = false;
        o.castShadow = true;
      }
    });

    // The avatar's frame inside the three.js scene: +Z (its forward) along robot +X.
    // B maps MuJoCo world vectors/rotations (Z-up) into the avatar's frame.
    const S = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);
    const A = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
    this.B = S.clone().invert().multiply(A);
    this.Binv = this.B.clone().invert();
    vrm.scene.quaternion.copy(S);
    view.scene.add(vrm.scene);

    const h = vrm.humanoid;
    h.resetNormalizedPose?.();
    vrm.scene.updateMatrixWorld(true);
    this.node = (name) => h.getNormalizedBoneNode(name);
    const restPos = (name) => {
      const n = h.getNormalizedBoneNode(name);
      return n && vrm.scene.worldToLocal(n.getWorldPosition(new THREE.Vector3()));
    };

    // --- robot zero pose (all joints at 0), from the model's body tree.
    const { model } = sim;
    const nb = model.nbody;
    const q0 = [], p0 = [];
    for (let b = 0; b < nb; b++) {
      const bq = model.body_quat, bp = model.body_pos;
      const lq = new THREE.Quaternion(bq[4 * b + 1], bq[4 * b + 2], bq[4 * b + 3], bq[4 * b]);
      const lp = new THREE.Vector3(bp[3 * b], bp[3 * b + 1], bp[3 * b + 2]);
      if (b === 0) { q0.push(new THREE.Quaternion()); p0.push(new THREE.Vector3()); continue; }
      const par = model.body_parentid[b];
      q0.push(q0[par].clone().multiply(lq));
      p0.push(p0[par].clone().add(lp.applyQuaternion(q0[par])));
    }
    const bodyId = (name) => {
      const i = sim.bodyNames.indexOf(name);
      if (i < 0) throw new Error(`Robot has no link "${name}"`);
      return i;
    };
    const pelvis = bodyId(sim.cfg.root_body ?? "pelvis");
    this.pelvis = pelvis;
    this.pelvisRest = p0[pelvis].clone();

    // Scale the avatar so its hips sit at the robot's pelvis height.
    const hipsRest = restPos("hips");
    this.scale = this.pelvisRest.z / hipsRest.y;
    vrm.scene.scale.setScalar(this.scale);
    this.hipsRest = h.getNormalizedBoneNode("hips").position.clone();

    // --- calibration, parents first.
    this.bones = [];
    const C = { hips: new THREE.Quaternion() };
    for (const [bone, link, dir, parent] of MAP) {
      const node = h.getNormalizedBoneNode(bone);
      if (!node) continue;
      const par = parent && (C[parent] ? parent : parent === "chest" ? "spine" : null);
      const c = par ? C[par].clone() : new THREE.Quaternion();
      const child = VRM_CHILD[bone];
      if (dir && child && restPos(child)) {
        const from = restPos(child).sub(restPos(bone)).normalize().applyQuaternion(c);
        const to = p0[bodyId(dir[1])].clone().sub(p0[bodyId(dir[0])]).applyQuaternion(this.B).normalize();
        c.premultiply(new THREE.Quaternion().setFromUnitVectors(from, to));
      }
      C[bone] = c;
      const links = (Array.isArray(link) ? link : [link]).map(bodyId);
      this.bones.push({
        bone, node, parent: par, calib: c,
        links, restInv: links.map((i) => q0[i].clone().invert()),
        world: new THREE.Quaternion(),
      });
    }
    this.byName = Object.fromEntries(this.bones.map((b) => [b.bone, b]));

    // A relaxed hand: curl the fingers a little (they're straight in the T-pose).
    for (const side of ["left", "right"]) {
      const sign = side === "left" ? -1 : 1;
      for (const f of FINGERS)
        ["Proximal", "Intermediate", "Distal"].forEach((seg, k) =>
          this.node(side + f + seg)?.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), sign * (0.25 + 0.15 * k)));
      this.node(side + "ThumbProximal")?.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), -sign * 0.3);
    }

    this.blinkAt = 2;
    this.time = 0;
    this.update(0);
    vrm.springBoneManager?.reset?.();
  }

  // Robot link rotation since its zero pose, in the avatar's frame.
  linkDelta(i, k, out) {
    const xq = this.sim.data.xquat;
    const id = this.bones[i].links[k];
    out.set(xq[4 * id + 1], xq[4 * id + 2], xq[4 * id + 3], xq[4 * id]).multiply(this.bones[i].restInv[k]);
    return out.premultiply(this.B).multiply(this.Binv);
  }

  update(dt) {
    const { bones } = this;
    for (let i = 0; i < bones.length; i++) {
      const b = bones[i];
      this.linkDelta(i, 0, b.world);
      if (b.links.length > 1) b.world.slerp(this.linkDelta(i, 1, _q), 0.5);
      b.world.multiply(b.calib);
      // local = parentWorld^-1 * world (bones in between keep their identity rest).
      const pw = b.parent ? this.byName[b.parent].world : null;
      b.node.quaternion.copy(pw ? _q2.copy(pw).invert().multiply(b.world) : b.world);
    }

    // Hips follow the pelvis (avatar units are scaled, so divide by the scale).
    const xp = this.sim.data.xpos, p = this.pelvis;
    _v.set(xp[3 * p], xp[3 * p + 1], xp[3 * p + 2]).sub(this.pelvisRest).applyQuaternion(this.B).divideScalar(this.scale);
    this.byName.hips.node.position.copy(this.hipsRest).add(_v);

    // Blink now and then.
    this.time += dt;
    const em = this.vrm.expressionManager;
    if (em) {
      const t = this.time - this.blinkAt;
      em.setValue("blink", t > 0 && t < 0.15 ? Math.sin((t / 0.15) * Math.PI) : 0);
      if (t >= 0.15) this.blinkAt = this.time + 2 + Math.random() * 4;
    }
    this.vrm.update(dt);
  }

  // Call after the robot is teleported (reset), so hair and clothes don't fly.
  resetSprings() {
    this.update(0);
    this.vrm.springBoneManager?.reset?.();
  }

  dispose() {
    this.view.scene.remove(this.vrm.scene);
    VRMUtils.deepDispose(this.vrm.scene);
  }
}

// Robot look: "solid", "ghost" (see-through) or "hidden". Hidden meshes stay
// pickable, so dragging the avatar still pulls the robot underneath.
export function setRobotLook(view, look) {
  const ghost = (view._ghostMaterial ??= new THREE.MeshStandardMaterial({
    color: 0x4c6ef5, transparent: true, opacity: 0.22, depthWrite: false,
  }));
  const hidden = (view._hiddenMaterial ??= new THREE.MeshBasicMaterial({ visible: false }));
  for (const { mesh } of view.geoms) {
    mesh.userData.material ??= mesh.material;
    mesh.material = look === "ghost" ? ghost : look === "hidden" ? hidden : mesh.userData.material;
    mesh.castShadow = look === "solid";
  }
}
