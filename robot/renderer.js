// three.js view of a MuJoCo model: one Mesh per visual geom, updated from
// data.geom_xpos / geom_xmat every frame. MuJoCo is Z-up; everything lives under
// `this.world`, which is rotated so that +Z becomes three.js +Y.

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { toCreasedNormals } from "three/addons/utils/BufferGeometryUtils.js";

export class RobotView {
  constructor(container) {
    this.container = container;
    const renderer = (this.renderer = new THREE.WebGLRenderer({ antialias: true }));
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(container.clientWidth, container.clientHeight);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    container.appendChild(renderer.domElement);

    const scene = (this.scene = new THREE.Scene());
    scene.background = new THREE.Color(0x0f1318);
    scene.fog = new THREE.Fog(0x0f1318, 8, 28);

    this.camera = new THREE.PerspectiveCamera(40, container.clientWidth / container.clientHeight, 0.05, 100);
    this.camera.position.set(2.2, 1.3, 2.6);
    this.controls = new OrbitControls(this.camera, renderer.domElement);
    this.controls.target.set(0, 0.6, 0);
    this.controls.enableDamping = true;
    this.controls.enablePan = false; // always orbit around the character
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.minDistance = 0.6;
    this.controls.maxDistance = 12;

    scene.add(new THREE.HemisphereLight(0xffffff, 0x3a4450, 1.4));
    const sun = (this.sun = new THREE.DirectionalLight(0xffffff, 2.2));
    sun.position.set(3, 6, 2);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    const sc = sun.shadow.camera;
    sc.left = sc.bottom = -3;
    sc.right = sc.top = 3;
    sc.near = 0.5;
    sc.far = 20;
    sun.shadow.bias = -0.0005;
    sun.shadow.normalBias = 0.02;
    scene.add(sun, sun.target);

    scene.add(makeGround());

    this.world = new THREE.Group();
    this.world.rotation.x = -Math.PI / 2; // Z-up -> Y-up
    scene.add(this.world);

    this.follow = true;
    this.recenter = false; // set on reset: glide back to the robot even if follow is off
    this.geoms = [];

    window.addEventListener("resize", () => this.resize());
  }

  resize() {
    const w = this.container.clientWidth, h = this.container.clientHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  // Build meshes for a MuJoCo model. Visual geoms are those in groups 1/2; if a model
  // has none, all geoms except planes are shown.
  setModel(sim) {
    const { mj, model } = sim;
    for (const g of this.geoms) this.world.remove(g.mesh);
    this.geoms = [];

    const T = mj.mjtGeom;
    const types = {
      plane: T.mjGEOM_PLANE.value, sphere: T.mjGEOM_SPHERE.value, capsule: T.mjGEOM_CAPSULE.value,
      ellipsoid: T.mjGEOM_ELLIPSOID.value, cylinder: T.mjGEOM_CYLINDER.value, box: T.mjGEOM_BOX.value,
      mesh: T.mjGEOM_MESH.value,
    };

    let hasVisualGroup = false;
    for (let i = 0; i < model.ngeom; i++) if (model.geom_group[i] === 1 || model.geom_group[i] === 2) hasVisualGroup = true;

    const meshCache = new Map();
    const materialCache = new Map();

    for (let i = 0; i < model.ngeom; i++) {
      const type = model.geom_type[i];
      const group = model.geom_group[i];
      if (type === types.plane) continue; // we draw our own ground
      if (hasVisualGroup ? !(group === 1 || group === 2) : group > 2) continue;
      if (model.geom_bodyid[i] === 0) continue; // static world geometry

      const size = model.geom_size.subarray(3 * i, 3 * i + 3);
      let geometry;
      switch (type) {
        case types.mesh: {
          const id = model.geom_dataid[i];
          if (!meshCache.has(id)) meshCache.set(id, buildMeshGeometry(model, id));
          geometry = meshCache.get(id);
          break;
        }
        case types.sphere:
          geometry = new THREE.SphereGeometry(size[0], 24, 16);
          break;
        case types.ellipsoid:
          geometry = new THREE.SphereGeometry(1, 24, 16).scale(size[0], size[1], size[2]);
          break;
        case types.capsule:
          geometry = new THREE.CapsuleGeometry(size[0], 2 * size[1], 8, 16).rotateX(Math.PI / 2);
          break;
        case types.cylinder:
          geometry = new THREE.CylinderGeometry(size[0], size[0], 2 * size[1], 24).rotateX(Math.PI / 2);
          break;
        case types.box:
          geometry = new THREE.BoxGeometry(2 * size[0], 2 * size[1], 2 * size[2]);
          break;
        default:
          continue;
      }

      const rgba = geomColor(model, i);
      const key = rgba.join(",");
      if (!materialCache.has(key)) {
        const dark = rgba[0] + rgba[1] + rgba[2] < 1.0;
        materialCache.set(
          key,
          new THREE.MeshStandardMaterial({
            color: new THREE.Color(rgba[0], rgba[1], rgba[2]).convertSRGBToLinear(),
            transparent: rgba[3] < 1,
            opacity: rgba[3],
            roughness: dark ? 0.55 : 0.35,
            metalness: dark ? 0.15 : 0.05,
          })
        );
      }
      const mesh = new THREE.Mesh(geometry, materialCache.get(key));
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.matrixAutoUpdate = false;
      mesh.userData.body = model.geom_bodyid[i];
      this.world.add(mesh);
      this.geoms.push({ id: i, mesh });
    }
  }

  // Copy geom poses from MuJoCo data into the three.js meshes.
  sync(sim) {
    const { geom_xpos: p, geom_xmat: R } = sim.data;
    for (const { id, mesh } of this.geoms) {
      const r = 9 * id, t = 3 * id;
      mesh.matrix.set(
        R[r], R[r + 1], R[r + 2], p[t],
        R[r + 3], R[r + 4], R[r + 5], p[t + 1],
        R[r + 6], R[r + 7], R[r + 8], p[t + 2],
        0, 0, 0, 1
      );
    }

    // Camera / shadow follow the robot root (Z-up -> Y-up).
    const [x, y] = sim.rootPosition();
    const root = new THREE.Vector3(x, sim.cfg.camera_target_height ?? 0.6, -y);
    // The camera orbits the character: its pivot glides to the robot (quickly, so it
    // also swings back after a reset) and the camera moves along, keeping the user's
    // angle and zoom. Held still while the user drags the robot, so the grab stays put.
    const now = performance.now();
    const dt = Math.min(0.25, (now - (this._lastFollowTime ?? now)) / 1000);
    this._lastFollowTime = now;
    if ((this.follow || this.recenter) && !sim.perturb) {
      const off = root.clone().sub(this.controls.target);
      if (off.length() < 0.005) this.recenter = false;
      const delta = off.multiplyScalar(1 - Math.exp(-dt * 10));
      this.controls.target.add(delta);
      this.camera.position.add(delta);
    }
    this.sun.position.set(root.x + 3, 6, root.z + 2);
    this.sun.target.position.set(root.x, 0, root.z);
  }

  render() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  // Convert between MuJoCo world coordinates and three.js scene coordinates.
  toThree([x, y, z]) {
    return new THREE.Vector3(x, z, -y);
  }
  toMujoco(v) {
    return [v.x, -v.z, v.y];
  }
}

function geomColor(model, i) {
  const mat = model.geom_matid[i];
  const src = mat >= 0 ? model.mat_rgba.subarray(4 * mat, 4 * mat + 4) : model.geom_rgba.subarray(4 * i, 4 * i + 4);
  return Array.from(src);
}

function buildMeshGeometry(model, id) {
  const vadr = model.mesh_vertadr[id], vnum = model.mesh_vertnum[id];
  const fadr = model.mesh_faceadr[id], fnum = model.mesh_facenum[id];
  const positions = model.mesh_vert.slice(3 * vadr, 3 * (vadr + vnum));
  const faces = model.mesh_face.slice(3 * fadr, 3 * (fadr + fnum));
  let g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(positions), 3));
  g.setIndex(new THREE.BufferAttribute(new Uint32Array(faces), 1));
  g = toCreasedNormals(g, Math.PI / 5);
  g.computeBoundingSphere();
  return g;
}

function makeGround() {
  const size = 512;
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = size;
  const ctx = canvas.getContext("2d");
  ctx.fillStyle = "#1d232b";
  ctx.fillRect(0, 0, size, size);
  ctx.fillStyle = "#181d24";
  ctx.fillRect(0, 0, size / 2, size / 2);
  ctx.fillRect(size / 2, size / 2, size / 2, size / 2);
  ctx.strokeStyle = "rgba(140,160,185,0.18)";
  ctx.lineWidth = 3;
  ctx.strokeRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(60, 60);
  tex.anisotropy = 8;
  tex.colorSpace = THREE.SRGBColorSpace;
  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(120, 120),
    new THREE.MeshStandardMaterial({ map: tex, roughness: 0.9 })
  );
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  ground.name = "ground";
  return ground;
}
