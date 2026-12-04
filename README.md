# AI-vtuber
its cool

## Robot locomotion in the browser (`robot.html`)

A physically simulated humanoid that walks with a real robotics RL policy, entirely
client-side: no server, no Python, no GPU needed.

- **Physics:** [MuJoCo](https://github.com/google-deepmind/mujoco) 4.1, official WebAssembly build (`@mujoco/mujoco`)
- **Robot:** Unitree G1, 12-DoF legs, from [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym) (BSD-3-Clause). Meshes decimated to ~60k triangles / 3 MB.
- **Brain:** Unitree's pretrained G1 walking policy (`deploy/pre_train/g1/motion.pt`): an LSTM (47→64) plus an MLP (64→32→12), about 31k parameters (125 KB).
  It runs at 50 Hz in plain JavaScript in about 0.1 ms per step. It is also exported to ONNX so other ONNX policies can be swapped in.
- **Rendering:** three.js r170

Total download is about 10 MB, mostly the MuJoCo WASM file (6 MB).

### Run it

Nothing to install, and no backend: physics and AI both run inside the browser.

- **Easiest:** double-click **`robot-standalone.html`**. It's one 5 MB file with the code, physics
  engine, robot and AI model built in. It works offline, straight from disk, and you can copy it
  anywhere or email it.
- **From the source files:** `robot.html` loads the separate files in `robot/`, which browsers only
  allow over http(s). Host the repo on any static host, such as GitHub Pages, or run any local
  static server. It is just a file server; no code runs on it.

After changing anything in `robot/`, rebuild the standalone file:

```
npm install
npm run build:standalone
```

### Controls

| | |
|---|---|
| `W` `S` / ↑ ↓ | walk forward / back |
| `A` `D` | sidestep |
| `Q` `E` / ← → | turn |
| `Space` | stop |
| drag the robot | pull it with a spring (it will try to keep its balance) |
| drag elsewhere / scroll | orbit / zoom |
| `P` | random shove |
| `R` | reset |
| `.` | pause |

The sliders set a steady velocity command; held keys override them.

URL options:
- `?policy=onnx` runs the ONNX version of the policy through onnxruntime-web, loaded from the jsDelivr CDN.
- `?robot=path/to/folder/` loads a different robot folder.

### How it works

Same loop as `unitree_rl_gym/deploy/deploy_mujoco/deploy_mujoco.py`:

1. Every 2 ms physics step: PD control, `torque = kp·(target − q) − kd·q̇` for each leg joint.
2. Every 10th step (50 Hz), the policy reads a 47-number observation and outputs 12 joint
   position offsets, giving `target = default_angle + 0.25·action`.
   The observation is made of body angular velocity, gravity direction, velocity command,
   joint positions and velocities, the last action, and a gait-phase clock.

The browser version was checked against a Python MuJoCo reference run: after 10 s walking at
0.5 m/s, the robot is at x = 4.58 m in the browser and 4.59 m in Python.

### Files

```
robot-standalone.html       generated single-file build (open directly, no server)
robot.html                  page + UI
robot/assets.js             loads files from the embedded bundle, or over fetch()
robot/main.js               app loop, keyboard, drag-to-pull, stats
robot/sim.js                MuJoCo loading (MJCF + meshes → MEMFS), observation builder, PD control
robot/policies.js           policy runners: lstm_mlp / mlp in plain JS, onnx via onnxruntime-web
robot/renderer.js           three.js scene built from the MuJoCo model (any MJCF)
robot/robots/g1/            config.json, scene.xml, g1_12dof.xml, meshes/, policy/
robot/vendor/               three.js r170, MuJoCo WASM 4.1.0
tools/build-standalone.mjs  builds robot-standalone.html (esbuild + gzip/base64 assets)
```

### Using another robot or policy

Make a folder with an MJCF scene and a `config.json` like `robot/robots/g1/config.json`, then
open `robot.html?robot=robot/robots/<name>/`. The config gives:

- the joint order the policy expects, with `kp`, `kd`, `default_angles` and `action_scale`
- the observation layout, as a list of terms: `base_ang_vel`, `base_lin_vel`, `projected_gravity`,
  `command`, `joint_pos_rel`, `joint_vel`, `last_action`, `gait_phase`, each with an optional scale
- the policy:
  - `{"type": "onnx", "model": "policy.onnx"}` for the usual Unitree / IsaacLab export
  - `lstm_mlp` / `mlp` with a raw float32 weights file

### Next: VRM overlay

`window.robotApp.sim` exposes what's needed to drive an avatar:

- `sim.bodyPoses()`: world position and quaternion of every robot link (MuJoCo Z-up)
- `sim.jointAngles()`: joint angles by name

The plan is to load the VRM (`texatan.vrm`) with `@pixiv/three-vrm` next to the robot, then
retarget each frame:

| robot link | VRM bone |
|---|---|
| `pelvis` | `hips` (position + rotation) |
| `*_hip_*` | `leftUpperLeg` / `rightUpperLeg` |
| `*_knee_link` | `leftLowerLeg` / `rightLowerLeg` |
| `*_ankle_*` | `leftFoot` / `rightFoot` |

The VRM's leg lengths should be scaled to the G1 (hip-to-ground ≈ 0.77 m). Arms would keep the
existing procedural idle animation, since this policy only drives the legs.
