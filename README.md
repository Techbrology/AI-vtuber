# AI-vtuber
its cool

## Robot locomotion and dancing in the browser (`robot.html`)

A physically simulated humanoid driven by real robotics RL policies, entirely client-side:
no server, no Python, no GPU needed.

- **Physics:** [MuJoCo](https://github.com/google-deepmind/mujoco) 4.1, official WebAssembly build (`@mujoco/mujoco`)
- **Robot:** Unitree G1, full body (29 joints), from [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco). Meshes decimated to 2 MB.
- **Policies** (ONNX, run with onnxruntime-web, about 0.2 ms per step at 50 Hz):

| Move | What it is | Source |
|---|---|---|
| Walk | steerable walking; stands still when you stop, and steps to catch itself when pushed | [holosoma](https://github.com/amazon-far/holosoma) (Amazon FAR) |
| Walk (Unitree) | Unitree's walking policy; keeps stepping in place when stopped | Unitree `unitree_rl_lab` |
| Walk (natural) | straighter legs, quicker and lighter steps, accurate speed; stands still when you stop | Unitree `unitree_rl_mjlab` (found via [center-of-mass](https://github.com/dundysm/center-of-mass)) |

Pick either walk in the Moves panel; after a dance or clip the robot goes back to the walk you picked last.
| Waltz, Violin, Jump, Long dance (2 min) | motion-capture clips tracked by RL ([BeyondMimic](https://github.com/HybridRobotics/whole_body_tracking)) | [RoboJuDo](https://github.com/HansZ8/RoboJuDo) |
| Dance 102, Gangnam Style | motion-capture dances tracked by RL | Unitree `unitree_rl_lab` |

  Pick a move and the robot switches policy on the spot. When a dance ends it goes back to
  walking. Every move was checked in Python MuJoCo and in the browser: each finishes without
  falling, and the robot stays within about 4 to 6° per joint of the motion-capture pose.
- **Original legs-only G1** (Unitree's `unitree_rl_gym` LSTM walking policy, run in plain JS) is
  still available via the link in the Moves panel, or `?robot=robot/robots/g1/`.
- **Rendering:** three.js r170

Sources and licenses are listed in `robot/robots/g1_29/NOTICE.md`.

### Run it

Nothing to install, and no backend: physics and AI both run inside the browser.

- **Easiest:** double-click **`robot-standalone.html`**. It's one 22 MB file with the code, physics
  engine, robots and policies built in. It works offline, straight from disk, and you can copy it
  anywhere. It leaves out the 7 MB "Long dance" to save space.
- **From the source files:** `robot.html` loads the separate files in `robot/`, which browsers only
  allow over http(s). Host the repo on any static host, such as GitHub Pages, or run any local
  static server. It is just a file server; no code runs on it.

After changing anything in `robot/`, run the build. It re-stamps `robot.html` with a version, so
browsers never mix cached old files with new ones, and it rebuilds the standalone file:

```
npm install
npm run build
```

### Controls

| | |
|---|---|
| `W` `S` / ↑ ↓ | walk forward / back |
| `A` `D` | sidestep |
| `Q` `E` / ← → | turn |
| `Space` | stop |
| drag the robot | pull it with a spring (it will try to keep its balance) |
| drag elsewhere / scroll | orbit around the character / zoom (the camera follows it, and swings back to it on reset) |
| `1`–`9` / Moves panel | switch move (walk, waltz, violin, dances, jump) |
| Clips panel | play a test motion clip (see below) |
| `P` | random shove |
| `R` | reset |
| `.` | pause |

The sliders set a steady velocity command; held keys override them.

URL options:
- `?policy=onnx` runs the ONNX version of the policy through onnxruntime-web, loaded from the jsDelivr CDN.
- `?robot=path/to/folder/` loads a different robot folder.

### Clips (test motions)

The Clips panel under Moves plays motion clips without a policy trained for each one:

- **Exact** writes the clip's pose into the robot every frame, with no physics. It never falls, so
  it is the best way to check how an avatar looks in a motion. At the end the robot is stood up
  where it stopped and goes back to walking.
- **Physics** has a general motion tracker (ProtoMotions' G1 tracker, `robot/robots/g1_29/tracker/`)
  follow the clip with full physics. Walks, runs and many dances work; fast fights, jumps and
  falls usually knock it over.

The list (`robot/robots/g1_29/clips.json`) has the two full-length Unitree dances plus 40 LAFAN1
clips (dance, fight, jump, run, walk, fall and get up). LAFAN1 is CC BY-NC-ND, so those clips are
downloaded from Hugging Face when played instead of being stored here. Dropping any G1 `.csv` clip
on the page plays it too: one row per frame of root xyz, root quaternion xyzw, then the 29 joint
angles in model order.

The single-file build leaves out the 23 MB tracker, so there only Exact works.

### How it works

Each move is a policy folder with a `policy.json`:

- joint order, PD gains and default pose
- action scale
- the observation layout: which terms, their scales, and how many past steps each keeps
- optionally, a motion clip to track

Every physics step applies PD torques toward the policy's joint targets. Every 20 ms the policy reads
the robot's state and outputs new targets. This is the same loop Unitree's own deploy code runs on
the real robot.

Dance policies also see the motion-capture reference for the current moment. Unitree's dances read
it from a CSV file; the BeyondMimic policies carry the whole clip inside the ONNX file and return
the reference pose for a given time step.

### Files

```
robot-standalone.html       generated single-file build (open directly, no server)
robot.html                  page + UI
robot/main.js               app loop, Moves panel, keyboard, drag-to-pull, stats
robot/sim.js                MuJoCo loading (MJCF + meshes -> MEMFS), physics, policy switching
robot/controller.js         generic policy controller: observations, history, motion clips, PD
robot/policies.js           network runners: ONNX (onnxruntime-web) and plain-JS LSTM/MLP
robot/quat.js               quaternion helpers
robot/vrm-overlay.js        VRM avatar retargeting (vrm.html)
robot/clips.js              motion clips: CSV loading, exact playback, physics tracker
vrm.html                    page: VRM avatar on the simulated robot
robot/renderer.js           three.js scene built from the MuJoCo model (any MJCF)
robot/assets.js             loads files from the embedded bundle, or over fetch()
robot/robots/g1_29/         full-body G1: config.json, MJCF, meshes, policies/<move>/
robot/robots/g1/            legs-only G1 (original)
robot/vendor/               three.js r170, MuJoCo WASM 4.1.0, onnxruntime-web 1.31.1
tools/build-standalone.mjs  builds robot-standalone.html (esbuild + gzip/base64 assets)
```

### Adding a move or a robot

Add `robot/robots/<robot>/policies/<move>/` with the ONNX file and a `policy.json`, copying one of
the existing ones, then list the move in that robot's `config.json`.

Observation terms you can use:

- `base_ang_vel`, `base_lin_vel`, `projected_gravity`
- `velocity_command`, or `command_lin_vel` + `command_ang_vel` (holosoma)
- `joint_pos_rel`, `joint_vel`, `last_action`, `gait_phase` (`period`; `still_zero` sends a zero clock below that command size, as mjlab policies expect), `foot_phase_sin` / `foot_phase_cos` (holosoma's per-foot gait clock, set from `foot_phase.period`; both feet share a phase at zero command, which means "stand still")
- `motion_command`, `motion_anchor_pos_b`, `motion_anchor_ori_b`

Each term takes an optional `scale` and `history`. Policies exported by IsaacLab, `unitree_rl_lab`
or BeyondMimic map onto these directly.

`stance` (used by `walk`): while standing, if the feet have slid or been dragged too wide, too narrow
or staggered, the robot takes a couple of seconds of steps in place to get them back under itself.
`avatar_stand_tall` sets how much vrm.html straightens the avatar's knees for that walk.

`arm_swing` (used by `walk`): the holosoma walk policy holds the arms still, so the controller
swings them itself, opposite the legs, with a slow breathing motion when standing. It only changes
the arm joint targets, and the policy keeps balancing. Keys: `gain`, `shoulder_pitch`,
`shoulder_roll`, `elbow`, `elbow_forward`, `breathe`, `smooth`.

## VRM avatar driven by the robot (`vrm.html`)

Same simulation and moves as `robot.html`, but you see `texatan.vrm` instead of the robot. Every
frame, each robot link's rotation is copied onto the matching VRM bone (`robot/vrm-overlay.js`,
using [`@pixiv/three-vrm`](https://github.com/pixiv/three-vrm) 3.6, MIT):

| robot link | VRM bone |
|---|---|
| `pelvis` | `hips` (position + rotation) |
| `pelvis` / `torso_link` (half-way) | `spine` |
| `torso_link` | `chest` |
| `*_hip_yaw_link`, `*_knee_link`, `*_ankle_roll_link` | upper leg, lower leg, foot |
| `*_shoulder_yaw_link`, `*_elbow_link`, `*_wrist_yaw_link` | upper arm, lower arm, hand |

- A calibration found at load time turns the VRM's T-pose into the robot's zero pose (arms down,
  forearms forward), so any VRM 1.0 or 0.x humanoid works.
- The avatar is scaled to the robot's hip height and its hips follow the pelvis, so it stands
  exactly where the robot does. Hair and clothes use the VRM's spring bones, and it blinks.
- The Avatar panel hides the robot, or shows it see-through or solid underneath.
- Drop any `.vrm` file onto the page to swap avatars, or open `vrm.html?avatar=<url>`.
- Dragging the avatar pulls the (hidden) robot.
