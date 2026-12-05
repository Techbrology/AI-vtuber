import * as THREE from "three";
import { RobotSim } from "./sim.js";
import { RobotView } from "./renderer.js";
import { fetchJson } from "./assets.js";

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
// ?robot=<folder with config.json>
const ROBOTS = {
  "robot/robots/g1_29/": "Full-body G1 (walk + dances)",
  "robot/robots/g1/": "Legs-only G1 (original)",
};
const robotUrl = params.get("robot") ?? "robot/robots/g1_29/";
// vrm.html sets data-avatar="<file.vrm>" on <body>; ?avatar=<url> overrides it.
const avatarUrl = params.get("avatar") ?? document.body.dataset.avatar;

const loading = $("loading");
const setStatus = (s) => (loading.textContent = s);

try {
  await main();
} catch (err) {
  console.error(err);
  loading.classList.add("error");
  loading.textContent =
    "Failed to start:\n\n" + (err?.stack || err) +
    "\n\nIf you opened robot.html directly from disk, open robot-standalone.html instead,\n" +
    "or serve the folder over http (GitHub Pages, or any static file server).";
}

async function main() {
  const sim = await RobotSim.load(robotUrl, { onStatus: setStatus });
  const view = new RobotView($("app"));
  view.setModel(sim);
  view.sync(sim);
  const avatarApi = avatarUrl ? await setupAvatar(sim, view) : null;
  loading.remove();
  $("robot-name").textContent = sim.cfg.name;

  window.robotApp = { sim, view, THREE, get avatar() { return avatarApi?.avatar; } };

  // Changes to the simulation (policy switch, reset) run between control steps,
  // never while a policy step is awaiting the network.
  const pending = [];
  const enqueue = (fn) => new Promise((resolve, reject) => pending.push({ fn, resolve, reject }));

  // -------------------------------------------------------------- other robot link
  const other = Object.keys(ROBOTS).find((u) => u !== robotUrl);
  if (other) {
    $("other-robot").textContent = "Switch to: " + ROBOTS[other];
    $("other-robot").href = "?robot=" + encodeURIComponent(other);
  } else $("other-robot").remove();

  // ------------------------------------------------------------------ moves panel
  const moveList = $("move-list");
  const buttons = new Map();
  const specs = await Promise.all(
    sim.policyNames.map((n) =>
      fetchJson(new URL(`policies/${n}/policy.json`, sim.baseUrl)).catch((e) => {
        console.error(e);
        $("move-desc").textContent = `Couldn't load move "${n}": ${e.message}`;
        return null;
      })
    )
  );
  sim.policyNames.forEach((name, i) => {
    const spec = specs[i];
    if (!spec) return;
    const b = document.createElement("button");
    const secs = spec.motion?.source === "onnx" ? spec.motion.frames * spec.step_dt
      : spec.motion ? (spec.motion.end - (spec.motion.start ?? 0)) : null;
    b.innerHTML = `<span>${i + 1}. ${spec.name}</span><small>${secs ? Math.round(secs) + " s" : "steer"}</small>`;
    b.title = [spec.description, spec.source].filter(Boolean).join("\n");
    b.onclick = () => selectMove(name);
    moveList.appendChild(b);
    buttons.set(name, { b, spec });
  });

  async function selectMove(name) {
    const entry = buttons.get(name);
    if (!entry) return;
    entry.b.classList.add("loading");
    try {
      await sim.loadPolicy(name); // download + compile outside the sim loop
      if ((await sim.loadPolicy(name)).isLocomotion) sim.command.fill(0);
      await enqueue(() => sim.setPolicy(name));
    } catch (e) {
      console.error(e);
      $("move-desc").textContent = `Couldn't load ${entry.spec.name}: ${e.message}`;
    } finally {
      entry.b.classList.remove("loading");
    }
  }

  sim.onPolicyChange = (name, ctrl) => {
    for (const [n, { b }] of buttons) b.classList.toggle("on", n === name);
    $("move-desc").textContent = ctrl.spec.description ?? "";
    const steer = ctrl.isLocomotion;
    sliders.forEach((el) => (el.disabled = !steer));
  };

  // ---------------------------------------------------------------- command UI
  const cmdCfg = sim.cfg.command ?? { min: [-1, -0.5, -1], max: [1, 0.5, 1] };
  const sliders = ["vx", "vy", "wz"].map((id, k) => {
    const el = $(id);
    el.min = cmdCfg.min[k];
    el.max = cmdCfg.max[k];
    el.value = 0;
    return el;
  });
  const outputs = {};
  for (const el of document.querySelectorAll("input[type=range]")) {
    const out = document.querySelector(`output[for=${el.id}]`);
    outputs[el.id] = out;
    const show = () => (out.textContent = Number(el.value).toFixed(2));
    el.addEventListener("input", show);
    show();
  }
  const setSliders = (vals) =>
    sliders.forEach((el, k) => {
      el.value = vals[k];
      outputs[el.id].textContent = Number(el.value).toFixed(2);
    });
  sim.onPolicyChange(sim.controllerName, sim.controller);
  setupClips(sim, enqueue);

  const keys = new Set();
  const moveKeys = {
    KeyW: [0, 1], ArrowUp: [0, 1], KeyS: [0, -1], ArrowDown: [0, -1],
    KeyA: [1, 1], KeyD: [1, -1], KeyQ: [2, 1], ArrowLeft: [2, 1], KeyE: [2, -1], ArrowRight: [2, -1],
  };
  let paused = false;
  const pauseBtn = $("pause");
  const togglePause = () => {
    paused = !paused;
    pauseBtn.classList.toggle("on", paused);
    pauseBtn.textContent = paused ? "Resume" : "Pause";
  };
  const stop = () => {
    setSliders([0, 0, 0]);
    sim.command.fill(0);
  };
  const reset = () => enqueue(resetNow);

  window.addEventListener("keydown", (e) => {
    if (e.target instanceof HTMLInputElement && e.target.type !== "checkbox" && !moveKeys[e.code]) return;
    if (moveKeys[e.code]) {
      keys.add(e.code);
      e.preventDefault();
    } else if (e.code === "Space") { stop(); e.preventDefault(); }
    else if (e.code === "KeyR") reset();
    else if (e.code === "KeyP") sim.push();
    else if (e.code === "Period") togglePause();
    else if (/^Digit[1-9]$/.test(e.code)) {
      const name = sim.policyNames[Number(e.code.slice(5)) - 1];
      if (name) selectMove(name);
    }
  });
  window.addEventListener("keyup", (e) => keys.delete(e.code));
  window.addEventListener("blur", () => keys.clear());

  $("stop").onclick = stop;
  $("push").onclick = () => sim.push();
  $("reset").onclick = reset;
  pauseBtn.onclick = togglePause;
  $("follow").onchange = (e) => {
    view.follow = e.target.checked;
    view._lastFollow = null;
  };

  // Ramp the command toward its target so key presses feel smooth.
  function updateCommand(dt) {
    const target = sliders.map((el) => Number(el.value));
    if (keys.size) {
      const k = [0, 0, 0];
      for (const code of keys) {
        const m = moveKeys[code];
        if (m) k[m[0]] += m[1];
      }
      for (let i = 0; i < 3; i++) {
        if (k[i] > 0) target[i] = cmdCfg.max[i] * 0.8;
        else if (k[i] < 0) target[i] = cmdCfg.min[i] * 0.8;
        else target[i] = 0;
      }
    }
    const rate = [1.2, 1.2, 2.5]; // units per second
    for (let i = 0; i < 3; i++) {
      const d = target[i] - sim.command[i];
      sim.command[i] += Math.sign(d) * Math.min(Math.abs(d), rate[i] * dt);
    }
  }

  // ------------------------------------------------------------- drag to pull
  const raycaster = new THREE.Raycaster();
  const ndc = new THREE.Vector2();
  const dragPlane = new THREE.Plane();
  const canvas = view.renderer.domElement;
  const springLine = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
    new THREE.LineBasicMaterial({ color: 0xe8590c })
  );
  const springTip = new THREE.Mesh(new THREE.SphereGeometry(0.02, 12, 8), new THREE.MeshBasicMaterial({ color: 0xe8590c }));
  springLine.visible = springTip.visible = false;
  springLine.frustumCulled = false;
  view.scene.add(springLine, springTip);

  const setRay = (e) => {
    const r = canvas.getBoundingClientRect();
    ndc.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    raycaster.setFromCamera(ndc, view.camera);
  };

  canvas.addEventListener("pointerdown", (e) => {
    if (e.button !== 0) return;
    setRay(e);
    const hit = raycaster.intersectObjects(view.geoms.map((g) => g.mesh), false)[0];
    if (!hit) return;
    const body = hit.object.userData.body;
    const p = view.toMujoco(hit.point);
    sim.perturb = { body, localPoint: sim.bodyPointLocal(body, p), target: p, prev: null };
    dragPlane.setFromNormalAndCoplanarPoint(view.camera.getWorldDirection(new THREE.Vector3()).negate(), hit.point);
    view.controls.enabled = false;
    canvas.setPointerCapture(e.pointerId);
    e.stopPropagation();
  }, { capture: true });

  canvas.addEventListener("pointermove", (e) => {
    if (!sim.perturb) return;
    setRay(e);
    const q = new THREE.Vector3();
    if (raycaster.ray.intersectPlane(dragPlane, q)) {
      q.y = Math.max(q.y, 0.02);
      sim.perturb.target = view.toMujoco(q);
    }
  });

  const endDrag = () => {
    if (!sim.perturb) return;
    sim.perturb = null;
    view.controls.enabled = true;
  };
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);

  function updateSpringVisual() {
    const g = sim.perturb;
    springLine.visible = springTip.visible = !!g;
    if (!g) return;
    const a = view.toThree(sim.bodyPointWorld(g.body, g.localPoint));
    const b = view.toThree(g.target);
    springLine.geometry.setFromPoints([a, b]);
    springTip.position.copy(b);
  }

  // ------------------------------------------------------------------ main loop
  let last = performance.now();
  let budget = 0;
  let fallenSince = null;
  let frames = 0, fps = 0, fpsT = last, rtf = 0, simAtFps = sim.time;
  let inferMs = 0;
  const stats = $("stats");
  const fallenEl = $("fallen");
  const speedEl = $("speed");
  const progressBar = $("move-progress").firstElementChild;

  async function frame(now) {
    try {
      await tick(now);
    } catch (e) {
      console.error(e);
    } finally {
      requestAnimationFrame(frame);
    }
  }

  async function tick(now) {
    const dt = Math.min((now - last) / 1000, 0.1);
    last = now;

    while (pending.length) {
      const { fn, resolve, reject } = pending.shift();
      try { resolve(await fn()); } catch (e) { reject(e); }
    }

    if (!paused) {
      updateCommand(dt);
      budget += dt * Number(speedEl.value);
      let steps = 0;
      while (budget >= sim.controller.spec.step_dt && steps < 8) {
        budget -= sim.controller.spec.step_dt;
        await sim.controlStep();
        steps++;
      }
      if (steps === 8) budget = 0; // can't keep up: drop time rather than spiral

      if (sim.hasFallen()) {
        fallenSince ??= sim.time;
        if ($("autoreset").checked && sim.time - fallenSince > 1.5) await resetNow();
      } else fallenSince = null;
    }
    fallenEl.style.display = fallenSince !== null && !$("autoreset").checked ? "block" : "none";

    view.sync(sim);
    avatarApi?.avatar?.update(dt);
    updateSpringVisual();
    view.render();

    const ctrl = sim.controller;
    progressBar.style.width = `${(ctrl.progress * 100).toFixed(1)}%`;
    inferMs = 0.9 * inferMs + 0.1 * (ctrl.inferenceMs ?? 0);
    frames++;
    if (now - fpsT > 500) {
      fps = (frames * 1000) / (now - fpsT);
      rtf = (sim.time - simAtFps) / ((now - fpsT) / 1000);
      frames = 0;
      fpsT = now;
      simAtFps = sim.time;
    }
    const [x, y, z] = sim.rootPosition();
    const c = sim.command;
    stats.textContent =
      `sim time   ${sim.time.toFixed(1)} s  (${rtf.toFixed(2)}× real time)\n` +
      `render     ${fps.toFixed(0)} fps\n` +
      `policy     ${ctrl.name} (${ctrl.runner.kind}), ${inferMs.toFixed(2)} ms @ ${(1 / ctrl.spec.step_dt).toFixed(0)} Hz\n` +
      (ctrl.motion
        ? `motion     ${(ctrl.step * ctrl.spec.step_dt).toFixed(1)} / ${(ctrl.motionSteps * ctrl.spec.step_dt).toFixed(1)} s\n`
        : `command    vx ${c[0].toFixed(2)}  vy ${c[1].toFixed(2)}  wz ${c[2].toFixed(2)}\n`) +
      `root       x ${x.toFixed(2)}  y ${y.toFixed(2)}  h ${z.toFixed(2)} m`;
  }

  async function resetNow() {
    await sim.reset();
    avatarApi?.avatar?.resetSprings();
    stop();
    view._lastFollow = null;
    fallenSince = null;
  }

  requestAnimationFrame(frame);
}

// ------------------------------------------------------------------ motion clips
// Play any G1 motion clip: exactly (no physics) or with the physics tracker.
// A G1 .csv dropped on the page is played the same way.
async function setupClips(sim, enqueue) {
  const sel = $("clip-select"), mode = $("clip-mode"), play = $("clip-play"), status = $("clip-status");
  if (!sel) return;
  let cfg;
  try {
    cfg = await fetchJson(new URL("clips.json", sim.baseUrl));
  } catch {
    $("clips").style.display = "none";
    return;
  }
  const entries = [];
  for (const g of cfg.groups) {
    const og = document.createElement("optgroup");
    og.label = g.label;
    for (const c of g.clips) {
      const o = document.createElement("option");
      o.value = entries.length;
      o.textContent = c.name;
      og.appendChild(o);
      entries.push({ ...c, url: new URL(c.url, sim.baseUrl).href });
    }
    sel.appendChild(og);
  }
  const clipsMod = import("./clips.js");
  const cache = new Map();

  async function run(entry) {
    play.disabled = true;
    const physics = mode.value === "physics";
    status.textContent = `Loading ${entry.name}…`;
    try {
      const { loadClip, ClipPlayer, TrackerController } = await clipsMod;
      const key = entry.bytes ? null : entry.url;
      let clip = key && cache.get(key);
      if (!clip) {
        clip = await loadClip(sim, entry);
        if (key) cache.set(key, clip);
      }
      if (physics) status.textContent = "Loading the motion tracker (23 MB, once)…";
      const ctrl = physics
        ? await TrackerController.create(sim, clip, new URL(cfg.tracker, sim.baseUrl).href)
        : new ClipPlayer(sim, clip);
      await enqueue(() => sim.playClip(ctrl));
      status.textContent = `${entry.name} · ${clip.seconds.toFixed(1)} s · ${physics ? "physics" : "exact"}`;
    } catch (e) {
      console.error(e);
      status.textContent = `Couldn't play ${entry.name}: ${e.message}`;
    } finally {
      play.disabled = false;
    }
  }
  play.onclick = () => run(entries[sel.value]);

  window.addEventListener("dragover", (e) => e.preventDefault());
  window.addEventListener("drop", async (e) => {
    const file = e.dataTransfer?.files?.[0];
    if (!file || !/\.csv$/i.test(file.name)) return;
    e.preventDefault();
    const fps = Number(prompt(`Frames per second of ${file.name}?`, "30")) || 30;
    run({ name: file.name, bytes: new Uint8Array(await file.arrayBuffer()), fps });
  });
}

// ------------------------------------------------------------------ VRM avatar
// Loads the avatar, wires up its panel (robot look, avatar on/off) and lets a .vrm file
// be dropped onto the page to swap avatars.
async function setupAvatar(sim, view) {
  setStatus("Loading avatar…");
  const { VrmAvatar, setRobotLook } = await import("./vrm-overlay.js");
  const api = { avatar: await VrmAvatar.load(avatarUrl, sim, view) };
  const look = $("robot-look");
  const applyLook = () => setRobotLook(view, look?.value ?? "hidden");
  if (look) look.onchange = applyLook;
  applyLook();
  const show = $("show-avatar");
  if (show) show.onchange = () => (api.avatar.vrm.scene.visible = show.checked);

  const lookCam = $("look-camera");
  if (lookCam) lookCam.onchange = () => (api.avatar.lookAtCamera = lookCam.checked);

  const status = $("avatar-status");
  window.addEventListener("dragover", (e) => e.preventDefault());
  window.addEventListener("drop", async (e) => {
    e.preventDefault();
    const file = e.dataTransfer?.files?.[0];
    if (!file || !/\.vrm$/i.test(file.name)) return;
    if (status) status.textContent = `Loading ${file.name}…`;
    try {
      const next = await VrmAvatar.load(await file.arrayBuffer(), sim, view);
      api.avatar.dispose();
      api.avatar = next;
      if (show) next.vrm.scene.visible = show.checked;
      if (lookCam) next.lookAtCamera = lookCam.checked;
      if (status) status.textContent = file.name;
    } catch (err) {
      console.error(err);
      if (status) status.textContent = `Couldn't load ${file.name}: ${err.message}`;
    }
  });
  return api;
}
