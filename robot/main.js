import * as THREE from "three";
import { RobotSim } from "./sim.js";
import { RobotView } from "./renderer.js";

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
// ?robot=<folder with config.json>   ?policy=onnx  (use the ONNX version of the policy)
const robotUrl = params.get("robot") ?? "robot/robots/g1/";

const loading = $("loading");
const setStatus = (s) => (loading.textContent = s);

try {
  await main();
} catch (err) {
  console.error(err);
  loading.classList.add("error");
  loading.textContent =
    "Failed to start:\n\n" + (err?.stack || err) +
    "\n\nIf you opened this file directly, serve the folder instead, e.g.\n  python -m http.server 8000\nthen open http://localhost:8000/robot.html";
}

async function main() {
  const sim = await RobotSim.load(robotUrl, {
    onStatus: setStatus,
    policyOverride: params.get("policy"),
  });
  const view = new RobotView($("app"));
  view.setModel(sim);
  view.sync(sim);
  loading.remove();
  $("robot-name").textContent = sim.cfg.name;

  window.robotApp = { sim, view, THREE }; // handy for debugging / future VRM retargeting

  // ---------------------------------------------------------------- command UI
  const cmdCfg = sim.cfg.command ?? { min: [-1, -0.5, -1], max: [1, 0.5, 1] };
  const sliders = ["vx", "vy", "wz"].map((id, k) => {
    const el = $(id);
    el.min = cmdCfg.min[k];
    el.max = cmdCfg.max[k];
    el.value = sim.command[k];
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
  const reset = () => {
    sim.reset();
    stop();
    view._lastFollow = null;
    fallenSince = null;
  };

  window.addEventListener("keydown", (e) => {
    if (e.target instanceof HTMLInputElement && e.target.type !== "checkbox" && !moveKeys[e.code]) return;
    if (moveKeys[e.code]) {
      keys.add(e.code);
      e.preventDefault();
    } else if (e.code === "Space") { stop(); e.preventDefault(); }
    else if (e.code === "KeyR") reset();
    else if (e.code === "KeyP") sim.push();
    else if (e.code === "Period") togglePause();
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
  const controlPeriod = sim.cfg.sim_dt * sim.cfg.control_decimation;
  let last = performance.now();
  let budget = 0;
  let fallenSince = null;
  let frames = 0, fps = 0, fpsT = last, rtf = 0, simAtFps = sim.time;
  const stats = $("stats");
  const fallenEl = $("fallen");
  const speedEl = $("speed");

  async function frame(now) {
    const dt = Math.min((now - last) / 1000, 0.1);
    last = now;

    if (!paused) {
      updateCommand(dt);
      budget += dt * Number(speedEl.value);
      let steps = 0;
      while (budget >= controlPeriod && steps < 8) {
        await sim.controlStep();
        budget -= controlPeriod;
        steps++;
      }
      if (steps === 8) budget = 0; // can't keep up: drop time rather than spiral

      if (sim.hasFallen()) {
        fallenSince ??= sim.time;
        if ($("autoreset").checked && sim.time - fallenSince > 1.5) reset();
      } else fallenSince = null;
    }
    fallenEl.style.display = fallenSince !== null && !$("autoreset").checked ? "block" : "none";

    view.sync(sim);
    updateSpringVisual();
    view.render();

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
      `policy     ${sim.policy.kind}, ${sim.policyMs.toFixed(2)} ms/step @ ${(1 / controlPeriod).toFixed(0)} Hz\n` +
      `command    vx ${c[0].toFixed(2)}  vy ${c[1].toFixed(2)}  wz ${c[2].toFixed(2)}\n` +
      `root       x ${x.toFixed(2)}  y ${y.toFixed(2)}  h ${z.toFixed(2)} m`;

    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}
