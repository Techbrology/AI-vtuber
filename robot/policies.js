// Network runners. Each runner exposes
//   await runner.run(obs: Float32Array, timeStep?: number) -> { actions, ...other outputs }
//   runner.reset()   clears recurrent state
//
// policy.json selects one:
//   "model": "policy.onnx"                     any ONNX policy, run with onnxruntime-web
//       "onnx": { "state": [["h_in","h_out"]] } optional recurrent state pairs
//   "runner": { "type": "lstm_mlp", ... }      1-layer LSTM + MLP evaluated in plain JS
//   "runner": { "type": "mlp", ... }           MLP evaluated in plain JS
//
// The plain-JS weights file is float32 little-endian, concatenated:
//   [lstm_mlp only] W_ih [4H, In], W_hh [4H, H], b_ih [4H], b_hh [4H]  (PyTorch gate order i, f, g, o)
//   then each MLP layer: W [out, in], b [out]

import { fetchBytes, isEmbedded, versioned } from "./assets.js";

const ORT_WASM = "robot/vendor/onnxruntime/ort-wasm-simd-threaded.wasm";

export async function createRunner(spec, baseUrl) {
  if (spec.runner) {
    if (spec.runner.type === "lstm_mlp" || spec.runner.type === "mlp") return createDenseRunner(spec.runner, baseUrl);
    throw new Error(`Unknown runner type "${spec.runner.type}"`);
  }
  if (spec.model) return createOnnxRunner(spec, baseUrl);
  throw new Error(`${spec.name}: policy.json needs "model" or "runner"`);
}

// ------------------------------------------------------------------ ONNX
let ortPromise = null;
export function loadOrt() {
  ortPromise ??= (async () => {
    const ort = await import("./vendor/onnxruntime/ort.wasm.bundle.min.mjs");
    ort.env.wasm.numThreads = 1; // no cross-origin isolation needed
    ort.env.wasm.proxy = false;
    if (isEmbedded(ORT_WASM)) ort.env.wasm.wasmBinary = await fetchBytes(ORT_WASM);
    else ort.env.wasm.wasmPaths = { wasm: versioned(new URL(ORT_WASM, document.baseURI).href) };
    return ort;
  })();
  return ortPromise;
}

async function createOnnxRunner(spec, baseUrl) {
  const ort = await loadOrt();
  const bytes = await fetchBytes(new URL(spec.model, baseUrl));
  const session = await ort.InferenceSession.create(bytes, { executionProviders: ["wasm"] });
  const statePairs = spec.onnx?.state ?? [];
  const inputs = new Set(session.inputNames);
  const obsName = spec.onnx?.input_name ?? (inputs.has("obs") ? "obs" : session.inputNames[0]);
  const actName = spec.onnx?.output_name ?? (session.outputNames.includes("actions") ? "actions" : session.outputNames[0]);
  const hasTime = inputs.has("time_step");

  const stateShapes = {};
  for (const [inp] of statePairs) {
    const meta = session.inputMetadata?.find?.((m) => m.name === inp);
    stateShapes[inp] = meta?.shape?.map((d) => (typeof d === "number" ? d : 1)) ?? spec.onnx.state_shape;
  }
  let state = {};
  const reset = () => {
    state = {};
    for (const [inp] of statePairs) {
      const shape = stateShapes[inp];
      state[inp] = new ort.Tensor("float32", new Float32Array(shape.reduce((a, b) => a * b, 1)), shape);
    }
  };
  reset();

  // Serialize calls: one InferenceSession must not run concurrently.
  let queue = Promise.resolve();
  const runOnce = async (obs, timeStep) => {
    const feeds = { [obsName]: new ort.Tensor("float32", obs, [1, obs.length]), ...state };
    if (hasTime) feeds.time_step = new ort.Tensor("float32", Float32Array.of(timeStep ?? 0), [1, 1]);
    const out = await session.run(feeds);
    for (const [inp, outp] of statePairs) state[inp] = out[outp];
    const result = {};
    for (const [k, t] of Object.entries(out)) result[k === actName ? "actions" : k] = t.data;
    return result;
  };

  return {
    kind: "onnx",
    run(obs, timeStep) {
      const p = queue.then(() => runOnce(obs, timeStep));
      queue = p.catch(() => {});
      return p;
    },
    reset,
  };
}

// ------------------------------------------------------------------ plain JS
const activations = {
  elu: (x) => (x > 0 ? x : Math.exp(x) - 1),
  relu: (x) => (x > 0 ? x : 0),
  tanh: Math.tanh,
};
const sigmoid = (x) => 1 / (1 + Math.exp(-x));

function affine(W, b, x, y, nIn, nOut) {
  for (let o = 0; o < nOut; o++) {
    let s = b[o];
    const row = o * nIn;
    for (let i = 0; i < nIn; i++) s += W[row + i] * x[i];
    y[o] = s;
  }
}

async function createDenseRunner(cfg, baseUrl) {
  const bytes = await fetchBytes(new URL(cfg.weights, baseUrl));
  const data = new Float32Array(bytes.buffer, bytes.byteOffset, bytes.byteLength / 4);
  const act = activations[cfg.activation ?? "elu"];
  if (!act) throw new Error(`Unknown activation "${cfg.activation}"`);
  let off = 0;
  const take = (n) => data.subarray(off, (off += n));

  const nIn = cfg.input;
  const H = cfg.type === "lstm_mlp" ? cfg.lstm_hidden : 0;
  const lstm = H
    ? {
        Wih: take(4 * H * nIn), Whh: take(4 * H * H), bih: take(4 * H), bhh: take(4 * H),
        h: new Float32Array(H), c: new Float32Array(H), g: new Float32Array(4 * H), t: new Float32Array(4 * H),
      }
    : null;
  const layers = [];
  for (let l = 0; l < cfg.mlp.length - 1; l++) {
    const i = cfg.mlp[l], o = cfg.mlp[l + 1];
    layers.push({ W: take(o * i), b: take(o), nIn: i, nOut: o, out: new Float32Array(o) });
  }
  if (off !== data.length) throw new Error(`Weights size mismatch: used ${off} floats, file has ${data.length}`);

  return {
    kind: cfg.type,
    async run(obs) {
      let x = obs;
      if (lstm) {
        const { Wih, Whh, bih, bhh, h, c, g, t } = lstm;
        affine(Wih, bih, obs, g, nIn, 4 * H);
        affine(Whh, bhh, h, t, H, 4 * H);
        for (let k = 0; k < H; k++) {
          const ig = sigmoid(g[k] + t[k]);
          const fg = sigmoid(g[H + k] + t[H + k]);
          const gg = Math.tanh(g[2 * H + k] + t[2 * H + k]);
          const og = sigmoid(g[3 * H + k] + t[3 * H + k]);
          c[k] = fg * c[k] + ig * gg;
          h[k] = og * Math.tanh(c[k]);
        }
        x = h;
      }
      layers.forEach((L, l) => {
        affine(L.W, L.b, x, L.out, L.nIn, L.nOut);
        if (l < layers.length - 1) for (let k = 0; k < L.nOut; k++) L.out[k] = act(L.out[k]);
        x = L.out;
      });
      return { actions: Float32Array.from(x) };
    },
    reset() {
      if (lstm) { lstm.h.fill(0); lstm.c.fill(0); }
    },
  };
}
