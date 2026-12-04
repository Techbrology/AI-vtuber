// Policy runners. Each runner exposes:
//   await runner.act(obs: Float32Array) -> Float32Array (actions)
//   runner.reset()                       (clears recurrent state)
//
// "lstm_mlp": a 1-layer LSTM followed by an MLP, evaluated in plain JS.
//   This is the shape of the legged_gym / unitree_rl_gym recurrent policies.
//   Weights file: float32 little-endian, concatenated in this order:
//     W_ih [4H, In], W_hh [4H, H], b_ih [4H], b_hh [4H]   (PyTorch gate order i, f, g, o)
//     then for every MLP layer: W [out, in], b [out]
//
// "mlp": the same MLP without the LSTM (most feed-forward RL policies).
//
// "onnx": any ONNX policy, run with onnxruntime-web (loaded on demand from a CDN).
//   Optional recurrent state is passed as input/output pairs, e.g. [["h_in","h_out"]].

import { fetchBytes } from "./assets.js";

const ORT_URL = "https://cdn.jsdelivr.net/npm/onnxruntime-web@1.31.1/dist/ort.wasm.min.mjs";

export async function createPolicy(cfg, baseUrl) {
  switch (cfg.type) {
    case "lstm_mlp":
    case "mlp":
      return createDensePolicy(cfg, baseUrl);
    case "onnx":
      return createOnnxPolicy(cfg, baseUrl);
    default:
      throw new Error(`Unknown policy type "${cfg.type}"`);
  }
}

async function fetchFloats(url) {
  const bytes = await fetchBytes(url);
  return new Float32Array(bytes.buffer, bytes.byteOffset, bytes.byteLength / 4);
}

const activations = {
  elu: (x) => (x > 0 ? x : Math.exp(x) - 1),
  relu: (x) => (x > 0 ? x : 0),
  tanh: Math.tanh,
  identity: (x) => x,
};

const sigmoid = (x) => 1 / (1 + Math.exp(-x));

// y = W x + b, W row-major [out, in]
function affine(W, b, x, y, nIn, nOut) {
  for (let o = 0; o < nOut; o++) {
    let s = b[o];
    const row = o * nIn;
    for (let i = 0; i < nIn; i++) s += W[row + i] * x[i];
    y[o] = s;
  }
}

async function createDensePolicy(cfg, baseUrl) {
  const data = await fetchFloats(new URL(cfg.weights, baseUrl));
  const act = activations[cfg.activation ?? "elu"];
  if (!act) throw new Error(`Unknown activation "${cfg.activation}"`);

  let off = 0;
  const take = (n) => {
    const v = data.subarray(off, off + n);
    off += n;
    return v;
  };

  const nIn = cfg.input;
  const H = cfg.type === "lstm_mlp" ? cfg.lstm_hidden : 0;
  let lstm = null;
  if (H) {
    lstm = {
      Wih: take(4 * H * nIn),
      Whh: take(4 * H * H),
      bih: take(4 * H),
      bhh: take(4 * H),
      h: new Float32Array(H),
      c: new Float32Array(H),
      gates: new Float32Array(4 * H),
      tmp: new Float32Array(4 * H),
    };
  }

  const sizes = cfg.mlp; // e.g. [64, 32, 12]
  const layers = [];
  for (let l = 0; l < sizes.length - 1; l++) {
    const i = sizes[l], o = sizes[l + 1];
    layers.push({ W: take(o * i), b: take(o), nIn: i, nOut: o, out: new Float32Array(o) });
  }
  if (off !== data.length) {
    throw new Error(`Policy weights size mismatch: used ${off} floats, file has ${data.length}`);
  }
  if (sizes[0] !== (H || nIn)) throw new Error("mlp[0] must equal lstm_hidden (or input for mlp)");

  function step(obs) {
    let x = obs;
    if (lstm) {
      const { Wih, Whh, bih, bhh, h, c, gates, tmp } = lstm;
      affine(Wih, bih, obs, gates, nIn, 4 * H);
      affine(Whh, bhh, h, tmp, H, 4 * H);
      for (let k = 0; k < H; k++) {
        const ig = sigmoid(gates[k] + tmp[k]);
        const fg = sigmoid(gates[H + k] + tmp[H + k]);
        const gg = Math.tanh(gates[2 * H + k] + tmp[2 * H + k]);
        const og = sigmoid(gates[3 * H + k] + tmp[3 * H + k]);
        c[k] = fg * c[k] + ig * gg;
        h[k] = og * Math.tanh(c[k]);
      }
      x = h;
    }
    for (let l = 0; l < layers.length; l++) {
      const L = layers[l];
      affine(L.W, L.b, x, L.out, L.nIn, L.nOut);
      if (l < layers.length - 1) for (let k = 0; k < L.nOut; k++) L.out[k] = act(L.out[k]);
      x = L.out;
    }
    return x;
  }

  return {
    kind: cfg.type,
    async act(obs) {
      return Float32Array.from(step(obs));
    },
    reset() {
      if (lstm) {
        lstm.h.fill(0);
        lstm.c.fill(0);
      }
    },
  };
}

async function createOnnxPolicy(cfg, baseUrl) {
  const ort = await import(/* @vite-ignore */ cfg.ort_url ?? ORT_URL);
  ort.env.wasm.numThreads = 1;
  const modelBytes = await fetchBytes(new URL(cfg.model, baseUrl));
  const session = await ort.InferenceSession.create(modelBytes, {
    executionProviders: ["wasm"],
  });
  const inName = cfg.input_name ?? session.inputNames[0];
  const outName = cfg.output_name ?? session.outputNames[0];
  const statePairs = cfg.state ?? [];

  // Work out the state tensor shapes from the model metadata when available.
  const stateShapes = {};
  for (const [inp] of statePairs) {
    const meta = session.inputMetadata?.find?.((m) => m.name === inp);
    const shape = meta?.shape?.map((d) => (typeof d === "number" ? d : 1)) ?? cfg.state_shape;
    if (!shape) throw new Error(`Cannot determine shape of state input "${inp}"; set state_shape`);
    stateShapes[inp] = shape;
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

  return {
    kind: "onnx",
    async act(obs) {
      const feeds = { [inName]: new ort.Tensor("float32", Float32Array.from(obs), [1, obs.length]), ...state };
      const out = await session.run(feeds);
      for (const [inp, outp] of statePairs) state[inp] = out[outp];
      return Float32Array.from(out[outName].data);
    },
    reset,
  };
}
