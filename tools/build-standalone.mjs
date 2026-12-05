// 1. Stamps robot.html with a version hash of everything under robot/, so browsers
//    (and GitHub Pages' 10-minute cache) never mix old and new files after an update.
// 2. Builds robot-standalone.html: one self-contained file (code, MuJoCo wasm, robot
//    meshes, policies) that runs by double-clicking it, without any web server.
//
//   npm install
//   npm run build
//
// The code is bundled with esbuild. Assets are gzipped, base64-encoded and put in a
// JSON <script> block, which robot/assets.js reads in place of fetch().

import * as esbuild from "esbuild";
import fs from "node:fs";
import path from "node:path";
import zlib from "node:zlib";
import crypto from "node:crypto";
import { fileURLToPath } from "node:url";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const rel = (p) => path.relative(root, p).split(path.sep).join("/");

// 0. Version-stamp robot.html and vrm.html.
const listFiles = (dir) =>
  fs.readdirSync(dir, { withFileTypes: true }).flatMap((e) =>
    e.isDirectory() ? listFiles(path.join(dir, e.name)) : [path.join(dir, e.name)]
  );
const robotFiles = listFiles(path.join(root, "robot")).sort();
const hash = crypto.createHash("sha256");
for (const f of robotFiles) hash.update(rel(f)).update(fs.readFileSync(f));
const version = hash.digest("hex").slice(0, 10);
for (const pageName of ["robot.html", "vrm.html"]) {
  const htmlPath = path.join(root, pageName);
  let page = fs.readFileSync(htmlPath, "utf8");
  const modules = robotFiles.map(rel).filter((f) => /\.m?js$/.test(f) && !f.startsWith("robot/vendor/three/addons/"));
  const imports = {
    three: `./robot/vendor/three/three.module.min.js?v=${version}`,
    "three/addons/": "./robot/vendor/three/addons/",
    ...Object.fromEntries(modules.map((f) => [`./${f}`, `./${f}?v=${version}`])),
  };
  const mapJson = JSON.stringify({ imports }, null, 2).replace(/\n/g, "\n      ");
  page = page.replace(/<script type="importmap">[\s\S]*?<\/script>/, `<script type="importmap">\n      ${mapJson}\n    </script>`);
  page = page.replace(/<meta name="robot-version"[^>]*>\s*/, "");
  page = page.replace("<head>", `<head>\n    <meta name="robot-version" content="${version}" />`);
  page = page.replace(/<script type="module" src="\.\/robot\/main\.js[^"]*"><\/script>/, `<script type="module" src="./robot/main.js?v=${version}"></script>`);
  fs.writeFileSync(htmlPath, page);
  console.log(`Stamped ${pageName} with version ${version}`);
}

// 1. Bundle the app. Resolve the import map entries the way the browser would.
const importMap = {
  three: path.join(root, "robot/vendor/three/three.module.min.js"),
  "three/addons/": path.join(root, "robot/vendor/three/addons/"),
};
const importMapPlugin = {
  name: "import-map",
  setup(build) {
    build.onResolve({ filter: /^three(\/addons\/.*)?$/ }, (args) => {
      if (args.path === "three") return { path: importMap.three };
      return { path: importMap["three/addons/"] + args.path.slice("three/addons/".length) };
    });
  },
};
const bundle = await esbuild.build({
  entryPoints: [path.join(root, "robot/main.js")],
  bundle: true,
  format: "esm",
  platform: "browser",
  target: "es2022",
  minify: true,
  write: false,
  legalComments: "none",
  external: ["module"], // only used by MuJoCo's Node.js code path
  plugins: [importMapPlugin],
  logLevel: "warning",
});
const code = bundle.outputFiles[0].text.replace(/<\/script/gi, "<\\/script");

// 2. Collect assets: every robot folder plus the MuJoCo and onnxruntime wasm.
//    Big optional policies are left out to keep the file small; the hosted robot.html
//    still has them. Their names are removed from the embedded robot config too.
const SKIP_POLICIES = { "robot/robots/g1_29": ["dance"] };
const SKIP_FILES = new Set([
  "robot/robots/g1/policies/walk/motion_lstm.onnx",
  "robot/robots/g1_29/tracker/tracker.onnx", // 23 MB; the Physics clip mode fetches it when served
]);
const assets = {};
let rawBytes = 0, packedBytes = 0;
function addFile(file, data = fs.readFileSync(file)) {
  const gz = zlib.gzipSync(data, { level: 9 });
  assets[rel(file)] = gz.toString("base64");
  rawBytes += data.length;
  packedBytes += gz.length;
}
function addDir(dir) {
  for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
    const p = path.join(dir, entry.name);
    const r = rel(p);
    if (SKIP_FILES.has(r)) continue;
    if (Object.entries(SKIP_POLICIES).some(([robot, names]) => names.some((n) => r === `${robot}/policies/${n}`))) continue;
    if (entry.isDirectory()) addDir(p);
    else if (entry.name === "config.json" && SKIP_POLICIES[rel(dir)]) {
      const cfg = JSON.parse(fs.readFileSync(p, "utf8"));
      cfg.policies = cfg.policies.filter((n) => !SKIP_POLICIES[rel(dir)].includes(n));
      addFile(p, Buffer.from(JSON.stringify(cfg)));
    } else if (!/^LICENSE/.test(entry.name)) addFile(p);
  }
}
addDir(path.join(root, "robot/robots"));
addFile(path.join(root, "robot/vendor/mujoco/mujoco.wasm"));
addFile(path.join(root, "robot/vendor/onnxruntime/ort-wasm-simd-threaded.wasm"));

// 3. Write the page: robot.html with the import map and module script swapped out.
let html = fs.readFileSync(path.join(root, "robot.html"), "utf8");
html = html.replace(/\s*<script type="importmap">[\s\S]*?<\/script>/, "");
html = html.replace(
  /<script type="module" src="\.\/robot\/main\.js[^"]*"><\/script>/,
  () =>
    `<script type="application/json" id="embedded-assets">${JSON.stringify(assets)}</script>\n` +
    `    <script type="module">${code}</script>`
);
html = html.replace(
  "<head>",
  "<head>\n    <!-- Generated by tools/build-standalone.mjs from robot.html. Do not edit by hand. -->"
);
const out = path.join(root, "robot-standalone.html");
fs.writeFileSync(out, html);

const mb = (n) => (n / 1e6).toFixed(1) + " MB";
console.log(
  `Wrote ${rel(out)}: ${mb(fs.statSync(out).size)} ` +
    `(code ${mb(code.length)}, ${Object.keys(assets).length} assets ${mb(rawBytes)} -> ${mb(packedBytes)} gzipped)`
);
