// Asset loading that works both when served over HTTP and from a single
// self-contained HTML file (robot-standalone.html) opened straight from disk.
//
// The standalone build puts every file in a <script type="application/json"
// id="embedded-assets"> block: { "robot/robots/g1/scene.xml": "<base64 gzip>", ... }.
// Keys are paths relative to the page. Anything not embedded is fetched normally.

let embedded;
function embeddedAssets() {
  if (embedded === undefined) {
    const el = typeof document !== "undefined" && document.getElementById("embedded-assets");
    embedded = el ? JSON.parse(el.textContent) : null;
  }
  return embedded;
}

function keyFor(url) {
  const full = new URL(url, document.baseURI).href;
  const base = new URL("./", document.baseURI).href;
  return full.startsWith(base) ? decodeURIComponent(full.slice(base.length)) : null;
}

export function isEmbedded(url) {
  const assets = embeddedAssets();
  return !!assets && keyFor(url) in assets;
}

async function gunzipBase64(b64) {
  const bin = atob(b64);
  const bytes = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}

export async function fetchBytes(url) {
  const assets = embeddedAssets();
  if (assets) {
    const key = keyFor(url);
    if (key in assets) return gunzipBase64(assets[key]);
  }
  const res = await fetch(url);
  if (!res.ok) throw new Error(`Failed to load ${url}: ${res.status}`);
  return new Uint8Array(await res.arrayBuffer());
}

export async function fetchJson(url) {
  return JSON.parse(new TextDecoder().decode(await fetchBytes(url)));
}
