// Robot control page: camera view, time-of-flight overlay, driving.

const $ = (id) => document.getElementById(id);
const img = $("camera");
const overlay = $("overlay");
const ctx = overlay.getContext("2d");

let ws = null;
let config = { tof_fov_in_camera: [0.69, 0.91] };
let lastTof = null;

// ---------------------------------------------------------------- connection

function connect() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${location.host}/ws`);
  ws.binaryType = "blob";

  ws.onopen = () => setConn(true);
  ws.onclose = () => {
    setConn(false);
    setTimeout(connect, 1000);
  };
  ws.onmessage = (event) => {
    if (event.data instanceof Blob) return showFrame(event.data);
    const msg = JSON.parse(event.data);
    if (msg.type === "hello") config = msg.config;
    else if (msg.type === "tof") { lastTof = msg; drawOverlay(); }
    else if (msg.type === "state") showState(msg);
  };
}

function send(msg) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
}

function setConn(on) {
  const el = $("conn");
  el.textContent = on ? "online" : "offline";
  el.className = `pill ${on ? "on" : "off"}`;
}

// ---------------------------------------------------------------- camera

let frameUrl = null;
function showFrame(blob) {
  const url = URL.createObjectURL(blob);
  img.onload = () => {
    if (frameUrl) URL.revokeObjectURL(frameUrl);
    frameUrl = url;
  };
  img.src = url;
  $("nocam").hidden = true;
}

// ---------------------------------------------------------------- overlay

function imageRect() {
  // Where the 4:3 image is drawn inside the element (object-fit: contain).
  const w = overlay.clientWidth, h = overlay.clientHeight;
  const aspect = 4 / 3;
  const iw = Math.min(w, h * aspect), ih = iw / aspect;
  return { x: (w - iw) / 2, y: (h - ih) / 2, w: iw, h: ih };
}

function distanceColor(mm, alpha) {
  // Near = red, far = blue.
  const k = Math.min(1, Math.max(0, mm / 2000));
  return `hsla(${Math.round(k * 220)}, 85%, 55%, ${alpha})`;
}

function drawOverlay() {
  const dpr = window.devicePixelRatio || 1;
  const w = overlay.clientWidth, h = overlay.clientHeight;
  if (overlay.width !== Math.round(w * dpr)) {
    overlay.width = Math.round(w * dpr);
    overlay.height = Math.round(h * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  if (!lastTof || !$("showTof").checked) return;

  const r = imageRect();
  const [fx, fy] = config.tof_fov_in_camera;
  const gw = r.w * fx, gh = r.h * fy;
  const gx = r.x + (r.w - gw) / 2, gy = r.y + (r.h - gh) / 2;
  const cw = gw / 8, ch = gh / 8;

  ctx.font = `${Math.max(9, Math.min(13, cw / 4))}px ui-monospace, monospace`;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  for (let i = 0; i < 64; i++) {
    const x = gx + (i % 8) * cw, y = gy + Math.floor(i / 8) * ch;
    if (!lastTof.valid[i]) continue;
    const mm = lastTof.distance[i];
    ctx.fillStyle = distanceColor(mm, 0.28);
    ctx.fillRect(x + 1, y + 1, cw - 2, ch - 2);
    if (cw > 34) {
      ctx.fillStyle = "rgba(255,255,255,0.9)";
      ctx.fillText((mm / 10).toFixed(0), x + cw / 2, y + ch / 2);
    }
  }
  ctx.strokeStyle = "rgba(255,255,255,0.35)";
  ctx.strokeRect(gx, gy, gw, gh);
}
window.addEventListener("resize", drawOverlay);
$("showTof").addEventListener("change", drawOverlay);

// ---------------------------------------------------------------- state

function setBar(el, value) {
  const pct = Math.min(1, Math.abs(value)) * 50;
  el.style.width = `${pct}%`;
  el.style.left = value >= 0 ? "50%" : `${50 - pct}%`;
}

function showState(s) {
  $("fps").textContent = s.camera_fps;
  $("stops").textContent = s.watchdog_stops;
  setBar($("barL"), s.left);
  setBar($("barR"), s.right);
}

// ---------------------------------------------------------------- driving

const KEYMAP = {
  ArrowUp: "fwd", w: "fwd", z: "fwd", i: "fwd",
  ArrowDown: "back", s: "back", k: "back",
  ArrowLeft: "left", a: "left", q: "left", j: "left",
  ArrowRight: "right", d: "right", l: "right",
};
const held = new Set();
let wasDriving = false;

function command() {
  const power = Number($("power").value);
  const dir = (held.has("fwd") ? 1 : 0) - (held.has("back") ? 1 : 0);
  const side = (held.has("right") ? 1 : 0) - (held.has("left") ? 1 : 0);
  // Spin in place a bit slower than full speed; curve gently while moving.
  const turn = side * power * (dir === 0 ? 0.7 : 0.5);
  return { speed: dir * power, turn };
}

function tick() {
  const driving = held.size > 0 && !held.has("stop");
  if (driving) send({ type: "drive", ...command() });
  else if (wasDriving || held.has("stop")) send({ type: "stop" });
  wasDriving = driving;
  for (const b of document.querySelectorAll("#pad button")) {
    b.classList.toggle("active", held.has(b.dataset.key));
  }
}
setInterval(tick, 100); // faster than the server's 300 ms safety timeout

function press(key) { if (!held.has(key)) { held.add(key); tick(); } }
function release(key) { if (held.delete(key)) tick(); }
function releaseAll() { held.clear(); tick(); }

window.addEventListener("keydown", (e) => {
  const key = KEYMAP[e.key] ?? KEYMAP[e.key.toLowerCase()];
  if (!key || e.target.tagName === "INPUT" && e.target.type !== "range" && e.target.type !== "checkbox") return;
  e.preventDefault();
  press(key);
});
window.addEventListener("keyup", (e) => {
  const key = KEYMAP[e.key] ?? KEYMAP[e.key.toLowerCase()];
  if (key) release(key);
});
window.addEventListener("blur", releaseAll);
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll(); });

for (const b of document.querySelectorAll("#pad button")) {
  b.addEventListener("pointerdown", (e) => { b.setPointerCapture(e.pointerId); press(b.dataset.key); });
  b.addEventListener("pointerup", () => release(b.dataset.key));
  b.addEventListener("pointercancel", () => release(b.dataset.key));
}

$("power").addEventListener("input", () => {
  $("powerOut").textContent = `${Math.round($("power").value * 100)}%`;
});

connect();
