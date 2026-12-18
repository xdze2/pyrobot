// Robot control page: camera view, time-of-flight overlay, driving.

const $ = (id) => document.getElementById(id);
const img = $("camera");
const overlay = $("overlay");
const ctx = overlay.getContext("2d");

let ws = null;
let config = { tof_fov_in_camera: [0.69, 0.91] };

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
    else if (msg.type === "tof") updateTof(msg);
    else if (msg.type === "state") showState(msg);
    else if (msg.type === "goal_done") showGoalDone(msg);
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
//
// Raw ToF frames jitter by a few cm and zones drop in and out, so each zone
// is smoothed over time and kept for a few frames when it goes invalid.

const NEAR_MM = 150, FAR_MM = 2000;  // colour scale; farther is transparent
const DROP_AFTER = 5;                // invalid frames before a zone is hidden
const smooth = new Array(64).fill(null);
const invalidCount = new Array(64).fill(0);
let haveTof = false;

function isFloor(i) {
  // Low rows see the floor; only readings closer than it are obstacles.
  const floor = (config.tof_floor_mm || [])[Math.floor(i / 8)];
  return Boolean(floor) && smooth[i] >= 0.85 * floor;
}

function updateTof(msg) {
  for (let i = 0; i < 64; i++) {
    if (msg.valid[i]) {
      const d = msg.distance[i];
      if (smooth[i] === null) smooth[i] = d;
      else {
        // Follow big changes fast (something moved), filter small jitter.
        const a = Math.abs(d - smooth[i]) > 250 ? 0.6 : 0.25;
        smooth[i] += a * (d - smooth[i]);
      }
      invalidCount[i] = 0;
    } else if (++invalidCount[i] > DROP_AFTER) {
      smooth[i] = null;
    }
  }
  haveTof = true;
  drawOverlay();
}

function imageRect() {
  // Where the 4:3 image is drawn inside the element (object-fit: contain).
  const w = overlay.clientWidth, h = overlay.clientHeight;
  const aspect = 4 / 3;
  const iw = Math.min(w, h * aspect), ih = iw / aspect;
  return { x: (w - iw) / 2, y: (h - ih) / 2, w: iw, h: ih };
}

const RAMP = [ // k (0 = near, 1 = far) -> rgb, same as the legend
  [0.0, [235, 50, 40]],
  [0.35, [245, 150, 40]],
  [0.7, [240, 220, 60]],
  [1.0, [240, 220, 60]],
];

function nearness(mm) {
  return Math.min(1, Math.max(0, (mm - NEAR_MM) / (FAR_MM - NEAR_MM)));
}

function rampRgb(k) {
  for (let j = 1; j < RAMP.length; j++) {
    const [k1, c1] = RAMP[j];
    if (k <= k1) {
      const [k0, c0] = RAMP[j - 1];
      const t = (k - k0) / (k1 - k0);
      return c0.map((v, n) => Math.round(v + t * (c1[n] - v)));
    }
  }
  return RAMP[RAMP.length - 1][1];
}

// 8x8 offscreen image, scaled up with smoothing into a soft heatmap.
const heat = document.createElement("canvas");
heat.width = heat.height = 8;
const heatCtx = heat.getContext("2d");
const heatPixels = heatCtx.createImageData(8, 8);

function drawOverlay() {
  const dpr = window.devicePixelRatio || 1;
  const w = overlay.clientWidth, h = overlay.clientHeight;
  if (overlay.width !== Math.round(w * dpr)) {
    overlay.width = Math.round(w * dpr);
    overlay.height = Math.round(h * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const mode = $("tofMode").value;
  $("legend").hidden = mode !== "heat";
  if (!haveTof || mode === "off") return;

  const r = imageRect();
  const [fx, fy] = config.tof_fov_in_camera;
  const gw = r.w * fx, gh = r.h * fy;
  const gx = r.x + (r.w - gw) / 2, gy = r.y + (r.h - gh) / 2;
  const cw = gw / 8, ch = gh / 8;
  const centre = (i) => [gx + (i % 8 + 0.5) * cw, gy + (Math.floor(i / 8) + 0.5) * ch];

  // Sensor field of view.
  ctx.setLineDash([4, 4]);
  ctx.strokeStyle = "rgba(255,255,255,0.3)";
  ctx.strokeRect(gx, gy, gw, gh);
  ctx.setLineDash([]);

  if (mode === "heat") {
    const px = heatPixels.data;
    for (let i = 0; i < 64; i++) {
      const hidden = smooth[i] === null || isFloor(i);
      const k = hidden ? 1 : nearness(smooth[i]);
      const [cr, cg, cb] = rampRgb(k);
      px.set([cr, cg, cb, hidden ? 0 : Math.round(215 * (1 - k) ** 1.4)], i * 4);
    }
    heatCtx.putImageData(heatPixels, 0, 0);
    ctx.imageSmoothingEnabled = true;
    ctx.imageSmoothingQuality = "high";
    ctx.drawImage(heat, gx, gy, gw, gh);
  } else {
    ctx.font = `600 ${Math.max(10, Math.min(15, cw / 3.2))}px ui-monospace, monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.lineWidth = 3;
    ctx.strokeStyle = "rgba(0,0,0,0.75)";
    for (let i = 0; i < 64; i++) {
      if (smooth[i] === null) continue;
      const [x, y] = centre(i);
      const [cr, cg, cb] = rampRgb(nearness(smooth[i]));
      const text = Math.round(smooth[i] / 10).toString();
      ctx.strokeText(text, x, y);
      ctx.fillStyle = isFloor(i) ? "rgba(200,200,200,0.55)" : `rgb(${cr},${cg},${cb})`;
      ctx.fillText(text, x, y);
    }
  }

  // Nearest obstacle: one stable label instead of 64 changing numbers.
  let nearest = -1;
  for (let i = 0; i < 64; i++) {
    if (smooth[i] === null || isFloor(i)) continue;
    if (nearest < 0 || smooth[i] < smooth[nearest]) nearest = i;
  }
  if (mode === "heat" && nearest >= 0) {
    const [x, y] = centre(nearest);
    const label = `${Math.round(smooth[nearest] / 10)} cm`;
    ctx.font = "600 13px system-ui, sans-serif";
    const tw = ctx.measureText(label).width;
    ctx.beginPath();
    ctx.arc(x, y, 5, 0, 2 * Math.PI);
    ctx.fillStyle = "#fff";
    ctx.fill();
    const bx = Math.min(x + 10, r.x + r.w - tw - 14), by = y - 11;
    ctx.fillStyle = "rgba(0,0,0,0.65)";
    ctx.beginPath();
    ctx.roundRect(bx, by, tw + 12, 22, 11);
    ctx.fill();
    ctx.fillStyle = "#fff";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText(label, bx + 6, y);
  }
}
window.addEventListener("resize", drawOverlay);
$("tofMode").addEventListener("change", drawOverlay);

// ---------------------------------------------------------------- state

function setBar(el, value) {
  const pct = Math.min(1, Math.abs(value)) * 50;
  el.style.width = `${pct}%`;
  el.style.left = value >= 0 ? "50%" : `${50 - pct}%`;
}

function showState(s) {
  $("fps").textContent = s.camera_fps;
  $("stops").textContent = s.watchdog_stops;
  // Shown clockwise positive like a compass; the robot uses CCW internally.
  if (s.heading !== undefined) $("heading").textContent = `${(-s.heading).toFixed(1)}°`;
  $("lifted").hidden = !s.handled;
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

$("zeroHeading").addEventListener("click", () => send({ type: "reset_heading" }));

// Turn buttons: angles are counter-clockwise positive on the wire.
for (const b of document.querySelectorAll("[data-turn]")) {
  b.addEventListener("click", () => {
    send({ type: "turn", angle: Number(b.dataset.turn) });
    $("goal").textContent = "turning…";
  });
}

function showGoalDone(g) {
  const text = g.status === "done"
    ? `turn done: error ${Math.abs(g.error).toFixed(1)}° in ${g.duration}s`
    : `turn ${g.status}`;
  $("goal").textContent = text;
}

$("power").addEventListener("input", () => {
  $("powerOut").textContent = `${Math.round($("power").value * 100)}%`;
});

connect();
