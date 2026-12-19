// Robot control page: camera view, time-of-flight overlay, driving.

const $ = (id) => document.getElementById(id);
const img = $("camera");
const overlay = $("overlay");
const ctx = overlay.getContext("2d");

let ws = null;
let markers = [], markersT = 0;  // ArUco markers in the latest frame
let landmarks = [];              // markers placed on the map
let graph = null;                // graph SLAM: stops, markers, ellipses
let route = [];                  // planned path, map metres
let mapView = null;              // last drawMap transform, for clicks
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
    else if (msg.type === "map") updateMap(msg);
    else if (msg.type === "route") showRoute(msg);
    else if (msg.type === "graph") showGraph(msg);
    else if (msg.type === "markers") { markers = msg.markers; markersT = performance.now(); drawOverlay(); }
    else if (msg.type === "landmarks") {
      landmarks = msg.landmarks;
      for (const e of msg.events || []) {
        if (e.action === "located") $("goal").textContent = `located by marker #${e.id}`;
        if (e.action === "lost") $("goal").textContent = "position lost: locating again";
        if (e.action === "moved, forgotten") $("goal").textContent = `marker #${e.id} was moved: placing it again`;
      }
      $("lost").hidden = msg.localized !== false;
      drawMap();
    }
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
  // Height of the hit above the floor, from the zone's elevation (same
  // geometry as the map, see mapping.py): the floor is not an obstacle.
  const g = config.tof_geometry;
  if (!g || smooth[i] === null) return false;
  const row = Math.floor(i / 8);
  const elev = ((3.5 - row) * g.fov_deg / 8 + g.pitch_deg) * Math.PI / 180;
  const z = g.height_m + (smooth[i] / 1000) * Math.sin(elev);
  return Math.abs(z) <= g.floor_tolerance_m;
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
  if (overlay.width !== Math.round(w * dpr) || overlay.height !== Math.round(h * dpr)) {
    overlay.width = Math.round(w * dpr);
    overlay.height = Math.round(h * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const mode = $("tofMode").value;
  $("legend").hidden = mode !== "heat";
  const r = imageRect();
  drawMarkers(r);
  if (!haveTof || mode === "off") return;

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
function drawMarkers(r) {
  if (performance.now() - markersT > 1000) return;  // stale
  const [w0, h0] = config.camera_size || [800, 600];
  const sx = r.w / w0, sy = r.h / h0;
  ctx.lineWidth = 3;
  ctx.font = "600 13px system-ui, sans-serif";
  for (const m of markers) {
    const pts = m.corners.map(([x, y]) => [r.x + x * sx, r.y + y * sy]);
    ctx.strokeStyle = "#35d07f";
    ctx.beginPath();
    pts.forEach(([x, y], k) => (k ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
    ctx.closePath();
    ctx.stroke();
    const label = `#${m.id} · ${Math.round(m.distance * 100)} cm`;
    const [lx, ly] = [Math.min(...pts.map((p) => p[0])), Math.min(...pts.map((p) => p[1]))];
    const tw = ctx.measureText(label).width;
    ctx.fillStyle = "rgba(20,120,70,0.9)";
    ctx.beginPath();
    ctx.roundRect(lx, ly - 24, tw + 12, 20, 6);
    ctx.fill();
    ctx.fillStyle = "#fff";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText(label, lx + 6, ly - 14);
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
  if (s.localized !== undefined) $("lost").hidden = s.localized;
  if (s.pose) { pose = s.pose; drawMap(); }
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
// Sign of life: turns, scans and routes stop after 1 s without it, so also
// when the page is hidden.
setInterval(() => { if (!document.hidden) send({ type: "ping" }); }, 200);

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
  let text = `${g.kind} ${g.status}`;
  if (g.kind === "turn" && g.status === "done") {
    text = `turn done: error ${Math.abs(g.error).toFixed(1)}° in ${g.duration}s`;
  } else if (g.kind === "straight" && g.distance !== undefined) {
    text = `straight ${g.status}: ~${Math.round(Math.abs(g.distance) * 100)} cm`;
  } else if (g.kind === "route") {
    text = g.status === "done" ? `arrived in ${g.duration}s` : `route ${g.status}`;
  } else if (g.kind === "scan") {
    text = `scan ${g.status}: ${g.stops} stops in ${g.duration ?? "?"}s`;
    const m = g.match;
    if (m && m.matched) {
      const shift = Math.hypot(...m.shift_m) * 100;
      text += ` · position corrected by ${shift.toFixed(1)} cm, ${m.turn_deg}°`;
    } else if (m) text += ` · ${m.reason}`;
  }
  $("goal").textContent = text;
  $("mapInfo").textContent = g.kind === "scan" ? text : $("mapInfo").textContent;
}

// ---------------------------------------------------------------- map
//
// Top-down grid from the server: robot's starting direction (map heading
// 0, +x) points up, +y (left) points left.

const mapCanvas = $("map");
const mapCtx = mapCanvas.getContext("2d");
const mapImg = document.createElement("canvas");
let mapMsg = null;
let pose = { x: 0, y: 0, heading: 0 };
let mapBounds = null; // known area, in offscreen pixels

function cssColor(name) {
  const c = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const n = parseInt(c.slice(1), 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}

function updateMap(msg) {
  mapMsg = msg;
  pose = msg.pose;
  landmarks = msg.landmarks || [];
  const n = msg.size;
  const bytes = Uint8Array.from(atob(msg.data), (c) => c.charCodeAt(0));
  mapImg.width = mapImg.height = n;
  const mctx = mapImg.getContext("2d");
  const image = mctx.createImageData(n, n);
  const free = cssColor("--map-free"), occ = cssColor("--map-occ"), cover = cssColor("--map-cover");
  // Covered cells (something above the robot, e.g. under a bed): bits.
  const bits = msg.overhead ? Uint8Array.from(atob(msg.overhead), (c) => c.charCodeAt(0)) : null;
  const covered = (k) => bits && (bits[k >> 3] >> (7 - (k & 7))) & 1;
  let minU = n, maxU = -1, minV = n, maxV = -1;
  for (let i = 0; i < n; i++) {       // row: y
    for (let j = 0; j < n; j++) {     // column: x
      const v = bytes[i * n + j];
      const under = covered(i * n + j);
      if (v > 112 && v < 144 && !under) continue;  // unknown: transparent
      const u = n - 1 - i, w = n - 1 - j;  // screen: x up, y left
      const k = (w * n + u) * 4;
      // Strength of the evidence sets the opacity.
      const sure = Math.min(1, Math.abs(v - 128) / 90);
      if (v >= 144) image.data.set([...occ, Math.round(150 + 105 * sure)], k);
      else if (under) image.data.set([...cover, 200], k);
      else image.data.set([...free, Math.round(150 + 105 * sure)], k);
      minU = Math.min(minU, u); maxU = Math.max(maxU, u);
      minV = Math.min(minV, w); maxV = Math.max(maxV, w);
    }
  }
  mctx.putImageData(image, 0, 0);
  mapBounds = maxU >= 0 ? { minU, maxU, minV, maxV } : null;
  $("mapInfo").textContent ||= `${msg.scans} scans`;
  drawMap();
}

function drawMap() {
  if (!mapMsg) return;
  const dpr = window.devicePixelRatio || 1;
  const w = mapCanvas.clientWidth, h = mapCanvas.clientHeight;
  if (mapCanvas.width !== Math.round(w * dpr) || mapCanvas.height !== Math.round(h * dpr)) {
    mapCanvas.width = Math.round(w * dpr);
    mapCanvas.height = Math.round(h * dpr);
  }
  const n = mapMsg.size, cell = mapMsg.cell_m;
  const toPx = (x, y) => [n / 2 - y / cell, n / 2 - x / cell];  // offscreen px
  const [ru, rv] = toPx(pose.x, pose.y);

  // Fit the known area, the landmarks and the robot, at least 2 m across.
  let b = mapBounds || { minU: ru, maxU: ru, minV: rv, maxV: rv };
  let minU = Math.min(b.minU, ru) - 8, maxU = Math.max(b.maxU, ru) + 8;
  let minV = Math.min(b.minV, rv) - 8, maxV = Math.max(b.maxV, rv) + 8;
  const shown = graph && $("graphOn").checked ? graph : { stops: [], markers: [], sightings: [] };
  const oldMarkers = $("oldOn").checked ? landmarks : [];
  for (const m of [...oldMarkers, ...shown.stops, ...shown.markers]) {
    const [u, v] = toPx(m.x, m.y);
    minU = Math.min(minU, u - 8); maxU = Math.max(maxU, u + 8);
    minV = Math.min(minV, v - 8); maxV = Math.max(maxV, v + 8);
  }
  const minSpan = 2 / cell;
  const scale = Math.min(w / Math.max(maxU - minU, minSpan), h / Math.max(maxV - minV, minSpan));
  const cu = (minU + maxU) / 2, cv = (minV + maxV) / 2;
  const sx = (u) => w / 2 + (u - cu) * scale, sy = (v) => h / 2 + (v - cv) * scale;
  mapView = { w, h, cu, cv, scale, n, cell };

  mapCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
  mapCtx.clearRect(0, 0, w, h);

  // 50 cm grid.
  mapCtx.strokeStyle = "rgba(128,128,128,0.35)";
  mapCtx.lineWidth = 1;
  const step = 0.5 / cell;
  mapCtx.beginPath();
  for (let u = n / 2 + Math.ceil((minU - n / 2 - 40) / step) * step; u < maxU + 40; u += step) {
    mapCtx.moveTo(sx(u), 0); mapCtx.lineTo(sx(u), h);
  }
  for (let v = n / 2 + Math.ceil((minV - n / 2 - 40) / step) * step; v < maxV + 40; v += step) {
    mapCtx.moveTo(0, sy(v)); mapCtx.lineTo(w, sy(v));
  }
  mapCtx.stroke();

  mapCtx.imageSmoothingEnabled = false;
  if ($("tofOn").checked) mapCtx.drawImage(mapImg, sx(0), sy(0), n * scale, n * scale);

  // Planned route: dashed line and a flag at the goal.
  if (route.length > 1) {
    mapCtx.strokeStyle = "#e0402f";
    mapCtx.lineWidth = 2.5;
    mapCtx.setLineDash([6, 5]);
    mapCtx.beginPath();
    route.forEach(([x, y], k) => {
      const [u, v] = toPx(x, y);
      k ? mapCtx.lineTo(sx(u), sy(v)) : mapCtx.moveTo(sx(u), sy(v));
    });
    mapCtx.stroke();
    mapCtx.setLineDash([]);
    const [gu, gv] = toPx(...route[route.length - 1]);
    const gx = sx(gu), gy = sy(gv);
    mapCtx.fillStyle = "#e0402f";
    mapCtx.beginPath();
    mapCtx.moveTo(gx, gy);
    mapCtx.lineTo(gx, gy - 18);
    mapCtx.lineTo(gx + 12, gy - 13);
    mapCtx.lineTo(gx, gy - 8);
    mapCtx.closePath();
    mapCtx.fill();
    mapCtx.fillRect(gx - 1, gy - 18, 2, 18);
  }

  drawGraph(shown, (p) => { const [u, v] = toPx(p.x, p.y); return [sx(u), sy(v)]; }, scale / cell);
  drawRobot(sx(ru), sy(rv), scale / cell);

  // Old method's landmarks: green squares with their id (hollow while being
  // placed), a tick for the way they face.
  mapCtx.font = "600 12px system-ui, sans-serif";
  mapCtx.textAlign = "left";
  mapCtx.textBaseline = "middle";
  for (const m of oldMarkers) {
    const [u, v] = toPx(m.x, m.y);
    const x = sx(u), y = sy(v);
    const f = ((m.facing || 0) * Math.PI) / 180;  // CCW from map +x (up)
    mapCtx.strokeStyle = "#1f9d5c";
    mapCtx.lineWidth = 2;
    mapCtx.beginPath();
    mapCtx.moveTo(x, y);
    mapCtx.lineTo(x - Math.sin(f) * 14, y - Math.cos(f) * 14);
    mapCtx.stroke();
    if (m.anchored) {
      mapCtx.fillStyle = "#1f9d5c";
      mapCtx.fillRect(x - 6, y - 6, 12, 12);
    } else {
      mapCtx.strokeRect(x - 5, y - 5, 10, 10);
    }
    mapCtx.fillStyle = getComputedStyle(document.documentElement).getPropertyValue("--text");
    mapCtx.fillText(`#${m.id}`, x + 9, y);
  }

  $("mapScale").textContent = "grid 50 cm";
}

// Graph SLAM: the stops and the moves between them, a thin line for each
// sighting, round markers; the 95 % ellipses show how sure each place is.
function drawGraph(g, at, pxPerM) {
  const c = mapCtx;
  const place = new Map(g.markers.map((m) => [m.id, at(m)]));
  const line = (a, b) => { c.beginPath(); c.moveTo(...a); c.lineTo(...b); c.stroke(); };
  c.save();
  c.strokeStyle = "rgba(138,75,224,0.3)";
  c.lineWidth = 1;
  for (const [stop, id] of g.sightings) line(at(g.stops[stop]), place.get(id));
  for (const p of [...g.stops, ...g.markers]) {
    const [a, b, deg] = p.ellipse;
    const f = (deg * Math.PI) / 180;  // CCW from map +x (up)
    c.beginPath();
    c.ellipse(...at(p), a * pxPerM, b * pxPerM, Math.atan2(-Math.cos(f), -Math.sin(f)), 0, 2 * Math.PI);
    c.fillStyle = "rgba(138,75,224,0.12)";
    c.fill();
    c.strokeStyle = "rgba(138,75,224,0.5)";
    c.stroke();
  }
  c.strokeStyle = c.fillStyle = "#8a4be0";
  c.lineWidth = 2;
  for (let i = 1; i < g.stops.length; i++) line(at(g.stops[i - 1]), at(g.stops[i]));
  for (const p of g.stops) { c.beginPath(); c.arc(...at(p), 3, 0, 2 * Math.PI); c.fill(); }
  c.font = "600 12px system-ui, sans-serif";
  c.textAlign = "right";
  c.textBaseline = "middle";
  for (const m of g.markers) {
    const [x, y] = at(m);
    c.beginPath(); c.arc(x, y, 5, 0, 2 * Math.PI); c.fill();
    c.fillText(`#${m.id}`, x - 9, y);
  }
  c.restore();
}

function showGraph(msg) {
  graph = msg;
  const parts = [`${msg.stops.length} stops`, `${msg.markers.length} markers`];
  if (msg.dof) parts.push(`cost/dof ${msg.reduced_cost} (${msg.dof} dof)`);
  if (msg.status) parts.push(msg.status);
  $("graphInfo").textContent = msg.stops.length || msg.status ? parts.join(" · ") : "";
  drawMap();
}
for (const id of ["tofOn", "graphOn", "oldOn"]) $(id).addEventListener("change", drawMap);

// Robot seen from above, to scale (from photos): spin centre on the wheel
// axle, wheels 12 cm apart, chassis mostly behind the axle, red ToF board
// at the front. Units: metres; forward = up before rotation.
function drawRobot(x, y, pxPerM) {
  const k = Math.max(pxPerM, 110);  // keep it readable when zoomed out
  const c = mapCtx;
  const accent = getComputedStyle(document.documentElement).getPropertyValue("--accent").trim();
  c.save();
  c.translate(x, y);
  c.rotate((-pose.heading * Math.PI) / 180);  // heading is CCW, canvas CW
  const m = (v) => v * k;

  // Field of view of the ToF (44 deg), 60 cm long, from the sensor.
  const fov = (22.1 * Math.PI) / 180, reach = m(0.6), sy0 = -m(0.03);
  const grad = c.createLinearGradient(0, sy0, 0, sy0 - reach);
  grad.addColorStop(0, "rgba(47,111,223,0.28)");
  grad.addColorStop(1, "rgba(47,111,223,0)");
  c.fillStyle = grad;
  c.beginPath();
  c.moveTo(0, sy0);
  c.lineTo(-Math.tan(fov) * reach, sy0 - reach);
  c.lineTo(Math.tan(fov) * reach, sy0 - reach);
  c.closePath();
  c.fill();

  // What the back sweeps when spinning in place (~13 cm).
  c.setLineDash([3, 4]);
  c.strokeStyle = "rgba(128,128,128,0.45)";
  c.lineWidth = 1;
  c.beginPath();
  c.arc(0, 0, m(0.13), 0, 2 * Math.PI);
  c.stroke();
  c.setLineDash([]);

  // Wheels (orange tyres, ~6.5 cm diameter, 2.5 cm wide), axle at y = 0.
  c.fillStyle = "#f0a24a";
  c.strokeStyle = "rgba(0,0,0,0.35)";
  for (const side of [-1, 1]) {
    c.beginPath();
    c.roundRect(side * m(0.06) - m(0.0125), -m(0.0325), m(0.025), m(0.065), m(0.006));
    c.fill();
    c.stroke();
  }

  // Chassis: 4.5 cm ahead of the axle, 12.5 cm behind, rounded rear.
  c.fillStyle = "#26292e";
  c.strokeStyle = accent;
  c.lineWidth = 2;
  c.beginPath();
  c.roundRect(-m(0.047), -m(0.045), m(0.094), m(0.17), [m(0.02), m(0.02), m(0.045), m(0.045)]);
  c.fill();
  c.stroke();

  // Heading chevron.
  c.strokeStyle = "rgba(255,255,255,0.85)";
  c.lineWidth = Math.max(1.5, m(0.006));
  c.lineCap = "round";
  c.beginPath();
  c.moveTo(-m(0.02), m(0.035));
  c.lineTo(0, m(0.015));
  c.lineTo(m(0.02), m(0.035));
  c.stroke();

  // Red ToF board and the camera on the front bracket.
  c.fillStyle = "#e0402f";
  c.fillRect(-m(0.0125), -m(0.04), m(0.025), m(0.012));
  c.fillStyle = "#111";
  c.beginPath();
  c.arc(0, -m(0.025), Math.max(1.5, m(0.004)), 0, 2 * Math.PI);
  c.fill();

  // Spin centre.
  c.fillStyle = accent;
  c.beginPath();
  c.arc(0, 0, Math.max(2, m(0.006)), 0, 2 * Math.PI);
  c.fill();
  c.restore();
}
window.addEventListener("resize", drawMap);

// Click on the map: go there.
mapCanvas.addEventListener("click", (e) => {
  if (!mapView) return;
  const r = mapCanvas.getBoundingClientRect();
  const { w, h, cu, cv, scale, n, cell } = mapView;
  const u = cu + (e.clientX - r.left - w / 2) / scale;
  const v = cv + (e.clientY - r.top - h / 2) / scale;
  const x = (n / 2 - v) * cell, y = (n / 2 - u) * cell;
  send({ type: "goto", x, y });
  $("goal").textContent = "planning…";
});

function showRoute(msg) {
  route = msg.path || [];
  if (msg.status === "driving") $("goal").textContent = `driving ${Math.round(msg.length * 100)} cm…`;
  else if (msg.status && msg.status !== "done") $("goal").textContent = `go to: ${msg.status}`;
  drawMap();
}

$("scan").addEventListener("click", () => {
  send({ type: "scan" });
  $("goal").textContent = "scanning…";
  $("mapInfo").textContent = "scanning…";
});
$("mapReset").addEventListener("click", () => {
  send({ type: "map_reset" });
  $("mapInfo").textContent = "";
});
for (const b of document.querySelectorAll("[data-straight]")) {
  b.addEventListener("click", () => {
    send({ type: "straight", distance: Number(b.dataset.straight) });
    $("goal").textContent = "driving…";
  });
}

$("power").addEventListener("input", () => {
  $("powerOut").textContent = `${Math.round($("power").value * 100)}%`;
});

connect();
