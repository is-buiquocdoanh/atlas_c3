"use strict";
// ATLAS C3 web: ban do (canvas), lai tay, che do, ban do, lo trinh, trang thai, cai dat, nhat ky.

const $ = (s) => document.querySelector(s);
const $$ = (s) => Array.from(document.querySelectorAll(s));
const FOOT = { l: 0.40, w: 0.30 };          // khung robot (m)
const DEG = 180 / Math.PI;

const S = {                                  // trang thai phia trinh duyet
  ws: null, connected: false,
  state: null, status: null, settings: null,
  map: null, mapImg: null, scan: [], plan: [],
  view: { s: 60, ox: 0, oy: 0 }, follow: true, fitted: false,
  tool: "pan", drag: null, pointers: new Map(),
  route: { name: "", loop: false, pause: 0, wps: [] }, routes: [],
  maps: [], dirty: true,
};

// ---------------- tien ich ----------------
function toast(text, level = "info", ms = 3500) {
  const d = document.createElement("div");
  d.className = "toast " + level;
  d.textContent = text;
  $("#toasts").appendChild(d);
  setTimeout(() => d.remove(), ms);
}

async function api(path, method = "GET", body) {
  const opt = { method, headers: {} };
  if (body !== undefined) { opt.headers["Content-Type"] = "application/json"; opt.body = JSON.stringify(body); }
  let r;
  try { r = await fetch(path, opt); } catch (e) { toast("Mất kết nối tới robot", "error"); throw e; }
  const j = await r.json().catch(() => ({ ok: false, error: "Phản hồi không hợp lệ" }));
  if (!j.ok) { toast(j.error || "Lỗi", "error", 6000); throw new Error(j.error); }
  return j;
}

const fmt = (v, n = 2) => (v === null || v === undefined || Number.isNaN(v)) ? "–" : Number(v).toFixed(n);
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const wrapAng = (a) => Math.atan2(Math.sin(a), Math.cos(a));

// ---------------- WebSocket ----------------
function connect() {
  const ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
  S.ws = ws;
  ws.onopen = () => { S.connected = true; updateChips(); };
  ws.onclose = () => { S.connected = false; updateChips(); setTimeout(connect, 1500); };
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    switch (m.t) {
      case "state": onState(m); break;
      case "status": S.status = m; renderStatus(); updateChips(); break;
      case "scan": S.scan = m.pts || []; S.scanFrame = m.frame; S.dirty = true; break;
      case "plan": S.plan = m.pts || []; S.dirty = true; break;
      case "map": onMap(m); break;
      case "map_clear": S.map = null; S.mapImg = null; S.plan = []; S.fitted = false; S.dirty = true; break;
      case "toast": toast(m.text, m.level || "info", 6000); break;
    }
  };
}

function sendCmd(vx, vy, wz) {
  if (S.ws && S.ws.readyState === 1) S.ws.send(JSON.stringify({ t: "cmd", vx, vy, wz }));
}

function onMap(m) {
  const img = new Image();
  img.onload = () => {
    S.map = m; S.mapImg = img; S.dirty = true;
    if (!S.fitted) { fitView(); S.fitted = true; }
  };
  img.src = "data:image/png;base64," + m.png;
}

let lastMode = null, lastMap = null;
function onState(m) {
  const prev = S.state;
  S.state = m;
  S.dirty = true;
  if (m.mode !== lastMode || m.map !== lastMap) {
    lastMode = m.mode; lastMap = m.map;
    onModeChanged();
  }
  $$("#modes button").forEach((b) => b.classList.toggle("active", b.dataset.mode === m.mode));
  $$("#modes button").forEach((b) => (b.disabled = m.busy));
  // banner
  const bn = $("#banner");
  if (m.busy) { bn.hidden = false; bn.className = "banner busy"; bn.textContent = "⏳ " + (m.mode_msg || "Đang chuyển chế độ..."); }
  else if (m.mode === "navigation" && !m.localized) {
    bn.hidden = false; bn.className = "banner";
    bn.textContent = "Robot chưa biết vị trí: chọn 📍 Đặt vị trí, bấm vào chỗ robot đứng và kéo theo hướng đầu robot.";
  } else if (m.mode === "off") { bn.hidden = false; bn.className = "banner"; bn.textContent = "Robot đang tắt. Chọn Lái tay để bật đế + lidar."; }
  else bn.hidden = true;
  renderNav();
  updateChips();
  if (prev && prev.nav && m.nav && prev.nav.status === "active" && m.nav.status !== "active") {
    const lv = m.nav.status === "succeeded" ? "info" : (m.nav.status === "aborted" ? "error" : "warn");
    toast(m.nav.detail || m.nav.status, lv, 5000);
  }
}

function onModeChanged() {
  const nav = S.state.mode === "navigation";
  $$("#tools button[data-need]").forEach((b) => (b.hidden = S.state.mode !== b.dataset.need));
  if (!nav && S.tool !== "pan") setTool("pan");
  $("#savecard").hidden = S.state.mode !== "mapping";
  if (S.state.mode === "mapping" || S.state.mode === "manual") S.follow = true;
  $("#btn-follow").classList.toggle("active", S.follow);
  S.fitted = false;
  loadMaps();
  loadRoutes();
}

function updateChips() {
  const set = (id, cls, txt) => { const e = $(id); e.className = "chip " + cls; if (txt) e.textContent = txt; };
  set("#chip-conn", S.connected ? "ok" : "bad", S.connected ? "Web" : "Mất kết nối");
  const st = S.status, run = S.state && S.state.mode !== "off";
  if (st) {
    const jsr = st.rates.joint_states, scr = st.rates.scan;
    const esp = st.devices[S.settings ? S.settings.robot.esp32_port : "/dev/esp32"];
    const lid = st.devices[S.settings ? S.settings.robot.lidar_port : "/dev/ydlidar"];
    set("#chip-esp", jsr > 10 ? "ok" : (esp === false ? "bad" : (run ? "warn" : "")), "ESP32" + (esp === false ? " (không thấy cổng)" : ""));
    set("#chip-lidar", scr > 3 ? "ok" : (lid === false ? "bad" : (run ? "warn" : "")), "Lidar" + (lid === false ? " (không thấy cổng)" : ""));
  }
  const loc = $("#chip-loc");
  if (S.state && S.state.mode === "navigation") {
    loc.hidden = false;
    set("#chip-loc", S.state.localized ? "ok" : "warn", S.state.localized ? "Đã định vị" : "Chưa định vị");
  } else loc.hidden = true;
}

// ---------------- Che do ----------------
$$("#modes button").forEach((b) => b.addEventListener("click", async () => {
  const mode = b.dataset.mode;
  if (S.state && S.state.mode === mode) return;
  if (mode === "off" && !confirm("Tắt đế robot và lidar?")) return;
  if (S.state && S.state.mode === "mapping" && !confirm("Rời chế độ vẽ bản đồ? Bản đồ chưa lưu sẽ mất.")) return;
  b.classList.add("pending");
  try { await api("/api/mode", "POST", { mode }); } finally { setTimeout(() => b.classList.remove("pending"), 800); }
}));

$("#estop").addEventListener("click", () => { estopLocal(); api("/api/estop", "POST"); });
function estopLocal() { Joy.reset(); sendCmd(0, 0, 0); toast("Đã dừng khẩn cấp", "warn"); }

// ---------------- Ban do: ve ----------------
const cv = $("#map"), ctx = cv.getContext("2d");
function resize() {
  const r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  if (!S.fitted) fitView();
  S.dirty = true;
}
window.addEventListener("resize", resize);

const W = () => cv.getBoundingClientRect().width, H = () => cv.getBoundingClientRect().height;
const w2s = (x, y) => [S.view.ox + x * S.view.s, S.view.oy - y * S.view.s];
const s2w = (px, py) => [(px - S.view.ox) / S.view.s, (S.view.oy - py) / S.view.s];

function centerOn(x, y) { S.view.ox = W() / 2 - x * S.view.s; S.view.oy = H() / 2 + y * S.view.s; }
function fitView() {
  if (S.map) {
    const m = S.map, mw = m.w * m.res, mh = m.h * m.res;
    S.view.s = Math.max(5, Math.min(W() / mw, H() / mh) * 0.92);
    centerOn(m.ox + mw / 2, m.oy + mh / 2);
  } else {
    S.view.s = 60;
    const p = S.state && S.state.pose;
    centerOn(p ? p[0] : 0, p ? p[1] : 0);
  }
  S.dirty = true;
}
function zoomAt(px, py, f) {
  const [wx, wy] = s2w(px, py);
  S.view.s = Math.max(3, Math.min(600, S.view.s * f));
  S.view.ox = px - wx * S.view.s; S.view.oy = py + wy * S.view.s;
  S.dirty = true;
}

function drawGrid() {
  const s = S.view.s, step = s > 25 ? 1 : (s > 8 ? 5 : 10);
  const [x0, y1] = s2w(0, 0), [x1, y0] = s2w(W(), H());
  ctx.lineWidth = 1;
  for (let x = Math.floor(x0 / step) * step; x <= x1; x += step) {
    const [px] = w2s(x, 0);
    ctx.strokeStyle = x === 0 ? "#2c3a4a" : "#1a212b";
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, H()); ctx.stroke();
  }
  for (let y = Math.floor(y0 / step) * step; y <= y1; y += step) {
    const [, py] = w2s(0, y);
    ctx.strokeStyle = y === 0 ? "#2c3a4a" : "#1a212b";
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(W(), py); ctx.stroke();
  }
}

function arrow(x, y, yaw, len, color, width = 2) {
  const [px, py] = w2s(x, y), L = len * S.view.s;
  const ex = px + Math.cos(yaw) * L, ey = py - Math.sin(yaw) * L;
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width;
  ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(ex, ey); ctx.stroke();
  const h = Math.max(7, L * 0.3);
  ctx.beginPath(); ctx.moveTo(ex, ey);
  ctx.lineTo(ex - h * Math.cos(yaw - 0.45), ey + h * Math.sin(yaw - 0.45));
  ctx.lineTo(ex - h * Math.cos(yaw + 0.45), ey + h * Math.sin(yaw + 0.45));
  ctx.closePath(); ctx.fill();
}

function drawRobot(p, faded) {
  const [x, y, yaw] = p, [px, py] = w2s(x, y), s = S.view.s;
  ctx.save();
  ctx.translate(px, py); ctx.rotate(-yaw);
  ctx.globalAlpha = faded ? 0.4 : 1;
  ctx.fillStyle = "rgba(45,212,191,0.25)"; ctx.strokeStyle = "#2dd4bf"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.rect(-FOOT.l / 2 * s, -FOOT.w / 2 * s, FOOT.l * s, FOOT.w * s); ctx.fill(); ctx.stroke();
  ctx.fillStyle = "#2dd4bf";
  const t = Math.max(6, FOOT.w * s * 0.35);
  ctx.beginPath(); ctx.moveTo(FOOT.l / 2 * s, 0); ctx.lineTo(FOOT.l / 2 * s - t, -t * 0.7); ctx.lineTo(FOOT.l / 2 * s - t, t * 0.7);
  ctx.closePath(); ctx.fill();
  ctx.restore();
}

function drawWaypoints(wps, cur, color) {
  if (!wps.length) return;
  ctx.setLineDash([6, 5]); ctx.strokeStyle = color; ctx.lineWidth = 1.5;
  ctx.beginPath();
  wps.forEach((w, i) => { const [px, py] = w2s(w.x, w.y); i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); });
  if (S.route.loop && wps.length > 2) { const [px, py] = w2s(wps[0].x, wps[0].y); ctx.lineTo(px, py); }
  ctx.stroke(); ctx.setLineDash([]);
  wps.forEach((w, i) => {
    const c = i === cur ? "#4ade80" : color;
    arrow(w.x, w.y, w.yaw, 0.3, c, 2);
    const [px, py] = w2s(w.x, w.y);
    ctx.fillStyle = "#0d1117"; ctx.strokeStyle = c; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(px, py, 10, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    ctx.fillStyle = c; ctx.font = "bold 11px system-ui"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillText(String(i + 1), px, py);
  });
}

function draw() {
  requestAnimationFrame(draw);
  const st = S.state;
  if (S.follow && st && st.pose && !S.drag) {
    const [px, py] = w2s(st.pose[0], st.pose[1]);
    const m = 0.25;
    if (px < W() * m || px > W() * (1 - m) || py < H() * m || py > H() * (1 - m)) { centerOn(st.pose[0], st.pose[1]); S.dirty = true; }
  }
  if (!S.dirty) return;
  S.dirty = false;
  ctx.clearRect(0, 0, W(), H());
  drawGrid();
  if (S.mapImg && S.map) {
    const m = S.map, [px, py] = w2s(m.ox, m.oy + m.h * m.res);
    ctx.imageSmoothingEnabled = S.view.s * m.res < 3;
    ctx.drawImage(S.mapImg, px, py, m.w * m.res * S.view.s, m.h * m.res * S.view.s);
  }
  // lo trinh dang sua / dang chay
  const nav = st && st.nav;
  const running = nav && nav.status === "active" && nav.kind === "route";
  drawWaypoints(S.route.wps, running && nav.route === S.route.name ? nav.waypoint : -1, "#fbbf24");
  // duong di
  if (S.plan.length > 2) {
    ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 2.5; ctx.beginPath();
    for (let i = 0; i < S.plan.length; i += 2) { const [px, py] = w2s(S.plan[i], S.plan[i + 1]); i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); }
    ctx.stroke();
  }
  // dich
  if (nav && nav.status === "active" && nav.target) arrow(nav.target[0], nav.target[1], nav.target[2], 0.4, "#f472b6", 3);
  // scan
  const sz = Math.max(2, Math.min(4, S.view.s * 0.03));
  ctx.fillStyle = "#ff4d6d";
  for (let i = 0; i < S.scan.length; i += 2) {
    const [px, py] = w2s(S.scan[i], S.scan[i + 1]);
    ctx.fillRect(px - sz / 2, py - sz / 2, sz, sz);
  }
  if (st && st.pose) drawRobot(st.pose, st.mode === "navigation" && st.frame !== "map");
  // mui ten dang keo
  if (S.drag && S.drag.kind !== "pan") {
    const d = S.drag, yaw = d.yaw;
    const col = { pose: "#4ade80", goal: "#f472b6", wp: "#fbbf24" }[d.kind];
    arrow(d.wx, d.wy, yaw, Math.max(0.4, Math.hypot(d.cx - d.wx, d.cy - d.wy)), col, 3);
  }
}

// ---------------- Ban do: thao tac ----------------
function setTool(t) {
  S.tool = t;
  $$("#tools button").forEach((b) => b.classList.toggle("active", b.dataset.tool === t));
  cv.style.cursor = t === "pan" ? "grab" : "crosshair";
}
$$("#tools button").forEach((b) => b.addEventListener("click", () => setTool(b.dataset.tool)));
$("#btn-fit").addEventListener("click", () => { S.follow = false; $("#btn-follow").classList.remove("active"); fitView(); });
$("#btn-follow").addEventListener("click", () => {
  S.follow = !S.follow; $("#btn-follow").classList.toggle("active", S.follow);
  if (S.follow && S.state && S.state.pose) { centerOn(S.state.pose[0], S.state.pose[1]); S.dirty = true; }
});
$("#btn-zin").addEventListener("click", () => zoomAt(W() / 2, H() / 2, 1.3));
$("#btn-zout").addEventListener("click", () => zoomAt(W() / 2, H() / 2, 1 / 1.3));

cv.addEventListener("wheel", (e) => { e.preventDefault(); const r = cv.getBoundingClientRect(); zoomAt(e.clientX - r.left, e.clientY - r.top, e.deltaY < 0 ? 1.15 : 1 / 1.15); }, { passive: false });

function localXY(e) { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }

cv.addEventListener("pointerdown", (e) => {
  cv.setPointerCapture(e.pointerId);
  const [x, y] = localXY(e);
  S.pointers.set(e.pointerId, [x, y]);
  if (S.pointers.size === 2) {                      // chum 2 ngon: phong to
    const [a, b] = [...S.pointers.values()];
    S.drag = { kind: "pinch", d0: Math.hypot(a[0] - b[0], a[1] - b[1]), s0: S.view.s, mid: [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2] };
    return;
  }
  const [wx, wy] = s2w(x, y);
  if (S.tool === "pan") { S.drag = { kind: "pan", x, y, ox: S.view.ox, oy: S.view.oy }; cv.style.cursor = "grabbing"; }
  else S.drag = { kind: S.tool, wx, wy, cx: wx, cy: wy, yaw: 0 };
});

cv.addEventListener("pointermove", (e) => {
  const [x, y] = localXY(e);
  const [wx, wy] = s2w(x, y);
  $("#readout").textContent = `x ${wx.toFixed(2)}  y ${wy.toFixed(2)} m` + (S.state && S.state.frame ? `  (${S.state.frame})` : "");
  if (!S.pointers.has(e.pointerId)) return;
  S.pointers.set(e.pointerId, [x, y]);
  const d = S.drag;
  if (!d) return;
  if (d.kind === "pinch" && S.pointers.size === 2) {
    const [a, b] = [...S.pointers.values()];
    const f = (Math.hypot(a[0] - b[0], a[1] - b[1]) / d.d0) * d.s0 / S.view.s;
    zoomAt(d.mid[0], d.mid[1], f);
  } else if (d.kind === "pan") {
    S.view.ox = d.ox + (x - d.x); S.view.oy = d.oy + (y - d.y);
    if (Math.hypot(x - d.x, y - d.y) > 5 && S.follow) { S.follow = false; $("#btn-follow").classList.remove("active"); }
    S.dirty = true;
  } else if (d.kind !== "pinch") {
    d.cx = wx; d.cy = wy;
    if (Math.hypot(wx - d.wx, wy - d.wy) > 0.05) d.yaw = Math.atan2(wy - d.wy, wx - d.wx);
    S.dirty = true;
  }
});

function endPointer(e) {
  S.pointers.delete(e.pointerId);
  const d = S.drag;
  if (!d) return;
  if (d.kind === "pinch") { if (S.pointers.size === 0) S.drag = null; return; }
  S.drag = null;
  S.dirty = true;
  if (d.kind === "pan") { cv.style.cursor = "grab"; return; }
  if (e.type === "pointercancel") return;
  let yaw = d.yaw;
  if (Math.hypot(d.cx - d.wx, d.cy - d.wy) < 0.15) yaw = (S.state && S.state.pose) ? S.state.pose[2] : 0;
  const p = { x: +d.wx.toFixed(3), y: +d.wy.toFixed(3), yaw: +yaw.toFixed(3) };
  if (d.kind === "pose") { api("/api/initialpose", "POST", p).then(() => toast("Đã đặt vị trí ban đầu")); setTool("pan"); }
  else if (d.kind === "goal") { api("/api/goal", "POST", p).then(() => toast("Đã gửi đích")); setTool("pan"); }
  else if (d.kind === "wp") { S.route.wps.push(p); renderWps(); }
}
cv.addEventListener("pointerup", endPointer);
cv.addEventListener("pointercancel", endPointer);

// ---------------- Lai tay ----------------
const Joy = {
  jx: 0, jy: 0, rot: 0, keys: new Set(), active: false, wasMoving: false,
  reset() { this.jx = this.jy = this.rot = 0; this.keys.clear(); moveKnob(0, 0); $$(".rot button").forEach((b) => b.classList.remove("on")); },
};
const pad = $("#pad"), knob = $("#knob");
function moveKnob(nx, ny) { const R = 54; knob.style.left = 54 + nx * R + "px"; knob.style.top = 54 + ny * R + "px"; }
function padEvent(e) {
  const r = pad.getBoundingClientRect(), R = r.width / 2 - 20;
  let dx = (e.clientX - r.left - r.width / 2) / R, dy = (e.clientY - r.top - r.height / 2) / R;
  const n = Math.hypot(dx, dy);
  if (n > 1) { dx /= n; dy /= n; }
  Joy.jx = Math.abs(dx) < 0.08 ? 0 : dx; Joy.jy = Math.abs(dy) < 0.08 ? 0 : dy;
  moveKnob(dx, dy);
}
pad.addEventListener("pointerdown", (e) => { pad.setPointerCapture(e.pointerId); Joy.active = true; padEvent(e); });
pad.addEventListener("pointermove", (e) => { if (Joy.active) padEvent(e); });
const padUp = () => { Joy.active = false; Joy.jx = Joy.jy = 0; moveKnob(0, 0); };
pad.addEventListener("pointerup", padUp); pad.addEventListener("pointercancel", padUp);

function holdButton(id, val) {
  const b = $(id);
  const on = (e) => { e.preventDefault(); b.setPointerCapture(e.pointerId); Joy.rot = val; b.classList.add("on"); };
  const off = () => { if (Joy.rot === val) Joy.rot = 0; b.classList.remove("on"); };
  b.addEventListener("pointerdown", on); b.addEventListener("pointerup", off); b.addEventListener("pointercancel", off);
}
holdButton("#rot-l", 1); holdButton("#rot-r", -1);

const speed = $("#speed");
speed.addEventListener("input", () => { $("#speed-v").textContent = speed.value + "%"; localStorage.setItem("speed", speed.value); });
if (localStorage.getItem("speed")) { speed.value = localStorage.getItem("speed"); $("#speed-v").textContent = speed.value + "%"; }

const KEYMAP = { w: 1, s: 1, a: 1, d: 1, q: 1, e: 1 };
window.addEventListener("keydown", (e) => {
  if (e.target.matches("input, select, textarea")) return;
  const k = e.key.toLowerCase();
  if (k === " ") { e.preventDefault(); estopLocal(); api("/api/estop", "POST"); return; }
  if (KEYMAP[k]) { Joy.keys.add(k); e.preventDefault(); }
});
window.addEventListener("keyup", (e) => Joy.keys.delete(e.key.toLowerCase()));
window.addEventListener("blur", () => Joy.reset());
document.addEventListener("visibilitychange", () => { if (document.hidden) Joy.reset(); });

setInterval(() => {
  const t = (S.state && S.state.teleop) || { max_linear: 0.3, max_angular: 0.8 };
  const k = speed.value / 100, K = Joy.keys;
  let fx = -Joy.jy, fy = -Joy.jx, fr = Joy.rot;
  if (K.has("w")) fx = 1; if (K.has("s")) fx = -1;
  if (K.has("a")) fy = 1; if (K.has("d")) fy = -1;
  if (K.has("q")) fr = 1; if (K.has("e")) fr = -1;
  const vx = fx * t.max_linear * k, vy = fy * t.max_linear * k, wz = fr * t.max_angular * k;
  const moving = Math.abs(vx) + Math.abs(vy) + Math.abs(wz) > 1e-3;
  if (moving || Joy.wasMoving) sendCmd(+vx.toFixed(3), +vy.toFixed(3), +wz.toFixed(3));
  Joy.wasMoving = moving;
}, 100);

// ---------------- Dan duong ----------------
const NAVST = { idle: "Rảnh", active: "Đang chạy", succeeded: "Hoàn thành", aborted: "Thất bại", canceled: "Đã hủy" };
function renderNav() {
  const st = S.state, n = st.nav, nav = st.mode === "navigation";
  $("#navcard").style.opacity = nav ? 1 : 0.5;
  const rows = [["Trạng thái", NAVST[n.status] || n.status], ["Chi tiết", n.detail || "–"]];
  if (n.kind === "goal" && n.distance !== null) rows.push(["Còn lại", fmt(n.distance) + " m"]);
  if (n.kind === "route") {
    rows.push(["Lộ trình", n.route], ["Điểm", `${Math.min((n.waypoint ?? 0) + 1, n.total)} / ${n.total}`]);
    if (n.loop_count) rows.push(["Số vòng xong", n.loop_count]);
  }
  $("#navinfo").innerHTML = rows.map(([k, v]) => `<b>${k}</b><span>${esc(v)}</span>`).join("");
  $("#nav-cancel").disabled = n.status !== "active";
  $("#navhint").textContent = !nav ? "Chuyển sang chế độ Dẫn đường để dùng." :
    (!st.localized ? "Đặt vị trí ban đầu trước (công cụ 📍 trên bản đồ)." : "Chọn 🎯 Đặt đích rồi bấm và kéo trên bản đồ, hoặc chạy một lộ trình.");
}
$("#nav-cancel").addEventListener("click", () => api("/api/cancel", "POST"));

// ---------------- Tab ----------------
$$("#tabs button").forEach((b) => b.addEventListener("click", () => {
  $$("#tabs button").forEach((x) => x.classList.toggle("active", x === b));
  $$(".tab").forEach((t) => (t.hidden = t.id !== "tab-" + b.dataset.tab));
  if (b.dataset.tab === "maps") loadMaps();
  if (b.dataset.tab === "routes") loadRoutes();
  if (b.dataset.tab === "logs") loadLogs();
  if (b.dataset.tab === "settings") loadSettings();
}));

// ---------------- Ban do: quan ly ----------------
async function loadMaps() {
  const j = await api("/api/maps").catch(() => null);
  if (!j) return;
  S.maps = j.maps;
  const cur = S.state && S.state.map;
  $("#maplist").innerHTML = j.maps.length ? j.maps.map((m) => `
    <div class="mapitem">
      <img src="/api/maps/${encodeURIComponent(m.name)}/image.png?t=${m.mtime}" alt="">
      <div>
        <div class="name">${esc(m.name)} ${m.name === j.default ? '<span class="badge">mặc định</span>' : ""}
          ${m.name === cur ? '<span class="badge cur">đang dùng</span>' : ""}</div>
        <div class="meta">${m.error ? "Lỗi: " + esc(m.error) : `${m.size_m[0]} × ${m.size_m[1]} m · ${m.routes} lộ trình · ${new Date(m.mtime * 1000).toLocaleString("vi-VN")}`}</div>
        <div class="btns">
          <button class="go" data-act="nav" data-name="${esc(m.name)}">Dẫn đường</button>
          <button data-act="default" data-name="${esc(m.name)}">Mặc định</button>
          <button data-act="rename" data-name="${esc(m.name)}">Đổi tên</button>
          <button class="danger" data-act="delete" data-name="${esc(m.name)}">Xóa</button>
        </div>
      </div>
    </div>`).join("") : '<p class="hint">Chưa có bản đồ. Chọn chế độ Vẽ bản đồ để tạo.</p>';
  const sel = $("#set-default_map");
  if (sel) fillMapSelect(sel);
}
$("#maplist").addEventListener("click", async (e) => {
  const b = e.target.closest("button[data-act]");
  if (!b) return;
  const name = b.dataset.name;
  if (b.dataset.act === "nav") {
    if (S.state.mode === "mapping" && !confirm("Rời chế độ vẽ bản đồ? Bản đồ chưa lưu sẽ mất.")) return;
    await api("/api/mode", "POST", { mode: "navigation", map: name }); toast(`Đang bật dẫn đường với ${name}`);
  } else if (b.dataset.act === "default") { await api(`/api/maps/${name}/default`, "POST"); loadMaps(); }
  else if (b.dataset.act === "rename") {
    const nn = prompt("Tên mới (không dấu, không khoảng trắng):", name);
    if (nn && nn !== name) { await api(`/api/maps/${name}/rename`, "POST", { new: nn }); loadMaps(); }
  } else if (b.dataset.act === "delete") {
    if (confirm(`Xóa bản đồ "${name}" và các lộ trình của nó?`)) { await api(`/api/maps/${name}`, "DELETE"); loadMaps(); }
  }
});
$("#maps-refresh").addEventListener("click", loadMaps);
$("#save-map").addEventListener("click", async () => {
  const name = $("#save-name").value.trim();
  if (!name) { toast("Nhập tên bản đồ", "warn"); return; }
  $("#save-map").disabled = true;
  try {
    await api("/api/maps/save", "POST", { name, overwrite: $("#save-over").checked });
    toast(`Đã lưu bản đồ ${name}`); loadMaps();
  } finally { $("#save-map").disabled = false; }
});

// ---------------- Lo trinh ----------------
function routeMap() { return S.state && S.state.mode === "navigation" ? S.state.map : null; }
async function loadRoutes() {
  const m = routeMap();
  $("#rt-map").textContent = m || "–";
  $("#rt-editor").style.display = m ? "" : "none";
  if (!m) {
    $("#routelist").innerHTML = "";
    $("#rt-hint").textContent = "Lộ trình gắn với từng bản đồ. Bật chế độ Dẫn đường với bản đồ cần dùng để xem, sửa và chạy lộ trình.";
    S.route.wps = []; S.dirty = true;
    return;
  }
  $("#rt-hint").textContent = "Thêm điểm: chọn ➕ rồi bấm và kéo trên bản đồ (kéo để chọn hướng). Robot đi qua các điểm theo thứ tự.";
  const j = await api(`/api/routes/${m}`).catch(() => null);
  if (!j) return;
  S.routes = j.routes;
  const run = S.state.nav.status === "active" && S.state.nav.kind === "route";
  $("#routelist").innerHTML = j.routes.length ? j.routes.map((r) => `
    <div class="routeitem">
      <div class="nm">${esc(r.name)}<small>${r.points} điểm${r.loop ? " · lặp" : ""}</small></div>
      <button class="go" data-act="run" data-name="${esc(r.name)}">Chạy</button>
      <button data-act="edit" data-name="${esc(r.name)}">Sửa</button>
      <button class="danger" data-act="del" data-name="${esc(r.name)}">Xóa</button>
    </div>`).join("") : '<p class="hint">Chưa có lộ trình cho bản đồ này.</p>';
  renderRoute();
}
$("#routelist").addEventListener("click", async (e) => {
  const b = e.target.closest("button[data-act]");
  if (!b) return;
  const m = routeMap(), name = b.dataset.name;
  if (b.dataset.act === "run") { await api(`/api/routes/${m}/${name}/run`, "POST"); await editRoute(name); toast(`Chạy lộ trình ${name}`); }
  else if (b.dataset.act === "edit") editRoute(name);
  else if (b.dataset.act === "del" && confirm(`Xóa lộ trình "${name}"?`)) { await api(`/api/routes/${m}/${name}`, "DELETE"); loadRoutes(); }
});
async function editRoute(name) {
  const j = await api(`/api/routes/${routeMap()}/${name}`);
  S.route = { name, loop: j.route.loop, pause: j.route.pause_s || 0, wps: j.route.waypoints };
  renderRoute();
}
function renderRoute() {
  $("#rt-name").value = S.route.name; $("#rt-loop").checked = S.route.loop; $("#rt-pause").value = S.route.pause;
  renderWps();
}
function renderWps() {
  const n = S.state && S.state.nav, cur = n && n.status === "active" && n.kind === "route" && n.route === S.route.name ? n.waypoint : -1;
  $("#rt-wps").innerHTML = S.route.wps.map((w, i) => `
    <tr class="${i === cur ? "cur" : ""}"><td>${i + 1}</td><td>${fmt(w.x)}</td><td>${fmt(w.y)}</td><td>${Math.round(w.yaw * DEG)}°</td>
    <td><button data-i="${i}" data-a="up">↑</button><button data-i="${i}" data-a="down">↓</button><button data-i="${i}" data-a="rm">✕</button></td></tr>`).join("")
    || '<tr><td colspan="5" class="hint">Chưa có điểm</td></tr>';
  S.dirty = true;
}
$("#rt-wps").addEventListener("click", (e) => {
  const b = e.target.closest("button[data-a]");
  if (!b) return;
  const i = +b.dataset.i, w = S.route.wps;
  if (b.dataset.a === "rm") w.splice(i, 1);
  else if (b.dataset.a === "up" && i > 0) [w[i - 1], w[i]] = [w[i], w[i - 1]];
  else if (b.dataset.a === "down" && i < w.length - 1) [w[i + 1], w[i]] = [w[i], w[i + 1]];
  renderWps();
});
$("#rt-name").addEventListener("input", (e) => (S.route.name = e.target.value.trim()));
$("#rt-loop").addEventListener("change", (e) => { S.route.loop = e.target.checked; S.dirty = true; });
$("#rt-pause").addEventListener("change", (e) => (S.route.pause = Math.max(0, +e.target.value || 0)));
$("#rt-addtool").addEventListener("click", () => setTool("wp"));
$("#rt-addrobot").addEventListener("click", () => {
  const st = S.state;
  if (!st || !st.pose || st.frame !== "map") { toast("Robot chưa định vị trên bản đồ", "warn"); return; }
  S.route.wps.push({ x: st.pose[0], y: st.pose[1], yaw: st.pose[2] }); renderRoute();
});
$("#rt-clear").addEventListener("click", () => { if (confirm("Xóa hết các điểm?")) { S.route.wps = []; renderRoute(); } });
$("#rt-new").addEventListener("click", () => { S.route = { name: "", loop: false, pause: 0, wps: [] }; renderRoute(); setTool("wp"); });
async function saveRoute() {
  const m = routeMap();
  if (!S.route.name) { toast("Nhập tên lộ trình", "warn"); throw new Error("no name"); }
  await api(`/api/routes/${m}/${S.route.name}`, "PUT", { waypoints: S.route.wps, loop: S.route.loop, pause_s: S.route.pause });
  await loadRoutes();
}
$("#rt-save").addEventListener("click", async () => { await saveRoute(); toast("Đã lưu lộ trình"); });
$("#rt-run").addEventListener("click", async () => {
  await saveRoute();
  await api(`/api/routes/${routeMap()}/${S.route.name}/run`, "POST");
  setTool("pan"); toast(`Chạy lộ trình ${S.route.name}`);
});

// ---------------- Trang thai ----------------
function kv(rows) { return rows.map(([k, v]) => `<b>${k}</b><span>${v}</span>`).join(""); }
let statusTick = 0;
function renderStatus() {
  if ($("#tab-status").hidden) return;
  const st = S.status, s = S.state;
  if (!st || !s) return;
  const p = s.pose;
  $("#st-pose").innerHTML = kv([["Khung", s.frame || "–"], ["x", p ? fmt(p[0]) + " m" : "–"], ["y", p ? fmt(p[1]) + " m" : "–"],
    ["Hướng", p ? Math.round(p[2] * DEG) + "°" : "–"]]);
  const t = s.twist;
  $("#st-vel").innerHTML = kv([["Tiến", fmt(t[0]) + " m/s"], ["Ngang", fmt(t[1]) + " m/s"], ["Xoay", fmt(t[2]) + " rad/s"]]);
  const mx = Math.max(5, ...st.wheels.map(Math.abs));
  $("#st-wheels").innerHTML = ["FL", "FR", "RL", "RR"].map((n, i) => {
    const v = st.wheels[i], f = Math.abs(v) / mx * 50;
    return `<div class="bar"><span>${n}</span><div class="tr"><div class="fl" style="left:${v >= 0 ? 50 : 50 - f}%;width:${f}%"></div></div><span class="v">${fmt(v, 1)}</span></div>`;
  }).join("");
  $("#st-imu").innerHTML = kv([["Xoay z", fmt(st.imu.wz, 3) + " rad/s"], ["Gia tốc x", fmt(st.imu.ax)], ["Gia tốc y", fmt(st.imu.ay)], ["Gia tốc z", fmt(st.imu.az)]]);
  const R = st.rates;
  $("#st-rates").innerHTML = kv([["/joint_states", R.joint_states + " Hz"], ["/scan", R.scan + " Hz"], ["IMU", R.imu + " Hz"], ["EKF odom", R.odom + " Hz"]]);
  const y = st.sys;
  $("#st-sys").innerHTML = kv([["CPU", y.cpu + " %"], ["RAM", y.mem + " %"], ["Nhiệt độ", y.temp ? Math.round(y.temp) + " °C" : "–"], ["Tải", y.load.join(" ")],
    ...Object.entries(st.devices).map(([d, ok]) => [d, ok ? "có" : '<span style="color:var(--bad)">không thấy</span>'])]);
  const pr = (x) => x.alive ? `<span style="color:var(--ok)">chạy</span> · ${x.uptime}s` : (x.returncode === null ? "tắt" : `<span style="color:var(--bad)">dừng (mã ${x.returncode})</span>`);
  $("#st-procs").innerHTML = kv([["Đế + lidar", pr(st.procs.robot)], ["SLAM / Nav2", pr(st.procs.stack)]]);
}
$("#robot-restart").addEventListener("click", async () => {
  if (confirm("Khởi động lại đế + lidar? Robot sẽ dừng vài giây.")) await api("/api/robot/restart", "POST");
});

// ---------------- Cai dat ----------------
const SPEC = [
  ["teleop", "Lái tay", [["max_linear", "Tốc độ tối đa", "m/s", 0.01], ["max_angular", "Tốc độ xoay tối đa", "rad/s", 0.05]]],
  ["nav", "Dẫn đường", [["max_vel_x", "Tốc độ tiến tối đa", "m/s", 0.01], ["max_vel_y", "Tốc độ đi ngang tối đa", "m/s", 0.01],
    ["max_vel_theta", "Tốc độ xoay tối đa", "rad/s", 0.05], ["inflation_radius", "Vùng đệm quanh vật cản", "m · áp dụng khi bật lại dẫn đường", 0.01],
    ["xy_goal_tolerance", "Sai số vị trí đích", "m · áp dụng khi bật lại dẫn đường", 0.01], ["yaw_goal_tolerance", "Sai số hướng đích", "rad · áp dụng khi bật lại dẫn đường", 0.01]]],
  ["robot", "Robot · cần khởi động lại đế", [["wheel_radius", "Bán kính bánh", "m", 0.0001], ["lx_plus_ly", "lx + ly (hiệu dụng)", "m", 0.0005],
    ["esp32_port", "Cổng ESP32", "", "text"], ["lidar_port", "Cổng lidar", "", "text"]]],
  ["system", "Hệ thống", [["default_map", "Bản đồ mặc định", "", "map"], ["autostart_base", "Tự bật đế khi khởi động", "", "bool"],
    ["auto_initial_pose", "Tự đặt vị trí cuối khi dẫn đường", "CHỈ bật nếu robot không bị dời khi tắt; luôn kiểm tra lại tia lidar khớp tường", "bool"]]],
];
function fillMapSelect(sel) {
  const v = sel.value || (S.settings && S.settings.system.default_map);
  sel.innerHTML = S.maps.map((m) => `<option>${esc(m.name)}</option>`).join("");
  sel.value = v;
}
async function loadSettings() {
  const j = await api("/api/settings").catch(() => null);
  if (!j) return;
  S.settings = j.settings; S.limits = j.limits; S.defaults = j.defaults;
  renderSettings(j.settings);
}
function renderSettings(cfg) {
  $("#setform").innerHTML = SPEC.map(([sec, title, fields]) => `<fieldset><legend>${title}</legend>${fields.map(([k, label, unit, step]) => {
    const id = `set-${k}`, v = cfg[sec][k], lim = S.limits[`${sec}.${k}`];
    let input;
    if (step === "bool") input = `<input type="checkbox" id="${id}" ${v ? "checked" : ""}>`;
    else if (step === "text") input = `<input type="text" id="${id}" value="${esc(v)}">`;
    else if (step === "map") input = `<select id="${id}"><option>${esc(v)}</option></select>`;
    else input = `<input type="number" id="${id}" value="${v}" step="${step}" ${lim ? `min="${lim[0]}" max="${lim[1]}"` : ""}>`;
    return `<div class="field"><label for="${id}">${label}<small>${unit}${lim ? ` · ${lim[0]}–${lim[1]}` : ""}</small></label>${input}</div>`;
  }).join("")}</fieldset>`).join("");
  const sel = $("#set-default_map");
  if (S.maps.length) fillMapSelect(sel); else loadMaps();
}
function readSettings() {
  const out = {};
  SPEC.forEach(([sec, , fields]) => {
    out[sec] = {};
    fields.forEach(([k, , , step]) => {
      const el = $(`#set-${k}`);
      out[sec][k] = step === "bool" ? el.checked : (step === "text" || step === "map" ? el.value.trim() : parseFloat(el.value));
    });
  });
  return out;
}
$("#set-save").addEventListener("click", async () => {
  const j = await api("/api/settings", "POST", readSettings());
  S.settings = j.settings;
  $("#set-notes").innerHTML = j.notes.map((n) => `<div>• ${esc(n)}</div>`).join("");
  toast("Đã lưu cài đặt");
});
$("#set-defaults").addEventListener("click", () => { if (S.defaults) renderSettings(S.defaults); toast("Đã điền giá trị mặc định, bấm Lưu để áp dụng", "warn"); });

// ---------------- Nhat ky ----------------
async function loadLogs() {
  const j = await api(`/api/logs?proc=${$("#log-proc").value}&n=300`).catch(() => null);
  if (!j) return;
  const box = $("#logbox"), atEnd = box.scrollTop + box.clientHeight >= box.scrollHeight - 20;
  box.textContent = j.lines.join("\n") || "(chưa có)";
  if (atEnd) box.scrollTop = box.scrollHeight;
}
$("#log-proc").addEventListener("change", loadLogs);
$("#log-refresh").addEventListener("click", loadLogs);
setInterval(() => { if (!$("#tab-logs").hidden && $("#log-auto").checked) loadLogs(); }, 2000);
setInterval(() => { if (!$("#tab-routes").hidden) renderWps(); }, 1000);

// ---------------- Khoi dong ----------------
resize();
setTool("pan");
$("#btn-follow").classList.toggle("active", S.follow);
connect();
loadSettings();
requestAnimationFrame(draw);
