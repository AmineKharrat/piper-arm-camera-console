"use strict";
// Piper web console — frontend.
// Telemetry: poll /api/state at 10 Hz. Motion: hold-to-move jog with a server-side dead-man;
// the browser also stops jogs on release, pointer loss, tab hide and page close.

const JOG_TICK_MS = 120;     // resend cadence while a jog button is held (< server dead-man)
const POLL_MS = 100;         // 10 Hz telemetry
const CAM_MS = 500;          // camera frame refresh
const SIM_MS = 100;          // MuJoCo sim render refresh (10 Hz)
const ONBOARD_MS = 100;      // eye-in-hand onboard view refresh (10 Hz)

const $ = (id) => document.getElementById(id);
const NJ = 6;
let limits = [[-150,150],[0,180],[-170,0],[-100,100],[-70,70],[-120,120]];
let st = null;
const rows = [];

// ----------------------------------------------------------------- networking
async function post(path, body) {
  try {
    const r = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body || {}),
    });
    const j = await r.json();
    if (j && j.state) render(j.state);
    return j;
  } catch (e) { /* transient — next poll recovers */ }
}

// ----------------------------------------------------------------- jog (hold-to-move)
const heldTimers = {};   // axis -> interval id

function startJog(axis, dir, btn) {
  if (!canMove()) return;
  if (heldTimers[axis]) return;
  btn.classList.add("held");
  post("/api/jog", { axis, dir });                       // immediate
  heldTimers[axis] = setInterval(() => post("/api/jog", { axis, dir }), JOG_TICK_MS);
}
function stopJog(axis, btn) {
  if (heldTimers[axis]) { clearInterval(heldTimers[axis]); delete heldTimers[axis]; }
  if (btn) btn.classList.remove("held");
  post("/api/jog_stop", { axis });
}
function stopAllJogs() {
  let any = false;
  for (const a in heldTimers) { clearInterval(heldTimers[a]); delete heldTimers[a]; any = true; }
  document.querySelectorAll(".jog.held").forEach((b) => b.classList.remove("held"));
  if (any) {
    // beacon survives page unload; falls back to fetch otherwise
    const blob = new Blob([JSON.stringify({ axis: "all" })], { type: "application/json" });
    if (!(navigator.sendBeacon && navigator.sendBeacon("/api/jog_stop", blob))) {
      post("/api/jog_stop", { axis: "all" });
    }
  }
}

// ----------------------------------------------------------------- build joint rows
function buildRows() {
  const host = $("jointRows");
  for (let j = 1; j <= NJ; j++) {
    const row = document.createElement("div");
    row.className = "jrow";
    row.innerHTML = `
      <div class="jname">J${j}</div>
      <div class="jbar-wrap">
        <div class="jvals">
          <span class="cur" data-cur>0.0°</span>
          <span class="tgt" data-tgt>→ 0.0°</span>
          <span class="lim" data-lim></span>
        </div>
        <div class="jbar"><div class="zero" data-zero></div><div class="fill" data-fill></div><div class="tick" data-tick></div></div>
      </div>
      <button class="jog" data-neg disabled>–</button>
      <button class="jog" data-pos disabled>+</button>`;
    host.appendChild(row);
    const r = {
      cur: row.querySelector("[data-cur]"), tgt: row.querySelector("[data-tgt]"),
      lim: row.querySelector("[data-lim]"), fill: row.querySelector("[data-fill]"),
      tick: row.querySelector("[data-tick]"), zero: row.querySelector("[data-zero]"),
      neg: row.querySelector("[data-neg]"), pos: row.querySelector("[data-pos]"),
    };
    bindJog(r.neg, j, -1);
    bindJog(r.pos, j, +1);
    rows.push(r);
  }
}

function bindJog(btn, axis, dir) {
  btn.addEventListener("pointerdown", (e) => {
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch (_) {}
    startJog(axis, dir, btn);
  });
  const end = (e) => { stopJog(axis, btn); };
  btn.addEventListener("pointerup", end);
  btn.addEventListener("pointercancel", end);
  // contextmenu (long-press / right-click) shouldn't strand a held button
  btn.addEventListener("contextmenu", (e) => e.preventDefault());
}

// ----------------------------------------------------------------- render
function pct(v, lo, hi) { return Math.max(0, Math.min(1, (v - lo) / (hi - lo))); }

function canMove() { return st && st.connected && st.enabled && !st.estopped; }

function render(s) {
  st = s;
  if (s.limits && s.limits.length === NJ) limits = s.limits;

  for (let j = 0; j < NJ; j++) {
    const r = rows[j], lo = limits[j][0], hi = limits[j][1];
    const cur = s.joints[j], tgt = s.targets[j];
    r.cur.textContent = cur.toFixed(1) + "°";
    r.tgt.textContent = "→ " + tgt.toFixed(1) + "°";
    r.lim.textContent = `[${Math.round(lo)}, ${Math.round(hi)}]`;
    r.fill.style.width = (pct(cur, lo, hi) * 100) + "%";
    r.tick.style.left = (pct(tgt, lo, hi) * 100) + "%";
    r.zero.style.left = (pct(0, lo, hi) * 100) + "%";
  }

  // connection / enable / mode pills
  setPill($("conn"), s.connected, s.connected ? "linked" : "no link");
  setPill($("enState"), s.enabled && !s.estopped, s.estopped ? "E-STOPPED" : (s.enabled ? "ENABLED" : "DISABLED"));
  $("mode").textContent = s.mode;

  $("estopBanner").classList.toggle("hidden", !s.estopped);
  const err = $("errBanner");
  if (s.error) { err.textContent = "⚠ " + s.error; err.classList.remove("hidden"); }
  else err.classList.add("hidden");

  // button availability
  const move = canMove();
  const animating = s.mode === "animate";
  const following = s.mode === "follow";
  const busy = animating || following;   // a self-driving mode owns the arm -> lock manual controls
  rows.forEach((r) => { r.neg.disabled = !move || busy; r.pos.disabled = !move || busy; });
  $("home").disabled = !move || busy;
  // while a routine runs, only its own button stays live (as a Stop); the others lock out
  setAnimBtn($("animate"), "wave", false, "Wave / Animate", move, busy, s.anim, s.anim_loop);
  setAnimBtn($("animateBig"), "dance", false, "Dance (big motion)", move, busy, s.anim, s.anim_loop);
  setAnimBtn($("animateLoop"), "dance", true, "Loop Dance ∞", move, busy, s.anim, s.anim_loop);
  setFollowBtn($("follow"), s, move, animating, following);
  $("gripper").disabled = !move;
  $("gripOpen").disabled = !move;
  $("gripClose").disabled = !move;
  $("disable").disabled = !(s.connected && s.enabled);

  // speed slider reflects server cap
  const sp = $("speed");
  sp.max = s.speed_cap; sp.min = s.speed_min;
  if (document.activeElement !== sp) { sp.value = s.speed_pct; $("speedVal").textContent = s.speed_pct; }

  // sim view (MuJoCo) — panel only appears when the backend is running in SIM mode
  $("simCard").classList.toggle("hidden", !s.sim);

  // onboard (eye-in-hand) view + face-tracking state — appears when vision is available
  $("onboardCard").classList.toggle("hidden", !s.vision);
  const fo = s.follow || {};
  if (following && fo.locked) setPill($("faceState"), true, "tracking");
  else if (following) setPill($("faceState"), false, "searching…");
  else setPill($("faceState"), false, "idle");

  // camera availability
  if (s.camera) updateCam(s.camera);

  $("footState").textContent =
    `J(°): [${s.joints.map((v) => v.toFixed(1)).join(", ")}]  ·  speed ${s.speed_pct}%  ·  mode ${s.mode}` +
    (s.can_fps != null ? `  ·  CAN ${s.can_fps} fps` : "") +
    (s.error ? `  ·  ${s.error}` : "");
}

function setPill(el, good, text) {
  el.textContent = text;
  el.classList.toggle("pill-good", !!good);
  el.classList.toggle("pill-bad", !good);
}

function setAnimBtn(btn, name, loop, label, move, animating, which, whichLoop) {
  const active = animating && which === name && !!whichLoop === loop;
  btn.disabled = !move || (animating && !active);  // lock other animation buttons while one runs
  btn.textContent = active ? (loop ? "Stop loop" : "Stop") : label;
  btn.classList.toggle("active", active);
}

function setFollowBtn(btn, s, move, animating, following) {
  // stays live while following (so it acts as Stop); otherwise needs move + vision + no other mode
  btn.disabled = following ? false : (!move || animating || !s.vision);
  btn.textContent = following ? "Stop following" : "Follow person";
  btn.classList.toggle("active", following);
  btn.title = s.vision ? "" : "vision unavailable (OpenCV/cascade not installed)";
}

// ----------------------------------------------------------------- camera
function updateCam(cam) {
  const anyLive = (cam.color && cam.color.available) || (cam.depth && cam.depth.available);
  setPill($("camState"), anyLive, anyLive ? "live" : "offline");
  toggleCam("camColor", cam.color && cam.color.available);
  toggleCam("camDepth", cam.depth && cam.depth.available);
}
function toggleCam(imgId, on) {
  const frame = $(imgId).closest(".cam-frame");
  frame.classList.toggle("live", !!on);
}
function refreshSim() {
  if (!st || !st.sim) return;
  $("simView").src = "/api/sim.jpg?t=" + Date.now();
}
function refreshOnboard() {
  if (!st || !st.vision) return;
  $("onboardView").src = "/api/onboard.jpg?t=" + Date.now();
}
function refreshCam() {
  if (!st || !st.camera) return;
  const t = Date.now();
  if (st.camera.color && st.camera.color.available) $("camColor").src = "/api/camera/color.png?t=" + t;
  if (st.camera.depth && st.camera.depth.available) $("camDepth").src = "/api/camera/depth.png?t=" + t;
}

// ----------------------------------------------------------------- poll loop
async function poll() {
  try {
    const r = await fetch("/api/state");
    render(await r.json());
  } catch (e) {
    if (st) { st.connected = false; setPill($("conn"), false, "no link"); }
  }
}

// ----------------------------------------------------------------- wiring
function init() {
  buildRows();

  $("estop").addEventListener("click", () => post("/api/estop"));
  $("enable").addEventListener("click", () => post("/api/enable"));
  $("disable").addEventListener("click", () => {
    if (confirm("Disable powers off the motors — the arm goes LIMP and will drop under gravity if raised.\n\nMove it to a low/folded pose first. Continue?"))
      post("/api/disable");
  });
  $("home").addEventListener("click", () => {
    if (confirm("Home moves ALL joints to zero (large motion). Clear the workspace and keep a hand on E-STOP.\n\nContinue?"))
      post("/api/home");
  });
  $("animate").addEventListener("click", () => post("/api/animate", { routine: "wave" }));
  $("animateBig").addEventListener("click", () => post("/api/animate", { routine: "dance" }));
  $("animateLoop").addEventListener("click", () => post("/api/animate", { routine: "dance", loop: true }));
  $("follow").addEventListener("click", () => {
    // stopping is always safe; starting drives to a look pose first (a larger motion)
    if (st && st.mode === "follow") { post("/api/follow"); return; }
    if (confirm("Follow person moves the arm to a look-out pose, then tracks a face with the wrist camera. Clear the workspace and keep a hand on E-STOP.\n\nContinue?"))
      post("/api/follow");
  });

  const sp = $("speed");
  sp.addEventListener("input", () => { $("speedVal").textContent = sp.value; });
  sp.addEventListener("change", () => post("/api/speed", { pct: parseInt(sp.value, 10) }));

  $("gripper").addEventListener("change", (e) => post("/api/gripper", { value: parseInt(e.target.value, 10) / 100 }));
  $("gripOpen").addEventListener("click", () => { $("gripper").value = 100; post("/api/gripper", { value: 1 }); });
  $("gripClose").addEventListener("click", () => { $("gripper").value = 0; post("/api/gripper", { value: 0 }); });

  // global safety nets — stop all motion on pointer loss / tab hide / unload
  window.addEventListener("pointerup", () => stopAllJogs());
  window.addEventListener("blur", () => stopAllJogs());
  document.addEventListener("visibilitychange", () => { if (document.hidden) stopAllJogs(); });
  window.addEventListener("pagehide", () => stopAllJogs());
  window.addEventListener("beforeunload", () => stopAllJogs());
  // keyboard E-STOP
  window.addEventListener("keydown", (e) => { if (e.key === "Escape") post("/api/estop"); });

  poll();
  setInterval(poll, POLL_MS);
  setInterval(refreshCam, CAM_MS);
  setInterval(refreshSim, SIM_MS);
  setInterval(refreshOnboard, ONBOARD_MS);
}

document.addEventListener("DOMContentLoaded", init);
