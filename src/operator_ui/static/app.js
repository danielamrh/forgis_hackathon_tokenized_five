// C-06 operator UI frontend. Plain JS, no build step. All safety checks are repeated in the backend.
"use strict";

const $ = (id) => document.getElementById(id);
// One id per browser TAB (sessionStorage): a second tab is a separate session and starts as viewer.
// It survives a reload, so the driver keeps control after F5.
const clientId = sessionStorage.getItem("c06_client") || (crypto.randomUUID ? crypto.randomUUID() : String(Math.random()).slice(2));
sessionStorage.setItem("c06_client", clientId);
let myName = localStorage.getItem("c06_name") || "";

let S = null;            // latest status from the backend
let wsOk = false;
let stepLin = 5, stepRot = 1;
let toastTimer = null;
let wizardOpen = false;

// ------------------------------------------------------------------ backend calls
async function api(path, body = {}, { quiet = false, retried = false } = {}) {
  let res, data;
  try {
    res = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" },
                              body: JSON.stringify({ client: clientId, ...body }) });
    data = await res.json().catch(() => ({}));
  } catch (e) {
    toast("UI backend not reachable → is the UI process still running?", true, String(e));
    return null;
  }
  if (res.ok) return data;
  if (data.code === "need_ack" && !retried) {
    const yes = await confirmEstop();
    if (!yes) return null;
    await api("/api/ack");
    return api(path, body, { quiet, retried: true });
  }
  if (!quiet) toast(data.error || `Refused (${res.status})`, true);
  return null;
}

// ------------------------------------------------------------------ live status
function connectWs() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws?client=${encodeURIComponent(clientId)}&name=${encodeURIComponent(myName)}`);
  ws.onopen = () => { wsOk = true; };
  ws.onmessage = (ev) => { S = JSON.parse(ev.data); render(); };
  ws.onclose = () => { wsOk = false; render(); setTimeout(connectWs, 1000); };
  ws.onerror = () => ws.close();
  setInterval(() => { if (ws.readyState === 1) ws.send(JSON.stringify({ type: "hb", name: myName })); }, 5000);
}

// Why motion is not allowed right now (null = allowed). One line, plain words.
function motionBlock({ needReady = true } = {}) {
  if (!wsOk || !S) return "UI backend not connected.";
  if (!S.lock.you_are_driver) return S.lock.driver_name ? `View only: ${S.lock.driver_name} is driving.` : "Take control first.";
  const code = S.status.code;
  if (code === "disconnected") return "No connection to the cell.";
  if (code === "stale") return "Robot data is stale.";
  if (code === "estop" || code === "protective_stop") return "Stopped: press Recover first.";
  if (S.busy) return `Robot is busy: ${S.busy}.`;
  if (needReady && code === "disabled") return "Motors are off: press Enable.";
  if (needReady && code === "freedrive") return "Freedrive is on: turn it off first.";
  return null;
}

function setDisabled(els, reason) {
  els.forEach((el) => { el.disabled = !!reason; el.title = reason || el.dataset.tip || ""; });
}

const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(v) ? "–" : Number(v).toFixed(d));

function render() {
  if (!wsOk || !S) {
    $("light").className = "light grey";
    $("status-text").textContent = "UI backend offline";
    $("status-next").textContent = "Start it with: python -m src.operator_ui";
    setDisabled(document.querySelectorAll(".jog, #g-open, #g-close, #g-move"), "UI backend not connected.");
    return;
  }
  const st = S.status;
  $("light").className = `light ${st.level}`;
  $("status-text").textContent = st.text;
  $("status-next").textContent = st.next;
  $("f-age").textContent = S.age_s == null ? "–" : `${S.age_s.toFixed(2)} s`;
  $("f-mode").textContent = S.mode || "–";
  $("f-enabled").textContent = S.connected ? (S.enabled ? "on" : "off") : "–";
  $("f-mock").classList.toggle("hidden", !S.mock);
  $("mock-panel").classList.toggle("hidden", !S.mock);
  $("now").textContent = S.busy ? S.busy : (st.code === "ready" ? "idle" : st.text);

  // lock
  const L = S.lock;
  $("driver-text").textContent = L.you_are_driver ? `You are driving (${myName})`
    : L.driver_name ? `View only · ${L.driver_name} is driving` : "No driver · view only";
  $("btn-take").classList.toggle("hidden", L.you_are_driver);
  $("btn-take").textContent = L.driver_name ? "Take over…" : "Take control";
  $("btn-release").classList.toggle("hidden", !L.you_are_driver);

  // banner
  const showBanner = ["red", "amber", "grey", "blue"].includes(st.level);
  $("banner").className = `banner ${st.level}` + (showBanner ? "" : " hidden");
  $("banner-text").textContent = `${st.text} → ${st.next}`;
  const drv = L.you_are_driver;
  $("banner-recover").classList.toggle("hidden", !(drv && (st.code === "estop" || st.code === "protective_stop")));
  $("banner-enable").classList.toggle("hidden", !(drv && st.code === "disabled"));
  $("banner-freedrive-off").classList.toggle("hidden", !(drv && st.code === "freedrive"));

  // readouts
  const t = S.tcp_mm || [], r = S.rpy_deg || [];
  ["x", "y", "z"].forEach((k, i) => ($(`r-${k}`).textContent = fmt(t[i])));
  ["rx", "ry", "rz"].forEach((k, i) => ($(`r-${k}`).textContent = fmt(r[i])));
  const f = S.force_est_N || [];
  $("r-force").textContent = f.length && f[0] != null ? `Fx ${fmt(f[0])} · Fy ${fmt(f[1])} · Fz ${fmt(f[2])}` : "not available";
  $("r-wrench").textContent = S.wrench_available ? "" : "(F/T sensor: not available, estimate from motor currents)";
  const g = S.gripper || {};
  $("g-width").textContent = fmt(g.width_mm);
  $("g-grip").textContent = g.grip_detected ? "holding something" : "empty";

  // limits
  const lim = S.limits;
  const maxMm = Math.round(lim.max_lin_speed * 1000);
  const sp = $("speed");
  if (+sp.max !== maxMm) { sp.max = maxMm; if (+sp.value > maxMm) sp.value = maxMm; }
  $("speed-val").textContent = sp.value;
  $("speed-max").textContent = `(max ${maxMm})`;
  $("zfloor").textContent = lim.z_min_mm == null ? "not set (no workspace box on this cell!)" : `${fmt(lim.z_min_mm)} mm`;
  $("zfloor").className = lim.z_min_mm == null ? "warn" : "";

  // what is allowed
  const jogReason = motionBlock();
  setDisabled(document.querySelectorAll(".jog"), jogReason);
  $("jog-reason").textContent = jogReason || "";
  const gripReason = motionBlock({ needReady: false });
  setDisabled([$("g-open"), $("g-close"), $("g-move")], gripReason);
  $("grip-reason").textContent = gripReason || "";
  const ctl = drv ? null : "Take control first.";
  setDisabled([$("btn-zfloor"), $("btn-zclear")], ctl || (S.busy ? "Robot is busy." : null));

  // cameras
  document.querySelectorAll(".cam").forEach((el) => {
    const cam = el.dataset.cam, info = (S.cameras || {})[cam];
    const label = (S.camera_labels || {})[cam];
    if (label) el.querySelector(".cam-title").textContent = label;
    const msg = el.querySelector(".cam-msg");
    if (!info) { msg.textContent = "Camera not configured"; msg.classList.remove("hidden"); return; }
    msg.textContent = info.error || (info.ok ? "" : "Waiting for image…");
    msg.classList.toggle("hidden", info.ok && !info.error);
    el.querySelector(".snap").disabled = !info.ok;
  });

  // action log
  const ul = $("actions");
  const rows = (S.actions || []).slice().reverse().map((a) =>
    `<li>${a.time} · <b>${esc(a.who)}</b> · ${esc(a.action)} · <span class="${a.result === "error" ? "err" : ""}">${esc(a.result)}</span></li>`).join("");
  if (ul.dataset.html !== rows) { ul.innerHTML = rows; ul.dataset.html = rows; }

  // errors from the robot worker
  if (S.last_error && S.last_error.time !== render.lastErrT) {
    render.lastErrT = S.last_error.time;
    toast(S.last_error.text, true, S.last_error.details);
  }
}

const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

// ------------------------------------------------------------------ cameras (~3 fps)
function camLoop() {
  document.querySelectorAll(".cam").forEach((el) => {
    const cam = el.dataset.cam, info = S && (S.cameras || {})[cam];
    if (!info || !info.ok) return;
    const img = el.querySelector("img");
    if (img.dataset.loading) return;
    img.dataset.loading = "1";
    const next = new Image();
    next.onload = () => { img.src = next.src; delete img.dataset.loading; };
    next.onerror = () => { delete img.dataset.loading; };
    next.src = `/api/camera/${cam}.jpg?t=${Date.now()}`;
  });
}

// ------------------------------------------------------------------ toast + modals
function toast(text, isError = false, details = "") {
  $("toast").className = "toast" + (isError ? " error" : "");
  $("toast-text").textContent = text;
  $("toast-details").textContent = details || "";
  $("toast-details").classList.add("hidden");
  $("toast-details-link").classList.toggle("hidden", !details);
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => $("toast").classList.add("hidden"), isError ? 8000 : 2500);
}
$("toast-details-link").onclick = (e) => { e.preventDefault(); $("toast-details").classList.toggle("hidden"); clearTimeout(toastTimer); };

function modal(title, bodyHtml, buttons) {
  return new Promise((resolve) => {
    $("modal-title").textContent = title;
    $("modal-body").innerHTML = bodyHtml;
    const box = $("modal-actions");
    box.innerHTML = "";
    buttons.forEach((b) => {
      const el = document.createElement("button");
      el.className = "btn " + (b.cls || "");
      el.textContent = b.label;
      el.onclick = () => { $("modal").classList.add("hidden"); resolve(b.value); };
      box.appendChild(el);
    });
    $("modal").classList.remove("hidden");
    const first = box.querySelector(".primary, .danger");
    if (first) first.focus();
  });
}
const closeModal = () => $("modal").classList.add("hidden");

function confirmEstop() {
  return modal("Person at the e-stop?",
    "<p>The arm is about to move for the first time in this session.</p><p><b>Is a person standing at the emergency stop?</b></p>",
    [{ label: "No, cancel", value: false, cls: "ghost" }, { label: "Yes, a person is at the e-stop", value: true, cls: "primary" }]);
}

async function askName() {
  const v = await new Promise((resolve) => {
    $("modal-title").textContent = "Your name";
    $("modal-body").innerHTML = `<p>Shown to everyone so they know who is driving.</p><input type="text" id="name-in" maxlength="30" value="${esc(myName)}">`;
    $("modal-actions").innerHTML = "";
    const ok = document.createElement("button");
    ok.className = "btn primary"; ok.textContent = "Continue";
    ok.onclick = () => { closeModal(); resolve($("name-in").value.trim()); };
    $("modal-actions").appendChild(ok);
    $("modal").classList.remove("hidden");
    $("name-in").focus();
    $("name-in").onkeydown = (e) => { if (e.key === "Enter") ok.click(); };
  });
  if (v) { myName = v; localStorage.setItem("c06_name", v); }
  return myName;
}

// Guided recovery: recover() -> enable() -> ready.
async function recoverWizard() {
  if (wizardOpen) return;
  wizardOpen = true;
  const steps = (active, done) => `<ol class="steps">
    <li class="${done > 0 ? "done" : active === 0 ? "active" : ""}">1. Cause removed, e-stop released (twist it out)</li>
    <li class="${done > 1 ? "done" : active === 1 ? "active" : ""}">2. Clear the error (recover)</li>
    <li class="${done > 2 ? "done" : active === 2 ? "active" : ""}">3. Motors on (enable)</li></ol>`;
  try {
    const go = await modal("Recover", steps(0, 0) + "<p>Only continue when the cause is removed and nobody is in the arm's reach.</p>",
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Recover", value: true, cls: "danger" }]);
    if (!go) return;
    if (!(await api("/api/recover"))) return;
    const cleared = await waitFor(() => S && !["estop", "protective_stop"].includes(S.status.code) && !S.busy, 8000);
    if (!cleared) { toast("Still stopped. Is the e-stop released? " + (S ? S.status.next : ""), true); return; }
    if (S.status.code === "disabled") {
      const en = await modal("Recover", steps(2, 2) + "<p>Error cleared. Switch the motors on?</p>",
        [{ label: "Not now", value: false, cls: "ghost" }, { label: "Enable motors", value: true, cls: "primary" }]);
      if (!en) return;
      if (!(await api("/api/enable", { on: true }))) return;
      await waitFor(() => S && S.status.code !== "disabled" && !S.busy, 8000);
    }
    await modal("Ready", steps(3, 3) + `<p>Robot status: <b>${esc(S.status.text)}</b>.</p>`,
      [{ label: "OK", value: true, cls: "primary" }]);
  } finally {
    wizardOpen = false;
  }
}

function waitFor(cond, ms) {
  return new Promise((resolve) => {
    const t0 = Date.now();
    const iv = setInterval(() => {
      if (cond()) { clearInterval(iv); resolve(true); }
      else if (Date.now() - t0 > ms) { clearInterval(iv); resolve(false); }
    }, 150);
  });
}

// ------------------------------------------------------------------ actions
async function doStop() {
  const r = await api("/api/stop");
  if (r) toast("STOP sent");
}
$("btn-stop").onclick = doStop;

$("btn-take").onclick = async () => {
  if (!myName) await askName();
  if (!myName) return;
  let r = await api("/api/control/take", { name: myName }, { quiet: true });
  if (!r && S && S.lock.driver_name) {
    const yes = await modal("Take over control?",
      `<p><b>${esc(S.lock.driver_name)}</b> is driving right now. Taking over makes them view-only.</p>`,
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Take over", value: true, cls: "primary" }]);
    if (!yes) return;
    r = await api("/api/control/take", { name: myName, force: true });
  }
  if (r) toast(r.result);
};
$("btn-release").onclick = () => api("/api/control/release");

$("banner-recover").onclick = recoverWizard;
$("banner-enable").onclick = () => api("/api/enable", { on: true });
$("banner-freedrive-off").onclick = () => api("/api/freedrive", { on: false });

function jog(axis, dir, quiet = false) {
  const step = (axis.startsWith("r") ? stepRot : stepLin) * dir;
  const speed = +$("speed").value / 1000;
  const btn = document.querySelector(`.jog[data-axis="${axis}"][data-dir="${dir}"]`);
  if (btn) { btn.classList.add("flash"); setTimeout(() => btn.classList.remove("flash"), 200); }
  return api("/api/jog", { axis, step, speed }, { quiet });
}
document.querySelectorAll(".jog").forEach((b) => (b.onclick = () => jog(b.dataset.axis, +b.dataset.dir)));

function segment(id, setter) {
  document.querySelectorAll(`#${id} button`).forEach((b) => (b.onclick = () => {
    document.querySelectorAll(`#${id} button`).forEach((x) => x.classList.remove("on"));
    b.classList.add("on");
    setter(+b.dataset.v);
  }));
}
segment("step-lin", (v) => (stepLin = v));
segment("step-rot", (v) => (stepRot = v));
$("speed").oninput = () => ($("speed-val").textContent = $("speed").value);

$("g-open").onclick = () => api("/api/gripper", { action: "open" });
$("g-close").onclick = () => api("/api/gripper", { action: "close" });
$("g-move").onclick = () => api("/api/gripper", { action: "move", width_mm: +$("g-w").value, force_n: +$("g-f").value });

$("btn-zfloor").onclick = async () => {
  const z = S && S.tcp_mm ? S.tcp_mm[2] : null;
  const yes = await modal("Set Z floor?",
    `<p>No Cartesian move will go below the current tool height <b>${fmt(z)} mm</b>.</p><p>Touch the gripper lightly onto the table surface first (e.g. in freedrive), then set the floor.</p>`,
    [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Set floor", value: true, cls: "primary" }]);
  if (yes && (await api("/api/zfloor", { action: "set" }))) toast("Z floor set");
};
$("btn-zclear").onclick = () => api("/api/zfloor", { action: "clear" });

document.querySelectorAll(".snap").forEach((b) => (b.onclick = async () => {
  const r = await api("/api/snapshot", { cam: b.dataset.cam });
  if (r) toast(`Saved data/snapshots/${r.result}`);
}));
document.querySelectorAll("[data-fault]").forEach((b) => (b.onclick = () => api("/api/mock/inject", { fault: b.dataset.fault })));

// ------------------------------------------------------------------ keyboard
const KEYMAP = { ArrowLeft: ["x", -1], ArrowRight: ["x", 1], ArrowUp: ["y", 1], ArrowDown: ["y", -1],
                 PageUp: ["z", 1], PageDown: ["z", -1], q: ["rz", -1], e: ["rz", 1] };
document.addEventListener("keydown", (e) => {
  const typing = ["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName) && e.target.type !== "range";
  // STOP: Esc always, Space everywhere except while typing text
  if (e.key === "Escape" || (e.code === "Space" && !typing)) {
    e.preventDefault();
    if (!e.repeat) doStop();
    if (!$("modal").classList.contains("hidden") && !wizardOpen) closeModal();
    return;
  }
  if (typing || !$("modal").classList.contains("hidden")) return;
  if (["1", "2", "3"].includes(e.key)) {
    const b = document.querySelectorAll("#step-lin button")[+e.key - 1];
    if (b) b.click();
    return;
  }
  const k = KEYMAP[e.key] || KEYMAP[e.key.toLowerCase()];
  if (k) {
    e.preventDefault();
    // Holding a key repeats the step; while the robot is busy the repeat is refused silently.
    if (!motionBlock()) jog(k[0], k[1], e.repeat);
    else if (!e.repeat) toast(motionBlock(), true);
  }
});

// ------------------------------------------------------------------ start
connectWs();
setInterval(camLoop, 333);
render();
