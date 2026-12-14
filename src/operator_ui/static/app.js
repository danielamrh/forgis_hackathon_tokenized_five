// C-06 operator UI frontend. Plain JS, no build step. All safety checks are repeated in the backend.
"use strict";

const $ = (id) => document.getElementById(id);
const $$ = (sel) => [...document.querySelectorAll(sel)];
// One id per browser TAB (sessionStorage): a second tab is a separate session and starts as viewer.
// It survives a reload, so the driver keeps control after F5.
const clientId = sessionStorage.getItem("c06_client") || (crypto.randomUUID ? crypto.randomUUID() : String(Math.random()).slice(2));
sessionStorage.setItem("c06_client", clientId);
let myName = localStorage.getItem("c06_name") || "";

let S = null;            // latest status from the backend
let wsOk = false;
let stepLin = 5, stepRot = 1;
let plotKind = "contact";  // pushpull | contact | force | effort
let ppAutoSwitched = false;   // switch the plot to Push / Pull once when measured fingertip data shows up
let toastTimer = null;
let wizardOpen = false;
const HIST_S = 10;
const hist = [];         // {t, f:[fx,fy,fz], e:[...], w}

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
  ws.onmessage = (ev) => { S = JSON.parse(ev.data); pushHistory(); render(); window.dispatchEvent(new Event("c06-status")); };
  ws.onclose = () => { wsOk = false; render(); setTimeout(connectWs, 1000); };
  ws.onerror = () => ws.close();
  setInterval(() => { if (ws.readyState === 1) ws.send(JSON.stringify({ type: "hb", name: myName })); }, 5000);
}

function pushHistory() {
  if (!S || !S.connected) return;
  const now = Date.now() / 1000;
  const ft = S.fingertip || {};
  hist.push({ t: now, f: S.force_est_N || [], e: S.effort || [], g: S.force_guard || {}, w: S.gripper ? S.gripper.width_mm : null,
              pp: ft.available ? ft.push_pull_n : null, grip: ft.available ? ft.grip_n : null });
  while (hist.length && now - hist[0].t > HIST_S) hist.shift();
}

// Why motion is not allowed right now (null = allowed). One line, plain words.
const READ_ONLY = "Monitor mode: read-only (restart without --monitor to control).";
function motionBlock({ needReady = true } = {}) {
  if (!wsOk || !S) return "UI backend not connected.";
  if (S.read_only) return READ_ONLY;
  if (!S.lock.you_are_driver) return S.lock.driver_name ? `View only: ${S.lock.driver_name} is driving.` : "Take control to use this.";
  const code = S.status.code;
  if (code === "disconnected") return "No connection to the cell.";
  if (code === "stale") return "Robot data is stale.";
  if (code === "estop" || code === "protective_stop") return "Stopped: press Recover first.";
  if (S.busy) return `Robot is busy: ${S.busy}.`;
  if (needReady && code === "disabled") return "Motors are off: press Enable.";
  if (needReady && code === "freedrive") return "Freedrive is on: turn it off first.";
  return null;
}
function driverBlock() {
  if (!wsOk || !S) return "UI backend not connected.";
  if (S.read_only) return READ_ONLY;
  if (!S.lock.you_are_driver) return S.lock.driver_name ? `View only: ${S.lock.driver_name} is driving.` : "Take control to use this.";
  return null;
}

// Red is for real problems (stopped, no connection, stale data). "Take control first" or "motors off" is a
// precondition: shown neutral with a lock, once per card.
const PRECONDITION = /^(Take control|View only|Monitor mode|Motors are off|Freedrive is on|Robot is busy|Teleop is)/;
function tintReasons() {
  $$(".reason").forEach((el) => {
    const t = el.textContent.trim();
    el.classList.toggle("lock", !!t && PRECONDITION.test(t));
  });
}
function setDisabled(els, reason) {
  els.forEach((el) => { el.disabled = !!reason; el.title = reason || el.dataset.tip || ""; });
}

const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(v) ? "–" : Number(v).toFixed(d));
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const setHtml = (el, html) => { if (el.dataset.html !== html) { el.innerHTML = html; el.dataset.html = html; } };

function render() {
  if (!wsOk || !S) {
    $("light").className = "light grey";
    $("status-text").textContent = "UI backend offline";
    $("status-next").textContent = "Start it with: python -m src.operator_ui";
    setDisabled($$(".jog, #g-open, #g-close, #g-move"), "UI backend not connected.");
    return;
  }
  renderTop();
  renderCell();
  renderForce();
  renderPushPull();
  renderForceRail();
  renderTeach();
  renderLog();
  renderSkills();
  renderRecord();
  tintReasons();
  drawPlots();
  if (S.last_error && S.last_error.time !== render.lastErrT) {
    render.lastErrT = S.last_error.time;
    toast(S.last_error.text, true, S.last_error.details);
  }
}

// TOKENIZED FIVE sits exactly in the middle of the bar whenever that spot is free; when the controls on the right
// reach into the middle (narrow window, long state text) it falls back to the centre of the free space instead.
function placeTeam() {
  const bar = $("topbar"), team = document.querySelector(".cb-team");
  if (!bar || !team) return;
  team.classList.remove("abs");
  const range = document.createRange();
  range.selectNodeContents(team);
  const w = range.getBoundingClientRect().width;
  const B = bar.getBoundingClientRect();
  let leftEdge = B.left;
  for (let el = team.previousElementSibling; el; el = el.previousElementSibling) {
    const r = el.getBoundingClientRect();
    if (r.width) { leftEdge = r.right; break; }
  }
  let rightEdge = B.right;
  for (let el = team.nextElementSibling; el; el = el.nextElementSibling) {
    const r = el.getBoundingClientRect();
    if (r.width) { rightEdge = r.left; break; }
  }
  const mid = B.left + B.width / 2;
  team.classList.toggle("abs", mid - w / 2 > leftEdge + 16 && mid + w / 2 < rightEdge - 16);
}
window.addEventListener("resize", placeTeam);

function renderTop() {
  const st = S.status, sk = S.skill || {}, L = S.lock;
  // ---- state: one place, large. A running skill shows its step ("Inserting · End A · try 2").
  let big = st.text, sub = st.next;
  if (sk.running && sk.current) {
    const c = sk.current;
    big = `${STEP_LABEL[c.step] || c.step} · End ${c.end}${c.attempt > 1 ? ` · try ${c.attempt}` : ""}`;
    const nx = nextStepText(sk);
    const rec = (sk.plan || []).filter((p) => p.recovery || p.attempt > 1).length;
    sub = [nx ? `Next: ${nx}` : "Last step", `${fmt(sk.elapsed_s, 0)} s`, rec ? `${rec} recover${rec > 1 ? "ies" : "y"}` : ""]
      .filter(Boolean).join(" · ");
  } else if (S.read_only) {
    sub = ["red", "amber"].includes(st.level) ? `${st.next} (at the cell or in the control UI)`
      : "Watching only · this UI sends no commands (STOP still works)";
  } else if (st.code === "ready") {
    sub = "Next: jog, teach a pose, or start a run";
  }
  $("light").className = `light ${st.level}`;
  $("status-text").textContent = big;
  $("status-next").textContent = sub;
  $("topbar").className = `cbar state-${st.level}`;
  placeTeam();

  // ---- telemetry: real numbers with units
  const age = S.age_s;
  const ageEl = $("tele-age");
  ageEl.textContent = age == null ? "–" : age < 1 ? `${Math.round(age * 1000)} ms` : `${age.toFixed(1)} s`;
  ageEl.className = age != null && age > 0.3 ? "warn" : "";
  $("tele-mode").textContent = S.mode ? String(S.mode).replace(/_/g, " ") : "–";
  const ft = S.fingertip || {}, ftEl = $("tele-ft");
  if (ft.available && ft.push_pull_n != null) {
    const v = ft.push_pull_n;
    $("tele-ft-label").textContent = "Push / pull";
    ftEl.textContent = `${v > 0 ? "+" : v < 0 ? "−" : ""}${Math.abs(v).toFixed(1)} N`;
    ftEl.className = Math.abs(v) < 0.5 ? "" : v > 0 ? "push" : "pull";
  } else {
    const g = S.force_guard || {};
    $("tele-ft-label").textContent = "Contact (est.)";
    ftEl.textContent = g.contact_n == null ? "–" : `${g.contact_n.toFixed(0)} N`;
    ftEl.className = g.level === "red" ? "pull" : g.level === "yellow" ? "warn" : "";
  }

  // ---- mode chips
  const env = $("chip-env");
  env.textContent = S.read_only ? "Monitor · read-only" : S.mock ? "Mock robot" : "Real robot";
  env.className = `cb-chip ${S.read_only ? "monitor" : S.mock ? "mock" : "real"}`;
  $("chip-try").classList.toggle("hidden", !S.try);
  if (S.try) $("chip-try").textContent = `Try · ${S.try.elapsed_s.toFixed(0)} s`;
  $$(".mock-panel").forEach((p) => p.classList.toggle("hidden", !S.mock));
  $("driver-text").textContent = S.read_only ? "Watching only"
    : L.you_are_driver ? `Driving · ${myName}`
    : L.driver_name ? `View only · ${L.driver_name} drives` : "No driver";
  $("btn-take").classList.toggle("hidden", L.you_are_driver || S.read_only);
  $("btn-take").textContent = L.driver_name ? "Take over…" : "Take control";
  $("btn-take").classList.toggle("cta", !L.driver_name);   // the one thing to do first: make it obvious
  $("btn-release").classList.toggle("hidden", !L.you_are_driver);

  // ---- the action needed now sits next to the state (no extra banner row)
  const drv = L.you_are_driver;
  // Recover also while the motors are off: a controller fault (e.g. from the gripper) keeps the arm "disabled"
  // even after Enable, and only clearing the error helps. There it is the secondary button, next to Enable.
  const stopped = st.code === "estop" || st.code === "protective_stop";
  $("banner-recover").classList.toggle("hidden", !(drv && (stopped || st.code === "disabled")));
  $("banner-recover").classList.toggle("danger", stopped);
  $("banner-recover").classList.toggle("ghost", !stopped);
  $("banner-recover").title = stopped ? "" : "Motors stay off after Enable? Clear the robot's error first.";
  $("banner-enable").classList.toggle("hidden", !(drv && st.code === "disabled"));
  $("banner-freedrive-off").classList.toggle("hidden", !(drv && st.code === "freedrive"));

  // action logs (Cell + Log screens)
  const rows = (S.actions || []).slice().reverse().map((a) =>
    `<li>${a.time} · <b>${esc(a.who)}</b> · ${esc(a.action)} · <span class="${a.result === "error" ? "err" : ""}">${esc(a.result)}</span></li>`).join("");
  $$(".actions").forEach((ul) => setHtml(ul, rows));
  const last = (S.actions || []).slice(-1)[0];
  $("log-sum").textContent = last ? `${last.time} · ${last.action} · ${last.result}` : "";

  // cameras (all screens)
  $$(".cam").forEach((el) => {
    const cam = el.dataset.cam, info = (S.cameras || {})[cam];
    const label = (S.camera_labels || {})[cam];
    if (label) el.querySelector(".cam-title").textContent = label;
    const msg = el.querySelector(".cam-msg");
    if (!info) { msg.textContent = "Camera not configured"; msg.classList.remove("hidden"); return; }
    msg.textContent = info.error || (info.ok ? "" : "Waiting for image…");
    msg.classList.toggle("hidden", info.ok && !info.error);
    el.querySelector(".snap").disabled = !info.ok;
  });
}

function renderCell() {
  const t = S.tcp_mm || [], r = S.rpy_deg || [];
  ["x", "y", "z"].forEach((k, i) => ($(`r-${k}`).textContent = fmt(t[i])));
  ["rx", "ry", "rz"].forEach((k, i) => ($(`r-${k}`).textContent = fmt(r[i])));
  const g = S.gripper || {};
  $$(".g-width").forEach((el) => (el.textContent = fmt(g.width_mm)));
  $$(".g-grip").forEach((el) => (el.textContent = g.grip_detected ? "holding something" : "empty"));
  $$(".force-src").forEach((el) => (el.textContent = S.fingertip && S.fingertip.available ? "measured at the fingertips"
    : S.force_est_N && S.force_est_N[0] != null ? `source: ${S.force_source}` : "force: not available"));

  const lim = S.limits;
  const maxMm = Math.round(lim.max_lin_speed * 1000);
  const sp = $("speed");
  if (+sp.max !== maxMm) { sp.max = maxMm; if (+sp.value > maxMm) sp.value = maxMm; }
  $("speed-val").textContent = sp.value;
  $("speed-max").textContent = `(max ${maxMm})`;
  $("zfloor").textContent = lim.z_min_mm == null ? "not set (no workspace box on this cell!)" : `${fmt(lim.z_min_mm)} mm`;
  $("zfloor").className = lim.z_min_mm == null ? "warn" : "";

  const jogReason = motionBlock();
  setDisabled($$(".jog"), jogReason);
  $("jog-reason").textContent = jogReason || "";
  const gripReason = motionBlock({ needReady: false });
  setDisabled([$("g-open"), $("g-close"), $("g-move")], gripReason);
  $("grip-reason").textContent = gripReason || "";
  setDisabled([$("btn-zfloor"), $("btn-zclear")], driverBlock() || (S.busy ? "Robot is busy." : null));
}

// Contact force against the limit of the current step. The backend stops the arm; this only shows it.
const FORCE_WORD = { green: "OK", yellow: "Careful", red: "Over the limit", none: "No force data" };
const FORCE_STEP = { default: "jog / gripper", transfer: "transfer / go to pose",
                     "insert tap": "insert: tap (standing still)", "insert push": "insert: push (standing still)", "insert move": "insert: while moving",
                     "fingertip tap": "insert: tap, fingertips", "fingertip push": "insert: push, fingertips", "fingertip move": "insert: while moving, fingertips",
                     "carry": "all moves, motor estimate", "fingertip carry": "all moves, fingertips", "fingertip extract": "pull out, fingertips",
                     "model A": "trained model drives, end A", "model B": "trained model drives, end B" };
function renderForce() {
  const g = S.force_guard;
  if (!g) return;
  const measured = !!(S.fingertip && S.fingertip.available);
  // measured push/pull first in every force card; the estimate shrinks to one secondary line
  if (measured) $$(".pp-gauge").forEach((pp) => {
    const fg = pp.parentNode.querySelector(".force-gauge");
    if (fg && fg.compareDocumentPosition(pp) & Node.DOCUMENT_POSITION_FOLLOWING) fg.before(pp);
  });
  $$(".force-gauge").forEach((el) => el.classList.toggle("secondary", measured));
  const full = g.limit_n * 1.3, pct = (v) => `${Math.min(100, (100 * v) / full).toFixed(1)}%`;
  const t = g.last_trip, fresh = t && t.age_s < 8;
  const who = g.armed ? FORCE_STEP[g.step] || g.step : S.jog.on || S.read_only ? "display only, does not stop the arm" : "idle";
  const msg = !fresh ? "" : `<div class="force-trip">${t.stopped ? "■ Arm stopped" : "STOP FAILED: use the e-stop"} · ${esc(t.text)} · ${esc(FORCE_STEP[t.step] || t.step)}</div>`;
  const head = measured
    ? `<div class="fg-head"><span class="fg-name">Safety stop · contact estimate (motor currents)</span><b class="fg-${g.level}">${g.contact_n == null ? "–" : fmt(g.contact_n, 0)} N · ${FORCE_WORD[g.level]}</b>`
      + `<span class="muted">stops at ${fmt(g.limit_n, 0)} N · ${esc(who)} · stops so far: ${g.trips}</span></div>`
    : `<div class="fg-head"><b class="fg-${g.level}">${g.contact_n == null ? "–" : fmt(g.contact_n, 0)} N · ${FORCE_WORD[g.level]}</b>`
      + `<span class="muted">limit ${fmt(g.limit_n, 0)} N · ${esc(who)} · force stops: ${g.trips}</span></div>`;
  const html = head
    + `<div class="fg-bar"><div class="fg-fill fg-bg-${g.level}" style="width:${pct(g.contact_n || 0)}"></div>`
    + `<span class="fg-mark warn" style="left:${pct(g.warn_n)}"></span><span class="fg-mark stop-at" style="left:${pct(g.limit_n)}"></span></div>${msg}`;
  $$(".force-gauge").forEach((el) => setHtml(el, html));
  const steps = Object.keys(g.limits), sel = $("force-step");
  setHtml(sel, steps.map((s) => `<option value="${esc(s)}">${esc(FORCE_STEP[s] || s)}</option>`).join(""));
  if (document.activeElement !== $("force-limit") && !$("force-limit").dataset.edited) $("force-limit").value = g.limits[sel.value];
  const busy = S.busy ? "Robot is busy." : null;
  setDisabled([$("force-zero")], S.read_only ? null : driverBlock() || busy);
  setDisabled([$("force-save")], driverBlock() || busy);
}

function renderTeach() {
  const t = S.tcp_mm || [];
  $("t-pos").textContent = t.length ? `x ${fmt(t[0])} · y ${fmt(t[1])} · z ${fmt(t[2])}` : "–";
  const code = S.status.code;
  const onReason = motionBlock() || null;
  const offReason = driverBlock() || (code !== "freedrive" ? "Freedrive is already off." : null);
  setDisabled([$("fd-on")], code === "freedrive" ? "Freedrive is already on." : onReason);
  setDisabled([$("fd-off")], offReason);
  $("fd-on").classList.toggle("on-state", code === "freedrive");
  $("fd-reason").textContent = code === "freedrive" ? "" : (onReason || "");

  const saveReason = driverBlock() || (!S.connected ? "No connection to the cell." : null) || (S.busy ? `Robot is busy: ${S.busy}.` : null);
  setDisabled([$("pose-save")], saveReason);
  $("save-reason").textContent = saveReason || "";
  $("pose-file").textContent = S.mock ? "configs/poses_mock.yaml (mock only, never used on the real robot)" : "configs/poses.yaml";

  // pose name dropdown: standard names first, ✓ when taught
  const taught = new Set((S.poses || []).map((p) => p.name));
  const std = ["start_A", "start_B", "port_A", "port_B", "approach_start_A", "approach_start_B", "approach_port_A", "approach_port_B", "entry_A", "entry_B", "home"];
  const sel = $("pose-name");
  const optHtml = std.map((n) => `<option value="${n}">${taught.has(n) ? "✓ " : ""}${n}</option>`).join("");
  if (sel.dataset.html !== optHtml) { const v = sel.value; sel.innerHTML = optHtml; sel.dataset.html = optHtml; if (v) sel.value = v; }

  const gotoReason = motionBlock();
  const rows = (S.poses || []).map((p) => `<tr><td><b>${esc(p.name)}</b></td><td>${fmt(p.tcp_mm[0])}</td><td>${fmt(p.tcp_mm[1])}</td>
      <td>${fmt(p.tcp_mm[2])}</td><td class="muted">${esc((p.saved || "").slice(11, 16))} ${esc(p.by || "")}</td>
      <td class="nowrap"><button class="btn small primary goto" data-name="${esc(p.name)}">Go to</button>
      <button class="btn small ghost del" data-name="${esc(p.name)}">Delete</button></td></tr>`).join("")
    || `<tr><td colspan="6" class="muted">No poses yet. Freedrive ON → move the arm → Save pose.</td></tr>`;
  setHtml($("pose-rows"), rows);
  setDisabled($$(".goto"), gotoReason);
  setDisabled($$(".del"), driverBlock());
  $("goto-reason").textContent = (S.poses || []).length ? (gotoReason || "") : "";
}

// Measured push (+) / pull (-) from the RG2-FT fingertips: a fixed 0-50 N scale to each side (ticks every 5 N),
// with the two editable STOP limits as draggable markers (push right, pull left). The DOM is built once per card
// and then only updated, so a marker can be dragged while the 10 Hz status keeps coming.
// Scale at each end of the bar and the plot, N: editable (+-10 / 25 / 50), remembered in this browser.
const PP_RANGES = [10, 25, 50];
let PP_RANGE = PP_RANGES.includes(+localStorage.getItem("c06_pp_range")) ? +localStorage.getItem("c06_pp_range") : 25;
const ppLabelEvery = () => (PP_RANGE <= 25 ? 5 : 10);     // a number at every 5 N tick up to +-25, every 10 N at +-50
const ppSigned = (v) => (v > 0 ? `+${v}` : v < 0 ? `−${-v}` : "0");
const ppPct = (v) => 50 + (Math.max(-PP_RANGE, Math.min(PP_RANGE, v)) / PP_RANGE) * 50;   // -50..+50 N -> 0..100 %
let ppEdit = null;                         // {push, pull} while dragging or typing (not yet saved)
function ppTicksHtml() {
  let h = "";
  for (let v = -PP_RANGE; v <= PP_RANGE; v += 5) {
    const major = v % ppLabelEvery() === 0;
    h += `<span class="pp-tick${major ? " major" : ""}" style="left:${ppPct(v)}%">${major ? `<i>${ppSigned(v)}</i>` : ""}</span>`;
  }
  return h;
}
function buildPushPull(el) {
  el.innerHTML = `<div class="pp-head"><b class="pp-word"></b><span class="fchips"></span></div>`
    + `<div class="pp-bar"><span class="pp-label l">◀ pull</span><span class="pp-label r">push ▶</span>`
    + `<div class="pp-over l"></div><div class="pp-over r"></div>`
    + `<div class="pp-fill"></div><span class="pp-zero"></span>`
    + `<span class="pp-lim pull" data-kind="pull" title="Pull stop limit: drag (needs control)"><b></b></span>`
    + `<span class="pp-lim push" data-kind="push" title="Push stop limit: drag (needs control)"><b></b></span></div>`
    + `<div class="pp-ticks">${ppTicksHtml()}</div>`
    + `<div class="pp-foot muted"><span>pull N</span><span class="pp-peaks"></span><span>push N</span></div>`
    + `<div class="row pp-actions"><button class="btn small pp-zero-btn" title="Part held, not pushed or pulled">Zero push/pull</button>`
    + `<button class="btn small pp-cal-btn" title="Grip the cable, then pull it by hand for 3 s">Calibrate direction…</button>`
    + `<button class="btn small pp-flip-btn" title="A push shows as pull (or the other way round): invert">Flip push ⇄ pull</button>`
    + `<span class="pp-limits"><label class="pp-scale muted" title="Scale of the bar and the plot">Scale ±`
    + ` <select class="pp-range">${PP_RANGES.map((r) => `<option value="${r}"${r === PP_RANGE ? " selected" : ""}>${r}</option>`).join("")}</select> N</label>`
    + `<span class="muted">Stop at</span> push <input type="number" class="pp-in" data-kind="push" min="5" max="50" step="1">`
    + ` pull <input type="number" class="pp-in" data-kind="pull" min="5" max="50" step="1"> <i>N</i>`
    + ` <button class="btn small pp-lim-set">Set</button></span></div>`
    + `<div class="pp-lim-state muted"></div>`;
  el.dataset.built = "1";
  // drag a limit marker
  el.querySelectorAll(".pp-lim").forEach((m) => m.addEventListener("pointerdown", (e) => {
    if (driverBlock()) { toast(driverBlock(), true); return; }
    e.preventDefault();
    m.setPointerCapture(e.pointerId);
    const bar = el.querySelector(".pp-bar");
    const lim = (S.force_guard && S.force_guard.pp_limits) || { push: 15, pull: 40 };
    ppEdit = ppEdit || { ...lim };
    const move = (ev) => {
      const b = bar.getBoundingClientRect();
      const v = ((ev.clientX - b.left) / b.width) * 2 * PP_RANGE - PP_RANGE;
      const n = Math.round(Math.max(5, Math.min(PP_RANGE, m.dataset.kind === "push" ? v : -v)));
      ppEdit[m.dataset.kind] = n;
      renderPushPull();
    };
    const up = () => { m.removeEventListener("pointermove", move); m.removeEventListener("pointerup", up); savePPLimits(); };
    m.addEventListener("pointermove", move);
    m.addEventListener("pointerup", up);
  }));
  el.querySelectorAll(".pp-in").forEach((inp) => {
    inp.addEventListener("input", () => {
      const lim = (S.force_guard && S.force_guard.pp_limits) || { push: 15, pull: 40 };
      ppEdit = ppEdit || { ...lim };
      ppEdit[inp.dataset.kind] = +inp.value;
      renderPushPull();
    });
    inp.addEventListener("keydown", (e) => { if (e.key === "Enter") savePPLimits(); });
  });
  el.querySelector(".pp-lim-set").onclick = savePPLimits;
  el.querySelector(".pp-range").onchange = (e) => {
    PP_RANGE = +e.target.value;
    localStorage.setItem("c06_pp_range", String(PP_RANGE));
    $$(".pp-gauge").forEach((g) => { g.dataset.built = ""; });   // rebuild the ticks on every card
    renderPushPull();
    drawPlots();
  };
}
async function savePPLimits() {
  if (!ppEdit) return;
  const want = { ...ppEdit };
  const r = await api("/api/force/pplimits", want);
  ppEdit = null;
  if (r) toast(`Stop limits: push ${r.result.push} N · pull ${r.result.pull} N (measured)`);
  renderPushPull();
}
function renderPushPull() {
  const ft = S.fingertip;
  if (!ft) return;
  if (ft.available && !ppAutoSwitched) {
    ppAutoSwitched = true;
    const b = document.querySelector('.plot-kind button[data-v="pushpull"]');
    if (b) b.click();
  }
  const g = S.force_guard || {};
  const lim = ppEdit || g.pp_limits || { push: 15, pull: 40 };
  const pushes = hist.map((h) => h.pp ?? 0);
  const pk = { push: Math.max(0, ...pushes), pull: Math.min(0, ...pushes) };
  const canEdit = !driverBlock();
  $$(".pp-gauge").forEach((el) => {
    if (!ft.available) {
      el.dataset.built = "";
      setHtml(el, `<div class="pp-head"><b>Push / Pull</b><span class="muted">fingertip sensors: ${esc(ft.error || "not available")} · push/pull stop limits inactive</span></div>`);
      return;
    }
    if (!el.dataset.built) { el.dataset.html = ""; buildPushPull(el); }
    const v = ft.push_pull_n ?? 0;
    const dir = Math.abs(v) < 0.5 ? "none" : v > 0 ? "push" : "pull";
    const over = (dir === "push" && v > lim.push) || (dir === "pull" && -v > lim.pull);
    const word = el.querySelector(".pp-word");
    word.className = `pp-word pp-${dir}${over ? " pp-over-txt" : ""}`;
    word.innerHTML = dir === "none" ? `${fmt(Math.abs(v), 1)} N <small>no push / pull</small>`
      : `${dir === "push" ? "PUSH" : "PULL"} ${fmt(Math.abs(v), 1)} N <small>of ${dir === "push" ? lim.push : lim.pull} N stop</small>`;
    const chips = `<span class="fchip ok">measured</span>`
      + (ft.calibrated ? "" : `<span class="fchip warn" title="Calibrate direction: grip the cable and pull it by hand">direction not calibrated</span>`)
      + (ft.zeroed ? "" : `<span class="fchip warn" title="Zero push/pull while the part is held still">not zeroed</span>`);
    const ch = el.querySelector(".fchips");
    if (ch.dataset.html !== chips) { ch.innerHTML = chips; ch.dataset.html = chips; }
    const fill = el.querySelector(".pp-fill");
    fill.className = `pp-fill pp-bg-${dir}`;
    const a = ppPct(v);
    fill.style.left = `${Math.min(a, 50)}%`;
    fill.style.width = `${Math.abs(a - 50)}%`;
    el.querySelector(".pp-lim.push").style.left = `${ppPct(lim.push)}%`;
    el.querySelector(".pp-lim.pull").style.left = `${ppPct(-lim.pull)}%`;
    // a limit outside the scale stays visible, pinned at the edge with an arrow
    el.querySelector(".pp-lim.push b").textContent = lim.push > PP_RANGE ? `${lim.push} ›` : `${lim.push}`;
    el.querySelector(".pp-lim.pull b").textContent = lim.pull > PP_RANGE ? `‹ ${lim.pull}` : `${lim.pull}`;
    el.querySelector(".pp-lim.push").classList.toggle("beyond", lim.push > PP_RANGE);
    el.querySelector(".pp-lim.pull").classList.toggle("beyond", lim.pull > PP_RANGE);
    el.querySelector(".pp-over.l").style.width = `${ppPct(-lim.pull)}%`;          // zone beyond the pull limit
    el.querySelector(".pp-over.r").style.left = `${ppPct(lim.push)}%`;            // zone beyond the push limit
    el.querySelectorAll(".pp-lim").forEach((m) => m.classList.toggle("locked", !canEdit));
    el.querySelector(".pp-peaks").textContent = `10 s peaks: pull ${fmt(-pk.pull, 1)} N · push ${fmt(pk.push, 1)} N · grip ${fmt(ft.grip_n, 0)} N`;
    el.querySelectorAll(".pp-in").forEach((inp) => {
      if (document.activeElement !== inp) inp.value = lim[inp.dataset.kind];
      inp.disabled = !canEdit;
    });
    el.querySelector(".pp-lim-set").disabled = !canEdit || !ppEdit;
    el.querySelector(".pp-lim-state").textContent = ppEdit ? "Not saved yet: release the marker, press Enter or Set."
      : g.pp_active ? "Stops the arm during every manual move when the measured push or pull passes its limit (0.1 s). The motor-current guard below stays as backup."
      : "Limits inactive: no fingertip data.";
  });
  $$(".grip-n").forEach((el) => (el.textContent = ft.available ? fmt(ft.grip_n, 1) : "–"));
  $$(".grip-src").forEach((el) => (el.textContent = ft.available ? "(measured, fingertips)" : "(not available)"));
}

// Where the counters come from, in words (the jury must not mistake simulated runs for real ones).
function statsSource(c) {
  const n = c.tries ?? 0;
  if (!n) return "No runs logged yet.";
  return S.mock ? `Simulated: ${n} run${n > 1 ? "s" : ""} on the mock robot, not the real cell`
    : `Real robot: ${n} logged run${n > 1 ? "s" : ""}${n < 10 ? " (small sample)" : ""}`;
}
// Force rail next to the viewport: measured push (up) / pull (down) on the same scale as the force card,
// with the two stop limits; grip and the motor-current estimate underneath.
function renderForceRail() {
  // what the closed Control panel shows in its header
  const gr = S.gripper || {};
  const why = motionBlock();
  $("ctl-sum").textContent = (gr.width_mm == null ? "gripper –" : `gripper ${Math.round(gr.width_mm)} mm${gr.grip_detected ? " · holding" : ""}`)
    + ` · step ${stepLin} mm` + (why ? " · 🔒" : "");
  $("ctl-sum").title = why || "";
}

function renderLog() {
  const c = S.counters || {};
  $$(".stats-src").forEach((e) => (e.textContent = statsSource(c)));
  $("c-tries").textContent = c.tries ?? 0;
  $("c-succ").textContent = c.successes ?? 0;
  $("c-rate").textContent = c.success_rate == null ? "–" : `${c.success_rate}%`;
  $("c-rec").textContent = (c.recoveries ?? 0) + (c.retries ?? 0);
  $("c-cycle").textContent = c.mean_cycle_s == null ? "–" : fmt(c.mean_cycle_s);
  $("tries-file").textContent = S.mock ? "data/tries_mock.csv (mock)" : "data/tries.csv";

  const T = S.try;
  $("try-idle").classList.toggle("hidden", !!T);
  $("try-live").classList.toggle("hidden", !T);
  const reason = driverBlock();
  setDisabled([$("try-start"), $("try-success"), $("try-fail")], reason);
  $("try-reason").textContent = reason || "";
  if (T) {
    $("try-elapsed").textContent = fmt(T.elapsed_s);
    $("try-step").textContent = T.step || "–";
    $("try-peak").textContent = fmt(T.peak_force_n);
    $("try-push").textContent = T.peak_push_n == null ? "–" : fmt(T.peak_push_n);
    $("try-pull").textContent = T.peak_pull_n == null ? "–" : fmt(T.peak_pull_n);
    $("try-rec").textContent = T.recoveries;
    const steps = (S.steps || []).map((s) => `<button class="btn small step-btn ${T.step === s ? "on" : ""}" data-step="${s}">${s}</button>`).join("");
    setHtml($("try-steps"), `<span class="muted">Step reached:</span> ${steps}`);
    setDisabled($$(".step-btn"), reason);
  }
  const rows = (S.tries_recent || []).map((r) => `<tr class="${r.success === "1" ? "ok-row" : "fail-row"}">
      <td>${esc((r.timestamp || "").slice(11, 19))}</td><td>${esc(r.label)}</td>
      <td><b>${r.success === "1" ? "✓ success" : "✗ failure"}</b></td><td>${esc(r.step_reached || "–")}</td>
      <td>${esc(r.peak_force_n)}</td><td class="pp-push-txt">${esc(r.peak_push_n || "–")}</td><td class="pp-pull-txt">${esc(r.peak_pull_n || "–")}</td><td>${esc(r.recoveries)}</td><td>${esc(r.duration_s)}</td><td>${esc(r.note)}</td></tr>`).join("")
    || `<tr><td colspan="10" class="muted">No tries yet.</td></tr>`;
  setHtml($("try-rows"), rows);
}

// ------------------------------------------------------------------ skills, record
const STEP_LABEL = { locate: "Locating", grasp: "Grasping", extract: "Pulling out", transfer: "Moving to port",
                     align: "Aligning", insert: "Inserting", verify: "Verifying" };
let skEnd = "A";

// Program trace: the plan as readable pseudocode, current line live. Badges say honestly what each step
// really does today (baseline on taught poses vs. the planned vision/force version).
const STEP_CALL = { locate: (e) => `locate(board, end_${e})`, grasp: (e) => `grasp(start_${e})`,
                    extract: (e) => `extract(start_${e})`, transfer: (e) => `transfer(→ port_${e})`,
                    align: (e) => `align(port_${e})`, insert: (e) => `insert(port_${e})`, verify: (e) => `verify(port_${e})` };
const STEP_BADGE = {
  locate: { cls: "vision", text: "taught poses · vision next", tip: "Uses the taught poses. ArUco + rail constraint is planned." },
  align: { cls: "vision", text: "taught pose · servoing next", tip: "No wrist-camera servoing yet: goes to the taught approach pose." },
  verify: { cls: "partial", text: "release + retreat", tip: "Opens and goes back along the gripper. The tug test runs at the end of insert (needs entry_X and fingertip data)." },
  extract: { cls: "partial", text: "along taught axis · no latch", tip: "Pulls straight back to the approach pose (teach it on the tilted holder's axis). No latch handling yet." },
};
const MARK = { pending: " ", active: "▶", done: "✓", failed: "✗", skipped: "–" };

function traceHtml(plan, { badges = true } = {}) {
  if (!plan || !plan.length) return `<div class="trace-empty muted">No program yet. Start a step or a full run.</div>`;
  const ends = [...new Set(plan.map((p) => p.end))];
  const mock = S && S.mock ? `<span class="badge mock">MOCK cell</span>` : "";
  let html = `<div class="trace-head"><code>run(${plan.length > 7 ? "end_A, end_B" : `end_${plan[0].end}`})</code>${mock}</div>`;
  html += `<div class="trace-ends ${ends.length > 1 ? "two" : ""}">`;
  ends.forEach((e) => {
    html += `<div class="trace-end">`;
    if (ends.length > 1) html += `<div class="trace-block"><code># end ${e}: ${e === "A" ? "LC → Port A" : "SC → Port B"}</code></div>`;
    plan.filter((p) => p.end === e).forEach((p) => {
      const b = STEP_BADGE[p.step];
      const badge = badges && b ? `<span class="badge ${b.cls}" title="${esc(b.tip)}">${esc(b.text)}</span>` : "";
      const tries = p.attempt > 1 ? `<span class="try-n">try ${p.attempt}</span>` : "";
      // a recovery stays visible as a branch; the live reason only while the step runs (or failed)
      let note = "";
      if (p.recovery) note += `<div class="trace-note recovery">↳ ${esc(p.recovery)}</div>`;
      if (p.note && p.note !== p.recovery && (p.state === "active" || p.state === "failed"))
        note += `<div class="trace-note ${p.note_kind}">  ${esc(p.note)}</div>`;
      html += `<div class="trace-line ${p.state}"><span class="mark">${MARK[p.state] || " "}</span>`
        + `<code>${esc(STEP_CALL[p.step] ? STEP_CALL[p.step](p.end) : p.step)}</code>${tries}${badge}</div>${note}`;
    });
    html += `</div>`;
  });
  return html + `</div>`;
}

function nextStepText(sk) {
  if (!sk || !sk.running) return null;
  const nxt = (sk.plan || []).find((p) => p.state === "pending");
  return nxt ? `${STEP_LABEL[nxt.step] || nxt.step} · End ${nxt.end}` : "finish";
}

function chipsHtml(plan) {
  if (!plan || !plan.length) return "";
  const ends = [...new Set(plan.map((p) => p.end))];
  return ends.map((e) => `<div class="chip-row"><span class="chip-end">End ${e}</span>` + plan.filter((p) => p.end === e)
    .map((p) => `<span class="chip ${p.state}">${p.step}${p.attempt > 1 ? ` <b>×${p.attempt}</b>` : ""}</span>`).join("") + "</div>").join("");
}
function eventsHtml(evts, empty = "No run yet.") {
  return (evts || []).slice().reverse().map((e) => `<li class="ev-${e.kind}">${e.t} · ${esc(e.text)}</li>`).join("")
    || (empty ? `<li class="muted">${empty}</li>` : "");
}
function currentText(sk) {
  if (sk.running && sk.current) {
    const c = sk.current;
    const nx = nextStepText(sk);
    return { big: `${STEP_LABEL[c.step] || c.step} · End ${c.end}`,
             sub: (c.attempt > 1 ? `attempt ${c.attempt}` : `${fmt(sk.elapsed_s, 0)} s`) + (nx ? `  ·  next: ${nx}` : "") };
  }
  if (sk.result === "success") return { big: "✓ Success", sub: sk.name };
  if (sk.result === "failed") { const last = (sk.events || []).slice(-1)[0]; return { big: "✗ Failed", sub: last ? last.text : "" }; }
  if (sk.result === "stopped") return { big: "■ Stopped", sub: "STOP pressed: run aborted" };
  // idle: the robot's own state wins (never "Ready" while the motors are off or the arm is stopped)
  const st = S.status || {};
  if (st.code && st.code !== "ready") return { big: st.text, sub: st.next, level: st.level };
  if (S.read_only) return { big: "Ready", sub: "Watching only: start runs from the control UI." };
  if (!S.lock.you_are_driver) return { big: "Ready", sub: "Take control, then press Start." };
  return { big: "Ready to run", sub: "Press Start to run the full task." };
}

const MS_LABEL = { continue: "Continue", retry: "Retry", skip_to_insert: "Plug is in the gripper: skip to port", abort: "Abort" };
function renderMission() {
  const m = S.mission || {};
  $("ms-state").textContent = m.running ? `running · ${m.elapsed_s} s` : m.result ? `${m.result} · ${m.elapsed_s} s` : "";
  $("ms-wait").textContent = m.waiting || "";
  $("ms-wait").classList.toggle("hidden", !m.waiting);
  setHtml($("ms-choices"), (m.choices || []).map((c) => `<button class="btn ${c === "abort" ? "ghost" : "primary"}" data-ms="${c}">${MS_LABEL[c]}</button>`).join(""));
  setHtml($("ms-steps"), traceHtml((m.steps || []).map((s) => ({ ...s, step: s.title, end: s.end, attempt: 0, note: "", recovery: "" }))));
  setDisabled([$("ms-start")], m.running ? "The mission is running." : motionBlock());
}

function renderSkills() {
  renderMission();
  const sk = S.skill || {};
  const steps = ["locate", "grasp", "extract", "transfer", "align", "insert", "verify"];
  const btns = steps.map((st, i) => `<button class="btn sk-step" data-step="${st}">${i + 1}. ${st}</button>`).join("");
  setHtml($("sk-steps"), btns);
  const reason = motionBlock();
  setDisabled([...$$(".sk-step"), $("sk-end-all"), $("sk-full")], reason);
  $("sk-reason").textContent = reason || "";
  const byModel = !!(S.pick_with_model || {})[skEnd];
  $$("#sk-pick button").forEach((b) => b.classList.toggle("on", (b.dataset.v === "1") === byModel));
  const pr = sk.params || {};
  $("sk-params").textContent = `Insert: force limit ${fmt(pr.insert_force_n, 0)} N · ${fmt(pr.insert_speed_mm_s)} mm/s · up to ${pr.max_insert_attempts ?? "–"} attempts (spiral search)`;
  $("sk-name").textContent = sk.name || "";
  const ct = currentText(sk);
  $("sk-current").textContent = ct.big + (ct.sub ? `  ·  ${ct.sub}` : "");
  setHtml($("sk-chips"), traceHtml(sk.plan));
  setHtml($("sk-events"), eventsHtml(sk.events));
}

function renderRecord() {
  const R = S.record || {}, J = S.jog || {};
  const drv = driverBlock();
  const why = J.why && !/^not started/i.test(J.why) ? ` · ${J.why}` : "";
  $("jog-status").textContent = J.on ? `ON · ${J.device || "device"} · the UI's own motion controls are paused`
    : `off${J.device ? ` · device: ${J.device}` : " · no SpaceMouse/gamepad found on the cell"}${why}`;
  setDisabled([$("jog-on")], J.on ? "Teleop is already on." : motionBlock());
  setDisabled([$("jog-off")], J.on ? null : "Teleop is off.");
  $("jog-reason2").textContent = J.on ? "" : (motionBlock() || "");
  $("rec-idle").classList.toggle("hidden", !!R.recording);
  $("rec-live").classList.toggle("hidden", !R.recording);
  $("rec-secs").textContent = fmt(R.seconds, 0);
  $("rec-taskline").textContent = R.recording ? `“${R.task}” · ${R.episode}` : "";
  const notAvail = R.available === false ? "Recording status not available from the cell." : null;
  setDisabled([$("rec-start"), $("rec-ok"), $("rec-fail"), $("rec-discard")], drv || (!S.connected ? "No connection to the cell." : null));
  $("rec-reason").textContent = drv || notAvail || "";
  const L = R.last;
  $("rec-last").textContent = L ? `Last episode: ${L.episode || "?"} · ${fmt(L.seconds, 0)} s · ${L.kept === false ? "discarded" : (L.outcome || "kept")}`
    + (R.upload_queue ? ` · uploads queued: ${R.upload_queue}` : "") : (R.free_gb ? `${fmt(R.free_gb, 0)} GB free on the cell` : "");
}

// ------------------------------------------------------------------ plots (canvas, no library)
const COLORS = ["#d0312d", "#1f9d55", "#2563eb", "#1d232b", "#d98a00", "#7c3aed"];
function drawPlots() {
  const now = Date.now() / 1000;
  $$('canvas[data-plot="pp-live"]').forEach((cv) => { if (cv.offsetParent) drawPushPull(cv, now); });   // tile next to the cameras
  $$('canvas[data-plot="main"]').forEach((cv) => {
    if (!cv.offsetParent) return; // hidden screen
    let series, names, unit, dashed = 0;
    if (plotKind === "pushpull") {
      drawPushPull(cv, now);
      const legend = document.querySelector(`[data-legend="main"]`);
      if (legend && cv.closest("#screen-cell")) setHtml(legend, `<span><i style="background:#2563eb"></i>push (+)</span><span><i style="background:#e8590c"></i>pull (−)</span> <span class="muted">(N, measured)</span>`);
      return;
    }
    if (plotKind === "contact") {
      names = ["contact", "warning", "stop limit"]; unit = "N"; dashed = 2;
      series = ["contact_n", "warn_n", "limit_n"].map((k) => hist.map((h) => [h.t, h.g[k] ?? null]));
      if (!hist.some((h) => h.g.contact_n != null)) series = series.map(() => []);
    } else if (plotKind === "force") {
      names = ["Fx", "Fy", "Fz", "|F|"]; unit = "N";
      series = [0, 1, 2].map((i) => hist.map((h) => [h.t, h.f[i]]));
      series.push(hist.map((h) => [h.t, h.f.length >= 3 && h.f[0] != null ? Math.hypot(h.f[0], h.f[1], h.f[2]) : null]));
    } else {
      const n = Math.max(0, ...hist.map((h) => h.e.length));
      names = Array.from({ length: n }, (_, i) => `J${i + 1}`); unit = "Nm";
      series = names.map((_, i) => hist.map((h) => [h.t, h.e[i]]));
    }
    const has = series.some((s) => s.some((p) => p[1] != null));
    const colors = plotKind === "contact" ? ["#2563eb", "#d98a00", "#d0312d"] : COLORS;
    drawLines(cv, series, now, unit, has ? null : "not available", plotKind === "contact" ? [0, null] : undefined, colors, dashed);
    const legend = document.querySelector(`[data-legend="main"]`);
    if (legend) setHtml(legend, names.map((n, i) => `<span><i style="background:${colors[i]}"></i>${n}</span>`).join("") + ` <span class="muted">(${unit})</span>`);
    const mags = hist.map((h) => (h.f.length >= 3 && h.f[0] != null ? Math.hypot(h.f[0], h.f[1], h.f[2]) : 0));
    $$(".peak-f").forEach((el) => (el.textContent = hist.length && has ? fmt(Math.max(...mags)) : "–"));
  });
  $$('canvas[data-plot="grip"]').forEach((cv) => {
    if (!cv.offsetParent) return;
    const s = [hist.map((h) => [h.t, h.w])];
    drawLines(cv, s, now, "mm", s[0].some((p) => p[1] != null) ? null : "not available", [0, null]);
  });
}

function drawPushPull(cv, now) {
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const padL = 40, padR = 8, padT = 6, padB = 16;
  ctx.font = "11px system-ui"; ctx.fillStyle = "#6b7380";
  const pts = hist.filter((p) => p.pp != null).map((p) => [p.t, p.pp]);
  if (!pts.length) { ctx.fillText("Push / Pull: fingertip sensors not available", padL, h / 2); return; }
  const m = PP_RANGE;                       // fixed scale, same as the bar above
  const limP = (ppEdit || (S.force_guard || {}).pp_limits || { push: 15, pull: 40 });
  const X = (t) => padL + ((t - (now - HIST_S)) / HIST_S) * (w - padL - padR);
  const Y = (v) => padT + (1 - (v + m) / (2 * m)) * (h - padT - padB);
  // background halves + labels
  ctx.fillStyle = "rgba(37,99,235,0.06)"; ctx.fillRect(padL, padT, w - padL - padR, Y(0) - padT);
  ctx.fillStyle = "rgba(232,89,12,0.07)"; ctx.fillRect(padL, Y(0), w - padL - padR, h - padB - Y(0));
  for (let v = -m; v <= m; v += 5) {          // grid every 5 N; numbers every 5 N up to +-25, every 10 N at +-50
    const lab = v % ppLabelEvery() === 0;
    ctx.strokeStyle = lab ? "rgba(107,115,128,.22)" : "rgba(107,115,128,.09)";
    ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(padL, Y(v)); ctx.lineTo(w - padR, Y(v)); ctx.stroke();
    if (lab) { ctx.fillStyle = "#6b7380"; ctx.fillText(ppSigned(v), 2, Y(v) + 4); }
  }
  ctx.setLineDash([6, 4]); ctx.strokeStyle = "#d0312d"; ctx.lineWidth = 1.5;
  [limP.push, -limP.pull].forEach((v) => {
    if (Math.abs(v) > m) return;            // outside the scale: only named at the edge below
    ctx.beginPath(); ctx.moveTo(padL, Y(v)); ctx.lineTo(w - padR, Y(v)); ctx.stroke();
  });
  ctx.setLineDash([]);
  ctx.fillStyle = "#d0312d";
  ctx.fillText(limP.push > m ? `stop ${limP.push} N (above scale)` : `stop ${limP.push} N`, padL + 4, Y(Math.min(limP.push, m)) + (limP.push > m ? 11 : -3));
  ctx.fillText(limP.pull > m ? `stop ${limP.pull} N (below scale)` : `stop ${limP.pull} N`, padL + 4, Y(-Math.min(limP.pull, m)) + (limP.pull > m ? -3 : 12));
  ctx.save();                                 // values beyond the scale are clipped at the edge, not drawn outside
  ctx.beginPath(); ctx.rect(padL, padT, w - padL - padR, h - padT - padB); ctx.clip();
  ctx.fillStyle = "#2563eb"; ctx.fillText("push", w - padR - 30, padT + 10);
  ctx.fillStyle = "#e8590c"; ctx.fillText("pull", w - padR - 24, h - padB - 4);
  ctx.strokeStyle = "#9aa3ad"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(padL, Y(0)); ctx.lineTo(w - padR, Y(0)); ctx.stroke();
  ctx.fillStyle = "#6b7380"; ctx.fillText(`−${HIST_S} s`, padL, h - 3); ctx.fillText("now", w - padR - 22, h - 3);
  // filled area to zero, coloured by sign
  for (let i = 1; i < pts.length; i++) {
    const [t0, v0] = pts[i - 1], [t1, v1] = pts[i];
    ctx.fillStyle = (v0 + v1) / 2 >= 0 ? "rgba(37,99,235,0.35)" : "rgba(232,89,12,0.4)";
    ctx.beginPath(); ctx.moveTo(X(t0), Y(0)); ctx.lineTo(X(t0), Y(v0)); ctx.lineTo(X(t1), Y(v1)); ctx.lineTo(X(t1), Y(0)); ctx.fill();
  }
  ctx.lineWidth = 2;
  for (let i = 1; i < pts.length; i++) {
    const [t0, v0] = pts[i - 1], [t1, v1] = pts[i];
    ctx.strokeStyle = (v0 + v1) / 2 >= 0 ? "#2563eb" : "#e8590c";
    ctx.beginPath(); ctx.moveTo(X(t0), Y(v0)); ctx.lineTo(X(t1), Y(v1)); ctx.stroke();
  }
  ctx.restore();
}

function drawLines(cv, series, now, unit, emptyMsg, fixedRange, colors = COLORS, dashed = 0) {
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const padL = 40, padR = 8, padT = 6, padB = 16;
  ctx.font = "11px system-ui";
  ctx.fillStyle = "#6b7380";
  if (emptyMsg) { ctx.fillText(emptyMsg, padL, h / 2); return; }
  let lo = Infinity, hi = -Infinity;
  series.forEach((s) => s.forEach(([, v]) => { if (v != null) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }));
  if (fixedRange && fixedRange[0] != null) lo = Math.min(lo, fixedRange[0]);
  if (hi - lo < 2) { const m = (hi + lo) / 2; lo = m - 1; hi = m + 1; }
  const pad = (hi - lo) * 0.1; lo -= pad; hi += pad;
  const X = (t) => padL + ((t - (now - HIST_S)) / HIST_S) * (w - padL - padR);
  const Y = (v) => padT + (1 - (v - lo) / (hi - lo)) * (h - padT - padB);
  // grid: zero line + min/max labels
  ctx.strokeStyle = "#e6e8eb"; ctx.lineWidth = 1;
  [lo, (lo + hi) / 2, hi].forEach((v) => { ctx.beginPath(); ctx.moveTo(padL, Y(v)); ctx.lineTo(w - padR, Y(v)); ctx.stroke();
    ctx.fillText(v.toFixed(1), 2, Y(v) + 4); });
  if (lo < 0 && hi > 0) { ctx.strokeStyle = "#b9bec5"; ctx.beginPath(); ctx.moveTo(padL, Y(0)); ctx.lineTo(w - padR, Y(0)); ctx.stroke(); }
  ctx.fillText(`−${HIST_S} s`, padL, h - 3); ctx.fillText("now", w - padR - 22, h - 3); ctx.fillText(unit, 2, h - 3);
  series.forEach((s, i) => {
    ctx.setLineDash(i >= series.length - dashed ? [6, 4] : []);
    ctx.strokeStyle = colors[i % colors.length]; ctx.lineWidth = i === 3 && series.length === 4 ? 2.2 : 1.5;
    ctx.beginPath(); let pen = false;
    s.forEach(([t, v]) => { if (v == null) { pen = false; return; } pen ? ctx.lineTo(X(t), Y(v)) : ctx.moveTo(X(t), Y(v)); pen = true; });
    ctx.stroke();
  });
  ctx.setLineDash([]);
}

// ------------------------------------------------------------------ cameras (~3 fps)
function camLoop() {
  $$(".cam").forEach((el) => {
    if (!el.offsetParent) return; // only the visible screen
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

// ------------------------------------------------------------------ tabs
// Control accordion (jog + gripper): closed by default, open state kept for this browser tab.
function accordion(name) {
  const panel = $(`${name}-panel`), body = $(`${name}-body`), head = $(`${name}-toggle`);
  const set = (open) => {
    body.hidden = !open;
    head.setAttribute("aria-expanded", String(open));
    panel.classList.toggle("open", open);
    sessionStorage.setItem(`c06_${name}_open`, open ? "1" : "");
  };
  head.onclick = () => set(body.hidden);
  set(sessionStorage.getItem(`c06_${name}_open`) === "1");
}
accordion("ctl");
accordion("log");
accordion("fh");

// Cell stage: one hero view (3D twin by default) and the other views as live insets on the right edge.
// Click an inset: it swaps with the hero. The eye on an inset hides it; a chip at the bottom brings it back.
// Remembered in this browser.
const STAGE_VIEWS = ["twin", "wrist", "overhead"];
const STAGE_LABEL = { twin: "3D twin", wrist: "Wrist", overhead: "Overhead" };
let stageHero = STAGE_VIEWS.includes(localStorage.getItem("c06_hero")) ? localStorage.getItem("c06_hero") : "twin";
let stageHidden = (() => {
  try { return new Set((JSON.parse(localStorage.getItem("c06_hidden") || "[]")).filter((v) => STAGE_VIEWS.includes(v))); } catch (e) { return new Set(); }
})();
const stageTile = (v) => (v === "twin" ? $("vp-twin") : $("vp-cams").querySelector(`.cam[data-cam="${v === "wrist" ? "cam1" : "cam2"}"]`));
function setupStageTiles() {
  STAGE_VIEWS.forEach((v) => {
    const t = stageTile(v);
    t.dataset.view = v;
    if (t.querySelector(":scope > .tile-hit")) return;
    const hit = document.createElement("button");
    hit.className = "tile-hit";
    hit.title = `Show ${STAGE_LABEL[v]} large`;
    hit.setAttribute("aria-label", `Show ${STAGE_LABEL[v]} large`);
    hit.onclick = () => { stageHero = v; applyStage(); };
    const hide = document.createElement("button");
    hide.className = "tile-hide";
    hide.title = `Hide ${STAGE_LABEL[v]}`;
    hide.setAttribute("aria-label", `Hide ${STAGE_LABEL[v]}`);
    hide.onclick = (e) => { e.stopPropagation(); stageHidden.add(v); applyStage(); };
    t.append(hit, hide);
  });
}
function applyStage() {
  stageHidden.delete(stageHero);                                     // the hero is never hidden
  localStorage.setItem("c06_hero", stageHero);
  localStorage.setItem("c06_hidden", JSON.stringify([...stageHidden]));
  let slot = 1;
  STAGE_VIEWS.forEach((v) => {
    const t = stageTile(v);
    t.classList.remove("slot-hero", "slot-in1", "slot-in2", "slot-off", "hidden");
    if (v === stageHero) t.classList.add("slot-hero");
    else if (stageHidden.has(v)) t.classList.add("slot-off");
    else t.classList.add(`slot-in${slot++}`);
  });
  const chips = [...stageHidden].map((v) => `<button class="stage-chip" data-v="${v}" title="Show ${STAGE_LABEL[v]} again">${STAGE_LABEL[v]}</button>`).join("");
  setHtml($("stage-chips"), chips);
  $("stage-chips").querySelectorAll(".stage-chip").forEach((c) => (c.onclick = () => { stageHidden.delete(c.dataset.v); applyStage(); }));
  STAGE_VIEWS.forEach((x) => document.body.classList.toggle(`view-${x}`, x === stageHero || !stageHidden.has(x)));
  placeInsets();
  if (window.c06vision) window.c06vision.render();
}
// the second inset sits right under the first one (their size follows the stage width)
function placeInsets() {
  const a = $("vp-cams").querySelector(".slot-in1"), b = $("vp-cams").querySelector(".slot-in2");
  if (b) b.style.top = a ? `${a.offsetTop + a.offsetHeight + 12}px` : "";
  $("vp-cams").querySelectorAll(":scope > .cam, :scope > .vp-twin").forEach((t) => { if (!t.classList.contains("slot-in2")) t.style.top = ""; });
}
window.addEventListener("resize", placeInsets);
function showCellView(v) { if (stageHidden.has(v)) { stageHidden.delete(v); applyStage(); } }
setupStageTiles();

function showTab(name) {
  $$(".tab").forEach((t) => t.classList.toggle("active", t.dataset.tab === name));
  $$("main.screen").forEach((m) => m.classList.toggle("hidden", m.id !== `screen-${name}`));
  localStorage.setItem("c06_tab", name);
  render();
}
$$(".tab").forEach((t) => { t.title = t.dataset.tip || ""; t.onclick = () => !t.disabled && showTab(t.dataset.tab); });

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
    if (S.status.code === "disabled") {
      await modal("Still off", steps(2, 2) + `<p>The error was cleared but the motors <b>stay off</b>. The robot has a fault
        the cell API cannot clear (often the gripper / tool). At the cell: look up the error in UFactory Studio and clear it,
        or switch the tool power off and on, then Enable again.</p>`, [{ label: "OK", value: true, cls: "primary" }]);
      return;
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

// ------------------------------------------------------------------ actions: top + cell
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
$$(".jog").forEach((b) => (b.onclick = () => jog(b.dataset.axis, +b.dataset.dir)));

function segment(sel, setter) {
  $$(`${sel} button`).forEach((b) => (b.onclick = () => {
    $$(`${sel} button`).forEach((x) => x.classList.remove("on"));
    b.classList.add("on");
    setter(b.dataset.v);
  }));
}
segment("#step-lin", (v) => (stepLin = +v));
segment("#step-rot", (v) => (stepRot = +v));
segment(".plot-kind", (v) => { plotKind = v; drawPlots(); });
document.addEventListener("click", async (e) => {
  if (e.target.closest(".pp-zero-btn")) {
    if (await api("/api/fingertip/zero")) toast("Push/pull zeroed");
  } else if (e.target.closest(".pp-flip-btn")) {
    const yes = await modal("Flip push ⇄ pull?",
      "<p>Use this when a known <b>push</b> (plug pressed into the adapter) shows as <b>pull</b>, or the other way round.</p><p class=\"muted\">Saved for next time. Sends nothing to the robot.</p>",
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Flip", value: true, cls: "primary" }]);
    if (yes && (await api("/api/fingertip/flip"))) toast("Push/pull direction flipped");
  } else if (e.target.closest(".pp-cal-btn")) {
    const go = await modal("Calibrate push / pull direction",
      `<ol><li>The gripper holds the cable or plug (closed on it).</li>
       <li>Click <b>Start</b>, then <b>pull the cable by hand</b>, away from the gripper, firmly, for about 3 s.</li></ol>
       <p class="muted">Finds which pad axis is the insertion direction, so that pulling reads negative and pushing positive. Sends nothing to the robot.</p>`,
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Start (pull now)", value: true, cls: "primary" }]);
    if (!go) return;
    toast("PULL the cable now… (3 s)");
    const r = await api("/api/fingertip/calibrate");
    if (r) toast(`Calibrated: left ${r.result.left.pull_delta_n} N, right ${r.result.right.pull_delta_n} N during the pull`);
  }
});
$("speed").oninput = () => ($("speed-val").textContent = $("speed").value);

$("g-open").onclick = () => api("/api/gripper", { action: "open" });
$("g-close").onclick = () => api("/api/gripper", { action: "close" });
$("g-move").onclick = () => api("/api/gripper", { action: "move", width_mm: +$("g-w").value, force_n: +$("g-f").value });

$("force-zero").onclick = async () => { if (await api("/api/force/zero")) toast("Force set to zero"); };
$("force-limit").oninput = () => ($("force-limit").dataset.edited = "1");
$("force-step").onchange = () => { delete $("force-limit").dataset.edited; renderForce(); };
$("force-save").onclick = async () => {
  const step = $("force-step").value, limit_n = +$("force-limit").value;
  if (await api("/api/force/limit", { step, limit_n })) { delete $("force-limit").dataset.edited; toast(`Force limit for ${FORCE_STEP[step] || step}: ${limit_n} N`); }
};

$("btn-zfloor").onclick = async () => {
  const z = S && S.tcp_mm ? S.tcp_mm[2] : null;
  const yes = await modal("Set Z floor?",
    `<p>No Cartesian move will go below the current tool height <b>${fmt(z)} mm</b>.</p><p>Touch the gripper lightly onto the table surface first (e.g. in freedrive), then set the floor.</p>`,
    [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Set floor", value: true, cls: "primary" }]);
  if (yes && (await api("/api/zfloor", { action: "set" }))) toast("Z floor set");
};
$("btn-zclear").onclick = () => api("/api/zfloor", { action: "clear" });

$$(".snap").forEach((b) => (b.onclick = async () => {
  const r = await api("/api/snapshot", { cam: b.dataset.cam });
  if (r) toast(`Saved data/snapshots/${r.result}`);
}));
$$("[data-fault]").forEach((b) => (b.onclick = () => api("/api/mock/inject", { fault: b.dataset.fault })));

// ------------------------------------------------------------------ actions: teach
$("fd-on").onclick = async () => {
  const yes = await modal("Freedrive ON?", "<p>The arm becomes movable by hand. <b>Hold it</b> before you confirm, so it cannot sag.</p>",
    [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Freedrive ON", value: true, cls: "primary" }]);
  if (yes && (await api("/api/freedrive", { on: true }))) toast("Freedrive ON: move the arm by hand");
};
$("fd-off").onclick = async () => {
  const yes = await modal("Freedrive OFF?", "<p>The arm will hold its position again. Keep your hands on it until it holds.</p>",
    [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Freedrive OFF", value: true, cls: "primary" }]);
  if (yes && (await api("/api/freedrive", { on: false }))) toast("Freedrive OFF");
};
$("pose-save").onclick = async () => {
  const name = ($("pose-custom").value.trim() || $("pose-name").value).trim();
  if (!name) return;
  const exists = (S.poses || []).some((p) => p.name === name);
  if (exists) {
    const yes = await modal(`Replace ${name}?`, `<p>A pose named <b>${esc(name)}</b> exists. Replace it with the current position?</p>`,
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Replace", value: true, cls: "primary" }]);
    if (!yes) return;
  }
  const r = await api("/api/poses/save", { name });
  if (r) { toast(`Saved pose ${name}`); $("pose-custom").value = ""; }
};
$("pose-rows").addEventListener("click", async (e) => {
  const b = e.target.closest("button");
  if (!b || b.disabled) return;
  const name = b.dataset.name;
  if (b.classList.contains("del")) {
    const yes = await modal(`Delete ${name}?`, `<p>Remove the taught pose <b>${esc(name)}</b>? This cannot be undone.</p>`,
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Delete", value: true, cls: "danger" }]);
    if (yes && (await api("/api/poses/delete", { name }))) toast(`Deleted ${name}`);
    return;
  }
  if (b.classList.contains("goto")) {
    const pv = await fetch(`/api/poses/preview?name=${encodeURIComponent(name)}`).then((r) => r.json());
    if (!pv.ok) { toast(pv.error, true); return; }
    const p = pv.result;
    const big = p.max_joint_deg != null && p.max_joint_deg > 45;
    const yes = await modal(`Go to ${name}?`,
      `<p>Slow joint move to <b>${esc(name)}</b> (x ${fmt(p.target_mm[0])}, y ${fmt(p.target_mm[1])}, z ${fmt(p.target_mm[2])} mm).</p>
       <ul><li>Tool travels about <b>${fmt(p.distance_mm, 0)} mm</b></li>
       <li>Largest joint change <b>${fmt(p.max_joint_deg)}°</b> at ${fmt(p.speed_deg_s)} °/s, about <b>${fmt(p.est_time_s, 0)} s</b></li></ul>
       ${big ? '<p class="warn-text">Large move: check the path is clear and keep a hand on the e-stop.</p>' : ""}
       <p>Path is a joint move: the tool does <b>not</b> travel in a straight line.</p>`,
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: `Go to ${name}`, value: true, cls: "primary" }]);
    if (yes) await api("/api/poses/goto", { name });
  }
});

// ------------------------------------------------------------------ actions: skills, record
segment("#sk-end", (v) => (skEnd = v));
$$("#sk-pick button").forEach((b) => (b.onclick = () => api("/api/skills/pickup", { end: skEnd, model: b.dataset.v === "1" })));
async function runSkill(kind, step) {
  const what = kind === "full" ? "the FULL RUN (end A, then end B)" : kind === "end" ? `all steps for end ${skEnd}` : `step “${step}” for end ${skEnd}`;
  const yes = await modal("Start the robot?",
    `<p>Runs ${what} on the taught poses. The arm moves on its own until done or STOP.</p><p><b>Path clear, person at the e-stop?</b></p>`,
    [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Start", value: true, cls: "primary" }]);
  if (yes) await api("/api/skills/run", { kind, end: skEnd, step });
}
$("ms-start").onclick = async () => {
  const order = $("ms-order").value.split(","), step_mode = $("ms-step").checked;
  const yes = await modal("Start the mission?",
    `<p>Cable ${order.join(", then cable ")}: grip, pull out, carry, insert, let go. ${step_mode ? "Waits after every step." : "<b>Runs through without asking.</b>"}</p><p>The arm rises to 28 cm and turns there: <b>area around it clear, cable loose, person at the e-stop?</b></p>`,
    [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Start", value: true, cls: "primary" }]);
  if (yes) await api("/api/mission/start", { order, step_mode });
};
$("ms-choices").addEventListener("click", (e) => { const b = e.target.closest("[data-ms]"); if (b) api("/api/mission/decide", { what: b.dataset.ms }); });
$("sk-steps").addEventListener("click", (e) => { const b = e.target.closest(".sk-step"); if (b && !b.disabled) runSkill("step", b.dataset.step); });
$("sk-end-all").onclick = () => runSkill("end");
$("sk-full").onclick = () => runSkill("full");

$("jog-on").onclick = async () => {
  const yes = await modal("Teleop ON?", "<p>The SpaceMouse / gamepad at the cell will move the arm. The UI's own motion buttons pause until teleop is off. STOP still works.</p>",
    [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Teleop ON", value: true, cls: "primary" }]);
  if (yes && (await api("/api/jog/start", { gripper_force: +$("jog-force").value }))) toast("Teleop ON");
};
$("jog-off").onclick = async () => { if (await api("/api/jog/stop")) toast("Teleop OFF"); };
$("rec-start").onclick = async () => { if (await api("/api/record/start", { task: $("rec-task").value })) toast("Recording started"); };
$("rec-ok").onclick = async () => { if (await api("/api/record/stop", { outcome: "success" })) toast("Episode kept: success"); };
$("rec-fail").onclick = async () => { if (await api("/api/record/stop", { outcome: "failure" })) toast("Episode kept: failure"); };
$("rec-discard").onclick = async () => {
  const yes = await modal("Discard this recording?", "<p>The episode is deleted and not uploaded.</p>",
    [{ label: "Keep recording", value: false, cls: "ghost" }, { label: "Discard", value: true, cls: "danger" }]);
  if (yes && (await api("/api/record/stop", { outcome: "discard" }))) toast("Recording discarded");
};
$("mock-seed").onclick = async () => { const r = await api("/api/mock/seed"); if (r) toast(`Seeded ${r.result.length} poses + 2 ports`); };

// ------------------------------------------------------------------ actions: log
$("try-start").onclick = () => api("/api/tries/start", { label: $("try-label").value.trim() || "manual" });
$("try-steps").addEventListener("click", (e) => {
  const b = e.target.closest(".step-btn");
  if (b && !b.disabled) api("/api/tries/step", { step: b.dataset.step });
});
async function endTry(success) {
  const r = await api("/api/tries/end", { success, note: $("try-note").value.trim() });
  if (r) { $("try-note").value = ""; toast(success ? "Try logged: success" : "Try logged: failure"); }
}
$("try-success").onclick = () => endTry(true);
$("try-fail").onclick = () => endTry(false);

// ------------------------------------------------------------------ keyboard
const KEYMAP = { ArrowLeft: ["x", -1], ArrowRight: ["x", 1], ArrowUp: ["y", 1], ArrowDown: ["y", -1],
                 PageUp: ["z", 1], PageDown: ["z", -1], q: ["rz", -1], e: ["rz", 1] };
document.addEventListener("keydown", (e) => {
  const typing = ["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName) && e.target.type !== "range";
  // STOP: Esc always, Space everywhere except while typing text
  if (e.key === "Escape" || (e.code === "Space" && !typing)) {
    e.preventDefault();
    if (!e.repeat) doStop();
    // An open dialog is cancelled (its Cancel button), so the waiting action resolves cleanly.
    if (!$("modal").classList.contains("hidden")) {
      const cancel = document.querySelector("#modal-actions .ghost");
      if (cancel) cancel.click();
    }
    return;
  }
  if (typing || !$("modal").classList.contains("hidden")) return;
  if ($("screen-cell").classList.contains("hidden")) return;              // jog keys on the Cell screen
  if (window.c06twinActive && ["q", "e"].includes(e.key.toLowerCase())) return;   // 3D twin focused: W/E switch its handle
  if (["1", "2", "3"].includes(e.key)) {
    const b = $$("#step-lin button")[+e.key - 1];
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

// helpers for remote.js (the 3D Remote tab is an ES module)
window.c06 = { status: () => S, api, toast, modal, motionBlock, driverBlock, showView: showCellView, views: () => STAGE_VIEWS.filter((v) => !stageHidden.has(v)) };

// ------------------------------------------------------------------ start
connectWs();
setInterval(camLoop, 333);
const savedTab = localStorage.getItem("c06_tab");
if (savedTab === "remote") stageHero = "twin";                           // the old Remote 3D tab: the twin as hero
applyStage();
showTab(savedTab && $(`screen-${savedTab}`) ? savedTab : "cell");
