// Force history table (Cell tab): 30 rows per second + event rows, newest on top. The table shows the newest
// SHOW rows (a browser table with thousands of rows stutters); the CSV of a recording has every row.
// Live: always on, last 10 min, not saved. ● Record ... ■ Stop saves a recording (data/logs/force/rec_*.csv),
// which can be opened from the list, downloaded as CSV and deleted.
(() => {
  const C = window.c06;
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const MAX_LIVE = 30 * 60;   // keep 1 min live in the browser
  const SHOW = 600;           // rows drawn in the table (20 s live)
  let rows = [];            // newest last
  let lastT = 0;
  let view = "live";        // "live" or a recording id
  let paused = false;
  let recs = [], rec = null;

  const num = (v, d = 1) => (v === null || v === undefined || v === "" ? "–" : Number(v).toFixed(d));
  const mmss = (s) => `${String(Math.floor(s / 60)).padStart(2, "0")}:${String(s % 60).padStart(2, "0")}`;

  function rowHtml(r) {
    const pp = r.push_pull_n === "" || r.push_pull_n == null ? null : Number(r.push_pull_n);  // 2 decimals stored
    const ev = r.event || "";
    const cls = !ev ? "" : /arm stopped|STOP FAILED/i.test(ev) ? "fh-stop" : /^recording/.test(ev) ? "fh-rec" : "fh-ev";
    const ppCls = pp == null || Math.abs(pp) < 0.5 ? "" : pp > 0 ? "push" : "pull";
    return `<tr class="${cls}"><td>${esc(r.time)}</td><td class="num ${ppCls}">${pp == null ? "–" : (pp > 0 ? "+" : "") + pp.toFixed(1)}</td>`
      + `<td class="num">${num(r.grip_n)}</td><td class="num">${num(r.contact_n)}</td><td class="num">${num(r.gripper_mm)}</td>`
      + `<td class="num">${num(r.x_mm)}</td><td class="num">${num(r.y_mm)}</td><td class="num">${num(r.z_mm)}</td>`
      + `<td>${esc(r.action || "")}</td><td class="ev">${esc(ev)}</td></tr>`;
  }

  function canEdit() {
    const S = C.status();
    return !!S && (S.read_only || !C.driverBlock());
  }

  function render() {
    const body = $("fh-rows");
    if (!body) return;
    const wrap = body.closest(".fh-wrap");
    const holding = view === "live" && wrap && wrap.scrollTop > 4;   // scrolled down to read: don't move the rows
    if (!holding) {
      const shown = rows.slice(-SHOW).reverse();
      body.innerHTML = shown.map(rowHtml).join("") || `<tr><td colspan="10" class="muted">No rows yet.</td></tr>`;
    }
    const ev = rows.filter((r) => r.event).length;
    const sel = recs.find((r) => r.id === view);
    const cut = rows.length > SHOW ? ` · table shows the newest ${SHOW}` : "";
    $("fh-note").textContent = view === "live"
      ? (holding ? "Live held while you scroll · scroll to the top to follow again"
        : `Live: ${rows.length} rows (30/s), not saved${paused ? " · paused" : ""} · ${ev} events${cut} · press ● Record to save`)
      : `Recording ${sel ? sel.started : view}: ${rows.length} rows · ${ev} events${cut}, CSV has all${sel && sel.active ? " · still recording" : ""}`;
    const edit = canEdit();
    const btn = $("fh-rec");
    btn.textContent = rec ? `■ Stop  ${mmss(rec.seconds)} · ${rec.rows} rows` : "● Record";
    btn.classList.toggle("recording", !!rec);
    btn.disabled = !edit;
    btn.title = edit ? "" : (C.driverBlock() || "");
    $("fh-pause").textContent = paused ? "Resume" : "Pause";
    $("fh-pause").disabled = view !== "live";
    $("fh-csv").classList.toggle("disabled", view === "live");
    $("fh-csv").href = view === "live" ? "#" : `/api/force/history.csv?rec=${view}`;
    $("fh-del").disabled = view === "live" || !edit || (sel && sel.active);
    const sum = $("fh-sum");
    sum.textContent = rec ? `● REC ${mmss(rec.seconds)} · ${rec.rows} rows` : `${recs.length} recording${recs.length === 1 ? "" : "s"} · live`;
    sum.classList.toggle("rec", !!rec);
  }

  function renderList() {
    const s = $("fh-view");
    const html = `<option value="live">Live (not saved)</option>`
      + recs.map((r) => `<option value="${r.id}">${r.active ? "● " : ""}${r.started} · ${r.rows} rows</option>`).join("");
    if (s.dataset.html !== html) {
      s.innerHTML = html; s.dataset.html = html;
      s.value = recs.some((r) => r.id === view) ? view : "live";
      if (s.value !== view) { view = "live"; rows = []; lastT = 0; }
    }
  }

  async function poll() {
    const panel = $("fh-panel");
    if (!panel || !panel.offsetParent) return;
    try {
      const live = view === "live" && !paused;
      const r = await fetch(`/api/force/history?since=${live ? lastT : 9e12}`).then((x) => x.json());
      recs = r.recordings || []; rec = r.recording;
      renderList();
      if (live && r.rows && r.rows.length) {
        rows = rows.concat(r.rows).slice(-MAX_LIVE);
        lastT = r.rows[r.rows.length - 1].t;
      }
      render();
    } catch (e) { /* backend offline: the header already says so */ }
  }

  async function openRec(id) {
    const r = await fetch(`/api/force/history?rec=${id}`).then((x) => x.json());
    rows = r.rows || [];
    render();
  }

  $("fh-view").onchange = async (e) => {
    view = e.target.value;
    if (view === "live") { rows = []; lastT = 0; paused = false; await poll(); } else { await openRec(view); }
  };
  $("fh-pause").onclick = () => { paused = !paused; if (!paused) poll(); render(); };
  $("fh-rec").onclick = async () => {
    if (rec) {
      const r = await C.api("/api/force/rec/stop");
      if (r) C.toast(`Recording saved: ${r.result.rows} rows, ${mmss(r.result.seconds)}`);
    } else {
      const r = await C.api("/api/force/rec/start");
      if (r) C.toast("Recording force data… press ■ Stop to save it");
    }
    poll();
  };
  $("fh-del").onclick = async () => {
    const sel = recs.find((r) => r.id === view);
    if (!sel) return;
    const yes = await C.modal("Delete this recording?",
      `<p><b>${esc(sel.started)}</b> · ${sel.rows} rows</p><p>The file is deleted from this laptop and cannot be restored.</p>`,
      [{ label: "Cancel", value: false, cls: "ghost" }, { label: "Delete", value: true, cls: "danger" }]);
    if (!yes) return;
    if (await C.api("/api/force/rec/delete", { id: sel.id })) {
      C.toast("Recording deleted");
      view = "live"; rows = []; lastT = 0;
      await poll();
    }
  };
  setInterval(poll, 500);
  poll();
  window.c06history = { get rows() { return rows; }, poll };
})();
