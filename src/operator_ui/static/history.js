// Force history table (Cell tab): one row per second + event rows, newest on top.
// "Live" polls rows newer than the last one; a past day loads that day's CSV from data/logs/force_YYYYMMDD.csv.
(() => {
  const C = window.c06;
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const MAX_LIVE = 600;
  let rows = [];            // newest last
  let lastT = 0;
  let day = "live";
  let paused = false;
  let days = [], today = "";

  const num = (v, d = 1) => (v === null || v === undefined || v === "" ? "–" : Number(v).toFixed(d));
  const dayLabel = (d) => `${d.slice(6, 8)}.${d.slice(4, 6)}.${d.slice(0, 4)}`;

  function rowHtml(r) {
    const pp = r.push_pull_n === "" || r.push_pull_n == null ? null : Number(r.push_pull_n);
    const ev = r.event || "";
    const cls = !ev ? "" : /arm stopped|STOP FAILED/i.test(ev) ? "fh-stop" : "fh-ev";
    const ppCls = pp == null || Math.abs(pp) < 0.5 ? "" : pp > 0 ? "push" : "pull";
    return `<tr class="${cls}"><td>${esc(r.time)}</td><td class="num ${ppCls}">${pp == null ? "–" : (pp > 0 ? "+" : "") + pp.toFixed(1)}</td>`
      + `<td class="num">${num(r.grip_n)}</td><td class="num">${num(r.contact_n)}</td><td class="num">${num(r.gripper_mm)}</td>`
      + `<td>${esc(r.action || "")}</td><td class="ev">${esc(ev)}</td></tr>`;
  }

  function render() {
    const body = $("fh-rows");
    if (!body) return;
    const shown = rows.slice(-MAX_LIVE * 5).reverse();
    body.innerHTML = shown.map(rowHtml).join("") || `<tr><td colspan="7" class="muted">No rows yet.</td></tr>`;
    const ev = rows.filter((r) => r.event).length;
    $("fh-note").textContent = day === "live"
      ? `Live: last ${Math.min(rows.length, MAX_LIVE)} rows${paused ? " · paused (new rows are still recorded)" : ""} · ${ev} events · saved per day in data/logs/force_${today}.csv`
      : `${dayLabel(day)}: ${rows.length} rows · ${ev} events`;
    const csvDay = day === "live" ? today : day;
    $("fh-csv").href = csvDay ? `/api/force/history.csv?day=${csvDay}` : "#";
    $("fh-pause").textContent = paused ? "Resume" : "Pause";
    $("fh-pause").disabled = day !== "live";
  }

  function renderDays() {
    const sel = $("fh-day");
    const html = `<option value="live">Live (today)</option>` + days.filter((d) => d !== today || true)
      .map((d) => `<option value="${d}">${dayLabel(d)}${d === today ? " (whole day)" : ""}</option>`).join("");
    if (sel.dataset.html !== html) { sel.innerHTML = html; sel.dataset.html = html; sel.value = day; }
  }

  async function poll() {
    const panel = $("fh-panel");
    if (!panel || !panel.offsetParent || day !== "live" || paused) return;
    try {
      const r = await fetch(`/api/force/history?since=${lastT}`).then((x) => x.json());
      days = r.days || []; today = r.today || "";
      renderDays();
      if (r.rows && r.rows.length) {
        rows = rows.concat(r.rows).slice(-MAX_LIVE);
        lastT = r.rows[r.rows.length - 1].t;
      }
      render();
    } catch (e) { /* backend offline: the header already says so */ }
  }

  async function loadDay(d) {
    const r = await fetch(`/api/force/history?day=${d}`).then((x) => x.json());
    rows = r.rows || [];
    render();
  }

  $("fh-day").onchange = async (e) => {
    day = e.target.value;
    if (day === "live") { rows = []; lastT = 0; paused = false; await poll(); } else { await loadDay(day); }
  };
  $("fh-pause").onclick = () => { paused = !paused; if (!paused) poll(); render(); };
  setInterval(poll, 1000);
  poll();
  window.c06history = { get rows() { return rows; }, poll };
})();
