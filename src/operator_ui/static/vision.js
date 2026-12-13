// Port vision (overhead camera cam2): boxes on every overhead image + the setup panel in the Remote 3D tab.
// Teach a port = click it once in the image. Calibrate = drive the tool somewhere, click the tool tip, >= 4 times.
// The backend finds the ports every second and, once calibrated, gives their x/y/z for the 3D twin (remote.js).
(() => {
  const C = window.c06;
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const fmt = (v, d = 0) => (v == null || Number.isNaN(v) ? "–" : Number(v).toFixed(d));
  let mode = null;            // null | {kind: "teach", name} | {kind: "point"}

  // ---------------------------------------------------------------- overlay on every overhead camera image
  function ensureOverlay(body) {
    let svg = body.querySelector("svg.vis-overlay");
    if (!svg) {
      svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
      svg.classList.add("vis-overlay");
      body.appendChild(svg);
      body.addEventListener("click", (e) => onImageClick(e, body));
    }
    return svg;
  }

  // where the image really is inside its box (object-fit: contain) and the scale to frame pixels
  function imageRect(body, V) {
    const img = body.querySelector("img");
    const W = (V && V.size && V.size[0]) || img.naturalWidth, H = (V && V.size && V.size[1]) || img.naturalHeight;
    const bw = body.clientWidth, bh = body.clientHeight;
    if (!W || !H || !bw || !bh) return null;
    const k = Math.min(bw / W, bh / H);
    return { k, ox: (bw - W * k) / 2, oy: (bh - H * k) / 2, W, H };
  }

  function drawOverlay(body, V) {
    const svg = ensureOverlay(body);
    const r = imageRect(body, V);
    body.classList.toggle("vis-picking", !!mode);
    if (!r || !V) { svg.innerHTML = ""; return; }
    svg.setAttribute("viewBox", `0 0 ${body.clientWidth} ${body.clientHeight}`);
    const P = (px) => [r.ox + px[0] * r.k, r.oy + px[1] * r.k];
    const box = Math.max(18, 80 * r.k);                // the template is 80 x 80 frame pixels
    let html = "";
    for (const p of V.ports) {
      if (!p.taught || !p.px) continue;
      const [x, y] = P(p.px);
      const cls = p.found ? "ok" : "lost";
      const where = p.xyz_mm ? ` · ${fmt(p.xyz_mm[0])}, ${fmt(p.xyz_mm[1])} mm` : "";
      html += `<g class="vis-port ${cls}"><rect x="${x - box / 2}" y="${y - box / 2}" width="${box}" height="${box}" rx="3"/>`
        + `<text x="${x - box / 2}" y="${y - box / 2 - 5}">${esc(p.label)}${p.found ? where : " · not found"}</text></g>`;
    }
    if (mode && mode.kind === "point" || (V.calib && V.calib.n && !V.calib.ok)) {
      for (const q of V.calib.points) {
        const [x, y] = P(q.px);
        html += `<g class="vis-cal"><line x1="${x - 7}" y1="${y}" x2="${x + 7}" y2="${y}"/><line x1="${x}" y1="${y - 7}" x2="${x}" y2="${y + 7}"/></g>`;
      }
    }
    if (mode) {
      const what = mode.kind === "teach" ? `Click ${esc(labelOf(mode.name))} in the image` : "Click the tool tip (between the fingers) in the image";
      html += `<g class="vis-hint"><rect x="8" y="8" width="${Math.min(body.clientWidth - 16, 9 + what.length * 7.1)}" height="26" rx="4"/>`
        + `<text x="16" y="26">${what}</text></g>`;
    }
    svg.innerHTML = html;
  }

  function labelOf(name) {
    const V = C.status() && C.status().vision;
    const p = V && V.ports.find((x) => x.name === name);
    return p ? p.label : name;
  }

  async function onImageClick(e, body) {
    if (!mode) return;
    const V = C.status() && C.status().vision;
    const r = imageRect(body, V);
    if (!r) return;
    const b = body.getBoundingClientRect();
    const u = (e.clientX - b.left - r.ox) / r.k, v = (e.clientY - b.top - r.oy) / r.k;
    if (u < 0 || v < 0 || u >= r.W || v >= r.H) return;
    const m = mode;
    mode = null;
    if (m.kind === "teach") {
      const res = await C.api("/api/vision/teach", { name: m.name, u, v });
      if (res) C.toast(`${labelOf(m.name)} taught${res.result && res.result.score != null ? ` (match ${fmt(res.result.score * 100)} %)` : ""}.`);
    } else {
      const res = await C.api("/api/vision/point", { u, v });
      if (res) {
        const c = res.result;
        C.toast(c.ok ? `Calibration point ${c.n} saved · fit ${fmt(c.rms_mm, 1)} mm` : `Calibration point ${c.n} of ${c.needed} saved: move the tool somewhere else for the next one.`);
      }
    }
    render();
  }

  // (no Esc to cancel: Esc is STOP in this UI. The panel shows a Cancel button while picking.)

  // ---------------------------------------------------------------- setup panel (Remote 3D tab)
  function renderPanel(V) {
    const panel = $("vis-panel");
    if (!panel) return;
    if (!V) { panel.classList.add("hidden"); return; }
    panel.classList.remove("hidden");
    const S = C.status();
    const block = C.driverBlock ? C.driverBlock() : null;
    const canEdit = !block || (S && S.read_only);
    const rows = V.ports.map((p) => {
      const state = !p.taught ? `<span class="muted">not taught</span>`
        : p.found ? `<span class="vis-ok">found ${fmt(p.score * 100)} %</span>` : `<span class="vis-lost">not found${p.score != null ? ` (${fmt(p.score * 100)} %)` : ""}</span>`;
      const where = p.xyz_mm ? `${fmt(p.xyz_mm[0])} · ${fmt(p.xyz_mm[1])} · ${fmt(p.xyz_mm[2])}` : "–";
      return `<tr><td><b>${esc(p.label)}</b></td><td>${state}</td><td class="mono">${where}</td>`
        + `<td class="nowrap"><button class="btn small vis-teach" data-name="${p.name}" ${canEdit ? "" : "disabled"}>${p.taught ? "Re-teach" : "Teach"}</button>`
        + (p.taught ? ` <button class="btn small ghost vis-forget" data-name="${p.name}" ${canEdit ? "" : "disabled"}>Forget</button>` : "")
        + `</td></tr>`;
    }).join("");
    const c = V.calib;
    const calib = c.ok ? `<span class="vis-ok">calibrated</span> · ${c.n} points · fit ${fmt(c.rms_mm, 1)} mm`
      : `<span class="vis-lost">not calibrated</span> · ${c.n} of ${c.needed} points`;
    const picking = mode ? `<div class="vis-picking-row"><b>${mode.kind === "teach" ? `Click ${esc(labelOf(mode.name))} in the overhead image` : "Click the tool tip in the overhead image"}</b>`
      + ` <button class="btn small" id="vis-cancel">Cancel</button></div>` : "";
    const html = picking + `<table class="vis-table"><thead><tr><th>Port</th><th>Camera</th><th>x · y · z mm</th><th></th></tr></thead><tbody>${rows}</tbody></table>`
      + `<div class="vis-cal-row"><span>Camera → robot: ${calib}</span>`
      + `<span><button class="btn small" id="vis-point" ${canEdit ? "" : "disabled"}>+ Point: click tool tip</button> `
      + `<button class="btn small ghost" id="vis-clear" ${canEdit && c.n ? "" : "disabled"}>Clear</button></span></div>`
      + `<div class="muted small-text">Calibrate: drive the tool to a spot on the board, click <b>+ Point</b>, then click the tool tip in the overhead image. `
      + `Repeat at ${c.needed}+ spots spread over the board. Double-click a port in the 3D view to put the target 60 mm above it.</div>`
      + (block && !(S && S.read_only) ? `<div class="reason lock">${esc(block)}</div>` : "")
      + (V.error ? `<div class="reason">${esc(V.error)}</div>` : "");
    const body = $("vis-body");
    if (body.dataset.html !== html) {
      body.innerHTML = html; body.dataset.html = html;
      const toOverhead = () => { if (C.view && C.view() === "twin") C.setView("overhead"); };   // clicks go on the overhead image
      body.querySelectorAll(".vis-teach").forEach((b) => (b.onclick = () => { toOverhead(); mode = { kind: "teach", name: b.dataset.name }; render(); }));
      body.querySelectorAll(".vis-forget").forEach((b) => (b.onclick = () => C.api("/api/vision/forget", { name: b.dataset.name })));
      const pt = $("vis-point"); if (pt) pt.onclick = () => { toOverhead(); mode = { kind: "point" }; render(); };
      const cl = $("vis-clear"); if (cl) cl.onclick = () => C.api("/api/vision/clear", {});
      const cc = $("vis-cancel"); if (cc) cc.onclick = () => { mode = null; render(); };
    }
  }

  function render() {
    const S = C.status();
    const V = S && S.vision;
    renderPanel(V);
    document.querySelectorAll('.cam[data-cam="cam2"] .cam-body').forEach((b) => { if (b.offsetParent) drawOverlay(b, V); });
  }

  window.addEventListener("c06-status", render);
  window.addEventListener("resize", render);
  window.c06vision = { render, get mode() { return mode; } };
})();
