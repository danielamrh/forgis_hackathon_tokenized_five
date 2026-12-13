// Remote tab: live 3D twin of the UFactory 850 + "drag the target, then Go".
// Display: joint angles from the cell (10 Hz) drive the URDF model; the tool point is the model's tcp link.
// Control: a target gizmo you drag (move / rotate); the backend checks it (/api/remote/check) and moves only on Go
// (/api/remote/go), through the same safety as the jog buttons (speed cap, z floor, force guard, STOP).
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import URDFLoader from "/static/vendor/urdf-loader/URDFLoader.js";

const C = window.c06;               // helpers from app.js: status(), api(), toast(), motionBlock(), ...
// The Target / Go card was removed from the Cell tab: then the twin is a live view only (no drag handle, no Go).
// Missing panel elements resolve to detached stand-ins, so the rest of this file runs unchanged.
const HAS_TARGET = !!document.getElementById("rm-go");
const stand = {};
const $ = (id) => document.getElementById(id) || (stand[id] = stand[id] || document.createElement(id === "rm-speed" ? "input" : "div"));
const host = $("rm-view");

// ---------------------------------------------------------------- scene
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe9edf1);
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
host.appendChild(renderer.domElement);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8c96a0, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(1.5, 2.5, 1.2);
scene.add(sun);

// ROS is z-up, three.js y-up: everything robot-related lives in `world`, rotated once.
const world = new THREE.Group();
world.rotation.x = -Math.PI / 2;
scene.add(world);
const grid = new THREE.GridHelper(2, 20, 0x9aa3ad, 0xc9cfd6);
grid.rotation.x = Math.PI / 2;            // into the robot's xy plane (table)
world.add(grid);
const axes = new THREE.AxesHelper(0.12);   // base frame: x red, y green, z blue
world.add(axes);

const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enableDamping = true;
orbit.target.set(0.15, 0.25, 0.3);

// ---------------------------------------------------------------- robot
let robot = null;
const jointNames = ["J1", "J2", "J3", "J4", "J5", "J6"];
const shown = new Array(6).fill(0);       // smoothed joint values for display
let goal = null;                          // latest joint values from the cell
const loader = new URDFLoader();
loader.load("/static/robot/uf850.urdf", (r) => {
  robot = r;
  r.traverse((o) => {
    if (o.isMesh) {
      const base = o.material && o.material.color ? o.material.color.clone() : new THREE.Color(0xeeeeee);
      o.material = new THREE.MeshStandardMaterial({ color: base, roughness: 0.55, metalness: 0.1 });
    }
  });
  world.add(r);
  addGripper(r.links.tool0);
  setStatus("");
}, undefined, (e) => setStatus(`3D model could not load: ${e}`));

// RG2-FT twin on the flange, built from simple shapes at its rough size (there is no vendor CAD of the gripper in
// the challenge Drive). The fingers are two parallel links per side that follow the LIVE gripper width
// (status.gripper.width_mm); each fingertip is the RG2-FT's own F/T sensor with its round grip pad. The pads' flat
// faces sit at +-width/2, so "closed on a cable" looks right. Pad centre = tool point (229 mm) when closed.
const GRIP = { pivotZ: 0.175, pivotX: 0.014, arm: 0.055, padR: 0.012, padT: 0.004, sensorT: 0.012 };
let gripper = null;            // { sides: [{ s, arms, tip }] }
let gripWidth = 0.05;          // shown width (m), smoothed
let gripGoal = 0.05;           // latest width from the cell (m)

function addGripper(flange) {
  const g = new THREE.Group();
  const black = new THREE.MeshStandardMaterial({ color: 0x25292e, roughness: 0.5, metalness: 0.2 });
  const alu = new THREE.MeshStandardMaterial({ color: 0xd3d7dc, roughness: 0.45, metalness: 0.15 });
  const rubber = new THREE.MeshStandardMaterial({ color: 0x3b4046, roughness: 0.9 });
  const box = (w, d, h, m, x, y, z) => { const o = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), m); o.position.set(x, y, z); g.add(o); return o; };

  const adapter = new THREE.Mesh(new THREE.CylinderGeometry(0.0375, 0.0375, 0.02, 40), black);
  adapter.rotation.x = Math.PI / 2; adapter.position.z = 0.01; g.add(adapter);
  box(0.072, 0.044, 0.145, alu, 0, 0, 0.0925);          // housing
  box(0.074, 0.046, 0.008, black, 0, 0, 0.024);         // top band
  box(0.05, 0.036, 0.012, black, 0, 0, 0.171);          // finger nose
  // wrist camera (cam1) on the side, looking along the tool
  box(0.03, 0.022, 0.032, black, 0, 0.034, 0.06);
  const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.0065, 0.0065, 0.006, 20), new THREE.MeshStandardMaterial({ color: 0x0b0d10, roughness: 0.2, metalness: 0.6 }));
  lens.rotation.x = Math.PI / 2; lens.position.set(0, 0.034, 0.079); g.add(lens);

  const sides = [];
  for (const s of [-1, 1]) {
    const arms = [];
    for (const y of [-0.013, 0.013]) {
      const a = new THREE.Group();
      a.position.set(s * GRIP.pivotX, y, GRIP.pivotZ);
      const m = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.006, GRIP.arm), alu);
      m.position.z = GRIP.arm / 2; a.add(m);
      g.add(a); arms.push(a);
    }
    const tip = new THREE.Group();                      // origin = centre of the pad's gripping face
    const sensor = new THREE.Mesh(new THREE.CylinderGeometry(GRIP.padR + 0.003, GRIP.padR + 0.003, GRIP.sensorT, 40), black);
    sensor.rotation.z = Math.PI / 2;                    // cylinder axis along x (the gripping direction)
    sensor.position.x = s * (GRIP.padT + GRIP.sensorT / 2); tip.add(sensor);
    const pad = new THREE.Mesh(new THREE.CylinderGeometry(GRIP.padR, GRIP.padR, GRIP.padT, 40), rubber);
    pad.rotation.z = Math.PI / 2;
    pad.position.x = s * GRIP.padT / 2; tip.add(pad);
    g.add(tip);
    sides.push({ s, arms, tip });
  }
  flange.add(g);
  gripper = { sides };
  poseGripper(gripWidth);
}

// Place the parallel links and fingertips for a gripper width w (m, distance between the two pad faces).
function poseGripper(w) {
  if (!gripper) return;
  for (const { s, arms, tip } of gripper.sides) {
    const dx = w / 2 + GRIP.padT + GRIP.sensorT / 2 - GRIP.pivotX;   // pivot -> sensor centre, sideways
    const th = Math.asin(Math.max(-0.95, Math.min(0.95, dx / GRIP.arm)));
    for (const a of arms) a.rotation.y = s * th;
    tip.position.set(s * w / 2, 0, GRIP.pivotZ + GRIP.arm * Math.cos(th));
  }
}

// ---------------------------------------------------------------- target (drag) + ghost tool
const target = new THREE.Group();          // pose in the robot base frame (child of world)
world.add(target);
const ghostMat = new THREE.MeshStandardMaterial({ color: 0x2563eb, transparent: true, opacity: 0.35, depthWrite: false });
const ghost = new THREE.Group();
const gBody = new THREE.Mesh(new THREE.CylinderGeometry(0.038, 0.038, 0.09, 24), ghostMat);
gBody.rotation.x = Math.PI / 2; gBody.position.z = -0.229 + 0.045; ghost.add(gBody);
for (const s of [-1, 1]) {
  const f = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.024, 0.09), ghostMat);
  f.position.set(s * 0.028, 0, -0.044); ghost.add(f);
}
const tip = new THREE.Mesh(new THREE.SphereGeometry(0.008, 16, 12), ghostMat);
ghost.add(tip);
ghost.add(new THREE.AxesHelper(0.06));
target.add(ghost);

const gizmo = new TransformControls(camera, renderer.domElement);
gizmo.setSize(0.8);
if (HAS_TARGET) {
  gizmo.attach(target);
  scene.add(gizmo.getHelper());
}
target.visible = HAS_TARGET;
gizmo.addEventListener("dragging-changed", (e) => { orbit.enabled = !e.value; if (!e.value) scheduleCheck(); });
gizmo.addEventListener("objectChange", () => { dirty = true; scheduleCheck(); });

// path line: live tool point -> target
const lineGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
const line = new THREE.Line(lineGeo, new THREE.LineDashedMaterial({ color: 0x2563eb, dashSize: 0.01, gapSize: 0.008 }));
world.add(line);

// force arrow at the tool point, along the tool axis: blue push, orange pull (measured fingertips)
const arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.05, 0x2563eb, 0.02, 0.012);
world.add(arrow);

// ---------------------------------------------------------------- ports seen by the overhead camera (backend vision)
// Marker = small box at the port's x/y/z (camera x/y via the calibration, z from the taught pose) + a pin to the
// table + a label. Double-click a marker: the target goes 60 mm above it (then check + Go as usual).
const portGroup = new THREE.Group();
world.add(portGroup);
const portMarks = {};
const PORT_APPROACH_M = 0.06;
function labelSprite(text) {
  const cv = document.createElement("canvas");
  cv.width = 512; cv.height = 96;
  const g = cv.getContext("2d");
  g.font = "600 40px system-ui, sans-serif";
  const w = Math.min(500, g.measureText(text).width + 36);
  g.fillStyle = "rgba(15,20,25,.85)";
  g.beginPath(); g.roundRect(256 - w / 2, 14, w, 64, 14); g.fill();
  g.fillStyle = "#ffffff"; g.textAlign = "center"; g.textBaseline = "middle";
  g.fillText(text, 256, 47);
  const tex = new THREE.CanvasTexture(cv);
  tex.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  s.scale.set(0.16, 0.03, 1);
  s.renderOrder = 10;
  return s;
}
function updatePorts(V) {
  const seen = new Set();
  for (const p of (V && V.ports) || []) {
    if (!p.found || !p.xyz_mm) continue;
    seen.add(p.name);
    let m = portMarks[p.name];
    if (!m) {
      const g = new THREE.Group();
      g.userData.port = p.name;
      const box = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.026, 0.012),
        new THREE.MeshStandardMaterial({ color: 0x22c55e, transparent: true, opacity: 0.85, roughness: 0.5 }));
      box.userData.port = p.name;
      g.add(box);
      const pinGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -1)]);
      const pin = new THREE.Line(pinGeo, new THREE.LineDashedMaterial({ color: 0x22c55e, dashSize: 0.008, gapSize: 0.006 }));
      g.add(pin);
      const lab = labelSprite(p.label);
      lab.position.z = 0.04;
      g.add(lab);
      portGroup.add(g);
      m = portMarks[p.name] = { g, pin };
    }
    const [x, y, z] = p.xyz_mm.map((v) => v / 1000);
    m.g.position.set(x, y, z);
    m.pin.scale.set(1, 1, Math.max(0.001, z));        // pin down to the table (z = 0)
    m.pin.computeLineDistances();
    m.g.visible = true;
    m.data = p;
  }
  for (const [name, m] of Object.entries(portMarks)) if (!seen.has(name)) m.g.visible = false;
}
const raycaster = new THREE.Raycaster();
renderer.domElement.addEventListener("dblclick", (e) => {
  if (!HAS_TARGET) return;
  const b = renderer.domElement.getBoundingClientRect();
  const ndc = new THREE.Vector2(((e.clientX - b.left) / b.width) * 2 - 1, -((e.clientY - b.top) / b.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
  const hit = raycaster.intersectObjects(portGroup.children, true).find((h) => {
    let o = h.object;
    while (o && !o.userData.port) o = o.parent;
    return o && o.visible;
  });
  if (!hit) return;
  let o = hit.object;
  while (!o.userData.port) o = o.parent;
  const m = portMarks[o.userData.port];
  target.position.set(m.g.position.x, m.g.position.y, m.g.position.z + PORT_APPROACH_M);
  dirty = true;
  lastCheck = null;
  scheduleCheck();
  renderChecks();
  C.toast(`Target: ${Math.round(PORT_APPROACH_M * 1000)} mm above ${m.data.label} (orientation unchanged). Check, then Go.`);
});

let dirty = false;      // the target was moved by the user and not yet reached / reset
let framed = false;     // camera framed on the tool after the first status
let lastCheck = null;
let checkTimer = null;
let sentGo = false;

function targetPose() {
  const p = target.position, q = target.quaternion;
  return [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
}
function setTargetFrom(pose) {
  target.position.set(pose[0], pose[1], pose[2]);
  target.quaternion.set(pose[3], pose[4], pose[5], pose[6]).normalize();
}
function resetTarget() {
  const S = C.status();
  if (S && S.tcp_pose) setTargetFrom(S.tcp_pose);
  dirty = false;
  lastCheck = null;
  renderChecks();
}

function scheduleCheck() {
  clearTimeout(checkTimer);
  checkTimer = setTimeout(async () => {
    if (!dirty) return;
    try {
      const r = await fetch("/api/remote/check", { method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ pose: targetPose() }) }).then((x) => x.json());
      lastCheck = r.result;
    } catch (e) { lastCheck = { ok: false, reasons: ["UI backend not reachable."] }; }
    renderChecks();
  }, 120);
}

// ---------------------------------------------------------------- panel
function setStatus(t) { $("rm-status").textContent = t; }
const fmt = (v, d = 1) => (v == null || Number.isNaN(v) ? "–" : Number(v).toFixed(d));

function renderChecks() {
  const S = C.status();
  const block = C.motionBlock ? C.motionBlock() : null;
  const ok = dirty && lastCheck && lastCheck.ok;
  ghostMat.color.set(!dirty ? 0x9aa3ad : ok ? 0x2563eb : 0xd0312d);
  line.material.color.set(ok ? 0x2563eb : 0xd0312d);
  line.visible = dirty;
  let html;
  if (!dirty) {
    html = `<li class="muted">Drag the arrows (move) or rings (rotate) at the tool. The real arm moves only on Go.</li>`;
  } else if (!lastCheck) {
    html = `<li class="muted">Checking…</li>`;
  } else {
    html = `<li class="${lastCheck.distance_mm != null && lastCheck.distance_mm <= (S?.limits?.max_remote_mm || 100) ? "ok" : "bad"}">Distance <b>${fmt(lastCheck.distance_mm, 0)} mm</b></li>`
      + `<li class="${lastCheck.rotation_deg != null && lastCheck.rotation_deg <= 30 ? "ok" : "bad"}">Rotation <b>${fmt(lastCheck.rotation_deg, 0)}°</b></li>`
      + (lastCheck.reasons || []).map((r) => `<li class="bad">${r}</li>`).join("")
      + (lastCheck.ok ? `<li class="ok">Target OK: straight line, ${fmt(+$("rm-speed").value, 0)} mm/s</li>` : "");
  }
  $("rm-checks").innerHTML = html;
  const reason = block || (!dirty ? "Move the target first." : !lastCheck ? "Checking…" : !lastCheck.ok ? lastCheck.reasons[0] : null);
  $("rm-go").disabled = !!reason;
  $("rm-go").title = reason || "Enter";
  $("rm-reason").textContent = dirty && reason && reason !== "Checking…" ? reason : (block || "");
}

async function go() {
  if (!HAS_TARGET || $("rm-go").disabled) return;
  const r = await C.api("/api/remote/go", { pose: targetPose(), speed: +$("rm-speed").value / 1000 });
  if (r) { sentGo = true; C.toast(`Moving to target: ${fmt(r.result.distance_mm, 0)} mm`); }
}

$("rm-go").onclick = go;
$("rm-reset").onclick = resetTarget;
$("rm-move").onclick = () => setMode("translate");
$("rm-rotate").onclick = () => setMode("rotate");
$("rm-speed").oninput = () => { $("rm-speed-val").textContent = $("rm-speed").value; renderChecks(); };
function setMode(m) {
  gizmo.setMode(m);
  gizmo.setSpace(m === "rotate" ? "local" : "world");
  $("rm-move").classList.toggle("on", m === "translate");
  $("rm-rotate").classList.toggle("on", m === "rotate");
}
setMode("translate");

const VIEWS = {
  iso: [1.3, 1.0, 1.1], front: [0.25, 0.45, 1.6], side: [1.6, 0.45, -0.3], top: [0.2, 1.9, -0.25],
};
function view(name) {
  if (name === "tool" && robot) {                      // close-up on the gripper, from the side of the fingers
    const S0 = C.status();
    const tcp = robot.links.tcp, fl = robot.links.tool0;
    const a = new THREE.Vector3(), b = new THREE.Vector3();
    tcp.getWorldPosition(a); fl.getWorldPosition(b);
    const mid = a.clone().lerp(b, 0.3);
    const side = new THREE.Vector3(1, 0, 0).applyQuaternion(fl.getWorldQuaternion(new THREE.Quaternion()));
    const off = new THREE.Vector3().crossVectors(side, a.clone().sub(b).normalize()).normalize();   // look across the fingers
    orbit.target.copy(mid);
    camera.position.copy(mid).addScaledVector(off, 0.5).addScaledVector(side, 0.18).add(new THREE.Vector3(0, 0.08, 0));
    document.querySelectorAll(".rm-view-btn").forEach((x) => x.classList.toggle("on", x.dataset.v === name));
    return S0;
  }
  const S = C.status();
  const t = S && S.tcp_pose ? new THREE.Vector3(S.tcp_pose[0], S.tcp_pose[2], -S.tcp_pose[1]) : new THREE.Vector3(0.2, 0.3, 0.3);
  const mid = t.clone().multiplyScalar(0.5).add(new THREE.Vector3(0, 0.25, 0));
  orbit.target.copy(mid);
  const v = VIEWS[name];
  camera.position.set(mid.x + v[0], mid.y + v[1] - 0.3, mid.z + v[2]);
  document.querySelectorAll(".rm-view-btn").forEach((b) => b.classList.toggle("on", b.dataset.v === name));
}
document.querySelectorAll(".rm-view-btn").forEach((b) => (b.onclick = () => view(b.dataset.v)));

// The twin shares the screen with the cameras: its keys (W/E/R/Enter) only count after a click into it,
// a click anywhere else gives them back to the page (jog keys Q/E).
window.c06twinActive = false;
document.addEventListener("pointerdown", (e) => {
  window.c06twinActive = HAS_TARGET && host.contains(e.target);
  host.classList.toggle("focused", window.c06twinActive);
}, true);
document.addEventListener("keydown", (e) => {
  if (!host.offsetParent || !window.c06twinActive) return;
  if (["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName) && e.target.type !== "range") return;
  if (!document.getElementById("modal").classList.contains("hidden")) return;
  if (e.key === "Enter") { e.preventDefault(); go(); }
  else if (e.key === "w" || e.key === "W") setMode("translate");
  else if (e.key === "e" || e.key === "E") setMode("rotate");
  else if (e.key === "r" || e.key === "R") resetTarget();
});

// ---------------------------------------------------------------- live update (10 Hz from app.js) + render
window.addEventListener("c06-status", () => {
  const S = C.status();
  if (!S) return;
  if (S.joints_rad && S.joints_rad.length >= 6) goal = S.joints_rad.slice(0, 6);
  updatePorts(S.vision);
  const wmm = S.gripper && S.gripper.width_mm;
  if (typeof wmm === "number" && wmm >= 0) gripGoal = Math.min(0.1, wmm / 1000);
  if (!framed && S.tcp_pose) { framed = true; view("iso"); }       // frame the arm once real data is there
  if (!dirty && !gizmo.dragging && S.tcp_pose) setTargetFrom(S.tcp_pose);   // follow the tool until dragged
  if (sentGo && !S.busy && S.tcp_pose && dirty) {                         // reached (or stopped): follow again
    const d = Math.hypot(S.tcp_pose[0] - target.position.x, S.tcp_pose[1] - target.position.y, S.tcp_pose[2] - target.position.z);
    if (d < 0.003) { dirty = false; sentGo = false; lastCheck = null; }
    else if (S.last_error) { sentGo = false; }
  }
  const t = S.tcp_mm || [];
  $("rm-joints").textContent = (S.joints_deg || []).map((v, i) => `J${i + 1} ${fmt(v, 0)}°`).join("  ");
  const tp = targetPose();
  $("rm-target").textContent = dirty ? `x ${fmt(tp[0] * 1000)} · y ${fmt(tp[1] * 1000)} · z ${fmt(tp[2] * 1000)} mm` : "follows the tool";
  $("rm-mode-note").textContent = S.mock ? "Mock robot: model driven by simulated joints" : S.read_only ? "Monitor: watching only, Go is disabled" : "Live: model driven by the real joint angles";
  renderChecks();
});

function resize() {
  const w = host.clientWidth, h = host.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(host);

const tmpV = new THREE.Vector3(), tmpQ = new THREE.Quaternion();
function frame() {
  requestAnimationFrame(frame);
  if (!host.offsetParent) return;                       // render only while the 3D twin is on screen
  if (robot && goal) {
    for (let i = 0; i < 6; i++) {
      shown[i] += (goal[i] - shown[i]) * 0.35;           // smooth the 10 Hz updates
      robot.setJointValue(jointNames[i], shown[i]);
    }
  }
  if (gripper && Math.abs(gripGoal - gripWidth) > 0.0001) {
    gripWidth += (gripGoal - gripWidth) * 0.3;
    poseGripper(gripWidth);
  }
  if (robot) {
    const tcp = robot.links.tcp;
    tcp.updateWorldMatrix(true, false);
    tcp.getWorldPosition(tmpV); world.worldToLocal(tmpV);
    const pos = lineGeo.attributes.position;
    pos.setXYZ(0, tmpV.x, tmpV.y, tmpV.z);
    pos.setXYZ(1, target.position.x, target.position.y, target.position.z);
    pos.needsUpdate = true;
    line.computeLineDistances();
    // force arrow along the tool z axis
    const S = C.status(), ft = S && S.fingertip;
    const v = ft && ft.available ? ft.push_pull_n || 0 : 0;
    arrow.visible = Math.abs(v) >= 0.5;
    if (arrow.visible) {
      tcp.getWorldQuaternion(tmpQ);
      const wq = new THREE.Quaternion(); world.getWorldQuaternion(wq);
      const dir = new THREE.Vector3(0, 0, v > 0 ? 1 : -1).applyQuaternion(wq.invert().multiply(tmpQ));
      arrow.position.copy(tmpV);
      arrow.setDirection(dir);
      arrow.setLength(Math.min(0.25, 0.02 + Math.abs(v) * 0.006), 0.02, 0.012);
      arrow.setColor(v > 0 ? 0x2563eb : 0xe8590c);
    }
  }
  orbit.update();
  renderer.render(scene, camera);
}
window.c06remote = { scene, world, target, camera, orbit, gizmo, get robot() { return robot; }, get gripper() { return gripper; }, poseGripper, portMarks };   // for debugging in the console
resize();
view("iso");
frame();
setStatus("Loading 3D model…");
