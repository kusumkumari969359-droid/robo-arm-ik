// Robo-Arm IK Visualizer — UI + canvas rendering.
// The actual inverse/forward kinematics math lives in ik_math.js (loaded before
// this file), kept separate so it can be tested standalone with plain Node.

const canvas = document.getElementById("armCanvas");
const ctx = canvas.getContext("2d");

const manualModeBtn = document.getElementById("manualModeBtn");
const targetModeBtn = document.getElementById("targetModeBtn");
const hint = document.getElementById("hint");

const theta1Slider = document.getElementById("theta1");
const theta2Slider = document.getElementById("theta2");
const theta1ValEl = document.getElementById("theta1Val");
const theta2ValEl = document.getElementById("theta2Val");
const elbowUpToggle = document.getElementById("elbowUpToggle");

const link1Slider = document.getElementById("link1");
const link2Slider = document.getElementById("link2");
const link1ValEl = document.getElementById("link1Val");
const link2ValEl = document.getElementById("link2Val");

const endPosEl = document.getElementById("endPos");
const theta1DegEl = document.getElementById("theta1Deg");
const theta2DegEl = document.getElementById("theta2Deg");
const reachStatusEl = document.getElementById("reachStatus");

const baseX = canvas.width / 2;
const baseY = canvas.height - 40;

let mode = "manual"; // "manual" | "target"
let L1 = Number(link1Slider.value);
let L2 = Number(link2Slider.value);

let desiredTheta1 = (Number(theta1Slider.value) * Math.PI) / 180;
let desiredTheta2 = (Number(theta2Slider.value) * Math.PI) / 180;
let currentTheta1 = desiredTheta1;
let currentTheta2 = desiredTheta2;

let target = null; // {x, y} in world coords, only used/drawn in target mode
let lastReachable = true;

function toWorld(px, py) {
  return { x: px - baseX, y: baseY - py };
}
function toScreen(x, y) {
  return { px: baseX + x, py: baseY - y };
}

// ---------- Mode switching ----------
function setMode(newMode) {
  mode = newMode;
  manualModeBtn.classList.toggle("active", mode === "manual");
  targetModeBtn.classList.toggle("active", mode === "target");
  hint.textContent =
    mode === "manual"
      ? "Drag the sliders to move the arm."
      : "Click or drag anywhere on the canvas to move the arm there.";
}
manualModeBtn.addEventListener("click", () => setMode("manual"));
targetModeBtn.addEventListener("click", () => setMode("target"));

// ---------- Manual sliders ----------
theta1Slider.addEventListener("input", () => {
  desiredTheta1 = (Number(theta1Slider.value) * Math.PI) / 180;
  theta1ValEl.textContent = `${theta1Slider.value}°`;
});
theta2Slider.addEventListener("input", () => {
  desiredTheta2 = (Number(theta2Slider.value) * Math.PI) / 180;
  theta2ValEl.textContent = `${theta2Slider.value}°`;
});

link1Slider.addEventListener("input", () => {
  L1 = Number(link1Slider.value);
  link1ValEl.textContent = L1;
  if (target) applyTarget(target.x, target.y);
});
link2Slider.addEventListener("input", () => {
  L2 = Number(link2Slider.value);
  link2ValEl.textContent = L2;
  if (target) applyTarget(target.x, target.y);
});

// ---------- Target mode (canvas click/drag) ----------
function applyTarget(x, y) {
  target = { x, y };
  const result = solveIK(x, y, L1, L2, elbowUpToggle.checked);
  desiredTheta1 = result.theta1;
  desiredTheta2 = result.theta2;
  lastReachable = result.reachable;

  // Keep the manual sliders in sync so switching back to Manual continues smoothly
  theta1Slider.value = Math.round((result.theta1 * 180) / Math.PI);
  theta2Slider.value = Math.round((result.theta2 * 180) / Math.PI);
  theta1ValEl.textContent = `${theta1Slider.value}°`;
  theta2ValEl.textContent = `${theta2Slider.value}°`;
}

function canvasPointFromEvent(evt) {
  const rect = canvas.getBoundingClientRect();
  const scaleX = canvas.width / rect.width;
  const scaleY = canvas.height / rect.height;
  const clientX = evt.touches ? evt.touches[0].clientX : evt.clientX;
  const clientY = evt.touches ? evt.touches[0].clientY : evt.clientY;
  const px = (clientX - rect.left) * scaleX;
  const py = (clientY - rect.top) * scaleY;
  return toWorld(px, py);
}

let dragging = false;
canvas.addEventListener("mousedown", (e) => {
  if (mode !== "target") return;
  dragging = true;
  const { x, y } = canvasPointFromEvent(e);
  applyTarget(x, y);
});
canvas.addEventListener("mousemove", (e) => {
  if (mode !== "target" || !dragging) return;
  const { x, y } = canvasPointFromEvent(e);
  applyTarget(x, y);
});
window.addEventListener("mouseup", () => (dragging = false));

canvas.addEventListener(
  "touchstart",
  (e) => {
    if (mode !== "target") return;
    const { x, y } = canvasPointFromEvent(e);
    applyTarget(x, y);
    e.preventDefault();
  },
  { passive: false }
);
canvas.addEventListener(
  "touchmove",
  (e) => {
    if (mode !== "target") return;
    const { x, y } = canvasPointFromEvent(e);
    applyTarget(x, y);
    e.preventDefault();
  },
  { passive: false }
);

// ---------- Drawing ----------
function drawReachCircles() {
  const maxR = L1 + L2;
  const minR = Math.abs(L1 - L2);
  ctx.save();
  ctx.setLineDash([4, 6]);
  ctx.strokeStyle = "rgba(255,255,255,0.15)";
  ctx.beginPath();
  ctx.arc(baseX, baseY, maxR, 0, Math.PI * 2);
  ctx.stroke();
  if (minR > 1) {
    ctx.beginPath();
    ctx.arc(baseX, baseY, minR, 0, Math.PI * 2);
    ctx.stroke();
  }
  ctx.restore();
}

function drawArm(theta1, theta2) {
  const fk = forwardKinematics(theta1, theta2, L1, L2);
  const elbow = toScreen(fk.elbowX, fk.elbowY);
  const end = toScreen(fk.endX, fk.endY);

  // Link 1
  ctx.strokeStyle = "#6a8dff";
  ctx.lineWidth = 10;
  ctx.lineCap = "round";
  ctx.beginPath();
  ctx.moveTo(baseX, baseY);
  ctx.lineTo(elbow.px, elbow.py);
  ctx.stroke();

  // Link 2
  ctx.strokeStyle = "#a06bff";
  ctx.beginPath();
  ctx.moveTo(elbow.px, elbow.py);
  ctx.lineTo(end.px, end.py);
  ctx.stroke();

  // Joints
  ctx.fillStyle = "#eef1ff";
  ctx.beginPath();
  ctx.arc(baseX, baseY, 8, 0, Math.PI * 2);
  ctx.fill();
  ctx.beginPath();
  ctx.arc(elbow.px, elbow.py, 7, 0, Math.PI * 2);
  ctx.fill();

  // End effector
  ctx.fillStyle = "#ffd23f";
  ctx.beginPath();
  ctx.arc(end.px, end.py, 8, 0, Math.PI * 2);
  ctx.fill();

  return fk;
}

function drawTargetMarker() {
  if (!target) return;
  const p = toScreen(target.x, target.y);
  ctx.strokeStyle = lastReachable ? "#2ecc71" : "#ff6b6b";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(p.px - 8, p.py);
  ctx.lineTo(p.px + 8, p.py);
  ctx.moveTo(p.px, p.py - 8);
  ctx.lineTo(p.px, p.py + 8);
  ctx.stroke();
}

function updateStatus(fk) {
  endPosEl.textContent = `(${fk.endX.toFixed(0)}, ${fk.endY.toFixed(0)})`;
  theta1DegEl.textContent = `${((currentTheta1 * 180) / Math.PI).toFixed(1)}°`;
  theta2DegEl.textContent = `${((currentTheta2 * 180) / Math.PI).toFixed(1)}°`;
  reachStatusEl.textContent = mode === "target" ? (lastReachable ? "Yes" : "Out of reach (clamped)") : "--";
  reachStatusEl.style.color = mode === "target" && !lastReachable ? "#ff6b6b" : "#fff";
}

function lerpAngle(current, desired, t) {
  // Shortest-path angle interpolation so it doesn't spin the long way around
  let diff = desired - current;
  while (diff > Math.PI) diff -= 2 * Math.PI;
  while (diff < -Math.PI) diff += 2 * Math.PI;
  return current + diff * t;
}

function render() {
  currentTheta1 = lerpAngle(currentTheta1, desiredTheta1, 0.18);
  currentTheta2 = lerpAngle(currentTheta2, desiredTheta2, 0.18);

  ctx.clearRect(0, 0, canvas.width, canvas.height);
  drawReachCircles();
  const fk = drawArm(currentTheta1, currentTheta2);
  if (mode === "target") drawTargetMarker();
  updateStatus(fk);

  requestAnimationFrame(render);
}

setMode("manual");
render();
