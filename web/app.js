const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');
const topStats = document.getElementById('top-stats');
const driveList = document.getElementById('drive-list');
const steerList = document.getElementById('steer-list');
const btnResetSteer = document.getElementById('btn-reset-steer');
const canvasWrap = canvas.parentElement;

const LABELS = ['FL', 'RL', 'RR', 'FR'];
const COLORS = {
  steer: '#f0c14a',
  rollPos: '#3dd68c',
  rollNeg: '#f07178',
  cmd: '#56d4c0',
  fk: '#6eb5ff',
  chassis: '#5c6578',
  grid: '#1e2430',
  gridMajor: '#2a3140',
  module: '#9aa3b5',
  limit: '#3d4556',
};

let CHASSIS_L = 0.815;
let CHASSIS_W = 0.680;
let MODULE_R = 0.530713;
let MODULE_AZ = [0.6953414124, 2.4462512412, -2.4462512412, -0.6953414124];
let WHEEL_R = 0.075;
const VISUAL_PAD_M = 0.12;
const FIT_SHRINK = 0.94;
const CANVAS_PAD_PX = 28;

function applyGeometry(state) {
  if (state.chassis) {
    CHASSIS_L = state.chassis.length_m || CHASSIS_L;
    CHASSIS_W = state.chassis.width_m || CHASSIS_W;
  }
  if (state.module_geometry) {
    const g = state.module_geometry;
    if (g.module_center_distances?.length === 4) {
      MODULE_R = g.module_center_distances[0];
    }
    if (g.module_azimuths?.length === 4) {
      MODULE_AZ = g.module_azimuths;
    }
    if (g.wheel_radius) {
      WHEEL_R = g.wheel_radius;
    }
  }
}

function modulePos(i) {
  const a = MODULE_AZ[i];
  return { x: MODULE_R * Math.cos(a), y: MODULE_R * Math.sin(a) };
}

function degToRad(deg) {
  return (deg * Math.PI) / 180;
}

/** 机器人坐标 (+X 车头, +Y 左侧) → 视图坐标 (车头朝上) */
function worldToView(wx, wy) {
  return { x: -wy, y: wx };
}

function viewToScreen(vx, vy, transform) {
  const { cx, cy, scale } = transform;
  return { x: cx + vx * scale, y: cy - vy * scale };
}

/** 世界坐标 → 画布像素（原点居中，车头朝上） */
function worldToScreen(wx, wy, transform) {
  const v = worldToView(wx, wy);
  return viewToScreen(v.x, v.y, transform);
}

function viewExtent(wx, wy, extra = 0) {
  const v = worldToView(wx, wy);
  return Math.max(Math.abs(v.x), Math.abs(v.y)) + extra;
}

function computeTransform(w, h) {
  const hl = CHASSIS_L / 2;
  const hw = CHASSIS_W / 2;
  let extent = 0;

  [
    [-hl, -hw], [hl, -hw], [hl, hw], [-hl, hw],
  ].forEach(([x, y]) => {
    extent = Math.max(extent, viewExtent(x, y));
  });

  for (let i = 0; i < 4; i += 1) {
    const p = modulePos(i);
    extent = Math.max(extent, viewExtent(p.x, p.y, WHEEL_R + VISUAL_PAD_M));
  }

  extent += 0.08;

  const pad = CANVAS_PAD_PX;
  const scale = Math.min((w - 2 * pad) / (2 * extent), (h - 2 * pad) / (2 * extent)) * FIT_SHRINK;
  const cx = w / 2;
  const cy = h / 2;

  return { cx, cy, scale, extent };
}

function drawGrid(transform) {
  const step = 0.1;
  const ext = transform.extent;
  const minV = -ext;
  const maxV = ext;

  ctx.lineWidth = 1;
  for (let x = Math.floor(minV / step) * step; x <= maxV; x += step) {
    const major = Math.abs(x % 0.5) < 1e-6 || Math.abs(x) < 1e-6;
    ctx.strokeStyle = major ? COLORS.gridMajor : COLORS.grid;
    const top = viewToScreen(x, maxV, transform);
    const bot = viewToScreen(x, minV, transform);
    ctx.beginPath();
    ctx.moveTo(top.x, top.y);
    ctx.lineTo(bot.x, bot.y);
    ctx.stroke();
  }
  for (let y = Math.floor(minV / step) * step; y <= maxV; y += step) {
    const major = Math.abs(y % 0.5) < 1e-6 || Math.abs(y) < 1e-6;
    ctx.strokeStyle = major ? COLORS.gridMajor : COLORS.grid;
    const left = viewToScreen(minV, y, transform);
    const right = viewToScreen(maxV, y, transform);
    ctx.beginPath();
    ctx.moveTo(left.x, left.y);
    ctx.lineTo(right.x, right.y);
    ctx.stroke();
  }

  const o = viewToScreen(0, 0, transform);
  ctx.strokeStyle = COLORS.gridMajor;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(o.x - 12, o.y);
  ctx.lineTo(o.x + 12, o.y);
  ctx.moveTo(o.x, o.y - 12);
  ctx.lineTo(o.x, o.y + 12);
  ctx.stroke();
}

function drawArrowHeadScreen(tipX, tipY, fromX, fromY, headPx) {
  const px = tipX - fromX;
  const py = tipY - fromY;
  const plen = Math.hypot(px, py) || 1;
  const nx = px / plen;
  const ny = py / plen;
  const head = headPx;
  ctx.beginPath();
  ctx.moveTo(tipX, tipY);
  ctx.lineTo(tipX - nx * head - ny * head * 0.55, tipY - ny * head + nx * head * 0.55);
  ctx.lineTo(tipX - nx * head + ny * head * 0.55, tipY - ny * head - nx * head * 0.55);
  ctx.closePath();
  ctx.fill();
}

/** θ 正方向：始终可见 — 细轴 + 黄色箭头标定舵角朝向 */
function drawSteerTheta(wx, wy, steerRad, transform) {
  const ux = Math.cos(steerRad);
  const uy = Math.sin(steerRad);
  const half = 0.115;

  const pC = worldToScreen(wx, wy, transform);
  const pNeg = worldToScreen(wx - ux * half, wy - uy * half, transform);
  const pPos = worldToScreen(wx + ux * half, wy + uy * half, transform);

  ctx.strokeStyle = 'rgba(240, 193, 74, 0.35)';
  ctx.lineWidth = 1.5;
  ctx.setLineDash([5, 4]);
  ctx.beginPath();
  ctx.moveTo(pNeg.x, pNeg.y);
  ctx.lineTo(pPos.x, pPos.y);
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.strokeStyle = COLORS.steer;
  ctx.fillStyle = COLORS.steer;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(pC.x, pC.y);
  ctx.lineTo(pPos.x, pPos.y);
  ctx.stroke();
  drawArrowHeadScreen(pPos.x, pPos.y, pC.x, pC.y, 7);
}

/** 驱动力：粗箭头，绿/红表示沿 θ 轴的实际力方向 */
function drawDriveForce(wx, wy, steerRad, kinRpm, transform) {
  if (Math.abs(kinRpm) < 0.05) return;

  const sign = kinRpm >= 0 ? 1 : -1;
  const FORCE_SCALE = 7 / 8;
  const rpmNorm = Math.min(Math.abs(kinRpm) / 75, 1);
  const len = FORCE_SCALE * (0.055 + rpmNorm * 0.115);
  const dx = Math.cos(steerRad) * sign * len;
  const dy = Math.sin(steerRad) * sign * len;
  const color = kinRpm >= 0 ? COLORS.rollPos : COLORS.rollNeg;
  const lineWidth = FORCE_SCALE * (2.6 + rpmNorm * 2.4);
  const headPx = FORCE_SCALE * (7 + rpmNorm * 6);

  const p0 = worldToScreen(wx, wy, transform);
  const p1 = worldToScreen(wx + dx, wy + dy, transform);

  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = lineWidth;
  ctx.lineCap = 'round';
  ctx.beginPath();
  ctx.moveTo(p0.x, p0.y);
  ctx.lineTo(p1.x, p1.y);
  ctx.stroke();
  drawArrowHeadScreen(p1.x, p1.y, p0.x, p0.y, headPx);
}

function drawModuleSteerAndForce(wx, wy, steerRad, kinRpm, transform) {
  drawSteerTheta(wx, wy, steerRad, transform);
  drawDriveForce(wx, wy, steerRad, kinRpm, transform);
}

function drawArrowWorld(x0, y0, dx, dy, color, lineWidth, headPx) {
  const len = Math.hypot(dx, dy);
  if (len < 1e-6) return;
  const p0 = worldToScreen(x0, y0, drawArrowWorld.transform);
  const p1 = worldToScreen(x0 + dx, y0 + dy, drawArrowWorld.transform);
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = lineWidth;
  ctx.lineCap = 'round';
  ctx.beginPath();
  ctx.moveTo(p0.x, p0.y);
  ctx.lineTo(p1.x, p1.y);
  ctx.stroke();
  drawArrowHeadScreen(p1.x, p1.y, p0.x, p0.y, headPx);
}

function drawArcWorld(cx, cy, rM, startDeg, endDeg, color, lineWidth) {
  const t = drawArcWorld.transform;
  const steps = 24;
  const a0 = degToRad(startDeg);
  const a1 = degToRad(endDeg);
  ctx.strokeStyle = color;
  ctx.lineWidth = lineWidth;
  ctx.beginPath();
  for (let i = 0; i <= steps; i += 1) {
    const a = a0 + ((a1 - a0) * i) / steps;
    const p = worldToScreen(cx + rM * Math.cos(a), cy + rM * Math.sin(a), t);
    if (i === 0) ctx.moveTo(p.x, p.y);
    else ctx.lineTo(p.x, p.y);
  }
  ctx.stroke();
}

function drawChassis(transform) {
  const hl = CHASSIS_L / 2;
  const hw = CHASSIS_W / 2;
  const corners = [
    [-hl, -hw], [hl, -hw], [hl, hw], [-hl, hw],
  ];
  ctx.fillStyle = 'rgba(92, 101, 120, 0.12)';
  ctx.strokeStyle = COLORS.chassis;
  ctx.lineWidth = 2;
  ctx.beginPath();
  corners.forEach(([x, y], i) => {
    const p = worldToScreen(x, y, transform);
    if (i === 0) ctx.moveTo(p.x, p.y);
    else ctx.lineTo(p.x, p.y);
  });
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  const front = worldToScreen(hl * 0.55, 0, transform);
  const frontTip = worldToScreen(hl, 0, transform);
  ctx.strokeStyle = 'rgba(230, 234, 240, 0.35)';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(front.x, front.y);
  ctx.lineTo(frontTip.x, frontTip.y);
  ctx.stroke();
}

function drawModule(mod, i, transform) {
  const { x, y } = modulePos(i);
  const center = worldToScreen(x, y, transform);
  const rPx = Math.max(6, WHEEL_R * transform.scale * 0.85);

  ctx.fillStyle = 'rgba(20, 24, 32, 0.9)';
  ctx.strokeStyle = COLORS.module;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(center.x, center.y, rPx + 3, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();

  const limitR = 0.11;
  drawArcWorld.transform = transform;
  drawArcWorld(x, y, limitR, mod.limit_min_display, mod.limit_max_display, COLORS.limit, 1.2);

  const steerRad = degToRad(mod.steer_display_deg);
  drawModuleSteerAndForce(x, y, steerRad, mod.drive_fb_rpm, transform);

  ctx.fillStyle = '#c8ced9';
  ctx.font = '600 11px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(LABELS[i], center.x, center.y - rPx - 10);
}

function drawVelocityArrows(state, transform) {
  const scale = 0.35;
  drawArrowWorld.transform = transform;
  drawArrowWorld(0, 0, state.cmd_vel.vx * scale, state.cmd_vel.vy * scale, COLORS.cmd, 3, 11);
  drawArrowWorld(0, 0, state.body_twist.vx * scale, state.body_twist.vy * scale, COLORS.fk, 2.5, 9);

  const pCmd = worldToScreen(state.cmd_vel.vx * scale, state.cmd_vel.vy * scale, transform);
  ctx.fillStyle = COLORS.cmd;
  ctx.font = '10px system-ui';
  ctx.textAlign = 'left';
  ctx.fillText('cmd', pCmd.x + 6, pCmd.y - 4);
}

function rpmClass(rpm) {
  if (rpm > 0.05) return 'rpm-pos';
  if (rpm < -0.05) return 'rpm-neg';
  return 'rpm-zero';
}

function fmtSteerDeg(deg) {
  if (deg == null || Number.isNaN(deg)) return '—';
  return `${deg.toFixed(1)}°`;
}

async function resetSteerRange() {
  btnResetSteer.disabled = true;
  try {
    const res = await fetch('/api/reset_steer_range', { method: 'POST' });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    await poll();
  } catch (err) {
    console.error('reset steer range failed', err);
  } finally {
    btnResetSteer.disabled = false;
  }
}

btnResetSteer.addEventListener('click', resetSteerRange);

function renderTopBar(state) {
  const heading = state.desired_heading_deg != null
    ? `<span class="stat-item"><span class="stat-label">期望朝向</span> ${state.desired_heading_deg.toFixed(1)}°</span>`
    : '';

  topStats.innerHTML = `
    <span class="stat-item">
      <span class="stat-label">尺寸</span>
      ${CHASSIS_L.toFixed(3)} × ${CHASSIS_W.toFixed(3)} m
    </span>
    <span class="stat-item">
      <span class="stat-label">轮半径</span>
      ${WHEEL_R.toFixed(3)} m
    </span>
    <span class="stat-item">
      <span class="stat-label">cmd_vel</span>
      vx ${state.cmd_vel.vx.toFixed(3)} · vy ${state.cmd_vel.vy.toFixed(3)} · wz ${state.cmd_vel.wz.toFixed(3)}
    </span>
    <span class="stat-item">
      <span class="stat-label">body_twist</span>
      vx ${state.body_twist.vx.toFixed(3)} · vy ${state.body_twist.vy.toFixed(3)} · wz ${state.body_twist.wz.toFixed(3)}
    </span>
    ${heading}`;
}

function renderSidePanels(state) {
  const driveHtml = state.modules.map((m) => {
    const motorFb = m.drive_motor_fb_rpm ?? m.drive_fb_rpm;
    const motorCmd = m.drive_motor_rpm ?? m.drive_cmd_rpm;
    return `
      <div class="module-card">
        <header>
          <span class="tag">${m.label}</span>
          <span class="${rpmClass(m.drive_fb_rpm)}">${m.drive_fb_rpm.toFixed(1)} RPM</span>
        </header>
        <dl class="kv-grid">
          <dt>驱动 sign</dt><dd>${m.drive_direction_sign >= 0 ? '+' : ''}${m.drive_direction_sign.toFixed(0)}</dd>
          <dt>rpm 电机 fb</dt><dd>${motorFb.toFixed(1)}</dd>
          <dt>rpm 电机 cmd</dt><dd>${motorCmd.toFixed(1)}</dd>
          <dt>rpm 驱动 fb</dt><dd>${m.drive_fb_rpm.toFixed(1)}</dd>
          <dt>rpm 驱动 cmd</dt><dd>${m.drive_cmd_rpm.toFixed(1)}</dd>
        </dl>
      </div>`;
  }).join('');

  const steerHtml = state.modules.map((m) => {
    const dSteer = Math.abs(m.steer_cmd_deg - m.steer_fb_deg);
    return `
      <div class="module-card">
        <header>
          <span class="tag">${m.label}</span>
          <span class="steer-badge">${m.steer_display_deg.toFixed(1)}°</span>
        </header>
        <dl class="kv-grid">
          <dt>θ display</dt><dd>${m.steer_display_deg.toFixed(1)}°</dd>
          <dt>θ cmd / fb</dt><dd>${m.steer_cmd_deg.toFixed(1)}° / ${m.steer_fb_deg.toFixed(1)}°</dd>
          <dt>θ 当前</dt><dd>${fmtSteerDeg(m.steer_fb_clamped_deg ?? m.steer_fb_deg)}</dd>
          <dt>θ min</dt><dd>${fmtSteerDeg(m.steer_min_deg)}</dd>
          <dt>θ max</dt><dd>${fmtSteerDeg(m.steer_max_deg)}</dd>
          <dt>Δ steer</dt><dd>${dSteer.toFixed(2)}°</dd>
        </dl>
      </div>`;
  }).join('');

  driveList.innerHTML = driveHtml;
  steerList.innerHTML = steerHtml;
}

function resizeCanvas() {
  const w = Math.max(320, Math.floor(canvasWrap.clientWidth));
  const h = Math.max(320, Math.floor(canvasWrap.clientHeight));
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.floor(w * dpr);
  canvas.height = Math.floor(h * dpr);
  canvas.style.width = `${w}px`;
  canvas.style.height = `${h}px`;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { w, h };
}

function render(state) {
  applyGeometry(state);
  const { w, h } = resizeCanvas();
  const transform = computeTransform(w, h);

  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = '#0d0f12';
  ctx.fillRect(0, 0, w, h);

  drawGrid(transform);
  drawChassis(transform);
  drawVelocityArrows(state, transform);
  state.modules.forEach((m, i) => drawModule(m, i, transform));
  renderTopBar(state);
  renderSidePanels(state);
}

async function poll() {
  try {
    const res = await fetch('/api/state');
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    render(await res.json());
  } catch (err) {
    topStats.innerHTML = `<span class="stat-muted bad">等待 plant web… (${err.message})</span>`;
    driveList.innerHTML = `<div class="bad">等待 plant web… (${err.message})</div>`;
    steerList.innerHTML = `<div class="bad">等待 plant web… (${err.message})</div>`;
  }
}

window.addEventListener('resize', () => poll());
setInterval(poll, 100);
poll();
