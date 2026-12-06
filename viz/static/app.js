const SLIDERS = {
  imm: [
    { id: 'q_cv',            label: 'imm.q_xyz (CV稳态Q)',             min: 0.2,  max: 40.0,  step: 0.2,   val: 1.2,  fmt: v => v.toFixed(1) },
    { id: 'q_jerk',          label: 'imm.q_jerk (CA机动带宽)',         min: 10,   max: 400,   step: 5,     val: 150,  fmt: v => v.toFixed(0) },
    { id: 'q_xyz_high',      label: 'imm.q_xyz_high (3模型CV_agile)',  min: 0,    max: 150,   step: 5,     val: 0,    fmt: v => v <= 0 ? '关闭(2模型)' : v.toFixed(0) },
    { id: 'ca_tau',          label: 'imm.ca_tau (滤波阻尼 s)',         min: 0.15, max: 1.5,   step: 0.05,  val: 0.50, fmt: v => v.toFixed(2) },
    { id: 'ca_tau_pred',     label: 'imm.ca_tau_pred (外推阻尼 s)',    min: 0.08, max: 1.0,   step: 0.02,  val: 0.28, fmt: v => v.toFixed(2) },
    { id: 'pi_cv',           label: 'imm.pi_cv (80Hz保持匀速)',        min: 0.80, max: 0.995, step: 0.005, val: 0.98, fmt: v => v.toFixed(3) },
    { id: 'pi_ca',           label: 'imm.pi_ca (80Hz保持机动)',        min: 0.80, max: 0.995, step: 0.005, val: 0.96, fmt: v => v.toFixed(3) },
    { id: 'p0_accel',        label: 'imm.p0_accel (加速度先验)',       min: 4,    max: 80,    step: 1,     val: 25,   fmt: v => v.toFixed(0) },
    { id: 'huber_k',         label: 'imm.huber_k (离群σ阈值,0关)',     min: 0.0,  max: 6.0,   step: 0.1,   val: 2.8,  fmt: v => v.toFixed(1) },
    { id: 'accel_retention', label: 'imm.accel_retention (混合保留)',    min: 0.0,  max: 1.0,   step: 0.05,  val: 0.0,  fmt: v => v.toFixed(2) },
  ],
  r: [
    { id: 'r_yaw',        label: 'ekf.r_yaw (视线角方差, 对数)',   min: -5.0, max: -1.5, step: 0.05, val: -4.30, isLog: true, fmt: v => Math.pow(10, v).toExponential(1) },
    { id: 'r_dist_base',  label: 'ekf.r_dist_base (4m距离, 对数)', min: -2.3, max: 0.3,  step: 0.05, val: -1.40, isLog: true, fmt: v => Math.pow(10, v).toExponential(1) },
    { id: 'r_angle_base', label: 'ekf.r_angle_base (板朝向, 对数)',min: -3.0, max: -0.5, step: 0.05, val: -1.70, isLog: true, fmt: v => Math.pow(10, v).toExponential(1) },
    { id: 'q_cv_base',    label: '对比基线纯CV的 q_xyz',           min: 2,    max: 150,  step: 1,    val: 15,    fmt: v => v.toFixed(0) },
  ],
  sim: [
    { id: 'lead_ms',     label: '超前预测时间 (ms)',     min: 40,  max: 250, step: 10,  val: 120, fmt: v => v.toFixed(0) + ' ms' },
    { id: 'pixel_sigma', label: 'PnP 角点噪声 std (px)', min: 0.0, max: 3.5, step: 0.1, val: 1.5, fmt: v => v.toFixed(1) + ' px' },
  ]
};

const state = {};
let posMode = 'lead';
let xyMode = 'now';
let axisMode = 'auto';
let errMode = 'axis';
let viewT0 = null, viewT1 = null;
let hoverT = null;
let dragState = null;
let lastData = null;
let editorMode = false;
let editor = null;

function setPosMode(mode) {
  posMode = mode;
  document.getElementById('btn-pos-lead').classList.toggle('active', mode === 'lead');
  document.getElementById('btn-pos-now').classList.toggle('active', mode === 'now');
  if (lastData) renderAll(lastData);
}

function setXyMode(mode) {
  xyMode = mode;
  document.getElementById('btn-xy-now').classList.toggle('active', mode === 'now');
  document.getElementById('btn-xy-lead').classList.toggle('active', mode === 'lead');
  if (lastData) renderAll(lastData);
}

function setAxisMode(mode) {
  axisMode = mode;
  document.getElementById('btn-ax-auto').classList.toggle('active', mode === 'auto');
  document.getElementById('btn-ax-x').classList.toggle('active', mode === 'x');
  document.getElementById('btn-ax-y').classList.toggle('active', mode === 'y');
  if (lastData) renderAll(lastData);
}

function setErrMode(mode) {
  errMode = mode;
  document.getElementById('btn-err-axis').classList.toggle('active', mode === 'axis');
  document.getElementById('btn-err-3d').classList.toggle('active', mode === '3d');
  if (lastData) renderAll(lastData);
}

function resetZoom() {
  if (!lastData) return;
  viewT0 = lastData.t[0];
  viewT1 = lastData.t[lastData.t.length - 1];
  renderAll(lastData);
}

function buildSliders(groupKey, containerId) {
  const el = document.getElementById(containerId);
  SLIDERS[groupKey].forEach(s => {
    state[s.id] = s.val;
    const div = document.createElement('div');
    div.className = 'ctrl';
    div.innerHTML = `<div class="ctrl-head"><span>${s.label}</span><span class="ctrl-val" id="val-${s.id}">${s.fmt(s.val)}</span></div>
      <input type="range" id="in-${s.id}" min="${s.min}" max="${s.max}" step="${s.step}" value="${s.val}">`;
    el.appendChild(div);
    div.querySelector('input').addEventListener('input', e => {
      state[s.id] = parseFloat(e.target.value);
      document.getElementById('val-' + s.id).textContent = s.fmt(state[s.id]);
      scheduleRun();
    });
  });
}

buildSliders('imm', 'sliders-imm');
buildSliders('r', 'sliders-r');
buildSliders('sim', 'sliders-sim');

document.getElementById('sim').addEventListener('change', () => {
  if (editorMode) setEditorMode(false, false);
  updateCustomButtons();
  viewT0 = null;
  viewT1 = null;
  scheduleRun();
});
document.getElementById('sensor_mode').addEventListener('change', scheduleRun);
document.getElementById('colored_noise').addEventListener('change', scheduleRun);
document.getElementById('optimize_yaw').addEventListener('change', scheduleRun);
document.getElementById('use_lik_r').addEventListener('change', scheduleRun);

function setVal(id, rawVal) {
  state[id] = rawVal;
  const inp = document.getElementById('in-' + id);
  if (inp) inp.value = rawVal;
  for (const g of Object.values(SLIDERS)) {
    const s = g.find(x => x.id === id);
    if (s) document.getElementById('val-' + id).textContent = s.fmt(rawVal);
  }
}

function applyPreset(name) {
  if (name === 'new_std' || name === 'three_model') {
    setVal('q_cv', 1.2); setVal('q_jerk', 150); setVal('ca_tau', 0.50); setVal('ca_tau_pred', 0.28);
    setVal('pi_cv', 0.98); setVal('pi_ca', 0.96); setVal('p0_accel', 25); setVal('huber_k', 2.8); setVal('accel_retention', 0.0);
    setVal('q_xyz_high', name === 'three_model' ? 45 : 0);
    setVal('r_yaw', Math.log10(5e-5)); setVal('r_dist_base', Math.log10(4e-2)); setVal('r_angle_base', Math.log10(2e-2));
    setVal('q_cv_base', 15);
    document.getElementById('use_lik_r').checked = false;
  } else if (name === 'robust_dist') {
    setVal('q_cv', 1.2); setVal('q_jerk', 150); setVal('ca_tau', 0.50); setVal('ca_tau_pred', 0.28);
    setVal('pi_cv', 0.98); setVal('pi_ca', 0.96); setVal('p0_accel', 25); setVal('huber_k', 2.8); setVal('accel_retention', 0.0);
    setVal('q_xyz_high', 0);
    setVal('r_yaw', Math.log10(5e-5)); setVal('r_dist_base', Math.log10(2e-1)); setVal('r_angle_base', Math.log10(2e-2));
    setVal('q_cv_base', 15);
    document.getElementById('use_lik_r').checked = false;
  } else if (name === 'safe_car') {
    setVal('q_cv', 2.5); setVal('q_jerk', 140); setVal('ca_tau', 0.45); setVal('ca_tau_pred', 0.25);
    setVal('pi_cv', 0.97); setVal('pi_ca', 0.94); setVal('p0_accel', 25); setVal('huber_k', 3.5); setVal('accel_retention', 0.0);
    setVal('q_xyz_high', 0);
    setVal('r_yaw', Math.log10(2e-4)); setVal('r_dist_base', Math.log10(2e-1)); setVal('r_angle_base', Math.log10(3e-2));
    setVal('q_cv_base', 20);
    document.getElementById('use_lik_r').checked = false;
  }
  scheduleRun();
}

function updateYaml() {
  const r_yaw = Math.pow(10, state.r_yaw);
  const r_dist = Math.pow(10, state.r_dist_base);
  const r_ang = Math.pow(10, state.r_angle_base);
  const useLik = document.getElementById('use_lik_r').checked ? 'true' : 'false';
  const qHigh = state.q_xyz_high > 0 ? state.q_xyz_high.toFixed(1) : '-1.0';
  document.getElementById('yaml-out').textContent =
`ekf:
  q_xyz_acc_var: ${state.q_cv_base.toFixed(1)}
  q_yaw_acc_var: 120.0
  r_yaw: ${r_yaw.toExponential(1)}
  r_pitch: ${r_yaw.toExponential(1)}
  r_dist_base: ${r_dist.toExponential(1)}
  r_angle_base: ${r_ang.toExponential(1)}

  imm:
    enabled: true
    q_xyz: ${state.q_cv.toFixed(1)}
    q_jerk: ${state.q_jerk.toFixed(1)}
    q_yaw_ca: 120.0
    q_xyz_high: ${qHigh}
    pi_cv: ${state.pi_cv.toFixed(3)}
    pi_ca: ${state.pi_ca.toFixed(3)}
    mu_cv: 0.6
    p0_accel: ${state.p0_accel.toFixed(1)}
    ca_tau: ${state.ca_tau.toFixed(2)}
    ca_tau_pred: ${state.ca_tau_pred.toFixed(2)}
    use_lik_r: ${useLik}
    huber_k: ${state.huber_k.toFixed(1)}
    accel_retention: ${state.accel_retention.toFixed(2)}`;
}

function copyYaml() {
  navigator.clipboard.writeText(document.getElementById('yaml-out').textContent);
}

let timer = null;
function scheduleRun() {
  updateYaml();
  if (timer) clearTimeout(timer);
  timer = setTimeout(runSim, 25);
}

function collectFilterAndSensorParams() {
  return {
    sensor_mode: document.getElementById('sensor_mode').value,
    r_yaw: Math.pow(10, state.r_yaw),
    r_dist_base: Math.pow(10, state.r_dist_base),
    r_angle_base: Math.pow(10, state.r_angle_base),
    q_cv_base: state.q_cv_base,
    q_cv: state.q_cv,
    q_jerk: state.q_jerk,
    q_xyz_high: state.q_xyz_high > 0 ? state.q_xyz_high : -1.0,
    ca_tau: state.ca_tau,
    ca_tau_pred: state.ca_tau_pred,
    pi_cv: state.pi_cv,
    pi_ca: state.pi_ca,
    p0_accel: state.p0_accel,
    huber_k: state.huber_k,
    accel_retention: state.accel_retention,
    lead_ms: state.lead_ms,
    pixel_sigma: state.pixel_sigma,
    use_lik_r: document.getElementById('use_lik_r').checked ? '1' : '0',
    colored_noise: document.getElementById('colored_noise').checked ? '1' : '0',
    optimize_yaw: document.getElementById('optimize_yaw').checked ? '1' : '0',
  };
}

async function runSim() {
  const simEl = document.getElementById('sim');
  if (!editorMode && !simEl.value) return;
  const st = document.getElementById('status');
  st.textContent = '计算中...'; st.style.color = '#f59e0b';
  const params = collectFilterAndSensorParams();

  const t0 = performance.now();
  let resp;
  if (editorMode && editor) {
    resp = await fetch('/api/run_custom', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        trajectory: editor.getPayload(),
        sensor: {
          pixel_sigma: state.pixel_sigma,
          colored_noise: document.getElementById('colored_noise').checked,
          optimize_yaw: document.getElementById('optimize_yaw').checked,
        },
        params,
      }),
    });
  } else {
    const qs = new URLSearchParams({ sim: simEl.value, ...params });
    resp = await fetch('/api/run?' + qs.toString());
  }

  const data = await resp.json();
  if (data.error) {
    st.textContent = '失败'; st.style.color = '#f43f5e';
    document.getElementById('scenario-meta').textContent = '错误: ' + data.error;
    return;
  }
  lastData = data;
  if (viewT0 === null || viewT1 === null) {
    viewT0 = lastData.t[0];
    viewT1 = lastData.t[lastData.t.length - 1];
  }
  const ms = (performance.now() - t0).toFixed(0);
  st.textContent = `完成 (${ms}ms)`; st.style.color = '#10b981';
  const meta = lastData.meta;
  document.getElementById('scenario-meta').textContent =
    `${editorMode ? '[在线编辑] ' : ''}${meta.pnp_enabled ? 'PnP' : '3D高斯'} · ${meta.colored_noise ? '有色重尾' : '白噪声'} · 主轴:${meta.primary_axis.toUpperCase()} · 帧数:${meta.valid_frames}/${meta.total_frames}`;
  if (editor) editor.setSimOverlay(lastData);
  renderAll(lastData);
}

function activeAxis(d) {
  if (axisMode === 'x' || axisMode === 'y') return axisMode;
  return d.meta.primary_axis || 'y';
}

function attachChartEvents(canvasId) {
  const canvas = document.getElementById(canvasId);
  const padL = 48, padR = 40;
  canvas.addEventListener('wheel', e => {
    if (!lastData) return;
    e.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const pw = rect.width - padL - padR;
    const ratio = Math.max(0, Math.min(1, (e.clientX - rect.left - padL) / pw));
    const tAnchor = viewT0 + ratio * (viewT1 - viewT0);
    const factor = e.deltaY < 0 ? 0.78 : 1.28;
    const full0 = lastData.t[0], full1 = lastData.t[lastData.t.length - 1];
    const newSpan = Math.max(0.4, Math.min(full1 - full0, (viewT1 - viewT0) * factor));
    let n0 = tAnchor - ratio * newSpan;
    let n1 = n0 + newSpan;
    if (n0 < full0) { n0 = full0; n1 = full0 + newSpan; }
    if (n1 > full1) { n1 = full1; n0 = full1 - newSpan; }
    viewT0 = n0; viewT1 = n1;
    renderAll(lastData);
  }, { passive: false });

  canvas.addEventListener('mousedown', e => {
    if (!lastData) return;
    const rect = canvas.getBoundingClientRect();
    dragState = { startX: e.clientX, t0: viewT0, t1: viewT1, pw: rect.width - padL - padR };
  });

  canvas.addEventListener('mousemove', e => {
    if (!lastData) return;
    const rect = canvas.getBoundingClientRect();
    const pw = rect.width - padL - padR;
    if (dragState) {
      const dx = e.clientX - dragState.startX;
      const dt = -dx / dragState.pw * (dragState.t1 - dragState.t0);
      const full0 = lastData.t[0], full1 = lastData.t[lastData.t.length - 1];
      const span = dragState.t1 - dragState.t0;
      let n0 = dragState.t0 + dt;
      if (n0 < full0) n0 = full0;
      if (n0 + span > full1) n0 = full1 - span;
      viewT0 = n0; viewT1 = n0 + span;
      renderAll(lastData);
      return;
    }
    const ratio = (e.clientX - rect.left - padL) / pw;
    if (ratio >= 0 && ratio <= 1) {
      hoverT = viewT0 + ratio * (viewT1 - viewT0);
      updateHoverReadout();
      renderAll(lastData);
    }
  });

  canvas.addEventListener('mouseleave', () => {
    if (!dragState) { hoverT = null; renderAll(lastData); }
  });
}

window.addEventListener('mouseup', () => { dragState = null; });
['c-pos', 'c-vel', 'c-err', 'c-acc'].forEach(attachChartEvents);

function nearestTimeIdx(t, targetT) {
  let idx = 0, best = 1e9;
  for (let i = 0; i < t.length; i++) {
    const d = Math.abs(t[i] - targetT);
    if (d < best) { best = d; idx = i; }
  }
  return idx;
}

function updateHoverReadout() {
  if (!lastData || hoverT === null) return;
  const ax = activeAxis(lastData);
  const idx = nearestTimeIdx(lastData.t, hoverT);
  const pTrue = posMode === 'lead' ? lastData[`c${ax}_tr_lead`][idx] : lastData[`c${ax}_true`][idx];
  const pImm  = posMode === 'lead' ? lastData[`c${ax}_p_imm`][idx]   : lastData[`c${ax}_imm`][idx];
  const vTrue = lastData[`v${ax}_true`][idx];
  const vImm  = lastData[`v${ax}_imm`][idx];
  const aImm  = lastData[`a${ax}_imm`][idx];
  const muStr = lastData.meta.has_agile
    ? `μ_ca=${lastData.mu_ca[idx].toFixed(2)} μ_ag=${lastData.mu_agile[idx].toFixed(2)}`
    : `μ_ca=${lastData.mu_ca[idx].toFixed(2)}`;
  document.getElementById('hover-readout').textContent =
    `t=${lastData.t[idx].toFixed(3)}s | ${ax}_true=${pTrue.toFixed(2)}m ${ax}_imm=${pImm.toFixed(2)}m | v_true=${vTrue.toFixed(2)} v_imm=${vImm.toFixed(2)} | a_imm=${aImm.toFixed(2)} ${muStr}`;
}

function drawTopDownXY(d) {
  const canvas = document.getElementById('c-xy');
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.parentElement.getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return;
  canvas.width = Math.round(rect.width * dpr);
  canvas.height = Math.round(rect.height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.scale(dpr, dpr);
  const W = rect.width, H = rect.height;
  const pad = { l: 48, r: 16, t: 10, b: 22 };
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;

  const t = d.t;
  const t0 = viewT0 ?? t[0], t1 = viewT1 ?? t[t.length - 1];
  const tx = xyMode === 'lead' ? d.cx_tr_lead : d.cx_true;
  const ty = xyMode === 'lead' ? d.cy_tr_lead : d.cy_true;
  const cvx = xyMode === 'lead' ? d.cx_p_cv : d.cx_cv;
  const cvy = xyMode === 'lead' ? d.cy_p_cv : d.cy_cv;
  const imx = xyMode === 'lead' ? d.cx_p_imm : d.cx_imm;
  const imy = xyMode === 'lead' ? d.cy_p_imm : d.cy_imm;

  let xLo = Infinity, xHi = -Infinity, yLo = Infinity, yHi = -Infinity;
  const scan = (ax, ay) => {
    for (let i = 0; i < t.length; i++) {
      if (ax[i] < xLo) xLo = ax[i]; if (ax[i] > xHi) xHi = ax[i];
      if (ay[i] < yLo) yLo = ay[i]; if (ay[i] > yHi) yHi = ay[i];
    }
  };
  scan(tx, ty); scan(imx, imy); scan(cvx, cvy);
  const xSpan = Math.max(0.6, xHi - xLo);
  const ySpan = Math.max(0.6, yHi - yLo);
  const xMid = 0.5 * (xLo + xHi), yMid = 0.5 * (yLo + yHi);
  // Keep aspect ratio reasonable when plotting 2D, or fit box with padding
  const scale = Math.min(pw / (xSpan * 1.18), ph / (ySpan * 1.18));
  const halfW = (pw / scale) * 0.5, halfH = (ph / scale) * 0.5;
  const minX = xMid - halfW, maxX = xMid + halfW;
  const minY = yMid - halfH, maxY = yMid + halfH;
  const X = v => pad.l + (v - minX) / (maxX - minX) * pw;
  const Y = v => pad.t + (1 - (v - minY) / (maxY - minY)) * ph;

  ctx.clearRect(0, 0, W, H);
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.16)';
  ctx.fillStyle = '#94a3b8';
  ctx.font = '10px monospace';
  for (let i = 0; i <= 4; i++) {
    const xv = minX + (maxX - minX) * i / 4;
    const x = X(xv);
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ph); ctx.stroke();
    ctx.textAlign = 'center';
    ctx.fillText(xv.toFixed(1) + 'm', x, H - 5);

    const yv = minY + (maxY - minY) * i / 4;
    const y = Y(yv);
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(pad.l + pw, y); ctx.stroke();
    ctx.textAlign = 'right';
    ctx.fillText(yv.toFixed(1), pad.l - 6, y + 3);
  }

  ctx.save();
  ctx.beginPath(); ctx.rect(pad.l, pad.t, pw, ph); ctx.clip();

  if (xyMode === 'now') {
    ctx.fillStyle = 'rgba(148,163,184,0.45)';
    for (let i = 0; i < t.length; i++) {
      if (t[i] < t0 || t[i] > t1) continue;
      ctx.fillRect(X(d.cx_obs[i]) - 1.2, Y(d.cy_obs[i]) - 1.2, 2.4, 2.4);
    }
  }

  const drawPath = (ax, ay, color, lw, dash = []) => {
    ctx.beginPath();
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash);
    let started = false;
    for (let i = 0; i < t.length; i++) {
      if (t[i] < t0 || t[i] > t1) continue;
      const px = X(ax[i]), py = Y(ay[i]);
      if (!started) { ctx.moveTo(px, py); started = true; } else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  };

  drawPath(tx, ty, '#f8fafc', 2.0);
  drawPath(cvx, cvy, '#38bdf8', 1.6, [5, 4]);
  drawPath(imx, imy, '#f43f5e', 2.1);

  if (hoverT !== null && hoverT >= t0 && hoverT <= t1) {
    const hi = nearestTimeIdx(t, hoverT);
    const dot = (px, py, c) => {
      ctx.beginPath(); ctx.arc(X(px), Y(py), 4.2, 0, 2 * Math.PI);
      ctx.fillStyle = c; ctx.fill();
    };
    dot(tx[hi], ty[hi], '#f8fafc');
    dot(cvx[hi], cvy[hi], '#38bdf8');
    dot(imx[hi], imy[hi], '#f43f5e');
  }
  ctx.restore();
}

function drawChart(canvasId, t, a_mag, series, yMin, yMax, rightSeriesList = null) {
  const canvas = document.getElementById(canvasId);
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.parentElement.getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return;
  canvas.width = Math.round(rect.width * dpr);
  canvas.height = Math.round(rect.height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.scale(dpr, dpr);
  const W = rect.width, H = rect.height;
  const pad = { l: 48, r: rightSeriesList ? 40 : 14, t: 10, b: 22 };
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;

  const t0 = viewT0 ?? t[0], t1 = viewT1 ?? t[t.length - 1];
  const X = v => pad.l + (v - t0) / (t1 - t0) * pw;
  const Y = v => pad.t + (1 - (v - yMin) / (yMax - yMin)) * ph;

  ctx.clearRect(0, 0, W, H);
  ctx.save();
  ctx.beginPath();
  ctx.rect(pad.l, pad.t, pw, ph);
  ctx.clip();

  ctx.fillStyle = 'rgba(245, 158, 11, 0.12)';
  let inB = false, bx = 0;
  for (let i = 0; i < t.length; i++) {
    const b = a_mag[i] > 1.0;
    if (b && !inB) { inB = true; bx = X(t[i]); }
    else if (!b && inB) { inB = false; ctx.fillRect(bx, pad.t, X(t[i]) - bx, ph); }
  }
  if (inB) ctx.fillRect(bx, pad.t, X(t[t.length - 1]) - bx, ph);

  if (rightSeriesList) {
    const Yr = v => pad.t + (1 - v / 1.05) * ph;
    rightSeriesList.forEach((rs, idx) => {
      if (idx === 0) {
        ctx.beginPath();
        ctx.moveTo(X(t[0]), Yr(0));
        for (let i = 0; i < t.length; i++) ctx.lineTo(X(t[i]), Yr(rs.data[i]));
        ctx.lineTo(X(t[t.length - 1]), Yr(0));
        ctx.closePath();
        ctx.fillStyle = rs.fill || 'rgba(167, 139, 250, 0.16)';
        ctx.fill();
      }
      ctx.beginPath();
      for (let i = 0; i < t.length; i++) {
        const x = X(t[i]), y = Yr(rs.data[i]);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.strokeStyle = rs.color || '#a78bfa';
      ctx.lineWidth = 1.4;
      ctx.stroke();
    });
  }

  series.forEach(s => {
    if (s.dots) {
      ctx.fillStyle = s.color;
      for (let i = 0; i < t.length; i++) {
        if (t[i] < t0 || t[i] > t1) continue;
        ctx.fillRect(X(t[i]) - 1.2, Y(s.data[i]) - 1.2, 2.4, 2.4);
      }
      return;
    }
    ctx.beginPath();
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.lw || 1.8;
    ctx.setLineDash(s.dash || []);
    let started = false;
    for (let i = 0; i < t.length; i++) {
      const x = X(t[i]), y = Y(s.data[i]);
      if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  });

  if (hoverT !== null && hoverT >= t0 && hoverT <= t1) {
    const hx = X(hoverT);
    ctx.strokeStyle = 'rgba(226, 232, 240, 0.45)';
    ctx.lineWidth = 1;
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(hx, pad.t); ctx.lineTo(hx, pad.t + ph); ctx.stroke();
    ctx.setLineDash([]);
  }
  ctx.restore();

  ctx.strokeStyle = 'rgba(148, 163, 184, 0.16)';
  ctx.fillStyle = '#94a3b8';
  ctx.font = '10px monospace';
  ctx.lineWidth = 1;
  const nGrid = 4;
  for (let i = 0; i <= nGrid; i++) {
    const val = yMin + (yMax - yMin) * i / nGrid;
    const y = Y(val);
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(pad.l + pw, y); ctx.stroke();
    ctx.textAlign = 'right';
    ctx.fillText(val.toFixed(yMax - yMin >= 15 ? 0 : 2), pad.l - 6, y + 3);
  }
  const span = t1 - t0;
  const step = span > 5.0 ? 1.0 : (span > 2.5 ? 0.5 : (span > 1.0 ? 0.2 : 0.1));
  ctx.textAlign = 'center';
  for (let s = Math.ceil(t0 / step) * step; s <= t1 + 1e-6; s += step) {
    const x = X(s);
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ph); ctx.stroke();
    ctx.fillText(s.toFixed(step < 0.5 ? 2 : 1) + 's', x, H - 5);
  }
  if (rightSeriesList) {
    const Yr = v => pad.t + (1 - v / 1.05) * ph;
    ctx.fillStyle = '#a78bfa'; ctx.textAlign = 'left';
    ctx.fillText('1.0', pad.l + pw + 5, Yr(1.0) + 3);
    ctx.fillText('0.5', pad.l + pw + 5, Yr(0.5) + 3);
    ctx.fillText('0.0', pad.l + pw + 5, Yr(0.0) + 3);
  }
}

function autoRange(arrays, minSpan = 0.5, forceZeroMin = false) {
  let lo = Infinity, hi = -Infinity;
  arrays.forEach(arr => {
    for (let i = 0; i < arr.length; i++) {
      if (arr[i] < lo) lo = arr[i];
      if (arr[i] > hi) hi = arr[i];
    }
  });
  if (forceZeroMin) lo = 0;
  const span = Math.max(minSpan, hi - lo);
  const pad = span * 0.12;
  return [forceZeroMin ? 0 : lo - pad, hi + pad];
}

function renderAll(d) {
  const m = d.metrics;
  const ax = activeAxis(d);
  const fmtDiff = (imm, cv, unit) => {
    const diff = imm - cv;
    const cls = diff <= 0 ? 'good' : 'bad';
    const sign = diff <= 0 ? '' : '+';
    return [`<span class="${cls}">${imm} ${unit}</span>`, `基线CV: ${cv} ${unit} (<span class="${cls}">${sign}${diff.toFixed(2)}</span>)`];
  };
  const [mv, mvs] = fmtDiff(m.rmse_v_imm, m.rmse_v_cv, 'm/s');
  const [me, mes] = fmtDiff(m.rmse_e_imm, m.rmse_e_cv, 'cm');
  const [ms, mss] = fmtDiff(m.rmse_st_imm, m.rmse_st_cv, 'cm');
  const [ma, mas] = fmtDiff(m.rmse_all_3d_imm, m.rmse_all_3d_cv, 'cm');
  document.getElementById('lbl-axis-v').textContent = `v_${d.meta.primary_axis}`;
  document.getElementById('m-v').innerHTML = mv; document.getElementById('m-v-sub').innerHTML = mvs;
  document.getElementById('m-e').innerHTML = me; document.getElementById('m-e-sub').innerHTML = mes + ` | 3D: ${m.rmse_3d_imm}/${m.rmse_3d_cv}`;
  document.getElementById('m-st').innerHTML = ms; document.getElementById('m-st-sub').innerHTML = mss + ` | 错板: ${m.mm_imm}/${m.mm_cv}`;
  document.getElementById('m-all3d').innerHTML = ma; document.getElementById('m-all3d-sub').innerHTML = mas;

  document.getElementById('pos-title').textContent = `2. ${ax.toUpperCase()} 轴位置坐标 ${ax}(t) (m)`;
  document.getElementById('vel-title').textContent = `3. ${ax.toUpperCase()} 轴速度拟合 v_${ax} (m/s)`;
  document.getElementById('err-title').textContent =
    `4. ${state.lead_ms.toFixed(0)}ms ${errMode === '3d' ? '3D 总' : ax.toUpperCase() + ' 轴'}超前位置预测误差 (cm)`;
  document.getElementById('acc-title').textContent = `5. ${ax.toUpperCase()} 轴加速度响应 a_${ax} (m/s²) 与模式概率 μ`;

  const aMag = d.ax_true.map((vx, i) => Math.hypot(vx, d.ay_true[i]));
  drawTopDownXY(d);

  const posSeries = posMode === 'lead'
    ? [
        { data: d[`c${ax}_tr_lead`], color: '#f8fafc', lw: 2.0 },
        { data: d[`c${ax}_p_cv`],    color: '#38bdf8', lw: 1.7, dash: [5, 4] },
        { data: d[`c${ax}_p_imm`],   color: '#f43f5e', lw: 2.1 },
      ]
    : [
        { data: d[`c${ax}_obs`],  color: 'rgba(148,163,184,0.55)', dots: true },
        { data: d[`c${ax}_true`], color: '#f8fafc', lw: 2.0 },
        { data: d[`c${ax}_cv`],   color: '#38bdf8', lw: 1.7, dash: [5, 4] },
        { data: d[`c${ax}_imm`],  color: '#f43f5e', lw: 2.1 },
      ];
  const [pMin, pMax] = autoRange(posSeries.map(s => s.data), 0.5);
  drawChart('c-pos', d.t, aMag, posSeries, pMin, pMax);

  const vTrue = d[`v${ax}_true`], vCv = d[`v${ax}_cv`], vImm = d[`v${ax}_imm`];
  const [vMin, vMax] = autoRange([vTrue, vCv, vImm], 2.0);
  drawChart('c-vel', d.t, aMag, [
    { data: vTrue, color: '#f8fafc', lw: 2.0 },
    { data: vCv,   color: '#38bdf8', lw: 1.7, dash: [5, 4] },
    { data: vImm,  color: '#f43f5e', lw: 2.2 },
  ], vMin, vMax);

  const errCv = errMode === '3d'
    ? d.err3d_cv
    : d[`c${ax}_p_cv`].map((v, i) => Math.abs(v - d[`c${ax}_tr_lead`][i]) * 100.0);
  const errImm = errMode === '3d'
    ? d.err3d_imm
    : d[`c${ax}_p_imm`].map((v, i) => Math.abs(v - d[`c${ax}_tr_lead`][i]) * 100.0);
  const [eMin, eMax] = autoRange([errCv, errImm], 12.0, true);
  drawChart('c-err', d.t, aMag, [
    { data: errCv,  color: '#38bdf8', lw: 1.7, dash: [5, 4] },
    { data: errImm, color: '#f43f5e', lw: 2.1 },
  ], eMin, eMax);

  const aTrue = d[`a${ax}_true`], aImm = d[`a${ax}_imm`], aCa = d[`a${ax}_ca`];
  const [aMin, aMax] = autoRange([aTrue, aImm, aCa], 8.0);
  const rightList = [{ data: d.mu_ca, color: '#a78bfa', fill: 'rgba(167, 139, 250, 0.16)' }];
  document.getElementById('leg-mu-agile').style.display = d.meta.has_agile ? 'flex' : 'none';
  if (d.meta.has_agile) {
    rightList.push({ data: d.mu_agile, color: '#eab308' });
  }
  drawChart('c-acc', d.t, aMag, [
    { data: aTrue, color: '#94a3b8', lw: 1.4, dash: [4, 4] },
    { data: aCa,   color: '#2dd4bf', lw: 1.5 },
    { data: aImm,  color: '#fb923c', lw: 2.1 },
  ], aMin, aMax, rightList);
}

function populateScenarioSelect(data, selectId = null) {
  const sel = document.getElementById('sim');
  const prev = selectId || sel.value || 'configs/sim/rm_omni_cruise_burst.yaml';
  sel.innerHTML = '';
  data.groups.forEach(g => {
    const og = document.createElement('optgroup');
    og.label = g.label;
    g.items.forEach(item => {
      const opt = document.createElement('option');
      opt.value = item.id;
      opt.textContent = item.label;
      if (item.id === prev) opt.selected = true;
      og.appendChild(opt);
    });
    sel.appendChild(og);
  });
  updateCustomButtons();
}

function updateCustomButtons() {
  const val = document.getElementById('sim').value || '';
  const isCustom = val.startsWith('configs/sim/rm_custom_');
  document.getElementById('btn-load-custom').style.display = isCustom ? 'inline-block' : 'none';
  document.getElementById('btn-del-custom').style.display = isCustom ? 'inline-block' : 'none';
}

function setEditorMode(on, triggerRun = true) {
  editorMode = on;
  const panel = document.getElementById('editor-panel');
  const btn = document.getElementById('btn-toggle-editor');
  panel.style.display = on ? 'block' : 'none';
  btn.textContent = on ? '退出轨迹编辑' : '✏️ 在线编辑轨迹';
  btn.classList.toggle('active', on);
  if (on && editor) {
    requestAnimationFrame(() => editor.render());
  }
  if (triggerRun) {
    viewT0 = null;
    viewT1 = null;
    runSim();
  }
}

function toggleEditorMode() {
  setEditorMode(!editorMode, true);
}

async function loadSelectedCustom() {
  const simId = document.getElementById('sim').value;
  if (!simId) return;
  const resp = await fetch('/api/scenario_data?sim=' + encodeURIComponent(simId));
  const data = await resp.json();
  if (!data.ok || !data.editable) {
    document.getElementById('scenario-meta').textContent = data.error || '当前工况不可编辑';
    return;
  }
  editor.loadFromScenarioData(data);
  setEditorMode(true, true);
}

async function saveCustomScenario() {
  if (!editor) return;
  const nameInput = document.getElementById('ed-save-name');
  const name = (nameInput.value || '').trim();
  const resp = await fetch('/api/save_scenario', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      name,
      trajectory: editor.getPayload(),
      sensor: {
        pixel_sigma: state.pixel_sigma,
        colored_noise: document.getElementById('colored_noise').checked,
        optimize_yaw: document.getElementById('optimize_yaw').checked,
      },
    }),
  });
  const res = await resp.json();
  if (!res.ok) {
    document.getElementById('scenario-meta').textContent = '保存失败: ' + (res.error || '未知错误');
    return;
  }
  populateScenarioSelect(res.scenarios, res.id);
  document.getElementById('scenario-meta').textContent = `已保存自定义工况: ${res.id}`;
}

async function deleteSelectedCustom() {
  const simId = document.getElementById('sim').value;
  if (!simId.startsWith('configs/sim/rm_custom_')) return;
  const resp = await fetch('/api/delete_scenario', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ id: simId }),
  });
  const res = await resp.json();
  if (!res.ok) {
    document.getElementById('scenario-meta').textContent = '删除失败: ' + (res.error || '未知错误');
    return;
  }
  populateScenarioSelect(res.scenarios, 'configs/sim/rm_omni_cruise_burst.yaml');
  if (editorMode) setEditorMode(false, false);
  viewT0 = null;
  viewT1 = null;
  runSim();
}

async function initScenarios() {
  editor = new TrajectoryEditor({
    onChange: () => {
      if (editorMode) {
        viewT0 = null;
        viewT1 = null;
        scheduleRun();
      }
    },
  });
  const resp = await fetch('/api/scenarios');
  const data = await resp.json();
  populateScenarioSelect(data, 'configs/sim/rm_omni_cruise_burst.yaml');
  updateYaml();
  runSim();
}

window.addEventListener('resize', () => {
  if (editor && editorMode) editor.render();
  if (lastData) renderAll(lastData);
});
initScenarios();
