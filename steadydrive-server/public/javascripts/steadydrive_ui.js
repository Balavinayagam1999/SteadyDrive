// steadydrive_ui.js — SteadyDrive monitor: live charts, load tank, power
// gauge, speed control and start/stop.
//
// Talks to the server over socket.io (same pattern as the Assignment 3
// beatbox_ui.js): it polls 'status' 10×/s and sends 'target', 'start' and
// 'stop'; each gets a '<command>-reply' carrying steadydrive's JSON reply.
//
// Charts: speed (RPM + target), motor power (power sent + weight feedforward)
// and electrical power (W). Separate charts rather than one with two y-axes,
// because RPM, % and W are different scales. Hovering shows a crosshair
// across the charts with the values at that moment.
//
// Speed control: the slider and number box only edit the value; it is sent
// when you press "Set speed" or Enter, so dragging the slider doesn't fire a
// stream of changes. Preset buttons send immediately.

'use strict';

const WINDOW_S = 30;            // visible history
const KEEP_S = 60;              // history kept in memory
const GAP_S = 0.5;              // longer gaps (offline / paused) break the line
const TABLE_ROWS = 10;

// ---------------- data ----------------

let samples = [];               // { t, target, rpm, power, ff, weight }
let paused = false;
let hoverT = null;              // time under the mouse (s), or null
let dirty = true;
let lastTableT = -Infinity;
let tableRows = [];

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(v) ? '–' : v.toFixed(d));

function addSample(s) {
  const t = s.t_ms / 1000;
  // Controller restarted → its clock starts again from 0.
  if (samples.length && t < samples[samples.length - 1].t) {
    samples = [];
    tableRows = [];
    lastTableT = -Infinity;
  }
  samples.push({
    t,
    target: s.target_rpm,
    rpm: s.rpm,
    power: s.power_sent,
    ff: s.ff_out,
    weight: s.weight_kg,
    amps: typeof s.current_mA === 'number' ? s.current_mA / 1000 : null,
    watts: typeof s.power_mW === 'number' ? s.power_mW / 1000 : null,
  });
  while (samples.length && samples[0].t < t - KEEP_S) samples.shift();

  if (t - lastTableT >= 1) {
    lastTableT = t;
    tableRows.unshift(samples[samples.length - 1]);
    tableRows.length = Math.min(tableRows.length, TABLE_ROWS);
    renderTable();
  }
  dirty = true;
}

// ---------------- status, tiles, table ----------------

function setStatus(kind, text) {
  const el = $('status');
  el.dataset.kind = kind;
  el.querySelector('.status-text').textContent = text;
  el.querySelector('.status-icon').textContent =
    kind === 'good' ? '●' : kind === 'warning' ? '■' : kind === 'critical' ? '▲' : '●';
}

function updateHeader(s) {
  updateControls(s);
  updateTank(s);
  updatePowerGauge(s);
  updateRunStop(s);
  if (!s.online) {
    setStatus('critical', 'Controller offline');
    return;
  }
  if (s.state === 'FAULT') setStatus('critical', `Fault: ${(s.faults || []).join(', ') || 'unknown'}`);
  else if (s.state === 'RUNNING') setStatus('good', 'Running');
  else setStatus('warning', 'Stopped');

  $('gains').textContent =
    `Kp ${s.kp} · Ki ${s.ki} · Kd ${s.kd} · k_ff ${s.k_ff} %/kg` +
    (s.loop_overruns ? ` · ${s.loop_overruns} loop overruns` : '');
  $('v-rpm').textContent = fmt(s.rpm);
  $('v-target').textContent = fmt(s.target_rpm, 0);
  $('v-power').textContent = fmt(s.power_sent);
  $('v-ff').textContent = fmt(s.ff_out);
  $('v-weight').textContent = s.weight_kg === null ? '–' : fmt(s.weight_kg, 3);
  const hasIna = typeof s.current_mA === 'number';
  $('v-amps').textContent = hasIna ? fmt(s.current_mA / 1000, 3) : '–';
  $('v-watts').textContent = hasIna ? fmt(s.power_mW / 1000, 2) : '–';
  $('v-volts').textContent = hasIna ? fmt(s.voltage_mV / 1000, 2) : '–';
}

function renderTable() {
  const body = $('table-body');
  body.textContent = '';
  for (const r of tableRows) {
    const tr = document.createElement('tr');
    for (const v of [`${r.t.toFixed(1)} s`, fmt(r.target, 0), fmt(r.rpm), fmt(r.power), fmt(r.ff),
                     r.weight === null ? '–' : fmt(r.weight, 3),
                     r.amps === null ? '–' : fmt(r.amps, 3), r.watts === null ? '–' : fmt(r.watts, 2)]) {
      const td = document.createElement('td');
      td.textContent = v;
      tr.appendChild(td);
    }
    body.appendChild(tr);
  }
}

// ---------------- charts ----------------

function cssVar(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

function niceStep(range, ticks) {
  const raw = range / ticks;
  const mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const n = raw / mag;
  return (n <= 1 ? 1 : n <= 2 ? 2 : n <= 2.5 ? 2.5 : n <= 5 ? 5 : 10) * mag;
}

class LineChart {
  // series: [{ key, label, color: '--var', dashed }], fixedY: [min, max] or null
  constructor(canvas, series, fixedY, unit, minSpan = 40) {
    this.minSpan = minSpan;     // smallest y range when fitting to data
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.series = series;
    this.fixedY = fixedY;
    this.unit = unit;
    this.pad = { l: 44, r: 92, t: 10, b: 24 };

    canvas.addEventListener('mousemove', (e) => this.onHover(e));
    canvas.addEventListener('mouseleave', () => { hoverT = null; hideTooltip(); dirty = true; });
  }

  plotArea() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    return { x0: this.pad.l, x1: w - this.pad.r, y0: this.pad.t, y1: h - this.pad.b, w, h };
  }

  onHover(e) {
    if (!samples.length) return;
    const r = this.canvas.getBoundingClientRect();
    const a = this.plotArea();
    const x = e.clientX - r.left;
    if (x < a.x0 || x > a.x1) { hoverT = null; hideTooltip(); dirty = true; return; }
    const tEnd = samples[samples.length - 1].t;
    hoverT = tEnd - WINDOW_S + ((x - a.x0) / (a.x1 - a.x0)) * WINDOW_S;
    showTooltip(e.clientX, e.clientY);
    dirty = true;
  }

  draw() {
    const { canvas, ctx } = this;
    const dpr = window.devicePixelRatio || 1;
    const a = this.plotArea();
    if (canvas.width !== Math.round(a.w * dpr) || canvas.height !== Math.round(a.h * dpr)) {
      canvas.width = Math.round(a.w * dpr);
      canvas.height = Math.round(a.h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, a.w, a.h);

    const ink2 = cssVar('--text-secondary'), grid = cssVar('--grid'), axis = cssVar('--axis');
    const surface = cssVar('--surface-1');
    ctx.font = '11px system-ui, -apple-system, "Segoe UI", sans-serif';

    const tEnd = samples.length ? samples[samples.length - 1].t : WINDOW_S;
    const tStart = tEnd - WINDOW_S;
    const visible = samples.filter((s) => s.t >= tStart - 1);

    // Y range
    let yMin, yMax;
    if (this.fixedY) {
      [yMin, yMax] = this.fixedY;
    } else {
      // Fit to the data (a line chart needs no zero baseline), so a dip of a
      // few RPM at 150 is visible. At least MIN_SPAN wide so noise isn't magnified.
      const MIN_SPAN = this.minSpan;
      let lo = Infinity, hi = -Infinity;
      for (const s of visible) for (const sr of this.series) {
        const v = s[sr.key];
        if (typeof v === 'number') { lo = Math.min(lo, v); hi = Math.max(hi, v); }
      }
      if (!Number.isFinite(lo)) { lo = 0; hi = MIN_SPAN; }
      if (hi - lo < MIN_SPAN) { const mid = (hi + lo) / 2; lo = mid - MIN_SPAN / 2; hi = mid + MIN_SPAN / 2; }
      const pad = (hi - lo) * 0.08;
      const step = niceStep(hi - lo + 2 * pad, 4);
      yMin = Math.floor((lo - pad) / step) * step;
      yMax = Math.ceil((hi + pad) / step) * step;
    }
    const step = niceStep(yMax - yMin, 4);
    const X = (t) => a.x0 + ((t - tStart) / WINDOW_S) * (a.x1 - a.x0);
    const Y = (v) => a.y1 - ((v - yMin) / (yMax - yMin)) * (a.y1 - a.y0);

    // Grid + y ticks
    ctx.lineWidth = 1;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (let v = yMin; v <= yMax + 1e-9; v += step) {
      const y = Math.round(Y(v)) + 0.5;
      ctx.strokeStyle = v === yMin ? axis : grid;
      ctx.beginPath(); ctx.moveTo(a.x0, y); ctx.lineTo(a.x1, y); ctx.stroke();
      ctx.fillStyle = ink2;
      ctx.fillText(`${+v.toFixed(1)}`, a.x0 - 6, y);
    }
    // X ticks every 5 s, labelled relative to now
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let k = 0; k <= WINDOW_S; k += 5) {
      const x = X(tStart + k);
      ctx.fillStyle = ink2;
      ctx.fillText(k === WINDOW_S ? 'now' : `−${WINDOW_S - k} s`, x, a.y1 + 6);
    }

    // Lines (clipped to the plot area)
    ctx.save();
    ctx.beginPath();
    ctx.rect(a.x0, a.y0 - 2, a.x1 - a.x0, a.y1 - a.y0 + 4);
    ctx.clip();
    for (const sr of this.series) {
      ctx.strokeStyle = sr.dashed ? ink2 : cssVar(sr.color);
      ctx.lineWidth = sr.dashed ? 1.5 : 2;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.setLineDash(sr.dashed ? [6, 4] : []);
      ctx.beginPath();
      let prevT = null;
      for (const s of visible) {
        const v = s[sr.key];
        if (typeof v !== 'number') { prevT = null; continue; }
        if (prevT === null || s.t - prevT > GAP_S) ctx.moveTo(X(s.t), Y(v));
        else ctx.lineTo(X(s.t), Y(v));
        prevT = s.t;
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.restore();

    // Direct labels at the right end: short colour tick + name/value in text ink
    if (visible.length) {
      const last = visible[visible.length - 1];
      const labels = this.series
        .filter((sr) => typeof last[sr.key] === 'number')
        .map((sr) => ({ sr, y: Y(last[sr.key]), v: last[sr.key] }))
        .sort((p, q) => p.y - q.y);
      for (let i = 1; i < labels.length; i++)          // keep labels 14 px apart
        if (labels[i].y - labels[i - 1].y < 14) labels[i].y = labels[i - 1].y + 14;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      for (const { sr, y, v } of labels) {
        ctx.strokeStyle = sr.dashed ? ink2 : cssVar(sr.color);
        ctx.lineWidth = 2;
        ctx.setLineDash(sr.dashed ? [3, 2] : []);
        ctx.beginPath(); ctx.moveTo(a.x1 + 6, y); ctx.lineTo(a.x1 + 14, y); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = cssVar('--text-primary');
        ctx.fillText(`${sr.short} ${v.toFixed(sr.decimals ?? 1)}`, a.x1 + 18, y);
      }
    }

    // Hover crosshair + points
    if (hoverT !== null && hoverT >= tStart && hoverT <= tEnd) {
      const s = nearestSample(hoverT);
      if (s) {
        const x = Math.round(X(s.t)) + 0.5;
        ctx.strokeStyle = axis;
        ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(x, a.y0); ctx.lineTo(x, a.y1); ctx.stroke();
        for (const sr of this.series) {
          const v = s[sr.key];
          if (typeof v !== 'number') continue;
          ctx.beginPath();
          ctx.arc(X(s.t), Y(v), 4, 0, 2 * Math.PI);
          ctx.fillStyle = sr.dashed ? ink2 : cssVar(sr.color);
          ctx.fill();
          ctx.lineWidth = 2;
          ctx.strokeStyle = surface;
          ctx.stroke();
        }
      }
    }

    if (!samples.length) {
      ctx.fillStyle = ink2;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('Waiting for data from the controller…', (a.x0 + a.x1) / 2, (a.y0 + a.y1) / 2);
    }
  }
}

function nearestSample(t) {
  let best = null, bestD = Infinity;
  for (let i = samples.length - 1; i >= 0; i--) {
    const d = Math.abs(samples[i].t - t);
    if (d < bestD) { best = samples[i]; bestD = d; }
    else if (samples[i].t < t) break;
  }
  return bestD <= GAP_S ? best : null;
}

// ---------------- tooltip ----------------

const tooltip = $('tooltip');

function showTooltip(cx, cy) {
  const s = hoverT === null ? null : nearestSample(hoverT);
  if (!s) { hideTooltip(); return; }
  const tEnd = samples[samples.length - 1].t;
  const rows = [
    ['--series-1', false, 'Measured RPM', fmt(s.rpm)],
    [null, true, 'Target RPM', fmt(s.target, 0)],
    ['--power-fill', false, 'Power sent', `${fmt(s.power)} %`],
    ['--ff-line', false, 'Weight feedforward', `${fmt(s.ff)} %`],
    ['--elec-line', false, 'Electrical power', s.watts === null ? '–' : `${fmt(s.watts, 2)} W`],
    [null, null, 'Motor current', s.amps === null ? '–' : `${fmt(s.amps, 3)} A`],
  ];
  tooltip.innerHTML = '';
  const head = document.createElement('div');
  head.className = 'tt-time';
  head.textContent = `${(tEnd - s.t).toFixed(1)} s ago` + (s.weight === null ? '' : ` · ${fmt(s.weight, 3)} kg`);
  tooltip.appendChild(head);
  for (const [color, dashed, label, value] of rows) {
    const row = document.createElement('div');
    row.className = 'tt-row';
    const sw = document.createElement('span');
    sw.className = dashed === null ? 'swatch' : dashed ? 'swatch swatch-dash' : 'swatch swatch-line';
    if (color) sw.style.setProperty('--c', `var(${color})`);
    const name = document.createElement('span');
    name.textContent = label;
    const val = document.createElement('b');
    val.textContent = value;
    row.append(sw, name, val);
    tooltip.appendChild(row);
  }
  tooltip.hidden = false;
  const w = tooltip.offsetWidth, h = tooltip.offsetHeight;
  let x = cx + 14, y = cy + 14;
  if (x + w > window.innerWidth - 8) x = cx - w - 14;
  if (y + h > window.innerHeight - 8) y = cy - h - 14;
  tooltip.style.left = `${x}px`;
  tooltip.style.top = `${y}px`;
}

function hideTooltip() { tooltip.hidden = true; }

// ---------------- load tank ----------------
//
// Water level = weight / max_weight_kg (the load cell's capacity, reported by
// the controller). Inside of the tank spans y = 12 … 148 in the SVG.

const TANK_TOP = 12, TANK_BOTTOM = 148;
const tankEl = $('tank');
const tankWater = $('tank-water');
tankWater.removeAttribute('transform');               // CSS transform from here on (animates)
tankWater.style.transform = `translate(0px, ${TANK_BOTTOM}px)`;

function updateTank(s) {
  const max = s.max_weight_kg || 1;
  $('tank-max').textContent = fmt(max, max < 10 ? 1 : 0);

  const kg = s.online ? s.weight_kg : null;
  if (kg === null || kg === undefined) {
    tankEl.dataset.state = 'none';
    $('tank-kg').textContent = '–';
    $('tank-pct').textContent = '';
    $('tank-note').textContent = !s.online ? 'Controller offline'
      : 'No reading yet (zeroing, or load cell not connected)';
    tankWater.style.transform = `translate(0px, ${TANK_BOTTOM}px)`;
    return;
  }

  const frac = Math.max(0, kg) / max;
  const level = Math.min(1, frac);
  // Below ~0.5 % of capacity (noise around zero) show an empty tank.
  const shown = level < 0.005 ? 0 : level;
  tankWater.style.transform = `translate(0px, ${TANK_BOTTOM - shown * (TANK_BOTTOM - TANK_TOP)}px)`;
  tankWater.style.opacity = shown === 0 ? '0' : '1';

  $('tank-kg').textContent = fmt(kg, 3);
  $('tank-pct').textContent = `${Math.round(frac * 100)} % of max`;
  if (frac > 1) {
    tankEl.dataset.state = 'over';
    $('tank-note').textContent = 'Over the load-cell maximum';
  } else {
    tankEl.dataset.state = shown === 0 ? 'empty' : 'level';
    $('tank-note').textContent = shown === 0 ? 'Empty' : 'Weight on the platform';
  }
}

// ---------------- motor power gauge ----------------
//
// Same frame as the load tank: fill = power sent to the motor, 0 … 100 %.
// The readout splits it into the weight feedforward and the PID's correction.

const pgaugeEl = $('pgauge');
const pgaugeFill = $('pgauge-fill');
pgaugeFill.style.transform = `translate(0px, ${TANK_BOTTOM}px)`;

function updatePowerGauge(s) {
  if (!s.online || typeof s.power_sent !== 'number') {
    pgaugeEl.dataset.state = 'none';
    pgaugeFill.style.transform = `translate(0px, ${TANK_BOTTOM}px)`;
    $('pgauge-pct').textContent = '–';
    $('pgauge-split').textContent = '';
    $('pgauge-note').textContent = s.online ? 'No data' : 'Controller offline';
    return;
  }
  const pct = Math.max(0, Math.min(100, s.power_sent));
  pgaugeFill.style.transform = `translate(0px, ${TANK_BOTTOM - (pct / 100) * (TANK_BOTTOM - TANK_TOP)}px)`;
  $('pgauge-pct').textContent = fmt(pct);
  $('pgauge-split').textContent = `PID ${fmt(s.pid_out)} + FF ${fmt(s.ff_out)} %`;
  $('pgauge-split').title = 'PID correction + weight feedforward';

  if (s.state === 'FAULT' || s.state === 'STOPPED') {
    pgaugeEl.dataset.state = 'off';
    $('pgauge-note').textContent = s.state === 'FAULT' ? 'Motor stopped (fault)' : 'Motor stopped';
  } else if (pct >= 99.5) {
    pgaugeEl.dataset.state = 'max';
    $('pgauge-note').textContent = 'At full power: no headroom left';
  } else {
    pgaugeEl.dataset.state = 'level';
    $('pgauge-note').textContent = `${fmt(100 - pct, 0)} % headroom left`;
  }
}

// ---------------- start / stop ----------------

const runStop = $('runstop');
let runBusy = false;

function updateRunStop(s) {
  if (!s.online) { runStop.disabled = true; return; }
  runStop.disabled = runBusy;
  if (s.state === 'RUNNING') {
    runStop.textContent = 'Stop motor';
    runStop.dataset.action = 'stop';
  } else if (s.state === 'FAULT') {
    runStop.textContent = 'Clear fault & start';
    runStop.dataset.action = 'start';
  } else {
    runStop.textContent = 'Start motor';
    runStop.dataset.action = 'start';
  }
}

runStop.addEventListener('click', async () => {
  const action = runStop.dataset.action === 'stop' ? 'stop' : 'start';
  runBusy = true;
  runStop.disabled = true;
  try {
    const reply = await sendCommandToServer(action);
    if (!reply.ok) showControlMsg(`Could not ${action} the motor: ${reply.err || 'unknown error'}.`, 'error');
    else showControlMsg(action === 'stop' ? 'Motor stopped.' : 'Motor started.');
  } catch (err) {
    showControlMsg(`Could not ${action} the motor: ${err.message}`, 'error');
  } finally {
    runBusy = false;            // the next status update re-enables and relabels the button
  }
});

// ---------------- speed control ----------------

const slider = $('speed-slider');
const speedInput = $('speed-input');
const setButton = $('speed-set');
const presetButtons = [...document.querySelectorAll('.presets button')];
const controlMsg = $('control-msg');
let maxTarget = 240;
let currentTarget = null;
let lastUserEdit = 0;           // don't overwrite what the user is typing
let sending = false;

// source 'status' = set by the live status (offline / fault) and cleared by it;
// source 'user'   = result of the user's own change, left until the next one.
function showControlMsg(text, kind = '', source = 'user') {
  controlMsg.textContent = text;
  controlMsg.dataset.kind = kind;
  controlMsg.dataset.source = source;
}

function setControlsEnabled(on) {
  for (const el of [slider, speedInput, setButton, ...presetButtons]) el.disabled = !on || sending;
}

function updateControls(s) {
  if (!s.online) {
    setControlsEnabled(false);
    showControlMsg('Controller offline: start it with  sudo ./steadydrive  on the board.', 'error', 'status');
    return;
  }
  if (s.max_target_rpm && s.max_target_rpm !== maxTarget) {
    maxTarget = s.max_target_rpm;
    slider.max = speedInput.max = String(maxTarget);
  }
  if (s.state === 'FAULT') {
    setControlsEnabled(false);
    showControlMsg(`Fault latched (${(s.faults || []).join(', ')}): the motor is stopped. ` +
                   'Fix the cause, then press "Clear fault & start".', 'error', 'status');
  } else {
    setControlsEnabled(true);
    if (controlMsg.dataset.source === 'status') showControlMsg('');
  }

  currentTarget = s.target_rpm;
  $('c-current').textContent = fmt(currentTarget, 0);
  for (const b of presetButtons)
    b.setAttribute('aria-current', String(Number(b.dataset.rpm) === Math.round(currentTarget)));

  // Follow the controller's target (e.g. changed from another tab) unless the user is editing.
  if (Date.now() - lastUserEdit > 3000 && document.activeElement !== speedInput &&
      Number(speedInput.value) !== Math.round(currentTarget)) {
    speedInput.value = slider.value = String(Math.round(currentTarget));
  }
}

async function sendTarget(rpm) {
  if (!Number.isFinite(rpm) || rpm < 0 || rpm > maxTarget) {
    showControlMsg(`Enter a speed from 0 to ${maxTarget} RPM.`, 'error');
    return;
  }
  sending = true;
  setControlsEnabled(false);
  showControlMsg(`Setting target to ${rpm} RPM…`);
  try {
    const reply = await sendCommandToServer('target', rpm);
    if (reply.ok) showControlMsg(`Target set to ${fmt(reply.target_rpm, 0)} RPM.`);
    else showControlMsg(`Not changed: ${reply.err || 'unknown error'}.`, 'error');
  } catch (err) {
    showControlMsg(`Not changed: ${err.message}`, 'error');
  } finally {
    sending = false;
    lastUserEdit = 0;           // let the display follow the controller again
    setControlsEnabled(true);
  }
}

slider.addEventListener('input', () => { speedInput.value = slider.value; lastUserEdit = Date.now(); });
speedInput.addEventListener('input', () => {
  lastUserEdit = Date.now();
  const v = Number(speedInput.value);
  if (Number.isFinite(v)) slider.value = String(Math.min(maxTarget, Math.max(0, v)));
});
$('speed-form').addEventListener('submit', (e) => {
  e.preventDefault();
  sendTarget(Number(speedInput.value));
});
for (const b of presetButtons) {
  b.addEventListener('click', () => {
    speedInput.value = slider.value = b.dataset.rpm;
    sendTarget(Number(b.dataset.rpm));
  });
}

// ---------------- wiring ----------------

const rpmChart = new LineChart($('chart-rpm'), [
  { key: 'rpm', label: 'Measured RPM', short: 'RPM', color: '--series-1' },
  { key: 'target', label: 'Target', short: 'target', dashed: true, decimals: 0 },
], null, 'RPM');

const powerChart = new LineChart($('chart-power'), [
  { key: 'power', label: 'Power sent', short: 'sent', color: '--power-fill' },
  { key: 'ff', label: 'Weight feedforward', short: 'FF', color: '--ff-line' },
], [0, 100], '%');

const wattsChart = new LineChart($('chart-watts'), [
  { key: 'watts', label: 'Electrical power', short: 'W', color: '--elec-line', decimals: 2 },
], null, 'W', 2);

function frame() {
  if (dirty) {
    dirty = false;
    rpmChart.draw();
    powerChart.draw();
    wattsChart.draw();
  }
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

new ResizeObserver(() => { dirty = true; }).observe(document.querySelector('main'));
window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { dirty = true; });

$('pause').addEventListener('click', (e) => {
  paused = !paused;
  e.currentTarget.setAttribute('aria-pressed', String(paused));
  e.currentTarget.textContent = paused ? 'Resume' : 'Pause';
});

// ---------------- server connection (socket.io, as in Assignment 3) ----------------

const socket = io.connect();
const POLL_MS = 100;            // ask for status 10×/s
const OFFLINE_MS = 600;         // no status reply for this long → controller offline
let lastStatusAt = 0;
let controllerOnline = false;

function handleStatus(s) {
  updateHeader(s);
  if (s.online && !paused) addSample(s);
}

// Send one command and wait for its '<command>-reply' (JSON from steadydrive).
function sendCommandToServer(command, arg) {
  return new Promise((resolve, reject) => {
    if (!socket.connected) { reject(new Error('the UI server is not connected.')); return; }
    const replyName = `${command}-reply`;
    const cleanup = () => {
      clearTimeout(timer);
      socket.off(replyName, onReply);
      socket.off('steadydrive-error', onError);
    };
    const onReply = (text) => {
      cleanup();
      try { resolve(JSON.parse(text)); } catch { reject(new Error('bad reply from steadydrive.')); }
    };
    const onError = (msg) => { cleanup(); reject(new Error(msg)); };
    const timer = setTimeout(() => { cleanup(); reject(new Error('no reply (is steadydrive running?).')); }, 1500);
    socket.on(replyName, onReply);
    socket.on('steadydrive-error', onError);
    if (arg === undefined) socket.emit(command);
    else socket.emit(command, arg);
  });
}

socket.on('status-reply', (text) => {
  let s;
  try { s = JSON.parse(text); } catch { return; }
  if (!s.ok) return;
  lastStatusAt = Date.now();
  controllerOnline = true;
  handleStatus({ online: true, ...s });
});

// Poll like the Assignment 3 page does with setInterval + emit.
window.setInterval(() => {
  if (socket.connected) socket.emit('status');
  if (controllerOnline && Date.now() - lastStatusAt > OFFLINE_MS) {
    controllerOnline = false;
    handleStatus({ online: false });
  }
}, POLL_MS);

socket.on('connect', () => {
  if (controlMsg.dataset.source === 'status') showControlMsg('');
});
socket.on('disconnect', () => {
  controllerOnline = false;
  setStatus('critical', 'UI server offline');
  setControlsEnabled(false);
  runStop.disabled = true;
  showControlMsg('UI server offline: start it with  cd steadydrive-server && node server.js  on the board.', 'error', 'status');
});
// First status poll after page load: if steadydrive isn't running, say so.
setTimeout(() => { if (!controllerOnline && socket.connected) handleStatus({ online: false }); }, 1500);
